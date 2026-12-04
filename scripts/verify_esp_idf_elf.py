#!/usr/bin/env python3
"""
Automated ELF/MAP verification script for embedded_pidr ESP-IDF builds.

Verifies:
1. Placement of all embedded_pidr symbols (IRAM vs Flash) against expected mode
   (--expect-iram or --expect-flash).
2. Non-critical units (pidr_prepare, pidr_lifecycle except pidr_get_sample_id,
   pidr_diagnostics) remain in Flash even when CONFIG_EMBEDDED_PIDR_IN_IRAM=y.
3. External call targets from critical-path functions (IRAM, ROM, or Flash).
4. Hardware FMA instruction presence (madd.s on Xtensa, fmadd.s on RV32F, or
   software fmaf() calls on FPU-less targets).
5. Library Flash/IRAM/DRAM footprint from the linker .map file.
"""

import argparse
import re
import subprocess
import sys
from pathlib import Path

CRITICAL_SYMBOLS = [
    "pidr_update",
    "pidr_update_variable_dt",
    "pidr_apply_tracking",
    "pidr_apply_tracking_for_sample",
    "pidr_get_sample_id",
    "pidr_pid_eval_fixed",
    "pidr_pid_eval_variable_dt",
    "pidr_pid_commit",
    "pidr_resonator_eval",
    "pidr_resonator_commit",
    "pidr_aw_step_alpha",
    "pidr_aw_apply_integral",
    "pidr_aw_apply_resonators",
]

NON_CRITICAL_SYMBOLS = [
    "pidr_prepare",
    "pidr_validate_model",
    "pidr_invalidate_model",
    "pidr_init",
    "pidr_attach_workspace",
    "pidr_reset",
    "pidr_invalidate_controller",
    "pidr_make_harmonics",
    "pidr_get_diagnostics",
]


def run_tool(cmd):
    res = subprocess.run(cmd, capture_output=True, text=True, check=True)
    return res.stdout


def parse_sections(readelf_bin, elf_path):
    out = run_tool([readelf_bin, "-W", "-S", str(elf_path)])
    sections = []
    # Match: [ 9] .iram0.text PROGBITS 40080404 00d404 00b7df 00 AX ...
    pat = re.compile(
        r"\[\s*\d+\]\s+(\S+)\s+(\S+)\s+([0-9a-fA-F]+)\s+[0-9a-fA-F]+\s+([0-9a-fA-F]+)\s+\S+\s+(\S*)"
    )
    for line in out.splitlines():
        m = pat.search(line)
        if not m:
            continue
        name, stype, addr_hex, size_hex, flags = m.groups()
        addr = int(addr_hex, 16)
        size = int(size_hex, 16)
        if size > 0 and "A" in flags:
            sections.append((name, addr, addr + size, flags))
    return sections


def classify_address(addr, sections):
    for name, start, end, _flags in sections:
        if start <= addr < end:
            lname = name.lower()
            if "iram" in lname or "tcm" in lname:
                return ("IRAM", name)
            if "flash" in lname or "irom" in lname or "drom" in lname:
                return ("FLASH", name)
            if "dram" in lname or "bss" in lname or "data" in lname:
                return ("DRAM", name)
            return ("OTHER", name)
    # Symbols outside allocated ELF sections on ESP32 targets are typically ROM (A)
    return ("ROM", "<rom/abs>")


def parse_symbols(nm_bin, elf_path):
    out = run_tool([nm_bin, "-n", "--print-size", str(elf_path)])
    syms = {}
    for line in out.splitlines():
        parts = line.split()
        if len(parts) == 4:
            addr = int(parts[0], 16)
            size = int(parts[1], 16)
            stype = parts[2]
            name = parts[3]
            syms[name] = (addr, size, stype)
        elif len(parts) == 3:
            addr = int(parts[0], 16)
            stype = parts[1]
            name = parts[2]
            syms[name] = (addr, 0, stype)
    return syms


def analyze_disassembly(objdump_bin, elf_path, syms, sections, target_arch):
    fma_count = 0
    ext_calls = {}  # caller -> set of (callee_name, region, section)

    for fn in CRITICAL_SYMBOLS:
        if fn not in syms:
            continue
        addr, size, _ = syms[fn]
        if size == 0:
            continue
        out = run_tool([
            objdump_bin, "-d",
            f"--start-address=0x{addr:x}",
            f"--stop-address=0x{addr + size:x}",
            str(elf_path),
        ])
        for line in out.splitlines():
            if target_arch == "xtensa":
                if re.search(r"\bmadd\.s\b|\bmsub\.s\b", line):
                    fma_count += 1
                m = re.search(r"\b(?:call0|call4|call8|call12|callx0|callx4|callx8|callx12|j)\s+([0-9a-fA-F]+)\s+<([^+>]+)>", line)
            else:
                if re.search(r"\bfmadd\.s\b|\bfmsub\.s\b|\bfnmadd\.s\b|\bfnmsub\.s\b", line):
                    fma_count += 1
                m = re.search(r"(?:\b(?:jal|call|tail|j)\s+(?:[a-z0-9]+,)?\s*|#\s*)([0-9a-fA-F]+)\s+<([^+>]+)>", line)
            if m:
                taddr = int(m.group(1), 16)
                tname = m.group(2)
                if tname == fn or tname.startswith("pidr_") or tname in (
                    "finish_pid_only_step", "update_pr_only_path",
                    "update_unified_pidr_path", "apply_tracking_common",
                    "pidr_validate_workspace_for_controller",
                ):
                    continue
                region, sec = classify_address(taddr, sections)
                ext_calls.setdefault(fn, set()).add((tname, region, sec))

    return fma_count, ext_calls


def parse_map_sizes(map_path):
    """Sum embedded_pidr.a section contributions from GNU ld .map file."""
    totals = {"IRAM": 0, "FLASH_TEXT": 0, "FLASH_RODATA": 0, "DRAM_RODATA": 0, "DRAM_DATA_BSS": 0}
    by_obj = {}
    if not map_path or not Path(map_path).exists():
        return totals, by_obj

    current_out_sec = ""
    sec_re = re.compile(r"^(\.[A-Za-z0-9_.-]+)\s+0x[0-9a-fA-F]+")
    # Match lines referencing libembedded_pidr.a(obj.c.obj) with size
    obj_re = re.compile(
        r"^\s*(?:\S+)?\s+0x[0-9a-fA-F]+\s+0x([0-9a-fA-F]+)\s+.*libembedded_pidr\.a\(([^)]+)\)"
    )

    with open(map_path, "r", encoding="utf-8", errors="ignore") as f:
        for line in f:
            sm = sec_re.match(line)
            if sm:
                current_out_sec = sm.group(1)
                continue
            om = obj_re.match(line)
            if not om:
                continue
            size = int(om.group(1), 16)
            obj = om.group(2)
            out_l = current_out_sec.lower()
            if "iram" in out_l or "tcm" in out_l:
                bucket = "IRAM"
            elif "flash.text" in out_l or "irom" in out_l:
                bucket = "FLASH_TEXT"
            elif "flash.rodata" in out_l or "drom" in out_l:
                bucket = "FLASH_RODATA"
            elif "dram0.data" in out_l or ".data" in out_l:
                # Could be relocated rodata (noflash) or initialized data
                bucket = "DRAM_RODATA"
            elif "dram" in out_l or "bss" in out_l:
                bucket = "DRAM_DATA_BSS"
            else:
                continue
            totals[bucket] += size
            by_obj.setdefault(obj, {"IRAM": 0, "FLASH_TEXT": 0, "FLASH_RODATA": 0, "DRAM_RODATA": 0, "DRAM_DATA_BSS": 0})
            by_obj[obj][bucket] += size
    return totals, by_obj


def main():
    ap = argparse.ArgumentParser(description="Verify embedded_pidr ELF/MAP placement.")
    ap.add_argument("--elf", required=True, help="Path to built .elf file")
    ap.add_argument("--map", help="Path to built .map file")
    ap.add_argument("--toolchain-prefix", required=True, help="e.g. xtensa-esp32-elf- or riscv32-esp-elf-")
    ap.add_argument("--expect-iram", action="store_true", help="Expect critical symbols in IRAM")
    ap.add_argument("--expect-flash", action="store_true", help="Expect critical symbols in Flash")
    args = ap.parse_args()

    if args.expect_iram == args.expect_flash:
        print("ERROR: specify exactly one of --expect-iram or --expect-flash", file=sys.stderr)
        return 2

    arch = "xtensa" if "xtensa" in args.toolchain_prefix else "riscv"
    readelf_bin = args.toolchain_prefix + "readelf"
    nm_bin = args.toolchain_prefix + "nm"
    objdump_bin = args.toolchain_prefix + "objdump"

    sections = parse_sections(readelf_bin, args.elf)
    syms = parse_symbols(nm_bin, args.elf)

    errors = []
    expected_crit = "IRAM" if args.expect_iram else "FLASH"

    print(f"=== ELF Verification: {args.elf} (expect critical={expected_crit}) ===")
    print("Critical-path symbols:")
    found_crit = 0
    for name in CRITICAL_SYMBOLS:
        if name not in syms:
            continue
        found_crit += 1
        addr, size, _ = syms[name]
        region, sec = classify_address(addr, sections)
        status = "OK" if region == expected_crit else "FAIL"
        print(f"  [{status}] {name:32s} 0x{addr:08x} ({size:4d} B) -> {region:5s} ({sec})")
        if region != expected_crit:
            errors.append(f"Critical symbol {name} in {region} ({sec}), expected {expected_crit}")

    if found_crit == 0:
        errors.append("No critical pidr_* symbols found in ELF")

    print("Non-critical symbols (must remain in FLASH):")
    for name in NON_CRITICAL_SYMBOLS:
        if name not in syms:
            continue
        addr, size, _ = syms[name]
        region, sec = classify_address(addr, sections)
        status = "OK" if region == "FLASH" else "FAIL"
        print(f"  [{status}] {name:32s} 0x{addr:08x} ({size:4d} B) -> {region:5s} ({sec})")
        if region != "FLASH":
            errors.append(f"Non-critical symbol {name} in {region} ({sec}), expected FLASH")

    fma_count, ext_calls = analyze_disassembly(objdump_bin, args.elf, syms, sections, arch)
    print(f"Hardware FMA instructions in critical symbols: {fma_count}")
    print("External calls from critical symbols:")
    if not ext_calls:
        print("  (none)")
    else:
        for caller, callees in sorted(ext_calls.items()):
            for callee, region, sec in sorted(callees):
                print(f"  {caller} -> {callee} [{region} {sec}]")

    for helper in ("memcpy", "memset", "fmaf", "expm1f", "__divsf3"):
        if helper in syms:
            addr, size, _ = syms[helper]
            region, sec = classify_address(addr, sections)
            print(f"  Helper {helper:10s}: 0x{addr:08x} -> {region} ({sec})")

    if args.map:
        totals, by_obj = parse_map_sizes(args.map)
        print("Library .map totals (libembedded_pidr.a):")
        print(f"  IRAM={totals['IRAM']} B, FLASH_TEXT={totals['FLASH_TEXT']} B, "
              f"FLASH_RODATA={totals['FLASH_RODATA']} B, DRAM_RODATA={totals['DRAM_RODATA']} B, "
              f"DRAM_DATA_BSS={totals['DRAM_DATA_BSS']} B")
        for obj, sz in sorted(by_obj.items()):
            print(f"    {obj:28s}: IRAM={sz['IRAM']:4d}  FL_TXT={sz['FLASH_TEXT']:4d}  "
                  f"FL_RO={sz['FLASH_RODATA']:4d}  DR_RO={sz['DRAM_RODATA']:4d}")

    if errors:
        print("VERIFICATION FAILED:")
        for e in errors:
            print("  -", e)
        return 1

    print("VERIFICATION PASSED.")
    return 0


if __name__ == "__main__":
    sys.exit(main())
