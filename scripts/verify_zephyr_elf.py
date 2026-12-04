#!/usr/bin/env python3
"""
Automated ELF / MAP / Linker Script auditor for embedded_pidr on Zephyr RTOS.

Verifies:
  - Memory regions parsed directly from Zephyr's generated linker.cmd / map
  - Effective VMA and LMA of relocated sections (no reliance on fixed section names)
  - Relocation copy routine (data_copy_xip_relocation) when relocation is expected
  - Critical real-time symbols located in the expected target region (ITCM/CCM/RAM)
  - Non-critical symbols (prepare/lifecycle/diagnostics) preserved in FLASH
  - Handling of inlined internal helpers (under -O2/-O3/-flto)
  - Hardware FMA instructions (vfma.f32 / vfms.f32 / vfnma.f32 / vfnms.f32)
  - External call dependencies, veneers, and literal pools in critical functions
  - Optional application data symbols (e.g. DTCM verification on STM32H7)
  - Library memory footprint breakdown by region from zephyr.map

Returns non-zero exit code if any requested relocation or placement check fails.
"""

import argparse
import os
import re
import subprocess
import sys
from collections import defaultdict

CRITICAL_ENTRYPOINTS = [
    "pidr_update",
    "pidr_update_variable_dt",
    "pidr_apply_tracking",
    "pidr_apply_tracking_for_sample",
]

CRITICAL_INTERNAL_HELPERS = [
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
    "pidr_make_harmonics",
    "pidr_validate_model",
    "pidr_invalidate_model",
    "pidr_init",
    "pidr_attach_workspace",
    "pidr_reset",
    "pidr_invalidate_controller",
    "pidr_validate_workspace_for_controller",
    "pidr_get_diagnostics",
]


def run_tool(cmd):
    res = subprocess.run(cmd, stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True)
    if res.returncode != 0:
        raise RuntimeError(f"Command failed ({res.returncode}): {' '.join(cmd)}\n{res.stderr}")
    return res.stdout


def parse_memory_regions(map_path, linker_cmd_path=None):
    """Parse MEMORY regions from zephyr.map (Memory Configuration) or linker.cmd."""
    regions = {}
    if map_path and os.path.isfile(map_path):
        with open(map_path, "r", encoding="utf-8", errors="replace") as f:
            in_mem = False
            for line in f:
                if line.strip().startswith("Memory Configuration"):
                    in_mem = True
                    continue
                if in_mem:
                    if line.strip().startswith("Linker script and memory map"):
                        break
                    m = re.match(
                        r"^\s*([A-Za-z0-9_]+)\s+0x([0-9a-fA-F]+)\s+0x([0-9a-fA-F]+)\s*([a-zA-Z]*)",
                        line,
                    )
                    if m:
                        name = m.group(1)
                        if name == "*default*":
                            continue
                        origin = int(m.group(2), 16)
                        length = int(m.group(3), 16)
                        attrs = m.group(4)
                        regions[name] = {
                            "origin": origin,
                            "length": length,
                            "end": origin + length,
                            "attrs": attrs,
                        }
    if not regions and linker_cmd_path and os.path.isfile(linker_cmd_path):
        with open(linker_cmd_path, "r", encoding="utf-8", errors="replace") as f:
            text = f.read()
        for m in re.finditer(
            r"([A-Za-z0-9_]+)\s*\(([^)]*)\)\s*:\s*ORIGIN\s*=\s*(0x[0-9a-fA-F]+|\d+)\s*,\s*LENGTH\s*=\s*(0x[0-9a-fA-F]+|\d+)",
            text,
        ):
            name = m.group(1)
            attrs = m.group(2).strip()
            origin = int(m.group(3), 0)
            length = int(m.group(4), 0)
            regions[name] = {
                "origin": origin,
                "length": length,
                "end": origin + length,
                "attrs": attrs,
            }
    return regions


def addr_to_regions(addr, regions):
    """Return all memory regions containing addr, prioritizing specific over generic."""
    matches = []
    for name, r in regions.items():
        if name == "IDT_LIST":
            continue
        if r["origin"] <= addr < r["end"]:
            matches.append((r["length"], name))
    matches.sort()
    return [name for _, name in matches]


def parse_elf_sections(objdump, elf_path):
    """Return list of sections with name, size, VMA, LMA, flags."""
    out = run_tool([objdump, "-h", elf_path])
    sections = []
    lines = out.splitlines()
    i = 0
    while i < len(lines):
        m = re.match(
            r"^\s*\d+\s+(\S+)\s+([0-9a-fA-F]+)\s+([0-9a-fA-F]+)\s+([0-9a-fA-F]+)\s+([0-9a-fA-F]+)",
            lines[i],
        )
        if m:
            flags = lines[i + 1].strip() if (i + 1) < len(lines) else ""
            sections.append(
                {
                    "name": m.group(1),
                    "size": int(m.group(2), 16),
                    "vma": int(m.group(3), 16),
                    "lma": int(m.group(4), 16),
                    "flags": flags,
                }
            )
            i += 2
        else:
            i += 1
    return sections


def parse_symbols(nm, elf_path):
    """Parse symbols from nm -n -S."""
    out = run_tool([nm, "-n", "-S", elf_path])
    syms = {}
    addr_to_sym = {}
    for line in out.splitlines():
        parts = line.split()
        if len(parts) == 4:
            addr = int(parts[0], 16)
            size = int(parts[1], 16)
            stype = parts[2]
            name = parts[3]
            syms[name] = {"addr": addr, "size": size, "type": stype}
            addr_to_sym[addr] = name
        elif len(parts) == 3:
            try:
                addr = int(parts[0], 16)
            except ValueError:
                continue
            stype = parts[1]
            name = parts[2]
            if name not in syms:
                syms[name] = {"addr": addr, "size": 0, "type": stype}
            addr_to_sym.setdefault(addr, name)
    return syms, addr_to_sym


def inspect_disassembly(objdump, elf_path, func_names, syms, regions):
    """Disassemble critical functions: count FMA instructions, external calls, veneers, literal loads."""
    out = run_tool([objdump, "-d", elf_path])
    func_set = set(func_names)
    current = None
    fma_counts = defaultdict(int)
    ext_calls = defaultdict(list)
    veneers = []
    literal_loads = defaultdict(int)

    for line in out.splitlines():
        m_hdr = re.match(r"^[0-9a-fA-F]+\s+<([^>]+)>:", line)
        if m_hdr:
            fname = m_hdr.group(1)
            current = fname if fname in func_set else None
            continue
        if not current:
            continue
        if re.search(r"\b(vfma|vfms|vfnma|vfnms)\.f32\b", line):
            fma_counts[current] += 1
        if re.search(r"\b(vldr|ldr(?:\.w)?)\b.*\[pc,", line):
            literal_loads[current] += 1
        m_call = re.search(
            r"\b(?:bl|blx|b\.w|b)\s+([0-9a-fA-F]+)\s+<([^>]+)>", line
        )
        if m_call:
            target_addr = int(m_call.group(1), 16)
            target_name = m_call.group(2).split("+")[0]
            if target_name == current:
                continue
            t_regs = addr_to_regions(target_addr, regions)
            t_reg = t_regs[0] if t_regs else "UNKNOWN"
            if "veneer" in target_name:
                veneers.append((current, target_name, hex(target_addr), t_reg))
            if not target_name.startswith("pidr_"):
                ext_calls[current].append((target_name, hex(target_addr), t_reg))

    return fma_counts, ext_calls, veneers, literal_loads


def parse_map_library_sizes(map_path, regions):
    """Aggregate libembedded_pidr.a section contributions by memory region from zephyr.map."""
    totals = defaultdict(int)
    by_obj = defaultdict(lambda: defaultdict(int))
    if not map_path or not os.path.isfile(map_path):
        return totals, by_obj

    with open(map_path, "r", encoding="utf-8", errors="replace") as f:
        lines = f.readlines()

    prev_section = ""
    for line in lines:
        s = line.strip()
        # Capture section name when wrapped on its own line
        if s.startswith(".") and len(s.split()) == 1:
            prev_section = s
            continue
        if "libembedded_pidr.a(" not in line:
            prev_section = ""
            continue
        # Match: [.sec] 0xADDR 0xSIZE .../libembedded_pidr.a(obj.c.obj)
        m = re.search(
            r"(?:(\.\S+)\s+)?0x([0-9a-fA-F]+)\s+0x([0-9a-fA-F]+)\s+\S*libembedded_pidr\.a\(([^)]+)\)",
            line,
        )
        if m:
            sec = m.group(1) or prev_section or ".unknown"
            addr = int(m.group(2), 16)
            size = int(m.group(3), 16)
            obj = m.group(4)
            if size == 0 or sec.startswith((".debug", ".comment", ".ARM.attributes")):
                prev_section = ""
                continue
            if not sec.startswith((".text", ".rodata", ".data", ".bss", ".noinit")):
                prev_section = ""
                continue
            regs = addr_to_regions(addr, regions)
            reg = regs[0] if regs else "UNKNOWN"
            kind = "rodata" if ".rodata" in sec else ("text" if ".text" in sec else "data")
            totals[(reg, kind)] += size
            by_obj[obj][(reg, kind)] += size
        prev_section = ""

    return totals, by_obj


def main():
    ap = argparse.ArgumentParser(description="Verify embedded_pidr Zephyr ELF/MAP relocation.")
    ap.add_argument("--elf", required=True, help="Path to zephyr.elf")
    ap.add_argument("--map", required=True, help="Path to zephyr.map")
    ap.add_argument("--linker-cmd", default=None, help="Optional path to linker.cmd")
    ap.add_argument("--toolchain-prefix", default="arm-zephyr-eabi-", help="Toolchain prefix")
    ap.add_argument(
        "--expect-region",
        default="FLASH",
        help="Expected memory region for critical RT symbols (e.g. FLASH, CCM, ITCM, RAM)",
    )
    ap.add_argument(
        "--expect-get-sample-id-relocated",
        action="store_true",
        help="Require pidr_get_sample_id to be in --expect-region",
    )
    ap.add_argument(
        "--expect-data-region",
        default=None,
        help="Optional expected region for application g_pidr_* data symbols (e.g. DTCM)",
    )
    ap.add_argument(
        "--expect-fma",
        action="store_true",
        help="Require hardware FMA instructions (vfma/vfms) in critical functions",
    )
    args = ap.parse_args()

    nm = args.toolchain_prefix + "nm"
    objdump = args.toolchain_prefix + "objdump"

    regions = parse_memory_regions(args.map, args.linker_cmd)
    if not regions:
        print("FAIL: Could not parse MEMORY regions from map/linker.cmd", file=sys.stderr)
        return 1

    sections = parse_elf_sections(objdump, args.elf)
    syms, _ = parse_symbols(nm, args.elf)

    expect_reloc = args.expect_region.upper() != "FLASH"
    errors = []

    print(f"=== Zephyr ELF Audit: {args.elf} ===")
    print(f"Expected critical region: {args.expect_region} (relocation={'ON' if expect_reloc else 'OFF'})")
    print("Memory regions:")
    for name, r in regions.items():
        if name == "IDT_LIST":
            continue
        print(
            f"  {name:14s} origin=0x{r['origin']:08x} length=0x{r['length']:08x} "
            f"({r['length'] // 1024} KiB) attrs={r['attrs']}"
        )

    if args.expect_region not in regions:
        errors.append(f"Expected region '{args.expect_region}' not found in MEMORY map!")

    # 1. Verify critical entrypoints & helpers
    present_critical = []
    print("\nCritical RT symbols:")
    for name in CRITICAL_ENTRYPOINTS + CRITICAL_INTERNAL_HELPERS + ["pidr_get_sample_id"]:
        if name not in syms:
            if name in CRITICAL_INTERNAL_HELPERS:
                print(f"  {name:34s} [INLINED or GC'd]")
            elif name == "pidr_get_sample_id":
                print(f"  {name:34s} [NOT LINKED]")
            else:
                # pidr_update_variable_dt or tracking may be GC'd in minimal examples
                print(f"  {name:34s} [NOT LINKED / GC'd]")
            continue

        present_critical.append(name)
        s = syms[name]
        s_regs = addr_to_regions(s["addr"], regions)
        primary_reg = s_regs[0] if s_regs else "UNKNOWN"
        expected_for_sym = args.expect_region
        if name == "pidr_get_sample_id" and not args.expect_get_sample_id_relocated:
            expected_for_sym = "FLASH"

        ok = expected_for_sym in s_regs
        status = "OK" if ok else f"FAIL (expected {expected_for_sym})"
        print(
            f"  {name:34s} 0x{s['addr']:08x} size={s['size']:4d} B "
            f"region={primary_reg:10s} [{status}]"
        )
        if not ok:
            errors.append(
                f"Critical symbol {name} at 0x{s['addr']:08x} is in {s_regs}, expected {expected_for_sym}"
            )

    if "pidr_update" not in syms:
        errors.append("Core entrypoint pidr_update not found in ELF!")

    # 2. Verify non-critical symbols stay in FLASH
    print("\nNon-critical symbols (must remain in FLASH):")
    for name in NON_CRITICAL_SYMBOLS:
        if name not in syms:
            continue
        s = syms[name]
        s_regs = addr_to_regions(s["addr"], regions)
        primary_reg = s_regs[0] if s_regs else "UNKNOWN"
        ok = "FLASH" in s_regs
        status = "OK" if ok else "FAIL (must be in FLASH)"
        print(
            f"  {name:34s} 0x{s['addr']:08x} size={s['size']:4d} B "
            f"region={primary_reg:10s} [{status}]"
        )
        if not ok:
            errors.append(
                f"Non-critical symbol {name} at 0x{s['addr']:08x} is in {s_regs}, expected FLASH"
            )

    # 3. Verify VMA != LMA and boot relocation copy routine when relocation is active
    if expect_reloc:
        print("\nRelocated section VMA/LMA and boot copy check:")
        reloc_secs = [
            sec
            for sec in sections
            if sec["size"] > 0
            and args.expect_region in addr_to_regions(sec["vma"], regions)
            and "CODE" in sec["flags"]
        ]
        if not reloc_secs:
            errors.append(f"No executable CODE section found in {args.expect_region}!")
        for sec in reloc_secs:
            lma_regs = addr_to_regions(sec["lma"], regions)
            print(
                f"  {sec['name']:30s} size={sec['size']:5d} B "
                f"VMA=0x{sec['vma']:08x} ({args.expect_region}) "
                f"LMA=0x{sec['lma']:08x} ({lma_regs[0] if lma_regs else 'UNKNOWN'})"
            )
            if "FLASH" not in lma_regs:
                errors.append(
                    f"Relocated section {sec['name']} LMA 0x{sec['lma']:08x} is not in FLASH ({lma_regs})"
                )

        if "data_copy_xip_relocation" in syms:
            d = syms["data_copy_xip_relocation"]
            print(
                f"  Boot copy routine: data_copy_xip_relocation @ 0x{d['addr']:08x} ({d['size']} B) [OK]"
            )
        else:
            errors.append("Relocation boot copy routine 'data_copy_xip_relocation' missing from ELF!")

    # 4. Optional application data region check (e.g. DTCM on STM32H7)
    if args.expect_data_region:
        print(f"\nApplication data symbols (expected in {args.expect_data_region}):")
        data_syms = [n for n in sorted(syms) if n.startswith("g_pidr_") or n.startswith("g_var_")]
        if not data_syms:
            errors.append("No g_pidr_* / g_var_* application data symbols found for data region check!")
        for name in data_syms:
            s = syms[name]
            s_regs = addr_to_regions(s["addr"], regions)
            primary_reg = s_regs[0] if s_regs else "UNKNOWN"
            ok = args.expect_data_region in s_regs
            status = "OK" if ok else f"FAIL (expected {args.expect_data_region})"
            print(
                f"  {name:34s} 0x{s['addr']:08x} size={s['size']:4d} B "
                f"region={primary_reg:10s} [{status}]"
            )
            if not ok:
                errors.append(
                    f"Data symbol {name} at 0x{s['addr']:08x} is in {s_regs}, expected {args.expect_data_region}"
                )

    # 5. Disassembly audit: FMA, external calls, veneers, literal loads
    fma_counts, ext_calls, veneers, literal_loads = inspect_disassembly(
        objdump, args.elf, present_critical, syms, regions
    )
    total_fma = sum(fma_counts.values())
    print(f"\nHardware FMA audit (total vfma/vfms in critical path: {total_fma}):")
    for fn in present_critical:
        if fma_counts[fn] or literal_loads[fn]:
            print(f"  {fn:34s} fma={fma_counts[fn]:2d}  pc_rel_loads={literal_loads[fn]:2d}")
    if args.expect_fma and total_fma == 0:
        errors.append("Expected hardware FMA instructions (vfma/vfms) in critical path, found 0!")

    print("\nExternal calls from critical functions:")
    any_ext = False
    for fn in present_critical:
        if ext_calls[fn]:
            any_ext = True
            seen = sorted(set(ext_calls[fn]))
            for tname, taddr, treg in seen:
                print(f"  {fn:30s} -> {tname:24s} ({taddr}, {treg})")
    if not any_ext:
        print("  (none)")

    if veneers:
        print("\nLinker veneers detected:")
        for fn, vname, vaddr, vreg in veneers:
            print(f"  {fn:30s} -> {vname} ({vaddr}, {vreg})")
    else:
        print("\nLinker veneers detected: none")

    # 6. Library footprint by region from zephyr.map
    totals, by_obj = parse_map_library_sizes(args.map, regions)
    print("\nlibembedded_pidr.a footprint by region (from zephyr.map):")
    for (reg, kind), sz in sorted(totals.items()):
        print(f"  {reg:12s} {kind:8s}: {sz:6d} B")

    if errors:
        print("\nAUDIT FAILED:")
        for e in errors:
            print(f"  - {e}")
        return 1

    print("\nAUDIT PASSED: all relocation, placement, and symbol checks succeeded.")
    return 0


if __name__ == "__main__":
    sys.exit(main())
