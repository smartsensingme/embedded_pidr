#!/usr/bin/env python3
"""
Analyze and compare embedded_pidr benchmark CSV captures (Phase 10A/10B).

Features:
- Parses one or more serial/stdout capture files containing `#` metadata
  headers and CSV benchmark rows produced by benchmarks/{generic,esp_idf,zephyr}.
- Validates the canonical 43-column CSV schema and checks path_verified == 1.
- Compares prepared float coefficient hashes (`coeff_hash` / `# COEFF_DIGEST`)
  across platforms to separate `pidr_prepare()` libm differences from periodic
  execution differences (§5).
- Generates Markdown comparative tables (by MCU, memory region, optimization
  level, resonator count N, and vs pinned original components).
- Never fabricates or extrapolates missing measurements.
"""

import argparse
import csv
import io
import sys
from collections import defaultdict
from pathlib import Path
from typing import Dict, List, Tuple

REQUIRED_COLUMNS = [
    "mcu", "board", "framework", "sdk_version", "compiler", "cpu_freq_hz",
    "sample_rate_hz", "code_region", "data_region", "opt_level", "lto",
    "exec_mode", "impl", "case_id", "controller_type", "resonator_count",
    "phase_comp", "diagnostics", "anti_windup", "external_tracking",
    "saturation_cond", "timer_unit", "mean", "median", "min", "max_obs",
    "stddev", "p95", "p99", "jitter_range", "jitter_p99",
    "throughput_per_call", "time_median_us", "time_throughput_us",
    "sample_count", "throughput_calls", "overhead", "saturated_samples",
    "aw_nonzero_samples", "tracking_nonzero_samples", "path_verified",
    "coeff_hash", "validation_result",
]


def parse_capture(path: Path) -> Tuple[List[Dict[str, str]], List[str]]:
    """Extract CSV rows and `#` metadata lines from a benchmark capture."""
    meta_lines: List[str] = []
    csv_lines: List[str] = []
    header_seen = False

    with path.open("r", encoding="utf-8", errors="replace") as fh:
        for raw in fh:
            line = raw.strip()
            if not line:
                continue
            if line.startswith("#"):
                meta_lines.append(line)
                continue
            if line.startswith("mcu,board,framework,"):
                if not header_seen:
                    csv_lines.append(line)
                    header_seen = True
                continue
            if header_seen and "," in line:
                csv_lines.append(line)

    if not csv_lines:
        return [], meta_lines

    reader = csv.DictReader(io.StringIO("\n".join(csv_lines)))
    if reader.fieldnames != REQUIRED_COLUMNS:
        missing = [c for c in REQUIRED_COLUMNS if c not in (reader.fieldnames or [])]
        extra = [c for c in (reader.fieldnames or []) if c not in REQUIRED_COLUMNS]
        raise ValueError(
            f"{path}: CSV schema mismatch (missing={missing}, extra={extra})"
        )
    rows = list(reader)
    return rows, meta_lines


def check_coefficients(rows: List[Dict[str, str]]) -> List[str]:
    """Compare prepared float coeff_hash per case_id across platforms."""
    by_case: Dict[str, Dict[str, str]] = defaultdict(dict)
    for r in rows:
        if r["impl"] != "embedded_pidr":
            continue
        key = f"{r['mcu']}/{r['framework']}/{r['compiler']}"
        by_case[r["case_id"]][key] = r["coeff_hash"]

    lines = ["## Prepared Float Coefficient Equivalence (`coeff_hash`)", ""]
    divergences = 0
    for cid in sorted(by_case.keys()):
        hashes = set(by_case[cid].values())
        if len(hashes) > 1:
            divergences += 1
            detail = ", ".join(f"{k}={v}" for k, v in sorted(by_case[cid].items()))
            lines.append(f"- **DIVERGENCE** `{cid}`: {detail}")
    if divergences == 0:
        lines.append(
            f"- All `{len(by_case)}` `embedded_pidr` cases have identical `coeff_hash` "
            "across all loaded platforms/captures."
        )
    lines.append("")
    return lines


def generate_markdown(rows: List[Dict[str, str]]) -> str:
    """Generate comparative Markdown tables from validated CSV rows."""
    out: List[str] = ["# Benchmark Comparison Report (`embedded_pidr`)", ""]

    # 1. Path verification & validation audit
    unverified = [r for r in rows if r["path_verified"] != "1"]
    failed_val = [r for r in rows if r["validation_result"] == "FAIL"]
    out.append("## Audit Summary")
    out.append("")
    out.append(f"- Total CSV rows loaded: **{len(rows)}**")
    out.append(f"- Rows with `path_verified == 1`: **{len(rows) - len(unverified)}/{len(rows)}**")
    out.append(f"- Rows with `validation_result == FAIL`: **{len(failed_val)}**")
    out.append("")

    # 2. Coefficient equivalence check
    out.extend(check_coefficients(rows))

    # 3. Main performance table grouped by (mcu, code_region, data_region, opt_level, lto, exec_mode)
    groups: Dict[Tuple[str, ...], List[Dict[str, str]]] = defaultdict(list)
    for r in rows:
        gkey = (
            r["mcu"], r["framework"], r["code_region"], r["data_region"],
            r["opt_level"], r["lto"], r["exec_mode"], r["timer_unit"],
        )
        groups[gkey].append(r)

    for gkey, grows in sorted(groups.items()):
        mcu, fw, creg, dreg, opt, lto, emode, unit = gkey
        out.append(
            f"## `{mcu}` ({fw}) — Code: `{creg}`, Data: `{dreg}`, "
            f"Opt: `{opt}`, LTO: `{lto}`, Mode: `{emode}`"
        )
        out.append("")
        out.append(
            f"| Impl | Case | Ctrl | N | Ph | Diag | Sat | Median ({unit}) | "
            f"Mean ({unit}) | P99 ({unit}) | Max Obs ({unit}) | Thru/call ({unit}) | "
            f"Time Thru (us) | Sat/AW/Trk | Path OK |"
        )
        out.append(
            "|---|---|---|---:|---:|---:|---|---:|---:|---:|---:|---:|---:|---|---:|"
        )
        for r in grows:
            counts = f"{r['saturated_samples']}/{r['aw_nonzero_samples']}/{r['tracking_nonzero_samples']}"
            out.append(
                f"| `{r['impl']}` | `{r['case_id']}` | {r['controller_type']} | "
                f"{r['resonator_count']} | {r['phase_comp']} | {r['diagnostics']} | "
                f"{r['saturation_cond']} | {r['median']} | {r['mean']} | "
                f"{r['p99']} | {r['max_obs']} | {r['throughput_per_call']} | "
                f"{r['time_throughput_us']} | {counts} | {r['path_verified']} |"
            )
        out.append("")

    return "\n".join(out)


def main() -> int:
    parser = argparse.ArgumentParser(
        description="Validate and compare embedded_pidr benchmark CSV captures."
    )
    parser.add_argument("inputs", nargs="+", type=Path, help="Input CSV/log capture files")
    parser.add_argument("-o", "--output", type=Path, default=None, help="Output Markdown path")
    parser.add_argument("--strict", action="store_true", help="Exit non-zero if any path_verified != 1 or validation FAIL")
    args = parser.parse_args()

    all_rows: List[Dict[str, str]] = []
    for p in args.inputs:
        rows, _ = parse_capture(p)
        all_rows.extend(rows)

    if not all_rows:
        print("ERROR: No valid benchmark CSV rows found.", file=sys.stderr)
        return 1

    md = generate_markdown(all_rows)
    if args.output is not None:
        args.output.write_text(md, encoding="utf-8")
    else:
        print(md)

    if args.strict:
        bad_path = sum(1 for r in all_rows if r["path_verified"] != "1")
        bad_val = sum(1 for r in all_rows if r["validation_result"] == "FAIL")
        if bad_path > 0 or bad_val > 0:
            print(
                f"STRICT AUDIT FAILED: bad_path={bad_path}, bad_val={bad_val}",
                file=sys.stderr,
            )
            return 2

    return 0


if __name__ == "__main__":
    sys.exit(main())
