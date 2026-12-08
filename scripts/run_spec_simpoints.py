#!/usr/bin/env python3
# SPDX-License-Identifier: MIT
"""Batch SPEC2006 SimPoint / GCPT evaluation driver for Vela-RV64.

Runs Verilator SoC simulations (Vvela_soc_top built with tb_soc_bench.cpp) in
parallel across SimPoint checkpoint slices, computes weight-normalized per-
benchmark CPI, IPC, MPKI, and top-down stall shares, and aggregates overall
geometric-mean IPC (plus normalized SPEC score/GHz when reference runtimes and
dynamic instruction counts are provided).
"""

import argparse
import concurrent.futures
import csv
import json
import math
import os
import subprocess
import sys
import tempfile
import time
from pathlib import Path
from typing import Any, Dict, List, Optional, Tuple


def load_weights(
    weights_path: Path, ckpt_dir: Optional[Path]
) -> Tuple[Dict[str, List[Dict[str, Any]]], Dict[str, int]]:
    """Load SimPoint weights from JSON or CSV.

    Returns:
      (bench_slices, bench_dyn_insts)
    """
    bench_slices: Dict[str, List[Dict[str, Any]]] = {}
    bench_dyn_insts: Dict[str, int] = {}

    suffix = weights_path.suffix.lower()
    if suffix == ".csv":
        with weights_path.open("r", encoding="utf-8", newline="") as f:
            lines = [ln for ln in f if ln.strip() and not ln.lstrip().startswith("#")]
        reader = csv.DictReader(lines)
        required = {"benchmark", "ckpt", "weight"}
        if not reader.fieldnames or not required.issubset({c.strip() for c in reader.fieldnames}):
            raise ValueError(
                f"CSV weights file {weights_path} must contain header columns: benchmark,ckpt,weight"
            )
        for row in reader:
            bname = row["benchmark"].strip()
            ckpt_raw = row["ckpt"].strip()
            weight = float(row["weight"].strip())
            if weight <= 0.0:
                continue
            ckpt_path = resolve_ckpt(ckpt_raw, ckpt_dir, weights_path.parent)
            bench_slices.setdefault(bname, []).append(
                {"ckpt": str(ckpt_path), "ckpt_rel": ckpt_raw, "weight": weight}
            )
            if "dyn_insts" in row and row["dyn_insts"] and row["dyn_insts"].strip():
                bench_dyn_insts[bname] = int(float(row["dyn_insts"].strip()))
    else:
        with weights_path.open("r", encoding="utf-8") as f:
            data = json.load(f)
        if not isinstance(data, dict):
            raise ValueError(f"JSON weights file {weights_path} must map benchmark -> slices")
        for bname, entry in data.items():
            if isinstance(entry, list):
                pts = entry
            elif isinstance(entry, dict):
                pts = entry.get("points") or entry.get("slices") or entry.get("checkpoints") or []
                if "dyn_insts" in entry:
                    bench_dyn_insts[bname] = int(entry["dyn_insts"])
                elif "total_insts" in entry:
                    bench_dyn_insts[bname] = int(entry["total_insts"])
            else:
                raise ValueError(f"Unsupported entry format for benchmark '{bname}'")
            for pt in pts:
                ckpt_raw = str(pt["ckpt"])
                weight = float(pt["weight"])
                if weight <= 0.0:
                    continue
                ckpt_path = resolve_ckpt(ckpt_raw, ckpt_dir, weights_path.parent)
                bench_slices.setdefault(bname, []).append(
                    {"ckpt": str(ckpt_path), "ckpt_rel": ckpt_raw, "weight": weight}
                )

    if not bench_slices:
        raise ValueError(f"No valid SimPoint slices loaded from {weights_path}")
    return bench_slices, bench_dyn_insts


def resolve_ckpt(raw: str, ckpt_dir: Optional[Path], fallback_dir: Path) -> Path:
    p = Path(raw)
    if p.is_absolute():
        return p
    if ckpt_dir is not None:
        return (ckpt_dir / p).resolve()
    return (fallback_dir / p).resolve()


def load_ref_time(
    ref_path: Optional[Path],
) -> Tuple[Dict[str, float], Dict[str, int]]:
    """Load optional SPEC reference runtimes (seconds) and dynamic instruction counts."""
    ref_sec: Dict[str, float] = {}
    ref_dyn: Dict[str, int] = {}
    if ref_path is None:
        return ref_sec, ref_dyn
    with ref_path.open("r", encoding="utf-8") as f:
        data = json.load(f)
    if not isinstance(data, dict):
        raise ValueError(f"Reference time file {ref_path} must be a JSON object")
    for bname, val in data.items():
        if isinstance(val, (int, float)):
            ref_sec[bname] = float(val)
        elif isinstance(val, dict):
            if "ref_time_s" in val:
                ref_sec[bname] = float(val["ref_time_s"])
            elif "ref_time" in val:
                ref_sec[bname] = float(val["ref_time"])
            if "dyn_insts" in val:
                ref_dyn[bname] = int(val["dyn_insts"])
            elif "total_insts" in val:
                ref_dyn[bname] = int(val["total_insts"])
    return ref_sec, ref_dyn


def build_sim_cmd(
    args: argparse.Namespace,
    ckpt_path: str,
    json_out: Path,
    ddr_out: Optional[Path],
) -> List[str]:
    cmd = [
        str(args.sim),
        ckpt_path,
        "--no-diff",
        "--ram-mb",
        str(args.ram_mb),
        "--warmup-insts",
        str(args.warmup_insts),
        "--measure-insts",
        str(args.measure_insts),
        "--max-cyc",
        str(args.max_cyc),
        "--json-out",
        str(json_out),
    ]
    if not args.no_nemu_trap:
        cmd.append("--nemu-trap")
    if args.ddr_cfg:
        cmd.extend(["--ddr-cfg", str(args.ddr_cfg)])
        cmd.extend(["--cpu-ghz", str(args.cpu_ghz)])
        if ddr_out is not None:
            cmd.extend(["--ddr-out", str(ddr_out)])
    else:
        cmd.extend(["--ram-lat", str(args.ram_lat)])
    if args.load_addr:
        cmd.extend(["--load-addr", args.load_addr])
    if args.entry:
        cmd.extend(["--entry", args.entry])
    if args.rvfi_sig > 0:
        cmd.extend(["--rvfi-sig", str(args.rvfi_sig)])
    return cmd


def run_one_slice(
    args: argparse.Namespace,
    bench: str,
    idx: int,
    sl: Dict[str, Any],
    work_dir: Path,
) -> Dict[str, Any]:
    ckpt_path = sl["ckpt"]
    weight = float(sl["weight"])
    safe_bench = bench.replace("/", "_")
    slice_json = work_dir / f"{safe_bench}__slice{idx:03d}.json"
    ddr_out: Optional[Path] = None
    if args.ddr_cfg and args.ddr_out_dir:
        ddr_out = Path(args.ddr_out_dir) / f"{safe_bench}__slice{idx:03d}"
        ddr_out.mkdir(parents=True, exist_ok=True)

    cmd = build_sim_cmd(args, ckpt_path, slice_json, ddr_out)
    t0 = time.monotonic()

    if not Path(ckpt_path).is_file():
        return {
            "benchmark": bench,
            "slice_idx": idx,
            "ckpt": ckpt_path,
            "weight": weight,
            "ok": False,
            "error": f"Checkpoint file not found: {ckpt_path}",
            "cmd": cmd,
        }

    proc = subprocess.run(
        cmd,
        stdout=subprocess.PIPE,
        stderr=subprocess.PIPE,
        text=True,
    )
    wall_s = time.monotonic() - t0

    if proc.returncode != 0 or not slice_json.is_file():
        return {
            "benchmark": bench,
            "slice_idx": idx,
            "ckpt": ckpt_path,
            "weight": weight,
            "ok": False,
            "returncode": proc.returncode,
            "wall_sec": round(wall_s, 3),
            "stderr_tail": proc.stderr[-800:],
            "cmd": cmd,
        }

    with slice_json.open("r", encoding="utf-8") as f:
        metrics = json.load(f)

    m_insts = int(metrics.get("measure_insts", 0))
    m_cyc = int(metrics.get("measure_cycles", 0))
    m_ipc = float(metrics.get("measure_ipc", 0.0))
    m_cpi = float(metrics.get("measure_cpi", (m_cyc / m_insts) if m_insts > 0 else 0.0))
    ok = bool(metrics.get("pass", False)) and m_insts > 0 and m_cyc > 0

    return {
        "benchmark": bench,
        "slice_idx": idx,
        "ckpt": ckpt_path,
        "weight": weight,
        "ok": ok,
        "stop_reason": metrics.get("stop_reason", "unknown"),
        "wall_sec": round(wall_s, 3),
        "measure_insts": m_insts,
        "measure_cycles": m_cyc,
        "measure_ipc": m_ipc,
        "measure_cpi": m_cpi,
        "branch_mpki": float(metrics.get("branch_mpki", 0.0)),
        "l1i_mpki": float(metrics.get("l1i_mpki", 0.0)),
        "l1d_mpki": float(metrics.get("l1d_mpki", 0.0)),
        "l2_mpki": float(metrics.get("l2_mpki", 0.0)),
        "stall_shares": metrics.get("stall_shares", {}),
        "rvfi_sig": metrics.get("rvfi_sig", ""),
    }


def aggregate_benchmark(
    bench: str,
    slices: List[Dict[str, Any]],
    ref_time_s: Optional[float],
    dyn_insts: Optional[int],
) -> Dict[str, Any]:
    ok_slices = [s for s in slices if s.get("ok")]
    all_ok = len(ok_slices) == len(slices) and len(slices) > 0
    if not ok_slices:
        return {
            "benchmark": bench,
            "ok": False,
            "num_slices": len(slices),
            "passed_slices": 0,
            "slices": slices,
        }

    w_sum = sum(float(s["weight"]) for s in ok_slices)
    w_cpi = sum(float(s["weight"]) * float(s["measure_cpi"]) for s in ok_slices) / w_sum
    w_ipc = (1.0 / w_cpi) if w_cpi > 0.0 else 0.0
    w_br_mpki = sum(float(s["weight"]) * float(s["branch_mpki"]) for s in ok_slices) / w_sum
    w_l1i_mpki = sum(float(s["weight"]) * float(s["l1i_mpki"]) for s in ok_slices) / w_sum
    w_l1d_mpki = sum(float(s["weight"]) * float(s["l1d_mpki"]) for s in ok_slices) / w_sum
    w_l2_mpki = sum(float(s["weight"]) * float(s["l2_mpki"]) for s in ok_slices) / w_sum

    stall_keys = (
        "fe_empty_pct",
        "fe_partial_pct",
        "rob_pct",
        "iq_int_pct",
        "iq_mem_pct",
        "lq_sq_pct",
        "fl_chk_pct",
        "commit_4w_pct",
    )
    w_stalls: Dict[str, float] = {}
    for k in stall_keys:
        w_stalls[k] = round(
            sum(
                float(s["weight"]) * float(s.get("stall_shares", {}).get(k, 0.0))
                for s in ok_slices
            )
            / w_sum,
            2,
        )

    res: Dict[str, Any] = {
        "benchmark": bench,
        "ok": all_ok,
        "num_slices": len(slices),
        "passed_slices": len(ok_slices),
        "weight_sum": round(w_sum, 6),
        "weighted_cpi": round(w_cpi, 6),
        "weighted_ipc": round(w_ipc, 6),
        "branch_mpki": round(w_br_mpki, 4),
        "l1i_mpki": round(w_l1i_mpki, 4),
        "l1d_mpki": round(w_l1d_mpki, 4),
        "l2_mpki": round(w_l2_mpki, 4),
        "stall_shares": w_stalls,
        "slices": slices,
    }

    # Normalized SPEC score/GHz (purely timing normalization at a 1 GHz reference rate):
    #   T_1GHz = dyn_insts * weighted_cpi / 1e9
    #   score_per_ghz = ref_time_s / T_1GHz
    if ref_time_s is not None and dyn_insts is not None and dyn_insts > 0 and w_cpi > 0.0:
        est_sec_1ghz = (float(dyn_insts) * w_cpi) / 1.0e9
        score_per_ghz = float(ref_time_s) / est_sec_1ghz
        res["ref_time_s"] = ref_time_s
        res["dyn_insts"] = dyn_insts
        res["score_per_ghz"] = round(score_per_ghz, 4)

    return res


def geomean(vals: List[float]) -> float:
    pos = [v for v in vals if v > 0.0]
    if not pos:
        return 0.0
    return math.exp(sum(math.log(v) for v in pos) / len(pos))


def parse_args() -> argparse.Namespace:
    ap = argparse.ArgumentParser(
        description="Parallel SPEC2006 SimPoint / GCPT evaluator for Vela-RV64"
    )
    ap.add_argument("--sim", required=True, type=Path, help="Path to Vvela_soc_top binary")
    ap.add_argument("--ckpt-dir", type=Path, default=None, help="Base directory for checkpoints")
    ap.add_argument("--weights", required=True, type=Path, help="SimPoint weights JSON or CSV")
    ap.add_argument(
        "--ref-time",
        type=Path,
        default=None,
        help="Optional SPEC2006 reference runtimes (+ dyn_insts) JSON for normalized score/GHz",
    )
    ap.add_argument("--warmup-insts", type=int, default=20000000, help="Warmup instructions")
    ap.add_argument("--measure-insts", type=int, default=20000000, help="Measure instructions")
    ap.add_argument("--ram-mb", type=int, default=2048, help="DRAM size in MiB (1..8192)")
    ap.add_argument("--ram-lat", type=int, default=80, help="Fixed RAM latency in cycles")
    ap.add_argument("--ddr-cfg", type=Path, default=None, help="Optional DRAMsim3 config .ini")
    ap.add_argument("--ddr-out-dir", type=Path, default=None, help="Optional DRAMsim3 output dir")
    ap.add_argument(
        "--cpu-ghz",
        type=float,
        default=2.0,
        help="CPU:DRAM clock ratio reference in GHz for DRAMsim3 (default: 2.0)",
    )
    ap.add_argument("--load-addr", default=None, help="Optional hex load address override")
    ap.add_argument("--entry", default=None, help="Optional hex entry PC override")
    ap.add_argument("--max-cyc", type=int, default=0, help="Max cycles per slice (0=unlimited)")
    ap.add_argument("--rvfi-sig", type=int, default=0, help="Rolling RVFI signature stride")
    ap.add_argument(
        "--no-nemu-trap",
        action="store_true",
        help="Disable --nemu-trap (enabled by default for GCPT checkpoints)",
    )
    ap.add_argument("--jobs", type=int, default=2, help="Max concurrent simulation processes")
    ap.add_argument("--out-json", type=Path, default=None, help="Output aggregated JSON path")
    ap.add_argument(
        "--slice-json-dir",
        type=Path,
        default=None,
        help="Optional directory to preserve per-slice JSON files",
    )
    ap.add_argument(
        "--dry-run",
        action="store_true",
        help="Print planned simulator invocations without executing",
    )
    return ap.parse_args()


def main() -> int:
    args = parse_args()
    if args.jobs < 1:
        print("[ERR] --jobs must be >= 1", file=sys.stderr)
        return 1
    if not (1 <= args.ram_mb <= 8192):
        print("[ERR] --ram-mb must be within [1, 8192]", file=sys.stderr)
        return 1

    bench_slices, dyn_from_weights = load_weights(args.weights, args.ckpt_dir)
    ref_sec, dyn_from_ref = load_ref_time(args.ref_time)
    dyn_insts_map = dict(dyn_from_weights)
    dyn_insts_map.update(dyn_from_ref)

    jobs: List[Tuple[str, int, Dict[str, Any]]] = []
    for bench in sorted(bench_slices.keys()):
        for idx, sl in enumerate(bench_slices[bench]):
            jobs.append((bench, idx, sl))

    if args.dry_run:
        dummy_dir = args.slice_json_dir or Path("/tmp/vela_spec_slices")
        for bench, idx, sl in jobs:
            cmd = build_sim_cmd(
                args,
                sl["ckpt"],
                dummy_dir / f"{bench}__slice{idx:03d}.json",
                (args.ddr_out_dir / f"{bench}__slice{idx:03d}") if args.ddr_out_dir else None,
            )
            print(f"[DRY-RUN] {bench}[{idx}] (w={sl['weight']}): {' '.join(cmd)}")
        return 0

    if not args.sim.is_file() or not os.access(args.sim, os.X_OK):
        print(f"[ERR] Simulator binary not executable: {args.sim}", file=sys.stderr)
        return 1

    tmp_ctx = None
    if args.slice_json_dir is not None:
        args.slice_json_dir.mkdir(parents=True, exist_ok=True)
        work_dir = args.slice_json_dir
    else:
        tmp_ctx = tempfile.TemporaryDirectory(prefix="vela_simpoints_")
        work_dir = Path(tmp_ctx.name)

    results_by_bench: Dict[str, List[Dict[str, Any]]] = {b: [] for b in bench_slices}
    t_start = time.monotonic()

    try:
        with concurrent.futures.ThreadPoolExecutor(max_workers=args.jobs) as pool:
            fut_map = {
                pool.submit(run_one_slice, args, b, i, sl, work_dir): (b, i)
                for (b, i, sl) in jobs
            }
            done_cnt = 0
            for fut in concurrent.futures.as_completed(fut_map):
                r = fut.result()
                done_cnt += 1
                b = r["benchmark"]
                results_by_bench[b].append(r)
                status = "OK" if r.get("ok") else "FAIL"
                ipc_s = f"{r.get('measure_ipc', 0.0):.4f}" if r.get("ok") else "-"
                print(
                    f"[{done_cnt:3d}/{len(jobs):3d}] {status:4s} {b:18s} "
                    f"slice={r['slice_idx']:02d} w={r['weight']:.4f} "
                    f"mIPC={ipc_s} wall={r.get('wall_sec', 0.0):.1f}s",
                    flush=True,
                )
    finally:
        if tmp_ctx is not None:
            tmp_ctx.cleanup()

    bench_summaries: Dict[str, Dict[str, Any]] = {}
    ipcs: List[float] = []
    scores: List[float] = []
    any_fail = False

    print("\n=== Vela-RV64 SPEC2006 SimPoint Summary ===")
    header = (
        f"{'Benchmark':20s} {'Slices':>7s} {'wCPI':>8s} {'wIPC':>8s} "
        f"{'BrMPKI':>8s} {'L1iMPKI':>8s} {'L1dMPKI':>8s} {'L2MPKI':>8s} {'Score/GHz':>10s}"
    )
    print(header)
    print("-" * len(header))

    for b in sorted(results_by_bench.keys()):
        sl_sorted = sorted(results_by_bench[b], key=lambda x: x["slice_idx"])
        agg = aggregate_benchmark(b, sl_sorted, ref_sec.get(b), dyn_insts_map.get(b))
        bench_summaries[b] = agg
        if not agg.get("ok"):
            any_fail = True
        if agg.get("passed_slices", 0) > 0:
            ipcs.append(agg["weighted_ipc"])
            sc = agg.get("score_per_ghz")
            if sc is not None:
                scores.append(sc)
            sc_str = f"{sc:10.3f}" if sc is not None else f"{'n/a':>10s}"
            print(
                f"{b:20s} {agg['passed_slices']:3d}/{agg['num_slices']:<3d} "
                f"{agg['weighted_cpi']:8.4f} {agg['weighted_ipc']:8.4f} "
                f"{agg['branch_mpki']:8.2f} {agg['l1i_mpki']:8.2f} "
                f"{agg['l1d_mpki']:8.2f} {agg['l2_mpki']:8.2f} {sc_str}"
            )
        else:
            print(f"{b:20s}   0/{agg['num_slices']:<3d} {'FAIL':>8s}")

    gm_ipc = geomean(ipcs)
    gm_score = geomean(scores) if scores else None
    print("-" * len(header))
    gm_sc_str = f"{gm_score:10.3f}" if gm_score is not None else f"{'n/a':>10s}"
    print(f"{'GEOMEAN':20s} {'':7s} {'':8s} {gm_ipc:8.4f} {'':8s} {'':8s} {'':8s} {'':8s} {gm_sc_str}")

    report = {
        "config": {
            "sim": str(args.sim),
            "weights": str(args.weights),
            "warmup_insts": args.warmup_insts,
            "measure_insts": args.measure_insts,
            "ram_mb": args.ram_mb,
            "ram_lat": None if args.ddr_cfg else args.ram_lat,
            "ddr_cfg": str(args.ddr_cfg) if args.ddr_cfg else None,
            "cpu_ghz": args.cpu_ghz if args.ddr_cfg else None,
            "jobs": args.jobs,
        },
        "total_wall_sec": round(time.monotonic() - t_start, 3),
        "geomean_ipc": round(gm_ipc, 6),
        "geomean_score_per_ghz": round(gm_score, 4) if gm_score is not None else None,
        "all_passed": not any_fail,
        "benchmarks": bench_summaries,
    }

    if args.out_json is not None:
        args.out_json.parent.mkdir(parents=True, exist_ok=True)
        with args.out_json.open("w", encoding="utf-8") as f:
            json.dump(report, f, indent=2)
        print(f"\n[INFO] Wrote aggregated JSON report to {args.out_json}")

    return 0 if not any_fail else 2


if __name__ == "__main__":
    sys.exit(main())
