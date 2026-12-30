#!/usr/bin/env python3
"""
Parse ESP32-P4 PPA benchmark v2 serial log (CSV lines) and generate:
  1. Console summary of empirical & linearly-interpolated break-even thresholds (N_BE)
  2. Reproducible linear cost-model calibration on tight tiles (S=w, 16 <= N <= 16,384)
     with both in-sample fit error (S=w) and out-of-sample prediction error (S=800)
  3. Clean per-series CSV files for plotting in data/
"""
import argparse
import csv
import pathlib
from collections import defaultdict

INT_COLS = {
    "stride_px", "w", "h", "repeat", "pixels",
    "cpu_med_cyc", "cpu_iqr_cyc", "ppa_tot_med_cyc", "ppa_tot_iqr_cyc",
    "ppa_busy_med_cyc", "ppa_dma_med_cyc", "ppa_blk_med_cyc", "cache_sync_med_cyc",
    "cpu_cold_med_cyc", "ppa_dirty_med_cyc", "ppa_dirty_busy_med_cyc",
}


def parse_log(log_path: pathlib.Path):
    header = None
    rows = []
    with log_path.open("r", encoding="utf-8", errors="ignore") as f:
        for raw_line in f:
            raw_line = raw_line.strip()
            if "CSV," in raw_line and not raw_line.startswith("CSV,") and not raw_line.startswith("CSV_HEADER,"):
                idx = raw_line.find("CSV,")
                chunks = [raw_line[:idx], raw_line[idx:]]
            elif raw_line.startswith("CSV,") and "CSV," in raw_line[4:]:
                parts_split = raw_line.split("CSV,")
                chunks = ["CSV," + p for p in parts_split if p]
            else:
                chunks = [raw_line]

            for line in chunks:
                line = line.strip()
                if line.startswith("CSV_HEADER,"):
                    header = line.split(",")[1:]
                elif line.startswith("CSV,") and header is not None:
                    parts = line.split(",")[1:]
                    if len(parts) == len(header):
                        row = dict(zip(header, parts))
                        for k in header:
                            row[k] = int(row[k]) if k in INT_COLS else (
                                row[k] if k in ("mem", "fmt", "op", "geom") else float(row[k])
                            )
                        rows.append(row)
    return rows


def find_breakeven(series, metric_key: str):
    series = sorted(series, key=lambda r: r["pixels"])
    prev = None
    for r in series:
        if r[metric_key] >= 1.0:
            interp_n = float(r["pixels"])
            if prev is not None and prev[metric_key] < 1.0 and r[metric_key] > prev[metric_key]:
                frac = (1.0 - prev[metric_key]) / (r[metric_key] - prev[metric_key])
                interp_n = prev["pixels"] + frac * (r["pixels"] - prev["pixels"])
            label = f"{r['w']}x{r['h']}" + (f" (x{r['repeat']})" if r["repeat"] > 1 else "")
            return r["pixels"], round(interp_n), label, r[metric_key]
        prev = r
    return None


def fit_linear_cost(xs, ys):
    n = len(xs)
    mx = sum(xs) / n
    my = sum(ys) / n
    denom = sum((x - mx) ** 2 for x in xs)
    slope = sum((x - mx) * (y - my) for x, y in zip(xs, ys)) / denom if denom > 0 else 0.0
    intercept = my - slope * mx
    return intercept, slope


def main():
    ap = argparse.ArgumentParser(description="Analyze ESP32-P4 PPA benchmark serial CSV output.")
    ap.add_argument("logfile", type=pathlib.Path, help="Captured serial log file")
    ap.add_argument("--outdir", type=pathlib.Path, default=pathlib.Path("data"),
                    help="Output directory for per-series CSVs")
    args = ap.parse_args()

    rows = parse_log(args.logfile)
    if not rows:
        raise SystemExit("No CSV rows found. Ensure log contains CSV_HEADER and CSV lines.")

    grouped = defaultdict(list)
    for r in rows:
        grouped[(r["mem"], r["fmt"], r["op"], r["geom"])].append(r)

    print(f"Loaded {len(rows)} benchmark points across {len(grouped)} series.\n")
    print(f"{'MEM':<6} {'FMT':<9} {'OP':<9} {'GEOM':<11} | {'Grid N_BE (Interp)':<24} | {'Dirty N_BE':<18} | {'Busy N_BE':<18} | {'Max Lat (Dirty)'}")
    print("-" * 122)

    args.outdir.mkdir(parents=True, exist_ok=True)
    for key in sorted(grouped.keys()):
        mem, fmt, op, geom = key
        series = sorted(grouped[key], key=lambda r: r["pixels"])
        be_lat   = find_breakeven(series, "speedup_latency")
        be_dirty = find_breakeven(series, "speedup_lat_dirty") if "speedup_lat_dirty" in series[0] else None
        be_busy  = find_breakeven(series, "speedup_cpu_busy")
        max_sp   = max(r["speedup_latency"] for r in series)
        max_dsp  = max(r.get("speedup_lat_dirty", 0.0) for r in series)

        lat_str   = f"{be_lat[0]} (~{be_lat[1]})"     if be_lat   else "never"
        dirty_str = f"{be_dirty[0]} (~{be_dirty[1]})" if be_dirty else "never"
        busy_str  = f"{be_busy[0]} (~{be_busy[1]})"   if be_busy  else "never"
        print(f"{mem:<6} {fmt:<9} {op:<9} {geom:<11} | {lat_str:<24} | {dirty_str:<18} | {busy_str:<18} | {max_sp:.2f}x ({max_dsp:.2f}x)")

        out_csv = args.outdir / f"{mem.lower()}_{fmt.lower()}_{op}_{geom}.csv"
        with out_csv.open("w", newline="", encoding="utf-8") as cf:
            writer = csv.DictWriter(cf, fieldnames=list(series[0].keys()))
            writer.writeheader()
            writer.writerows(series)

    print("\n--- Reproducible Linear Model Calibration (Fit on S=w, 16 <= N <= 16,384; Validate on S=w & Out-of-Sample S=800) ---")
    for mem in ("SRAM", "PSRAM"):
        for fmt in ("RGB565", "ARGB8888"):
            for op in ("fill", "blend_a8"):
                sub = [r for r in grouped[(mem, fmt, op, "tile_tight")] if 16 <= r["pixels"] <= 16384]
                if len(sub) < 4:
                    continue
                xs = [r["pixels"] for r in sub]
                tc0, cc = fit_linear_cost(xs, [r["cpu_med_us"] for r in sub])
                tp0, cp = fit_linear_cost(xs, [r["ppa_tot_med_us"] for r in sub])
                tp_r = round(tp0, 1)
                tc_r = round(tc0, 1)
                dt_r = round(tp_r - tc_r, 1)
                cc_r = round(cc * 1e3, 2)
                cp_r = round(cp * 1e3, 2)
                be_tight = find_breakeven(grouped[(mem, fmt, op, "tile_tight")], "speedup_latency")
                be_blk   = find_breakeven(grouped[(mem, fmt, op, "block_2d")], "speedup_latency")
                if cc_r > cp_r:
                    pred = round((dt_r * 1000.0) / (cc_r - cp_r))
                    mt = be_tight[1]
                    mb = be_blk[1]
                    et = (pred - mt) / mt * 100.0
                    eb = (pred - mb) / mb * 100.0
                    print(f"{mem:<5} {fmt:<8} {op:<8} | Tp0={tp_r:4.1f} Tc0={tc_r:4.1f} dT0={dt_r:4.1f} us | "
                          f"c_cpu={cc_r:5.2f} c_ppa={cp_r:5.2f} ns/px | Pred={pred:5d} | "
                          f"Fit(S=w)={mt:4d} ({et:+5.1f}%) | OutSample(S=800)={mb:4d} ({eb:+5.1f}%)")
                else:
                    print(f"{mem:<5} {fmt:<8} {op:<8} | Tp0={tp_r:4.1f} Tc0={tc_r:4.1f} dT0={dt_r:4.1f} us | "
                          f"c_cpu={cc_r:5.2f} c_ppa={cp_r:5.2f} ns/px | Pred=  inf (slope-limited in cache)")

    print(f"\nExported {len(grouped)} pgfplots CSV files to {args.outdir.resolve()}")


if __name__ == "__main__":
    main()
