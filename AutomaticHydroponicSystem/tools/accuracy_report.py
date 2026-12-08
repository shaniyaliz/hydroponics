#!/usr/bin/env python3
"""How accurate are the dosing predictions, and is that changing over time?

Reads logs/tds_result.csv and logs/ph_result.csv (made by tools/fetch_log.py)
and writes:

    logs/accuracy.csv    one row per dose: predicted vs measured, errors
    logs/accuracy.html   charts of error and trim over time (open in a browser)

and prints an overall + per-week summary. Run it after fetch_log.py:

    python3 tools/fetch_log.py && python3 tools/accuracy_report.py

Per dose:
    pred_change  = expect - before   what the model said the dose would do
    actual_change= after - before    what it did
    error        = after - expect    + = ended higher than predicted
    pct_error    = error / expect    (TDS only)
    ratio        = actual_change / pred_change   1.00 = perfect, 0.8 = the dose
                   did 80% of what the model predicted
    big          = the predicted change is well above sensor noise (TDS >= 20 ppm,
                   pH >= 0.10); judge accuracy on these, small doses are mostly noise
Weekly summary:
    bias = mean error (consistently over/under?), mae = mean |error|,
    ratio = mean ratio of big doses, trim = last learned correction (1.00 = model exact)

Python 3 standard library only.
"""
import argparse
import csv
import html
import os
import statistics
from datetime import datetime

KINDS = {
    # kind: (file, unit, "big" threshold on |pred_change|, decimals)
    "TDS": ("tds_result.csv", "ppm", 20.0, 1),
    "pH": ("ph_result.csv", "pH", 0.10, 3),
}


def num(x):
    try:
        return float(x)
    except (TypeError, ValueError):
        return None


def load(path, kind, big_at):
    rows = []
    if not os.path.exists(path):
        return rows
    with open(path, newline="") as f:
        for r in csv.DictReader(f):
            before, after, expect = num(r.get("before")), num(r.get("after")), num(r.get("expect"))
            if None in (before, after, expect):
                continue  # e.g. pH rows logged before "expect" existed
            pred, actual = expect - before, after - before
            rows.append({
                "datetime": r["datetime"], "kind": kind, "pump": r.get("pump", ""),
                "ml": num(r.get("ml")), "before": before, "expect": expect, "after": after,
                "pred_change": pred, "actual_change": actual, "error": after - expect,
                "pct_error": (after - expect) / expect * 100 if kind == "TDS" and expect else None,
                "ratio": actual / pred if abs(pred) > 1e-9 else None,
                "big": abs(pred) >= big_at, "trim": num(r.get("trim")),
                "t": datetime.fromisoformat(r["datetime"]),
            })
    rows.sort(key=lambda r: r["t"])
    return rows


def summarize(rows):
    errs = [r["error"] for r in rows]
    ratios = [r["ratio"] for r in rows if r["big"] and r["ratio"] is not None]
    return {
        "n": len(rows), "big": len(ratios),
        "bias": statistics.mean(errs) if errs else None,
        "mae": statistics.mean(abs(e) for e in errs) if errs else None,
        "ratio": statistics.mean(ratios) if ratios else None,
        "ratio_sd": statistics.stdev(ratios) if len(ratios) > 1 else None,
        "trim": rows[-1]["trim"] if rows else None,
    }


def fmt(v, d):
    return "-" if v is None else f"{v:.{d}f}"


def print_report(kind, rows, unit, d):
    print(f"\n=== {kind} predictions ({len(rows)} doses) ===")
    if not rows:
        print("no doses with a prediction yet")
        return
    s = summarize(rows)
    print(f"overall: bias {fmt(s['bias'], d)} {unit}, mean |error| {fmt(s['mae'], d)} {unit}, "
          f"ratio {fmt(s['ratio'], 2)} (sd {fmt(s['ratio_sd'], 2)}, {s['big']} big doses), "
          f"trim now {fmt(s['trim'], 2)}")
    weeks = {}
    for r in rows:
        y, w, _ = r["t"].isocalendar()
        weeks.setdefault(f"{y}-W{w:02d}", []).append(r)
    print(f"{'week':9s} {'doses':>5s} {'bias':>8s} {'mae':>8s} {'ratio':>6s} {'trim':>5s}")
    for wk, rs in sorted(weeks.items()):
        s = summarize(rs)
        print(f"{wk:9s} {s['n']:5d} {fmt(s['bias'], d):>8s} {fmt(s['mae'], d):>8s} "
              f"{fmt(s['ratio'], 2):>6s} {fmt(s['trim'], 2):>5s}")


def svg_chart(rows, key, title, unit, ref):
    """Scatter of rows[key] over time; big doses filled, small hollow; dashed line at ref."""
    pts = [(r["t"].timestamp(), r[key], r["big"]) for r in rows if r[key] is not None]
    W, H, L, R, T, B = 760, 230, 60, 15, 28, 30
    out = [f'<svg viewBox="0 0 {W} {H}" width="{W}" height="{H}" role="img" aria-label="{html.escape(title)}">',
           f'<text x="{L}" y="18" class="title">{html.escape(title)}</text>']
    if not pts:
        out.append(f'<text x="{L}" y="{H/2}" class="axis">no data yet</text></svg>')
        return "".join(out)
    xs, ys = [p[0] for p in pts], [p[1] for p in pts] + ([ref] if ref is not None else [])
    x0, x1 = min(xs), max(xs) if max(xs) > min(xs) else min(xs) + 1
    y0, y1 = min(ys), max(ys)
    pad = (y1 - y0) * 0.1 or abs(y1) * 0.1 or 1
    y0, y1 = y0 - pad, y1 + pad
    X = lambda x: L + (x - x0) / (x1 - x0) * (W - L - R)
    Y = lambda y: T + (y1 - y) / (y1 - y0) * (H - T - B)
    for i in range(5):  # y grid + labels
        v = y0 + (y1 - y0) * i / 4
        out.append(f'<line x1="{L}" x2="{W-R}" y1="{Y(v):.1f}" y2="{Y(v):.1f}" class="grid"/>'
                   f'<text x="{L-6}" y="{Y(v)+4:.1f}" class="axis" text-anchor="end">{v:.3g}</text>')
    if ref is not None:
        out.append(f'<line x1="{L}" x2="{W-R}" y1="{Y(ref):.1f}" y2="{Y(ref):.1f}" class="ref"/>')
    for x, lab in ((x0, "start"), (x1, "end")):
        out.append(f'<text x="{X(x):.1f}" y="{H-8}" class="axis" text-anchor="{"start" if lab == "start" else "end"}">'
                   f'{datetime.fromtimestamp(x):%b %d %H:%M}</text>')
    for x, y, big in pts:
        out.append(f'<circle cx="{X(x):.1f}" cy="{Y(y):.1f}" r="4" class="{"big" if big else "small"}">'
                   f'<title>{datetime.fromtimestamp(x):%Y-%m-%d %H:%M}: {y:.3g} {unit}</title></circle>')
    out.append("</svg>")
    return "".join(out)


def write_html(path, data):
    parts = ["""<!DOCTYPE html><html><head><meta charset="utf-8"><title>Dosing prediction accuracy</title>
<style>
body{font-family:system-ui,sans-serif;margin:24px;color:#1f2328;background:#fff}
h2{margin:28px 0 4px} p{margin:4px 0 10px;color:#57606a;max-width:760px}
svg{display:block;margin:6px 0 18px;overflow:visible}
.title{font-size:13px;font-weight:600;fill:#1f2328}.axis{font-size:11px;fill:#57606a}
.grid{stroke:#d0d7de;stroke-width:1}.ref{stroke:#57606a;stroke-dasharray:4 4;stroke-width:1}
circle.big{fill:#2f6fd0} circle.small{fill:none;stroke:#2f6fd0;stroke-width:1.5}
@media (prefers-color-scheme:dark){body{background:#0d1117;color:#e6edf3}.title{fill:#e6edf3}
 .grid{stroke:#30363d}.ref{stroke:#8b949e}.axis,p{fill:#8b949e;color:#8b949e}}
</style></head><body><h1>Dosing prediction accuracy</h1>
<p>Filled dots: doses big enough to judge (predicted change well above sensor noise). Hollow: small doses, mostly noise.
Dashed line: perfect prediction.</p>"""]
    for kind, (rows, unit) in data.items():
        s = summarize(rows) if rows else None
        parts.append(f"<h2>{kind}</h2>")
        if s:
            parts.append(f"<p>{s['n']} doses. Bias {fmt(s['bias'], 3)} {unit}, mean |error| {fmt(s['mae'], 3)} {unit}, "
                         f"mean ratio {fmt(s['ratio'], 2)} over {s['big']} big doses, trim now {fmt(s['trim'], 2)}.</p>")
        parts.append(svg_chart(rows, "error", f"{kind}: measured − predicted after each dose ({unit})", unit, 0.0))
        parts.append(svg_chart(rows, "ratio", f"{kind}: actual change ÷ predicted change (1 = exact)", "", 1.0))
        parts.append(svg_chart(rows, "trim", f"{kind}: learned trim after each dose (1 = model exact)", "", 1.0))
    parts.append("</body></html>")
    with open(path, "w") as f:
        f.write("".join(parts))


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("-d", "--dir", default="logs", help="folder with the fetch_log.py CSVs (default: logs)")
    args = ap.parse_args()

    data, all_rows = {}, []
    for kind, (fname, unit, big_at, d) in KINDS.items():
        rows = load(os.path.join(args.dir, fname), kind, big_at)
        print_report(kind, rows, unit, d)
        data[kind] = (rows, unit)
        all_rows += rows

    cols = ["datetime", "kind", "pump", "ml", "before", "expect", "after", "pred_change",
            "actual_change", "error", "pct_error", "ratio", "big", "trim"]
    os.makedirs(args.dir, exist_ok=True)
    out_csv = os.path.join(args.dir, "accuracy.csv")
    with open(out_csv, "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=cols, extrasaction="ignore")
        w.writeheader()
        for r in sorted(all_rows, key=lambda r: r["t"]):
            w.writerow({k: (round(v, 4) if isinstance(v, float) else v) for k, v in r.items()})
    out_html = os.path.join(args.dir, "accuracy.html")
    write_html(out_html, data)
    print(f"\nwrote {out_csv} and {out_html}")


if __name__ == "__main__":
    main()
