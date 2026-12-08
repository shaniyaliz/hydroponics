#!/usr/bin/env python3
"""Download the board's server log into CSV files (one per kind of entry).

The board sends these over MQTT; the server saves every one in its database,
so nothing has to be running while the system works:

    reading     every measurement cycle: temp, tds, ph
    tds_calc    before a TDS dose: tds, target, mid of range, vol_l (V_current),
                model_ml = V_current*(TDS/target - 1), trim, ml (what will be dosed)
    dose        the pump run itself: pump, ms, ml
    tds_result  after the dose + mixing: before, after, expect (what the equation
                predicted), ml given, vol_l afterwards, trim afterwards
    ph_calc     before a pH dose: ph, target, mid, vol_l, model_ml, trim, ml
    ph_result   after the dose + mixing: before, after, target, ml, window_ml, trim
    tds_test    TDS mixing test readings (TDS_MIX_TEST): board_s, temp, tds

Usage (from any network):

    export HYDRO_API_KEY=<the app's API key>      # once, e.g. in ~/.zshrc
    python3 tools/fetch_log.py                    # writes logs/reading.csv, logs/tds_calc.csv, ...
    python3 tools/fetch_log.py -d run2 --types reading tds_result

Fetching again only adds entries the files don't have yet. The server returns
the newest 1000 events of ALL kinds per request (log messages included), so
fetch at least daily while the system runs or older entries can't be reached.

Python 3 standard library only.
"""
import argparse
import csv
import json
import os
import sys
import urllib.error
import urllib.request
from datetime import datetime

DEFAULT_TYPES = ["reading", "tds_calc", "dose", "tds_result", "ph_calc", "ph_result", "tds_test"]


def fetch(server, device, key):
    req = urllib.request.Request(f"{server}/devices/{device}/events?limit=1000",
                                 headers={"X-API-Key": key} if key else {})
    try:
        with urllib.request.urlopen(req, timeout=20) as r:
            return json.load(r)
    except urllib.error.HTTPError as e:
        if e.code == 401:
            sys.exit("Server refused the API key. Set HYDRO_API_KEY to the app's API key.")
        sys.exit(f"Server error {e.code}: {e.read()[:200]!r}")
    except urllib.error.URLError as e:
        sys.exit(f"Can't reach {server}: {e.reason}")


def merge(path, events):
    """Add events (all of one type) to the CSV at path. Returns (new rows, total rows)."""
    rows = {}
    if os.path.exists(path) and os.path.getsize(path) > 0:
        with open(path, newline="") as f:
            for row in csv.DictReader(f):
                rows[row["event_id"]] = row
    before = len(rows)
    for e in events:
        rows.setdefault(str(e["id"]), {
            "datetime": datetime.fromtimestamp(e["ts"]).isoformat(timespec="seconds"),
            "event_id": e["id"],
            **e.get("details", {}),
        })
    keys = ["datetime", "event_id"]
    for r in rows.values():
        keys += [k for k in r if k not in keys]
    ordered = sorted(rows.values(), key=lambda r: (r["datetime"], int(r["event_id"])))
    with open(path, "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=keys, restval="")
        w.writeheader()
        w.writerows(ordered)
    return len(rows) - before, len(rows)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("-d", "--dir", default="logs", help="folder for the CSV files (default: logs)")
    ap.add_argument("--types", nargs="+", default=DEFAULT_TYPES, help="which kinds to save")
    ap.add_argument("--server", default="http://129.80.250.184:8000")
    ap.add_argument("--device", default="tank1")
    args = ap.parse_args()

    events = fetch(args.server, args.device, os.environ.get("HYDRO_API_KEY", ""))
    os.makedirs(args.dir, exist_ok=True)
    for t in args.types:
        mine = [e for e in events if e.get("type") == t]
        path = os.path.join(args.dir, f"{t}.csv")
        if not mine and not os.path.exists(path):
            print(f"{t:11s} none yet")
            continue
        new, total = merge(path, mine)
        print(f"{t:11s} +{new:<4d} -> {path} ({total} rows)")
    if events:
        oldest = min(e["ts"] for e in events)
        print(f"(server returned events back to {datetime.fromtimestamp(oldest):%Y-%m-%d %H:%M})")


if __name__ == "__main__":
    main()
