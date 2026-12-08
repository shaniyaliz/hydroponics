#!/usr/bin/env python3
"""Save the TDS mixing test readings to a CSV over Wi-Fi (no USB cable).

With TDS_MIX_TEST 1 and USE_WIFI 1 in main.cpp, the board sends every reading to
the cloud MQTT broker as an event on hydro/<id>/events:
    {"type":"tds_test","ts":<unix time>,"board_s":<s since boot>,"temp":<C>,"tds":<ppm>}
This script subscribes to that topic (through the broker, so the laptop and the
board can be on different networks, e.g. eduroam and home Wi-Fi) and appends a
CSV row for each reading the moment it arrives. Stop it with Ctrl+C.

    python3 tools/log_data_wifi.py                  # writes tds_wifi_<date>_<time>.csv
    python3 tools/log_data_wifi.py -o run1.csv      # or add to this file

Broker address, login and device id are read from ./sdkconfig (the same ones the
board uses); the password is never printed. Needs mosquitto_sub
(brew install mosquitto). Start this BEFORE resetting the board: readings sent
while nothing is listening are not kept by the broker.
"""
import argparse
import json
import os
import re
import shutil
import subprocess
import sys
import tempfile
from datetime import datetime
from urllib.parse import urlparse

HEADER = "datetime,board_time_s,temp_C,tds_ppm\n"
HERE = os.path.dirname(os.path.abspath(__file__))


def read_sdkconfig(path):
    vals = {}
    with open(path) as f:
        for line in f:
            m = re.match(r'(CONFIG_HYDRO_[A-Z_]+)="?(.*?)"?\s*$', line)
            if m:
                vals[m.group(1)] = m.group(2)
    return vals


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("-o", "--out", help="CSV file (default: tds_wifi_<date>_<time>.csv)")
    ap.add_argument("--sdkconfig", default=os.path.join(HERE, "..", "sdkconfig"))
    ap.add_argument("--all", action="store_true", help="also print every other event the board sends")
    args = ap.parse_args()

    if not shutil.which("mosquitto_sub"):
        sys.exit("mosquitto_sub not found. Install it with: brew install mosquitto")
    cfg = read_sdkconfig(args.sdkconfig)
    uri = urlparse(cfg.get("CONFIG_HYDRO_MQTT_BROKER_URI", ""))
    if not uri.hostname:
        sys.exit(f"No CONFIG_HYDRO_MQTT_BROKER_URI in {args.sdkconfig}")
    topic = f"hydro/{cfg.get('CONFIG_HYDRO_DEVICE_ID', 'tank1')}/events"

    # Login goes in a private options file, not on the command line (where `ps` would show it).
    conf_dir = tempfile.mkdtemp()
    conf = os.path.join(conf_dir, "mosquitto_sub")
    with open(os.open(conf, os.O_WRONLY | os.O_CREAT, 0o600), "w") as f:
        if cfg.get("CONFIG_HYDRO_MQTT_USERNAME"):
            f.write(f"-u {cfg['CONFIG_HYDRO_MQTT_USERNAME']}\n")
        if cfg.get("CONFIG_HYDRO_MQTT_PASSWORD"):
            f.write(f"-P {cfg['CONFIG_HYDRO_MQTT_PASSWORD']}\n")
    env = dict(os.environ, XDG_CONFIG_HOME=conf_dir)
    cmd = ["mosquitto_sub", "-h", uri.hostname, "-p", str(uri.port or 1883), "-t", topic, "-q", "1"]

    out = args.out or datetime.now().strftime("tds_wifi_%Y-%m-%d_%H%M%S.csv")
    need_header = not os.path.exists(out) or os.path.getsize(out) == 0
    rows = 0
    print(f"Listening on {uri.hostname} topic {topic} -> {os.path.abspath(out)}  (Ctrl+C to stop)")
    proc = subprocess.Popen(cmd, stdout=subprocess.PIPE, text=True, env=env)
    try:
        with open(out, "a", newline="") as f:
            for line in proc.stdout:
                try:
                    ev = json.loads(line)
                except ValueError:
                    continue
                if ev.get("type") != "tds_test":
                    if args.all:
                        print("event:", line.strip())
                    continue
                when = datetime.fromtimestamp(ev["ts"]) if "ts" in ev else datetime.now()
                if need_header:
                    f.write(HEADER)
                    need_header = False
                f.write(f"{when.isoformat(timespec='seconds')},{ev.get('board_s', '')},"
                        f"{ev.get('temp', '')},{ev.get('tds', '')}\n")
                f.flush()
                rows += 1
                print(f"row {rows}: {when:%H:%M:%S}  temp {ev.get('temp')} C  TDS {ev.get('tds')} ppm")
        print(f"mosquitto_sub stopped (exit {proc.wait()}): check the broker address and login in sdkconfig")
    except KeyboardInterrupt:
        print(f"\nStopped. {rows} rows saved to {os.path.abspath(out)}")
    finally:
        proc.terminate()
        shutil.rmtree(conf_dir, ignore_errors=True)


if __name__ == "__main__":
    main()
