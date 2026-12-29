#!/usr/bin/env python3
"""Read-only X5 process/HTTP sampler. Run on the board; JSONL stays under records/."""
from __future__ import annotations
import argparse
import json
from pathlib import Path
import os
import time
import urllib.request


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--pid', type=int, required=True)
    parser.add_argument('--url', default='http://127.0.0.1:8315')
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--duration', type=float, default=1800)
    parser.add_argument('--interval', type=float, default=2)
    args = parser.parse_args()
    if args.pid < 1 or args.duration <= 0 or args.interval < 0.1:
        parser.error('PID, duration and interval must be positive')
    args.output.parent.mkdir(parents=True, exist_ok=True)
    process = Path('/proc') / str(args.pid)
    start, previous, previous_ticks = time.monotonic(), None, None
    with args.output.open('w') as log:
        while time.monotonic() - start < args.duration and process.exists():
            now = time.monotonic()
            row = {'elapsed_s': now-start, 'unix_time': time.time(), 'pid': args.pid}
            try:
                data = dict(line.split(':',1) for line in (process/'status').read_text().splitlines() if ':' in line)
                row.update(rss_kib=int(data.get('VmRSS','0 kB').split()[0]),
                           threads=int(data.get('Threads','0').strip()), fds=len(list((process/'fd').iterdir())))
                # comm in /proc/stat may contain spaces; fields after its final ')' start at state.
                stat = (process/'stat').read_text().rsplit(')',1)[1].split()
                ticks = int(stat[11]) + int(stat[12])
                if previous is not None:
                    row['cpu_core_percent'] = (ticks-previous_ticks) / os.sysconf('SC_CLK_TCK') / (now-previous) * 100
                previous, previous_ticks = now, ticks
                row['temperatures_c'] = [int(p.read_text())/1000 for p in Path('/sys/class/thermal').glob('thermal_zone*/temp')]
                for route in ['status','plan']:
                    with urllib.request.urlopen(args.url.rstrip('/')+'/'+route,timeout=3) as response:
                        row[route] = json.load(response)
            except (OSError, ValueError) as error:
                row['sample_error'] = str(error)
            log.write(json.dumps(row,ensure_ascii=False)+'\n')
            log.flush()
            time.sleep(min(args.interval,max(0,args.duration-(time.monotonic()-start))))
    return 0

if __name__ == '__main__':
    raise SystemExit(main())
