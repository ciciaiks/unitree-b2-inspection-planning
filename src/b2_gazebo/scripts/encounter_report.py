#!/usr/bin/env python3
"""Summarize B2 encounter CSVs without counting an aborted or missed trial as a pass."""
import argparse
import csv
from collections import Counter
from pathlib import Path

RESULTS = ('PASS', 'OVERLAP', 'TOO_CLOSE', 'TIMEOUT')


def aggregate(paths):
    totals = {'static': Counter(), 'dynamic': Counter()}
    for path in paths:
        events = {}
        with path.open(encoding='utf-8', newline='') as stream:
            for row in csv.DictReader(stream, delimiter='\t' if path.suffix == '.tsv' else ','):
                key = (row['lap'], row['station'], row['model'])
                result = row['result']
                if result not in RESULTS + ('MISSED', 'TRIGGER'):
                    raise ValueError(f'{path}: unknown result {result}')
                if key in events and events[key][1] != 'TRIGGER':
                    raise ValueError(f'{path}: duplicate final result {key}')
                events[key] = (row['type'], result)
        for kind, result in events.values():
            totals[kind]['INCOMPLETE' if result == 'TRIGGER' else result] += 1
    return totals


def summary(counts):
    valid = sum(counts[k] for k in RESULTS)
    n = counts['PASS']
    rate = f'{100*n/valid:.1f}%' if valid else 'N/A'
    return (f'{n}/{valid} ({rate})   轮廓重叠 {counts["OVERLAP"]}   '
            f'间距不足 {counts["TOO_CLOSE"]}   超时 {counts["TIMEOUT"]}   '
            f'未触发 {counts["MISSED"]}   未结算 {counts["INCOMPLETE"]}')


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('logs', type=Path, nargs='*', help='默认取最新一份，也可指定多份 CSV')
    args = ap.parse_args()
    files = list(dict.fromkeys(p.expanduser().resolve() for p in args.logs))
    if not files:
        logs = list((Path.home() / 'b2_patrol_logs').glob('encounter_*.csv'))
        if not logs:
            ap.error('未找到避障事件记录，请指定 CSV 文件')
        files = [max(logs, key=lambda p: p.stat().st_mtime)]
    for path in files:
        print(path)
    data = aggregate(files)
    print('静态', summary(data['static']))
    print('动态', summary(data['dynamic']))
    print('合计', summary(data['static'] + data['dynamic']))


if __name__ == '__main__':
    main()
