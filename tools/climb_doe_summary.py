#!/usr/bin/env python3
"""Summarise the climb-profile DOE log (crossing_manager with LITE3_CLIMB_PROFILE=true writes one
row per terrain crossing segment to LITE3_CLIMB_LOG, default ~/climb_doe.csv).

    python3 tools/climb_doe_summary.py ~/climb_doe.csv [more.csv ...]

Groups by profile label (LITE3_CLIMB_LABEL) and obstacle type: crossings, successes (outcome ok),
mean time, mean |overshoot| and |lateral| at the stop (m), peak pitch/roll, boosts per crossing.
Pure stdlib, runs on the laptop or the VC.
"""
import csv
import sys
from collections import defaultdict


def num(v):
    try:
        return float(v)
    except (TypeError, ValueError):
        return None


def main(paths):
    rows = []
    for p in paths:
        with open(p) as f:
            rows += list(csv.DictReader(f))
    groups = defaultdict(list)
    for r in rows:
        groups[(r.get('profile', ''), r.get('obstacle', ''))].append(r)
    head = ('profile', 'obstacle', 'n', 'ok', 'time_s', '|overshoot|', '|lateral|', 'pitch_max',
            'roll_max', 'boosts')
    print('  '.join(f'{h:>12}' for h in head))
    for (label, obstacle), rs in sorted(groups.items()):
        ok = [r for r in rs if r.get('outcome', '').startswith('ok')]

        def mean(key, absval=False, src=ok or rs):
            v = [num(r.get(key)) for r in src]
            v = [abs(x) if absval else x for x in v if x is not None]
            return f'{sum(v) / len(v):.2f}' if v else '-'

        def peak(key):
            v = [num(r.get(key)) for r in rs]
            v = [x for x in v if x is not None]
            return f'{max(v):.1f}' if v else '-'
        cells = (label or '(none)', obstacle, len(rs), len(ok), mean('time_s'),
                 mean('overshoot', True), mean('lateral', True), peak('max_pitch_deg'),
                 peak('max_roll_deg'), mean('boosts', src=rs))
        print('  '.join(f'{str(c):>12}' for c in cells))


if __name__ == '__main__':
    if len(sys.argv) < 2:
        sys.exit(__doc__)
    main(sys.argv[1:])
