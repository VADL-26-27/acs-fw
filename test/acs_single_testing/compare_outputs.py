#!/usr/bin/env python3
import argparse
import math
from pathlib import Path

FIELDS = ('d_cmd', 'apo_pred', 'out_ok', 'out_fault', 'mode', 'info_ok', 'info_fault')

def read(path):
    values = {}
    for line in path.read_text().splitlines():
        key, value = line.split()
        if key in values:
            raise ValueError(f'Duplicate field: {key}')
        values[key] = float(value)
    if set(values) != set(FIELDS):
        raise ValueError(f'Unexpected schema in {path}: {set(values) ^ set(FIELDS)}')
    return values

def main():
    p = argparse.ArgumentParser()
    p.add_argument('reference', type=Path)
    p.add_argument('actual', type=Path)
    args = p.parse_args()
    try:
        ref, actual = read(args.reference), read(args.actual)
    except (OSError, ValueError) as e:
        p.error(str(e))
    passed = True
    for key in FIELDS:
        a, b = ref[key], actual[key]
        ok = a == b or (key == 'apo_pred' and math.isnan(a) and math.isnan(b))
        print(f'{key:16} {a:12g} {b:12g} {"OK" if ok else "FAIL"}')
        passed &= ok
    return 0 if passed else 1

if __name__ == '__main__':
    raise SystemExit(main())
