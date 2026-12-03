"""Print commanded-versus-measured arm errors from one eateded control log."""

import argparse
import json
from pathlib import Path


MARKER = 'ARM_ARRIVAL '


def arrival_records(path):
    """Return the structured arrival lines in their execution order."""
    records = []
    for line in Path(path).read_text().splitlines():
        if MARKER in line:
            records.append(json.loads(line.split(MARKER, 1)[1]))
    return records


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('control_log', type=Path)
    args = parser.parse_args()
    records = arrival_records(args.control_log)
    if not records:
        parser.error('ARM_ARRIVAL records are missing from this control log')

    print('phase          J1       J2       J3       J4    max |error|')
    print('                              actual - commanded (degrees)')
    for record in records:
        errors = record['error_deg']
        if len(errors) != 4:
            parser.error('an arrival record has incomplete joint data')
        values = ' '.join(f'{value:+8.3f}' for value in errors)
        print(f'{record["phase"]:<13}{values}      {max(map(abs, errors)):6.3f}')
    print('These are joint feedback errors, not measured fingertip errors.')


if __name__ == '__main__':
    main()
