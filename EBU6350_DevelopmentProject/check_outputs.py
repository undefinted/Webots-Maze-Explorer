"""Portable Python checks for the teacher's six output contracts plus strict checks.

Does not create or repair student output files. No third-party packages required.
The teacher profile ports the documented checks; it does not execute MATLAB or
claim to emulate every dlmread parser edge case. The original .m is preserved.
"""
import argparse
import csv
import math
import contextlib
import datetime as dt
import hashlib
import io
import json
import sys
from pathlib import Path

HEADERS = {
    'signs_found.csv': 'number,score,row,col,side,time',
    'confidence_log.csv': 'time,confidence,dx,dy,dheading',
    'exploration_times.csv': 'explore_start_s,explore_end_s,explore_duration_s,goal_reached_s,cells_visited,signs_found',
}


def numeric(row, count):
    if len(row) != count:
        raise ValueError(f'expected {count} columns, got {len(row)}')
    values = list(map(float, row))
    if not all(map(math.isfinite, values)):
        raise ValueError('NaN or infinity is not a valid measurement')
    return values


def check(folder):
    errors = []
    tables = {}
    for name in ['wallmap.csv', 'pose_log.csv', *HEADERS]:
        try:
            with (folder / name).open(newline='', encoding='utf-8-sig') as f:
                rows = [r for r in csv.reader(f) if r]
            if name in HEADERS:
                if not rows or ','.join(rows.pop(0)).lower() != HEADERS[name]:
                    raise ValueError('incorrect header')
            tables[name] = rows
            if name == 'wallmap.csv':
                if len(rows) != 15:
                    raise ValueError('expected 15 rows')
                for row in rows:
                    if any(v != int(v) or not 0 <= v <= 15 for v in numeric(row, 15)):
                        raise ValueError('wall values must be integers 0..15')
            elif name == 'pose_log.csv':
                if len(rows) < 10:
                    raise ValueError('fewer than ten pose samples')
                last = -math.inf
                for row in rows:
                    t, x, y, heading = numeric(row, 4)
                    if t <= last or abs(heading) > math.pi + 1e-6:
                        raise ValueError('time must increase and heading must be within [-pi, pi]')
                    last = t
            elif name == 'signs_found.csv':
                seen = set()
                for row in rows:
                    if len(row) != 6:
                        raise ValueError('sign row must have six columns')
                    n, score, r, c, t = numeric([*row[:4], row[5]], 5)
                    if n != int(n) or not 0 <= n <= 11 or n in seen:
                        raise ValueError('sign numbers must be unique integers 0..11')
                    if any(v != int(v) or not 1 <= v <= 15 for v in [r, c]) or row[4] not in 'NESW' or len(row[4]) != 1:
                        raise ValueError('invalid sign cell or wall side')
                    if not (folder / f'signs/sign_{int(n)}.png').is_file():
                        raise ValueError(f'missing camera image for sign {int(n)}')
                    seen.add(n)
            elif name == 'confidence_log.csv':
                last = -math.inf
                for row in rows:
                    t, confidence, dx, dy, dh = numeric(row, 5)
                    if t <= last:
                        raise ValueError('intervention decision times must increase')
                    last = t
            else:
                if len(rows) != 1:
                    raise ValueError('expected exactly one data row')
                start, end, duration, goal, cells, signs = numeric(rows[0], 6)
                if not (0 <= cells <= 225 and cells == int(cells) and 0 <= signs <= 12 and signs == int(signs)):
                    raise ValueError('invalid cell/sign count')
                if end >= 0 and (end < start or abs(duration - (end-start)) > 0.05):
                    raise ValueError('inconsistent exploration duration')
            print(f'PASS {name}: {len(rows)} rows')
        except (ValueError, OSError) as e:
            errors.append(f'{name}: {e}')
    if not (folder / 'signs').is_dir() or not list((folder / 'signs').glob('sign_*.png')):
        errors.append('signs/: no sign camera image (teacher checker requires at least one)')
    for error in errors:
        print('FAIL ' + error)
    return errors


def check_teacher(folder):
    """Port the six checks in the unchanged teacher script to Python's CSV reader."""
    results = []
    def rows(name, header=False):
        with (folder / name).open(encoding='utf-8-sig', newline='') as stream:
            content = [r for r in csv.reader(stream) if r and any(v.strip() for v in r)]
        if header:
            if not content or ','.join(content.pop(0)).strip().lower() != HEADERS[name]:
                raise ValueError('incorrect header')
        return content
    def numbers(table, columns):
        if any(len(row) != columns for row in table):
            raise ValueError(f'expected {columns} columns')
        return [list(map(float, row)) for row in table]
    for name in ('wallmap.csv', 'pose_log.csv', 'signs_found.csv', 'signs/', 'confidence_log.csv', 'exploration_times.csv'):
        try:
            if name == 'wallmap.csv':
                data = numbers(rows(name), 15)
                if len(data) != 15 or any(not math.isfinite(v) or not 0 <= v <= 15 or v != round(v) for r in data for v in r):
                    raise ValueError('expected 15 x 15 integer wall codes 0..15')
                detail = '15 x 15 wall codes'
            elif name == 'pose_log.csv':
                data = numbers(rows(name), 4)
                if len(data) < 10:
                    raise ValueError('fewer than ten lines')
                if any(b[0] <= a[0] for a, b in zip(data, data[1:])):
                    raise ValueError('time must increase on every line')
                if any(abs(r[3]) > 3.2 for r in data):
                    raise ValueError('heading must be within the teacher bound +/-3.2 rad')
                detail = f'{len(data)} pose samples'
            elif name == 'signs_found.csv':
                data = rows(name, header=True)
                seen = set()
                for row in data:
                    if len(row) != 6:
                        raise ValueError('expected six fields')
                    n, r, c = float(row[0]), float(row[2]), float(row[3])
                    if not math.isfinite(n) or n != round(n) or not 0 <= n <= 11 or n in seen:
                        raise ValueError('numbers must be unique integers 0..11')
                    if not (1 <= r <= 15 and 1 <= c <= 15) or row[4].strip().upper() not in ('N', 'E', 'S', 'W'):
                        raise ValueError('invalid sign cell or wall side')
                    seen.add(n)
                detail = f'{len(data)} signs listed'
            elif name == 'signs/':
                images = list((folder / 'signs').glob('sign_*.png'))
                if not images:
                    raise ValueError('no sign_<number>.png files')
                detail = f'{len(images)} sign pictures'
            elif name == 'confidence_log.csv':
                data = numbers(rows(name, header=True), 5)
                detail = f'{len(data)} interventions; an empty data section is allowed'
            else:
                data = numbers(rows(name, header=True), 6)
                if len(data) != 1:
                    raise ValueError('expected six numbers on the second line')
                detail = 'six exploration summary values'
            results.append({'file': name, 'passed': True, 'detail': detail})
        except (ValueError, OSError, OverflowError) as error:
            results.append({'file': name, 'passed': False, 'detail': str(error)})
    return results


def build_report(folder, profile='both'):
    if profile not in ('teacher', 'strict', 'both'):
        raise ValueError('Unknown check profile')
    folder = Path(folder).resolve()
    teacher = check_teacher(folder) if profile in ('teacher', 'both') else []
    strict_log = io.StringIO()
    with contextlib.redirect_stdout(strict_log):
        strict_errors = check(folder) if profile in ('strict', 'both') else []
    source = folder / 'check_outputs.m'
    return {
        'backend': 'python', 'profile': profile, 'folder': str(folder),
        'generated_at_utc': dt.datetime.now(dt.timezone.utc).isoformat(),
        'matlab_executed': False,
        'teacher_script_sha256': hashlib.sha256(source.read_bytes()).hexdigest() if source.exists() else None,
        'teacher_contract_checks': teacher,
        'strict_errors': strict_errors, 'strict_log': strict_log.getvalue().splitlines(),
        'passed': all(r['passed'] for r in teacher) and not strict_errors,
        'compatibility_note': 'Python adaptation of the teacher output contracts, not MATLAB execution. Rectangular CSV is required; header-only confidence logs represent zero events.',
    }


if __name__ == '__main__':
    sys.stdout.reconfigure(encoding='utf-8')
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('folder', type=Path)
    parser.add_argument('--profile', choices=['teacher', 'strict', 'both'], default='both')
    parser.add_argument('--json', type=Path, help='Write a machine-readable check report, never a replacement input log')
    args = parser.parse_args()
    report = build_report(args.folder, args.profile)
    for row in report['teacher_contract_checks']:
        print(f'{"PASS" if row["passed"] else "FAIL"} teacher {row["file"]}: {row["detail"]}')
    if report['strict_log']:
        print('\nStrict checks:')
        print('\n'.join(report['strict_log']))
    if args.json:
        if args.json.suffix.lower() != '.json' or args.json.name in ('run_config.json', 'run_status.json', 'manifest.json', 'fault_injection.json'):
            parser.error('Choose a separate .json report path; raw logs and run metadata cannot be replaced')
        args.json.parent.mkdir(parents=True, exist_ok=True)
        args.json.write_text(json.dumps(report, ensure_ascii=False, indent=2), encoding='utf-8')
    print('\nALL PYTHON CHECKS PASSED' if report['passed'] else '\nSOME PYTHON CHECKS FAILED')
    raise SystemExit(not report['passed'])
