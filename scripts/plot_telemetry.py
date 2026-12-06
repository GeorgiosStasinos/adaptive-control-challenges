#!/usr/bin/env python3
"""Parse five-line browser-console aircraft telemetry and export CSV and plots."""
import argparse
import csv
import math
import re
from pathlib import Path

FIELDS = ('y', 'vx', 'vy', 'pitch_rate', 'T')
PREFIX = re.compile(r'^VM\d+:\d+\s+')
ROOT = Path(__file__).resolve().parents[1]


def extract_data(filename):
    """Accept raw numeric values or Chrome VM-prefixed lines; reject malformed records."""
    lines = [line.strip() for line in Path(filename).read_text(encoding='utf-8-sig').splitlines() if line.strip()]
    if len(lines) % len(FIELDS):
        raise ValueError(f'Expected groups of five values; found {len(lines)} lines')
    data = {field: [] for field in FIELDS}
    for i in range(0, len(lines), len(FIELDS)):
        try:
            record = [float(PREFIX.sub('', line)) for line in lines[i:i + len(FIELDS)]]
        except ValueError as exc:
            raise ValueError(f'Invalid numeric record starting at line {i + 1}') from exc
        if not all(math.isfinite(value) for value in record):
            raise ValueError(f'Non-finite record starting at line {i + 1}')
        for field, value in zip(FIELDS, record):
            data[field].append(value)
    if not data['T'] or any(a >= b for a, b in zip(data['T'], data['T'][1:])):
        raise ValueError('Expected a non-empty, strictly increasing time series')
    return data


def export_csv(data, output):
    with Path(output).open('w', newline='', encoding='utf-8') as file:
        writer = csv.writer(file)
        fields = ('T', 'y', 'vx', 'vy', 'pitch_rate')
        writer.writerow(fields)
        writer.writerows(zip(*(data[field] for field in fields)))


def plot_data(data, output, show=False):
    import matplotlib
    if not show:
        matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    fig, axes = plt.subplots(2, 2, figsize=(11, 6), sharex=True, constrained_layout=True)
    for ax, (field, title, unit) in zip(axes.flat, [('y', 'Altitude', 'm'), ('vx', 'Horizontal velocity', 'm/s'), ('vy', 'Vertical velocity', 'm/s'), ('pitch_rate', 'Pitch rate', 'rad/s')]):
        ax.plot(data['T'], data[field], linewidth=1.2)
        ax.set(title=title, xlabel='Time (s)', ylabel=unit)
        ax.grid(alpha=0.25)
    fig.suptitle('Recorded aircraft telemetry')
    fig.savefig(output, dpi=160)
    if show:
        plt.show()
    plt.close(fig)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('input', nargs='?', type=Path, default=ROOT / 'data/raw/aircraft-telemetry.txt')
    parser.add_argument('--output-dir', type=Path, default=ROOT / 'outputs')
    parser.add_argument('--show', action='store_true')
    args = parser.parse_args()
    data = extract_data(args.input)
    args.output_dir.mkdir(parents=True, exist_ok=True)
    export_csv(data, args.output_dir / 'aircraft-telemetry.csv')
    plot_data(data, args.output_dir / 'aircraft-telemetry.png', args.show)
    print(f'Exported {len(data["T"])} records to {args.output_dir}')


if __name__ == '__main__':
    main()
