#!/usr/bin/env python3

import argparse
import csv
import sys
from pathlib import Path


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description="Analyze an M1 V4L2 capture CSV")
    parser.add_argument("csv_file", type=Path)
    parser.add_argument("--max-drop-rate", type=float, default=0.1)
    parser.add_argument("--min-fps", type=float, default=29.0)
    return parser.parse_args()


def main() -> int:
    args = parse_args()
    with args.csv_file.open(newline="", encoding="utf-8") as stream:
        rows = list(csv.DictReader(stream))

    if len(rows) < 2:
        print("FAIL: fewer than two captured frames")
        return 1

    sequences = [int(row["sequence"]) for row in rows]
    elapsed_us = [int(row["elapsed_us"]) for row in rows]
    errors = sum(int(row["error"]) for row in rows)
    dropped = sum(
        max(current - previous - 1, 0)
        for previous, current in zip(sequences, sequences[1:])
    )
    expected = len(rows) + dropped
    drop_rate = dropped / expected * 100.0 if expected else 0.0
    span_seconds = (elapsed_us[-1] - elapsed_us[0]) / 1_000_000.0
    fps = (len(rows) - 1) / span_seconds if span_seconds > 0 else 0.0

    print("M1 CSV analysis")
    print(f"  frames:    {len(rows)}")
    print(f"  dropped:   {dropped}")
    print(f"  errors:    {errors}")
    print(f"  FPS:       {fps:.3f}")
    print(f"  drop rate: {drop_rate:.4f}%")

    passed = (
        errors == 0
        and drop_rate < args.max_drop_rate
        and fps >= args.min_fps
    )
    print("  result:    " + ("PASS" if passed else "FAIL"))
    return 0 if passed else 1


if __name__ == "__main__":
    sys.exit(main())

