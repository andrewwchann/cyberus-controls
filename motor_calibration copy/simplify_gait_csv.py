#!/usr/bin/env python3
"""
Simplify gait CSV by removing redundant points while preserving shape.
Uses Ramer-Douglas-Peucker on PWM_t1 and PWM_t2, then keeps the union.
"""

import argparse
import csv
import math
import os


def _point_line_distance(x0, y0, x1, y1, x2, y2):
    dx = x2 - x1
    dy = y2 - y1
    if dx == 0 and dy == 0:
        return math.hypot(x0 - x1, y0 - y1)

    t = ((x0 - x1) * dx + (y0 - y1) * dy) / (dx * dx + dy * dy)
    t = max(0.0, min(1.0, t))
    proj_x = x1 + t * dx
    proj_y = y1 + t * dy
    return math.hypot(x0 - proj_x, y0 - proj_y)


def _rdp_indices(xs, ys, epsilon, start_idx=0, end_idx=None):
    if end_idx is None:
        end_idx = len(xs) - 1

    if end_idx <= start_idx + 1:
        return {start_idx, end_idx}

    x1, y1 = xs[start_idx], ys[start_idx]
    x2, y2 = xs[end_idx], ys[end_idx]

    max_dist = -1.0
    index = None
    for i in range(start_idx + 1, end_idx):
        dist = _point_line_distance(xs[i], ys[i], x1, y1, x2, y2)
        if dist > max_dist:
            max_dist = dist
            index = i

    if max_dist > epsilon and index is not None:
        left = _rdp_indices(xs, ys, epsilon, start_idx, index)
        right = _rdp_indices(xs, ys, epsilon, index, end_idx)
        return left.union(right)

    return {start_idx, end_idx}


def simplify_csv(input_path, output_path, epsilon):
    rows = []
    xs = []
    t1 = []
    t2 = []

    with open(input_path, "r", newline="") as handle:
        reader = csv.DictReader(handle)
        fieldnames = reader.fieldnames
        if not fieldnames:
            raise ValueError("CSV has no header")

        for row in reader:
            try:
                x = float(row["Percent_para"])
                y1 = float(row["PWM_t1"])
                y2 = float(row["PWM_t2"])
            except (ValueError, KeyError):
                continue

            rows.append(row)
            xs.append(x)
            t1.append(y1)
            t2.append(y2)

    if len(rows) < 2:
        raise ValueError("Not enough valid rows to simplify")

    keep_t1 = _rdp_indices(xs, t1, epsilon)
    keep_t2 = _rdp_indices(xs, t2, epsilon)
    keep = sorted(keep_t1.union(keep_t2))

    with open(output_path, "w", newline="") as handle:
        writer = csv.DictWriter(handle, fieldnames=fieldnames)
        writer.writeheader()
        for idx in keep:
            writer.writerow(rows[idx])

    return len(rows), len(keep)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("input_csv")
    parser.add_argument("--output", default=None)
    parser.add_argument("--tol", type=float, default=5.0)
    args = parser.parse_args()

    output_path = args.output
    if output_path is None:
        output_path = args.input_csv

    total, kept = simplify_csv(args.input_csv, output_path, args.tol)
    print(f"Kept {kept} of {total} rows -> {output_path}")


if __name__ == "__main__":
    main()
