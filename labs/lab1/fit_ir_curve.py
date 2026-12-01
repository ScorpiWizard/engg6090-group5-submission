"""fit_ir_curve.py - ENGG*6090 Lab 1, IR sensor calibration helper (runs on the Mac).

What it does
  Fits the Sharp IR sensor curve  distance_cm = A * volts^B  (a "power law").
  The sensor output is not a straight line, but on log-log axes it is close
  to one, so a straight-line fit of log(cm) vs log(V) gives A and B.
  Paste A and B into ir_calibration.ino (FIT_A, FIT_B).

How to use
  1. Run ir_calibration.ino. For each distance, type the tape-measured cm.
  2. Copy the CSV lines from Serial Monitor (the ones starting with a number)
     into a text file, e.g. my_ir_data.csv.
  3. python3 fit_ir_curve.py my_ir_data.csv
  No file given -> it fits the datasheet points read off manual Figure 1.12.

Input format: any line "true_cm,raw,volts,..." (extra columns ignored).
Lines that do not start with a number are skipped, so you can paste
the whole Serial Monitor output.

Standard library only. Verified with python3 -m py_compile and a run on the
built-in datasheet points.
"""

import math
import sys

# Read off manual Figure 1.12 (GP2D12, white paper). About +/-0.05 V.
# Only the 10-80 cm range: below ~10 cm the curve folds back and one
# voltage matches two distances.
DATASHEET_POINTS = [
    (10, 2.50), (15, 1.80), (20, 1.37), (25, 1.13), (30, 0.97),
    (35, 0.84), (40, 0.75), (45, 0.66), (50, 0.61), (60, 0.53),
    (70, 0.47), (80, 0.42),
]


def read_points(path):
    """Return a list of (true_cm, volts) from a CSV pasted from Serial Monitor."""
    points = []
    with open(path) as f:
        for line in f:
            parts = [p.strip() for p in line.strip().split(",")]
            if len(parts) < 3:
                continue
            try:
                cm = float(parts[0])
                volts = float(parts[2])
            except ValueError:
                continue  # header or chatter line
            if cm > 0 and volts > 0:
                points.append((cm, volts))
    return points


def fit_power_law(points):
    """Least squares on ln(cm) = ln(A) + B*ln(V). Returns (A, B)."""
    xs = [math.log(v) for _, v in points]
    ys = [math.log(cm) for cm, _ in points]
    n = len(xs)
    mx = sum(xs) / n
    my = sum(ys) / n
    sxx = sum((x - mx) ** 2 for x in xs)
    sxy = sum((x - mx) * (y - my) for x, y in zip(xs, ys))
    b = sxy / sxx
    a = math.exp(my - b * mx)
    return a, b


def main():
    if len(sys.argv) > 1:
        points = read_points(sys.argv[1])
        source = sys.argv[1]
    else:
        points = DATASHEET_POINTS
        source = "datasheet points (manual Fig 1.12)"

    if len(points) < 3:
        sys.exit("Need at least 3 (cm, volts) points. Got %d." % len(points))

    a, b = fit_power_law(points)
    print("Source: %s  (%d points)" % (source, len(points)))
    print("Fit:    cm = %.3f * V^%.4f" % (a, b))
    print()
    print("%8s %8s %8s %8s" % ("true_cm", "volts", "fit_cm", "err_cm"))
    worst = 0.0
    for cm, v in sorted(points):
        est = a * v ** b
        err = est - cm
        worst = max(worst, abs(err))
        print("%8.1f %8.3f %8.1f %+8.1f" % (cm, v, est, err))
    print()
    print("Worst error: %.1f cm" % worst)
    print()
    print("Paste into ir_calibration.ino:")
    print("const float FIT_A = %.3f;" % a)
    print("const float FIT_B = %.4f;" % b)


if __name__ == "__main__":
    main()
