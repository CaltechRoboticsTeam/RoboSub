"""
Plot voltage vs. time for each test, one matplotlib figure per test, titled with
that test's pressure. Built to run with the VS Code "Run Python File" button:
edit the settings below, press run.

Install:  pip install numpy matplotlib

Matching test files to test numbers:
  1. A filename containing "test<N>" (e.g. test_3.csv, Test 12.csv) is test N.
  2. Otherwise, a filename ending in a bare number (e.g. run_7.csv) is test 7.
  3. If that doesn't give a unique match for every file, files are assigned to
     tests in sorted-filename order (correct for the logger's timestamped names).
The mapping is printed in the terminal; check it before trusting the plots.
"""

# ============================ SETTINGS: EDIT THESE ============================
from pathlib import Path

# Folder holding one CSV per test. Default: the folder this script is saved in.
DATA_DIR = Path.cwd()/"TestData_Sensor2"
# Example for a specific folder (Windows):  DATA_DIR = Path(r"C:\Users\you\tests")

# The summary sheet with "Test number" and "PSI" columns.
# None = auto-detect it inside DATA_DIR. Or give a path.
SUMMARY_CSV = "TestData_Sensor2/Test_Specs.csv"

# Voltage column to plot. None = auto (first column ending in "_V", else "value1").
COLUMN = "voltage1"

SHOW_PLOTS = False    # open the figures in matplotlib windows
SAVE_PNGS = True     # also save PNGs to DATA_DIR/plots
# ==============================================================================

import csv
import re
import sys
from datetime import datetime

import matplotlib.pyplot as plt
import numpy as np


def read_table(path):
    """Return (header, rows) from a CSV. Header names are stripped; blank rows dropped."""
    with open(path, newline="", encoding="utf-8-sig") as f:
        data = [r for r in csv.reader(f) if any(c.strip() for c in r)]
    if not data:
        return [], []
    return [c.strip() for c in data[0]], data[1:]


def to_float(row, i):
    try:
        return float(row[i])
    except (ValueError, IndexError):
        return np.nan


def column(rows, i):
    return np.array([to_float(r, i) for r in rows], dtype=float)


def find_summary(data_dir):
    for p in sorted(data_dir.glob("*.csv")):
        try:
            header, _ = read_table(p)
        except Exception:
            continue
        if "Test number" in header and "PSI" in header:
            return p
    sys.exit(f"No summary CSV (with 'Test number' and 'PSI' columns) found in {data_dir}. "
             "Set SUMMARY_CSV at the top of the script.")


def load_summary(path):
    header, rows = read_table(path)
    for needed in ("Test number", "PSI"):
        if needed not in header:
            sys.exit(f"Summary CSV has no '{needed}' column. Found: {header}")
    ti, pi = header.index("Test number"), header.index("PSI")
    tests, psi = column(rows, ti), column(rows, pi)
    ok = ~np.isnan(tests) & ~np.isnan(psi)
    return {int(t): float(p) for t, p in zip(tests[ok], psi[ok])}


def number_from_name(stem, valid):
    m = re.search(r"test[\s_-]*(\d+)", stem, re.I)
    if m:
        n = int(m.group(1))
        return n if n in valid else None
    m = re.search(r"(\d+)$", stem)
    if m:
        n = int(m.group(1))
        return n if n in valid else None
    return None


def match_files(files, psi_by_test):
    valid = set(psi_by_test)
    mapping, ok = {}, True
    for f in files:
        n = number_from_name(f.stem, valid)
        if n is None or n in mapping:
            ok = False
            break
        mapping[n] = f
    if ok:
        return mapping

    print("Could not match every filename to a test number; "
          "assigning by sorted filename order instead.")
    files = sorted(files, key=lambda p: p.name)
    tests = sorted(valid)
    if len(files) > len(tests):
        sys.exit(f"{len(files)} data files but only {len(tests)} tests in the summary.")
    return dict(zip(tests, files))


def pick_columns(header, rows, column_name):
    if column_name:
        if column_name not in header:
            sys.exit(f"Column '{column_name}' not found. Available: {header}")
        vname = column_name
    else:
        volt_cols = [c for c in header if c.endswith("_V")]
        if volt_cols:
            vname = volt_cols[0]
            if len(volt_cols) > 1:
                print(f"  Multiple voltage columns {volt_cols}; using '{vname}'. "
                      f"Set COLUMN to choose another.")
        elif "value1" in header:
            vname = "value1"
        else:
            vname = header[-1]
            print(f"  No recognized voltage column; using last column '{vname}'.")
    v = column(rows, header.index(vname))

    if "elapsed_s" in header:
        t, tlabel = column(rows, header.index("elapsed_s")), "Time (s)"
    elif "timestamp" in header:
        ti = header.index("timestamp")
        stamps = [datetime.fromisoformat(r[ti]) for r in rows]
        t = np.array([(s - stamps[0]).total_seconds() for s in stamps])
        tlabel = "Time (s)"
    else:
        t, tlabel = np.arange(len(rows), dtype=float), "Sample"
    return t, tlabel, v, vname


def plot_mean_std(mapping, psi_by_test, column_name=None):
    """Plot mean voltage +/- 1 standard deviation for every test, versus test PSI."""
    psi, means, stds = [], [], []
    for n in sorted(mapping):
        header, rows = read_table(mapping[n])
        if not rows:
            continue
        _, _, v, vname = pick_columns(header, rows, column_name)
        psi.append(psi_by_test[n])
        means.append(np.nanmean(v))
        stds.append(np.nanstd(v, ddof=1) if np.sum(~np.isnan(v)) > 1 else 0.0)

    fig, ax = plt.subplots(figsize=(8, 5))
    ax.errorbar(psi, means, yerr=stds, fmt="o", capsize=3, markersize=4, linewidth=1)
    ax.set_title("Mean voltage \u00b1 1 std dev vs. pressure")
    ax.set_xlabel("Pressure (PSI)")
    ax.set_ylabel(vname + ("" if vname.endswith("_V") else " (as recorded)"))
    ax.grid(True, alpha=0.3)
    fig.tight_layout()
    return fig



def main():
    data_dir = Path(DATA_DIR)
    summary = Path(SUMMARY_CSV) if SUMMARY_CSV else find_summary(data_dir)
    print(f"Data folder: {data_dir}\nSummary:     {summary}")
    psi_by_test = load_summary(summary)

    files = [p for p in data_dir.glob("*.csv") if p.resolve() != summary.resolve()]
    if not files:
        sys.exit(f"No test CSV files found in {data_dir}")
    mapping = match_files(files, psi_by_test)

    print("Test -> file")
    for n in sorted(mapping):
        print(f"  {n:>3} -> {mapping[n].name}")

    outdir = data_dir / "plots"
    if SAVE_PNGS:
        outdir.mkdir(exist_ok=True)

    plotted = 0
    for n in sorted(mapping):
        f = mapping[n]
        header, rows = read_table(f)
        if not rows:
            print(f"Test {n}: {f.name} is empty, skipped.")
            continue
        t, tlabel, v, vname = pick_columns(header, rows, COLUMN)

        fig, ax = plt.subplots(figsize=(8, 4.5))
        fig.canvas.manager.set_window_title(f"Test {n}")
        ax.plot(t, v, marker=".", markersize=3, linewidth=1)
        ax.set_title(f"{psi_by_test[n]:.3f} PSI")
        ax.set_xlabel(tlabel)
        ax.set_ylabel(vname + ("" if vname.endswith("_V") else " (as recorded)"))
        ax.grid(True, alpha=0.3)
        fig.tight_layout()
        if SAVE_PNGS:
            fig.savefig(outdir / f"test_{n:02d}.png", dpi=150)
        if not SHOW_PLOTS:
            plt.close(fig)
        plotted += 1

    fig = plot_mean_std(mapping, psi_by_test, COLUMN)
    if SAVE_PNGS:
        fig.savefig(outdir / f"aggregate_tests.png", dpi=150)
    if not SHOW_PLOTS:
        plt.close(fig)

    print(f"Plotted {plotted} tests." + (f" PNGs saved to {outdir}" if SAVE_PNGS else ""))
    if SHOW_PLOTS:
        plt.show()


if __name__ == "__main__":
    main()
