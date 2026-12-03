"""Merge the CSV files of one run folder into a single CSV, sorted by time.

The field recorder (racing/field, feat/field-day-kit) writes one run as six
CSV files (ultrasonic, control, actuator, line, frames, events). This joins
them into one file:

    python3 -m racing.logging.merge_run logs/field/<run folder>
    python3 -m racing.logging.merge_run logs/field/<run folder> -o run.csv

Output (default <run folder>/merged.csv): column ``source`` (the file the row
came from) followed by the union of all columns, rows sorted by ``t``. A row
only fills the columns of its own file; the others stay empty. Files without
a ``t`` column (and merged.csv itself) are skipped. The time stamps must share
one clock, which is true for the field recorder (time.monotonic).
"""
import argparse
import csv
from pathlib import Path


def merge(folder: Path, out_path: Path) -> int:
    rows, columns = [], ["source", "t"]
    for path in sorted(folder.glob("*.csv")):
        if path.resolve() == out_path.resolve():
            continue
        with open(path, newline="") as f:
            reader = csv.DictReader(f)
            if not reader.fieldnames or "t" not in reader.fieldnames:
                continue
            for name in reader.fieldnames:
                if name not in columns:
                    columns.append(name)
            for row in reader:
                try:
                    key = float(row["t"])
                except (TypeError, ValueError):
                    continue
                row["source"] = path.stem
                rows.append((key, row))
    rows.sort(key=lambda item: item[0])     # stable: same t keeps the file order
    with open(out_path, "w", newline="") as f:
        writer = csv.DictWriter(f, fieldnames=columns, extrasaction="ignore")
        writer.writeheader()
        for _, row in rows:
            writer.writerow(row)
    return len(rows)


def main(argv=None) -> None:
    ap = argparse.ArgumentParser(description="Merge the CSV files of one run folder into one CSV.")
    ap.add_argument("folder", type=Path, help="run folder with the CSV files")
    ap.add_argument("-o", "--out", type=Path, help="output CSV (default: <folder>/merged.csv)")
    args = ap.parse_args(argv)
    if not args.folder.is_dir():
        ap.error(f"not a folder: {args.folder}")
    out = args.out or args.folder / "merged.csv"
    count = merge(args.folder, out)
    print(f"{count} rows -> {out}")


if __name__ == "__main__":
    main()
