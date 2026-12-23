"""Separate raw 3-column accelerometer CSV data into X, Y, and Z axes.

Expected input format (with or without a header row):
    0.6973,-2.3315,-0.9487
    0.3838,-3.3076,-1.8491
    ...

Outputs:
    - <stem>_acceleration_x.csv  (column: "Acceleration X (g)")
    - <stem>_acceleration_y.csv  (column: "Acceleration Y (g)")
    - <stem>_acceleration_z.csv  (column: "Acceleration Z (g)")
    - <stem>_labeled.csv         (columns: "Acceleration X (g)", "Acceleration Y (g)", "Acceleration Z (g)")

Usage:
    python separate_acceleration_csv.py path/to/data.csv
    python separate_acceleration_csv.py path/to/data.csv --output-dir output_folder
"""

from __future__ import annotations

import argparse
import csv
from pathlib import Path
from typing import Dict, List, Tuple

HEADERS: Tuple[str, str, str] = (
    "Acceleration X (g)",
    "Acceleration Y (g)",
    "Acceleration Z (g)",
)


def _try_parse_xyz(row: List[str]) -> Tuple[float, float, float] | None:
    """Parse the first three entries of a CSV row as floats, or return None."""
    if len(row) < 3:
        return None
    try:
        return float(row[0].strip()), float(row[1].strip()), float(row[2].strip())
    except ValueError:
        return None


def load_acceleration_csv(
    input_path: str | Path,
    delimiter: str = ",",
) -> Dict[str, List[float]]:
    """Read a 3-column CSV file and separate it into X, Y, and Z lists."""
    path = Path(input_path)
    if not path.is_file():
        raise FileNotFoundError(f"Input CSV file not found: {path}")

    acc_x: List[float] = []
    acc_y: List[float] = []
    acc_z: List[float] = []

    with path.open("r", encoding="utf-8-sig", newline="") as f:
        reader = csv.reader(f, delimiter=delimiter)
        for row_num, row in enumerate(reader, start=1):
            # Skip blank lines
            if not row or all(cell.strip() == "" for cell in row):
                continue

            parsed = _try_parse_xyz(row)
            if parsed is None:
                # Automatically skip an existing header row on line 1
                if row_num == 1:
                    continue
                raise ValueError(
                    f"Invalid data on line {row_num}: expected 3 numeric values, got {row!r}"
                )

            x, y, z = parsed
            acc_x.append(x)
            acc_y.append(y)
            acc_z.append(z)

    return {
        HEADERS[0]: acc_x,
        HEADERS[1]: acc_y,
        HEADERS[2]: acc_z,
    }


def save_separated_csvs(
    input_path: str | Path,
    output_dir: str | Path | None = None,
    delimiter: str = ",",
    data: Dict[str, List[float]] | None = None,
) -> Dict[str, Path]:
    """Separate input CSV into individual axis CSVs and a combined labeled CSV."""
    src = Path(input_path)
    if data is None:
        data = load_acceleration_csv(src, delimiter=delimiter)

    out_dir = Path(output_dir) if output_dir is not None else src.parent
    out_dir.mkdir(parents=True, exist_ok=True)
    stem = src.stem

    axis_files = {
        HEADERS[0]: out_dir / f"{stem}_acceleration_x.csv",
        HEADERS[1]: out_dir / f"{stem}_acceleration_y.csv",
        HEADERS[2]: out_dir / f"{stem}_acceleration_z.csv",
    }

    # Write individual CSV files for each axis
    for header, out_path in axis_files.items():
        with out_path.open("w", encoding="utf-8", newline="") as f:
            writer = csv.writer(f)
            writer.writerow([header])
            for value in data[header]:
                writer.writerow([value])

    # Write combined CSV with explicit column headers
    combined_path = out_dir / f"{stem}_labeled.csv"
    with combined_path.open("w", encoding="utf-8", newline="") as f:
        writer = csv.writer(f)
        writer.writerow(HEADERS)
        for row in zip(data[HEADERS[0]], data[HEADERS[1]], data[HEADERS[2]]):
            writer.writerow(row)

    results = dict(axis_files)
    results["combined"] = combined_path
    return results


def main() -> None:
    parser = argparse.ArgumentParser(
        description=(
            "Separate a 3-column CSV file into Acceleration X (g), "
            "Acceleration Y (g), and Acceleration Z (g)."
        )
    )
    parser.add_argument("input_csv", help="Path to the input CSV file.")
    parser.add_argument(
        "-o",
        "--output-dir",
        default=None,
        help="Directory to write output CSV files (defaults to input file's folder).",
    )
    parser.add_argument(
        "-d",
        "--delimiter",
        default=",",
        help="CSV delimiter character (default: ',').",
    )
    args = parser.parse_args()

    data = load_acceleration_csv(args.input_csv, delimiter=args.delimiter)
    outputs = save_separated_csvs(
        args.input_csv,
        output_dir=args.output_dir,
        delimiter=args.delimiter,
        data=data,
    )

    sample_count = len(data[HEADERS[0]])
    print(f"Processed {sample_count} samples from: {args.input_csv}")
    for header in HEADERS:
        values = data[header]
        if values:
            mean_val = sum(values) / len(values)
            print(
                f"  {header:<20} | min: {min(values):8.4f} | "
                f"max: {max(values):8.4f} | mean: {mean_val:8.4f}"
            )

    print("\nSaved files:")
    for label, path in outputs.items():
        print(f"  {label:<20} -> {path}")


if __name__ == "__main__":
    main()
