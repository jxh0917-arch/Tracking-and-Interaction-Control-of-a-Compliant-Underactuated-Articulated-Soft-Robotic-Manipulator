"""Generate a Markdown metrics table from a CSV results file."""

from __future__ import annotations

import argparse
import csv
from pathlib import Path


DEFAULT_COLUMNS = [
    "experiment_id",
    "controller",
    "scenario",
    "mean_error_m",
    "max_error_m",
    "final_error_m",
    "contact_ratio",
    "max_torque_nm",
    "notes",
]


def _format_cell(value: str) -> str:
    return value.strip() if value and value.strip() else "TBD"


def generate_table(input_csv: Path, output_md: Path) -> None:
    with input_csv.open(newline="", encoding="utf-8") as handle:
        reader = csv.DictReader(handle)
        rows = list(reader)

    columns = reader.fieldnames or DEFAULT_COLUMNS
    output_md.parent.mkdir(parents=True, exist_ok=True)

    with output_md.open("w", encoding="utf-8", newline="\n") as handle:
        handle.write("# Controller Metrics Summary\n\n")
        handle.write("| " + " | ".join(columns) + " |\n")
        handle.write("| " + " | ".join("---" for _ in columns) + " |\n")
        for row in rows:
            handle.write("| " + " | ".join(_format_cell(row.get(column, "")) for column in columns) + " |\n")


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--input", type=Path, default=Path("results/metrics_template.csv"))
    parser.add_argument("--output", type=Path, default=Path("artifacts/tables/controller_comparison.md"))
    args = parser.parse_args()

    generate_table(args.input, args.output)
    print(f"Wrote {args.output}")


if __name__ == "__main__":
    main()
