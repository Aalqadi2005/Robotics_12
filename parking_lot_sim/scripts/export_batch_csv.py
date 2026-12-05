"""Combine run_batch.py summaries into a CSV on standard output."""

import argparse
import csv
import json
from pathlib import Path
import sys


COLUMNS = ("directory", "scenario", "status", "reason", "elapsed_wall_s", "timeout_s")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("summaries", nargs="+", type=Path, metavar="summary.json")
    args = parser.parse_args()
    rows = []
    for path in args.summaries:
        try:
            outcomes = json.loads(path.read_text(encoding="utf-8"))
            if not isinstance(outcomes, list):
                raise ValueError("expected a list of attempts")
            for outcome in outcomes:
                row = [str(path.parent)] + [outcome[key] for key in COLUMNS]
                rows.append(row + [outcome.get("git_commit"), outcome.get("git_tracked_changes")])
        except (OSError, ValueError, TypeError, KeyError) as error:
            parser.error(f"{path}: {error}")
    writer = csv.writer(sys.stdout, lineterminator="\n")
    writer.writerow(("batch", *COLUMNS, "git_commit", "git_tracked_changes"))
    writer.writerows(rows)


if __name__ == "__main__":
    main()
