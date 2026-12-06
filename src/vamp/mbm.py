"""Shared helpers for the MBM evaluation scripts: dataset loading and summary tables."""

import importlib
import pickle
from pathlib import Path
from typing import Any, Dict, List, Tuple, Union

from tabulate import tabulate

pd: Any = importlib.import_module("pandas")

PERCENTILES = [0.25, 0.5, 0.75, 0.95]
RESOURCES_DIR = Path(__file__).resolve().parents[2] / "resources"


def load_problems(robot: str, dataset: str, problem: Union[str, List[str]]) -> Tuple[Dict[str, Any], List[str]]:
    """Load a pickled MBM dataset for a robot and resolve the requested problem names."""
    with open(RESOURCES_DIR / robot / dataset, "rb") as f:
        problems: Dict[str, Any] = pickle.load(f)["problems"]

    names: List[str] = list(problems.keys())
    if isinstance(problem, str):
        problem = [problem]

    if not problem:
        problem = names
    else:
        for name in problem:
            if name not in names:
                raise RuntimeError(f"Problem `{name}` not available! Available problems: {names}")

    return problems, problem


def to_milliseconds(df: Any, fields: List[str]) -> None:
    for field in fields:
        df[field] = df[field].dt.total_seconds() * 1e3


def describe(df: Any, metrics: Dict[str, str]) -> Any:
    """Percentile summary of the metric columns, relabeled with display names."""
    stats = df[list(metrics)].describe(percentiles=PERCENTILES)
    stats = stats.drop(index=["count", "min", "max"]).T
    stats.index = [metrics[m] for m in stats.index]
    return stats


def print_metric_tables(df: Any, problems: List[str], metrics: Dict[str, str]) -> None:
    """Per-problem and all-environment summary tables of the paper metrics."""
    for name in problems:
        sub = df[df["problem"] == name]
        if sub.empty:
            continue

        print(f"\n{name} ({len(sub)} trials)")
        print(tabulate(describe(sub, metrics), headers="keys", tablefmt="github", floatfmt=".2f"))

    print(f"\nAll environments ({len(df)} trials)")
    print(tabulate(describe(df, metrics), headers="keys", tablefmt="github", floatfmt=".2f"))


def print_stats_table(df: Any, columns: Dict[str, str]) -> None:
    """Full describe() table (mean/std/percentiles/min/max) with display-name headers."""
    stats = df[list(columns)].describe(percentiles=PERCENTILES)
    stats.drop(index=["count"], inplace=True)
    print()
    print(tabulate(stats, headers=list(columns.values()), tablefmt="github"))
