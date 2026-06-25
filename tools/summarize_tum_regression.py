#!/usr/bin/env python3
import argparse
import json
import statistics
from pathlib import Path


def metric(run, path):
    value = run
    for part in path.split("."):
        value = value[part]
    return float(value)


def describe(values):
    return {
        "mean": statistics.mean(values),
        "median": statistics.median(values),
        "min": min(values),
        "max": max(values),
        "std": statistics.pstdev(values),
    }


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("results")
    parser.add_argument("output")
    args = parser.parse_args()

    root = Path(args.results)
    runs = []
    for metrics_path in sorted(root.glob("*/*/evaluation.json")):
        run_dir = metrics_path.parent
        sequence = run_dir.parent.name
        mode, run_number = run_dir.name.rsplit("_run", 1)
        evaluation = json.loads(metrics_path.read_text())
        runner = json.loads(
            (run_dir / "runner_summary.json").read_text()
        )
        input_frames = int(runner["input_frames"])
        state_counts = runner["state_counts"]
        ok_frames = int(state_counts.get("OK", 0)) + int(
            state_counts.get("OK_KLT", 0)
        )
        lost_frames = int(state_counts.get("LOST", 0)) + int(
            state_counts.get("RECENTLY_LOST", 0)
        )
        runs.append(
            {
                "sequence": sequence,
                "mode": mode,
                "run": int(run_number),
                "evaluation": evaluation,
                "runner": runner,
                "ok_ratio": ok_frames / input_frames,
                "lost_ratio": lost_frames / input_frames,
                "trajectory_ratio": (
                    int(evaluation["associated_poses"]) / input_frames
                ),
            }
        )

    if not runs:
        raise SystemExit("No evaluation.json files found")

    metric_paths = [
        "evaluation.ate_translation_m.rmse",
        "evaluation.rpe_translation_m.rmse",
        "evaluation.rpe_rotation_deg.rmse",
        "trajectory_ratio",
        "evaluation.association_ratio",
        "ok_ratio",
        "lost_ratio",
        "runner.tracking_ms_median",
        "runner.tracking_ms_p95",
    ]

    summary = {"runs": runs, "sequences": {}, "acceptance": {}}
    all_passed = True
    for sequence in sorted({run["sequence"] for run in runs}):
        summary["sequences"][sequence] = {}
        for mode in ("cpu", "gpu"):
            selected = [
                run
                for run in runs
                if run["sequence"] == sequence and run["mode"] == mode
            ]
            if not selected:
                raise SystemExit(f"Missing {mode} runs for {sequence}")
            summary["sequences"][sequence][mode] = {
                path: describe([metric(run, path) for run in selected])
                for path in metric_paths
            }

        cpu = summary["sequences"][sequence]["cpu"]
        gpu = summary["sequences"][sequence]["gpu"]
        checks = {
            "ate_not_regressed": (
                gpu["evaluation.ate_translation_m.rmse"]["median"]
                <= cpu["evaluation.ate_translation_m.rmse"]["median"]
                * 1.20
                + 0.005
            ),
            "rpe_translation_not_regressed": (
                gpu["evaluation.rpe_translation_m.rmse"]["median"]
                <= cpu[
                    "evaluation.rpe_translation_m.rmse"
                ]["median"]
                * 1.20
                + 0.005
            ),
            "rpe_rotation_not_regressed": (
                gpu["evaluation.rpe_rotation_deg.rmse"]["median"]
                <= cpu["evaluation.rpe_rotation_deg.rmse"]["median"]
                * 1.20
                + 0.10
            ),
            "trajectory_ratio_not_regressed": (
                gpu["trajectory_ratio"]["median"]
                >= cpu["trajectory_ratio"]["median"] - 0.01
            ),
            "tracking_ok_ratio_not_regressed": (
                gpu["ok_ratio"]["median"]
                >= cpu["ok_ratio"]["median"] - 0.01
            ),
            "lost_ratio_not_regressed": (
                gpu["lost_ratio"]["median"]
                <= cpu["lost_ratio"]["median"] + 0.01
            ),
        }
        passed = all(checks.values())
        all_passed = all_passed and passed
        summary["acceptance"][sequence] = {
            "passed": passed,
            "checks": checks,
        }

    summary["acceptance"]["all_passed"] = all_passed
    Path(args.output).write_text(
        json.dumps(summary, indent=2, sort_keys=True) + "\n",
        encoding="utf-8",
    )
    print(json.dumps(summary["acceptance"], indent=2, sort_keys=True))
    if not all_passed:
        raise SystemExit(1)


if __name__ == "__main__":
    main()
