"""Automated Monte Carlo fault-injection sweep generator for training the AI fault detector."""

from __future__ import annotations

import argparse
import csv
from pathlib import Path
from typing import List

import numpy as np

from sim.engine import DigitalTwinEngine
from sim.faults import FaultType
from .features import FEATURE_NAMES, extract_window_features

ARTIFACTS_DIR = Path(__file__).resolve().parent / "artifacts"


def generate_dataset(episodes: int = 120, output_csv: Path | None = None) -> Path:
    ARTIFACTS_DIR.mkdir(parents=True, exist_ok=True)
    out_path = output_csv if output_csv is not None else ARTIFACTS_DIR / "fault_dataset.csv"

    rng = np.random.default_rng(123)
    presets = ["warehouse", "grade_test", "slalom"]
    controllers = ["pid", "eco_mpc"]
    fault_classes = [ft.value for ft in FaultType]

    rows: List[List[float | str]] = []
    class_counts = {c: 0 for c in fault_classes}

    for ep in range(episodes):
        preset = presets[ep % len(presets)]
        ctrl = controllers[(ep // len(presets)) % len(controllers)]
        fault_label = fault_classes[ep % len(fault_classes)]
        severity = 0.0 if fault_label == FaultType.NONE.value else float(rng.uniform(0.35, 1.0))

        engine = DigitalTwinEngine(preset=preset)
        engine.production_loop = False
        engine.auto_dock_enabled = False
        engine.reset(controller_mode=ctrl)
        engine.set_fault(fault_label, severity)

        # Sample multiple non-overlapping 1.5s windows across each mission
        for step_idx in range(360):
            engine.step()
            if engine.arrived:
                break
            if step_idx >= 40 and step_idx % 25 == 0 and len(engine.feature_buffer) >= 20:
                feats = extract_window_features(list(engine.feature_buffer))
                rows.append([fault_label, round(severity, 3), *[round(float(x), 6) for x in feats]])
                class_counts[fault_label] += 1

    with out_path.open("w", encoding="utf-8", newline="") as handle:
        writer = csv.writer(handle)
        writer.writerow(["label", "severity", *FEATURE_NAMES])
        writer.writerows(rows)

    print(f"Saved {len(rows)} feature windows to {out_path}")
    print("Class counts:", class_counts)
    return out_path


def main() -> None:
    parser = argparse.ArgumentParser(description="Generate synthetic AMR fault telemetry dataset.")
    parser.add_argument("--episodes", type=int, default=120, help="Number of simulation episodes to run.")
    args = parser.parse_args()
    generate_dataset(episodes=args.episodes)


if __name__ == "__main__":
    main()
