"""Real-time hybrid AI fault detector (RandomForest + IsolationForest + physics fallback)."""

from __future__ import annotations

import argparse
import csv
import json
from pathlib import Path
from typing import Dict, List, Sequence

import joblib
import numpy as np
from sklearn.ensemble import IsolationForest, RandomForestClassifier
from sklearn.metrics import classification_report, confusion_matrix, f1_score
from sklearn.model_selection import train_test_split

from sim.faults import FAULT_LABELS, FaultType
from .features import FEATURE_NAMES, extract_window_features
from .generate_data import ARTIFACTS_DIR, generate_dataset

RF_PATH = ARTIFACTS_DIR / "rf_fault_classifier.joblib"
ISO_PATH = ARTIFACTS_DIR / "iso_anomaly_detector.joblib"
METRICS_PATH = ARTIFACTS_DIR / "model_metrics.json"


class FaultDetector:
    """Predicts fault class, confidence, and anomaly score from sliding telemetry windows."""

    def __init__(self) -> None:
        self.rf_model: RandomForestClassifier | None = None
        self.iso_model: IsolationForest | None = None
        self.metrics: Dict = {}
        self.mode: str = "physics_baseline"
        self.load()

    def load(self) -> bool:
        if RF_PATH.exists() and ISO_PATH.exists():
            try:
                self.rf_model = joblib.load(RF_PATH)
                self.iso_model = joblib.load(ISO_PATH)
                if METRICS_PATH.exists():
                    self.metrics = json.loads(METRICS_PATH.read_text(encoding="utf-8"))
                self.mode = "rf_model"
                return True
            except Exception:
                self.rf_model = None
                self.iso_model = None
        self.mode = "physics_baseline"
        return False

    def train(self, csv_path: Path | None = None, episodes: int = 90) -> dict:
        dataset_path = csv_path if csv_path is not None else ARTIFACTS_DIR / "fault_dataset.csv"
        if not dataset_path.exists():
            generate_dataset(episodes=episodes, output_csv=dataset_path)

        X_rows: List[List[float]] = []
        y_rows: List[str] = []
        with dataset_path.open("r", encoding="utf-8", newline="") as handle:
            reader = csv.DictReader(handle)
            for row in reader:
                X_rows.append([float(row[name]) for name in FEATURE_NAMES])
                y_rows.append(row["label"])

        X = np.array(X_rows, dtype=np.float64)
        y = np.array(y_rows)

        X_train, X_test, y_train, y_test = train_test_split(
            X, y, test_size=0.22, random_state=42, stratify=y
        )

        rf = RandomForestClassifier(
            n_estimators=180,
            max_depth=14,
            min_samples_leaf=2,
            class_weight="balanced",
            random_state=42,
            n_jobs=-1,
        )
        rf.fit(X_train, y_train)
        y_pred = rf.predict(X_test)
        macro_f1 = float(f1_score(y_test, y_pred, average="macro"))
        report = classification_report(y_test, y_pred, output_dict=True)

        # Unsupervised anomaly scorer fitted strictly on healthy windows
        healthy_mask = y_train == FaultType.NONE.value
        iso = IsolationForest(n_estimators=120, contamination=0.05, random_state=42)
        iso.fit(X_train[healthy_mask] if np.any(healthy_mask) else X_train)

        ARTIFACTS_DIR.mkdir(parents=True, exist_ok=True)
        joblib.dump(rf, RF_PATH)
        joblib.dump(iso, ISO_PATH)

        classes_sorted = sorted(list(set(y_rows)))
        cm = confusion_matrix(y_test, y_pred, labels=classes_sorted).tolist()
        per_class = {}
        for cls in classes_sorted:
            cls_rep = report.get(cls, {})
            per_class[cls] = {
                "precision": round(float(cls_rep.get("precision", 0.0)), 3),
                "recall": round(float(cls_rep.get("recall", 0.0)), 3),
                "f1": round(float(cls_rep.get("f1-score", 0.0)), 3),
                "support": int(cls_rep.get("support", 0)),
            }

        metrics = {
            "macro_f1": round(macro_f1, 4),
            "accuracy": round(float(report.get("accuracy", 0.0)), 4),
            "num_samples": int(len(y)),
            "classes": classes_sorted,
            "confusion_matrix": cm,
            "per_class": per_class,
            "feature_importances": {
                name: round(float(val), 4) for name, val in zip(FEATURE_NAMES, rf.feature_importances_)
            },
        }
        METRICS_PATH.write_text(json.dumps(metrics, indent=2), encoding="utf-8")

        self.rf_model = rf
        self.iso_model = iso
        self.metrics = metrics
        self.mode = "rf_model"
        return metrics

    def predict(self, window: Sequence[Dict[str, float]]) -> dict:
        if len(window) < 8:
            return {
                "status": "HEALTHY",
                "predicted_fault": FaultType.NONE.value,
                "label": "Nominal (Warming Up)",
                "confidence_pct": 100.0,
                "anomaly_score": 0.0,
                "model_mode": self.mode,
                "residuals": {},
            }

        feats = extract_window_features(window)
        f_map = {name: round(float(val), 3) for name, val in zip(FEATURE_NAMES, feats)}

        if self.rf_model is not None and self.iso_model is not None:
            probs = self.rf_model.predict_proba(feats.reshape(1, -1))[0]
            classes = self.rf_model.classes_
            best_idx = int(np.argmax(probs))
            pred_fault = str(classes[best_idx])
            confidence = float(probs[best_idx]) * 100.0

            # Convert IsolationForest decision_function (negative = more anomalous) to [0, 1]
            raw_score = float(self.iso_model.decision_function(feats.reshape(1, -1))[0])
            anomaly_score = max(0.0, min(1.0, 0.5 - raw_score * 2.2))
        else:
            pred_fault, confidence, anomaly_score = self._physics_residual_classify(f_map)

        if pred_fault == FaultType.NONE.value and anomaly_score < 0.55:
            status = "HEALTHY"
        elif anomaly_score >= 0.65 or (pred_fault != FaultType.NONE.value and confidence >= 65.0):
            status = "FAULT"
        else:
            status = "WARNING"

        return {
            "status": status,
            "predicted_fault": pred_fault,
            "label": FAULT_LABELS.get(pred_fault, pred_fault),
            "confidence_pct": round(confidence, 1),
            "anomaly_score": round(anomaly_score, 3),
            "model_mode": self.mode,
            "residuals": {
                "force_res_n": f_map["mean_force_residual_n"],
                "r0_proxy_mohm": round(f_map["mean_r0_proxy_ohm"] * 1000.0, 1),
                "rs_proxy_mohm": round(f_map["mean_rs_proxy_ohm"] * 1000.0, 1),
                "current_bias_a": f_map["mean_current_bias_a"],
                "motor_temp_slope_cps": f_map["motor_temp_slope_cps"],
            },
        }

    def _physics_residual_classify(self, f: Dict[str, float]) -> tuple[str, float, float]:
        """Deterministic residual-based classifier active before RF model training."""
        scores = {
            FaultType.SENSOR_DRIFT.value: 0.0,
            FaultType.BATTERY_AGING.value: 0.0,
            FaultType.WINDING_FAULT.value: 0.0,
            FaultType.BRAKE_DRAG.value: 0.0,
            FaultType.PAYLOAD_OVERLOAD.value: 0.0,
        }

        if abs(f["mean_current_bias_a"]) > 1.8 or f["std_current_a"] > 0.85:
            scores[FaultType.SENSOR_DRIFT.value] = min(
                1.0, (abs(f["mean_current_bias_a"]) / 6.5) + (max(0.0, f["std_current_a"] - 0.6) / 1.8)
            )
        if f["mean_r0_proxy_ohm"] > 0.125:
            scores[FaultType.BATTERY_AGING.value] = min(1.0, (f["mean_r0_proxy_ohm"] - 0.10) / 0.14)
        if f["mean_rs_proxy_ohm"] > 0.095:
            scores[FaultType.WINDING_FAULT.value] = min(1.0, (f["mean_rs_proxy_ohm"] - 0.078) / 0.10)
        if f["force_residual_per_accel"] > 45.0:
            scores[FaultType.PAYLOAD_OVERLOAD.value] = min(1.0, (f["force_residual_per_accel"] - 20.0) / 160.0)
        if f["mean_force_residual_n"] > 38.0 and f["mean_speed_mps"] > 0.15:
            drag_raw = (f["mean_force_residual_n"] - 25.0) / 140.0
            # De-prioritize brake drag if force residual strongly tracks acceleration/grade
            if f["force_residual_per_accel"] > 65.0:
                drag_raw *= 0.65
            scores[FaultType.BRAKE_DRAG.value] = min(1.0, max(0.0, drag_raw))

        best_fault = max(scores, key=lambda k: scores[k])
        best_score = scores[best_fault]

        if best_score < 0.25:
            return FaultType.NONE.value, max(78.0, 96.0 - best_score * 50.0), best_score
        return best_fault, min(96.0, 52.0 + best_score * 44.0), min(1.0, 0.32 + best_score * 0.68)


def main() -> None:
    parser = argparse.ArgumentParser(description="Train or inspect the AMR fault detector.")
    parser.add_argument("--train", action="store_true", help="Train RF + IsolationForest models.")
    parser.add_argument("--episodes", type=int, default=120, help="Episodes if generating dataset.")
    args = parser.parse_args()

    detector = FaultDetector()
    if args.train:
        metrics = detector.train(episodes=args.episodes)
        print("Training complete:")
        print(json.dumps(metrics, indent=2))
    else:
        print(f"Loaded detector mode={detector.mode}, metrics={detector.metrics}")


if __name__ == "__main__":
    main()
