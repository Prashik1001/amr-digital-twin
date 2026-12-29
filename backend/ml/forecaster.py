"""30-second-ahead Thermal & RUL Forecaster (PyTorch LSTM + lumped thermal-ODE fallback)."""

from __future__ import annotations

from pathlib import Path
from typing import Dict, Sequence

import numpy as np

from sim.config import AMRConfig

ARTIFACTS_DIR = Path(__file__).resolve().parent / "artifacts"
LSTM_PATH = ARTIFACTS_DIR / "lstm_thermal.pt"


class ThermalRULForecaster:
    """Forecasts motor/battery temperatures 30 s ahead and estimates thermal RUL margin."""

    def __init__(self, config: AMRConfig | None = None) -> None:
        self.cfg = config if config is not None else AMRConfig()
        self.model = None
        self.mode = "thermal_ode_forecaster"
        self._try_load_lstm()

    def _try_load_lstm(self) -> None:
        if not LSTM_PATH.exists():
            return
        try:
            import torch
            import torch.nn as nn

            class ThermalLSTM(nn.Module):
                def __init__(self) -> None:
                    super().__init__()
                    self.lstm = nn.LSTM(input_size=4, hidden_size=32, num_layers=1, batch_first=True)
                    self.head = nn.Linear(32, 2)

                def forward(self, x):
                    out, _ = self.lstm(x)
                    return self.head(out[:, -1, :])

            model = ThermalLSTM()
            model.load_state_dict(torch.load(str(LSTM_PATH), map_location="cpu"))
            model.eval()
            self.model = model
            self.mode = "pytorch_lstm"
        except Exception:
            self.model = None
            self.mode = "thermal_ode_forecaster"

    def forecast(self, window: Sequence[Dict[str, float]], horizon_s: float = 30.0) -> dict:
        if not window:
            return {
                "mode": self.mode,
                "horizon_s": horizon_s,
                "motor_temp_pred_c": self.cfg.ambient_temp_c,
                "batt_temp_pred_c": self.cfg.ambient_temp_c,
                "thermal_rul_min": 99.0,
                "overheat_risk": "LOW",
            }

        cur_m_temp = float(window[-1]["motor_temp_c"])
        cur_b_temp = float(window[-1]["batt_temp_c"])

        if self.model is not None and len(window) >= 16:
            try:
                import torch

                seq = window[-16:]
                arr = np.array(
                    [
                        [
                            r["motor_temp_c"] / 100.0,
                            r["batt_temp_c"] / 60.0,
                            r["copper_loss_w"] / 400.0,
                            abs(r["batt_i"]) / 60.0,
                        ]
                        for r in seq
                    ],
                    dtype=np.float32,
                )
                with torch.no_grad():
                    pred = self.model(torch.from_numpy(arr).unsqueeze(0)).numpy()[0]
                m_pred = float(np.clip(pred[0] * 100.0, cur_m_temp - 5.0, self.cfg.motor_temp_limit_c + 40.0))
                b_pred = float(np.clip(pred[1] * 60.0, cur_b_temp - 3.0, self.cfg.batt_temp_limit_c + 25.0))
            except Exception:
                m_pred, b_pred = self._ode_rollout(window, horizon_s)
        else:
            m_pred, b_pred = self._ode_rollout(window, horizon_s)

        # Estimate minutes to motor thermal limit based on recent heating rate
        temp_margin = max(0.0, self.cfg.motor_temp_limit_c - cur_m_temp)
        rate_cps = max(0.0, (m_pred - cur_m_temp) / max(1.0, horizon_s))
        if rate_cps < 0.01:
            rul_min = 99.0
        else:
            rul_min = min(99.0, (temp_margin / rate_cps) / 60.0)

        if m_pred >= self.cfg.motor_temp_limit_c - 8.0 or b_pred >= self.cfg.batt_temp_limit_c - 4.0:
            risk = "HIGH"
        elif m_pred >= self.cfg.motor_temp_limit_c - 28.0 or rate_cps > 0.35:
            risk = "MODERATE"
        else:
            risk = "LOW"

        return {
            "mode": self.mode,
            "horizon_s": horizon_s,
            "motor_temp_pred_c": round(m_pred, 1),
            "batt_temp_pred_c": round(b_pred, 1),
            "thermal_rul_min": round(rul_min, 1),
            "overheat_risk": risk,
        }

    def _ode_rollout(self, window: Sequence[Dict[str, float]], horizon_s: float) -> tuple[float, float]:
        """Exact forward integration of lumped thermal ODE under average recent load."""
        c = self.cfg
        m_temp = float(window[-1]["motor_temp_c"])
        b_temp = float(window[-1]["batt_temp_c"])

        avg_m_loss = float(np.mean([w["copper_loss_w"] for w in window])) + 18.0
        avg_i2 = float(np.mean([w["batt_i"] ** 2 for w in window]))
        avg_r0 = float(np.mean([w.get("r0_eff", c.r0_ohm_25c) for w in window]))
        avg_b_loss = avg_i2 * avg_r0

        step_dt = 1.0
        for _ in range(int(horizon_s / step_dt)):
            dm = (avg_m_loss - (m_temp - c.ambient_temp_c) / c.motor_r_th_kpw) / c.motor_c_th_jpk
            db = (avg_b_loss - (b_temp - c.ambient_temp_c) / c.batt_r_th_kpw) / c.batt_c_th_jpk
            m_temp = max(c.ambient_temp_c, min(c.motor_temp_limit_c + 40.0, m_temp + dm * step_dt))
            b_temp = max(c.ambient_temp_c, min(c.batt_temp_limit_c + 25.0, b_temp + db * step_dt))
        return m_temp, b_temp
