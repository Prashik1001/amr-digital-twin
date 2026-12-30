"""Train a PyTorch LSTM model to forecast motor & battery temperatures 30 seconds ahead.

Usage (Codespaces or Google Colab):
    pip install -r requirements-dl.txt
    python -m ml.train_lstm --episodes 60 --epochs 18
"""

from __future__ import annotations

import argparse
from pathlib import Path

import numpy as np

from sim.engine import DigitalTwinEngine
from sim.faults import FaultType

ARTIFACTS_DIR = Path(__file__).resolve().parent / "artifacts"
LSTM_PATH = ARTIFACTS_DIR / "lstm_thermal.pt"


def train_lstm(episodes: int = 60, epochs: int = 18) -> Path:
    try:
        import torch
        import torch.nn as nn
        from torch.utils.data import DataLoader, TensorDataset
    except ImportError as exc:
        raise RuntimeError("PyTorch is required. Run: pip install -r requirements-dl.txt") from exc

    rng = np.random.default_rng(99)
    presets = ["warehouse", "grade_test", "slalom"]
    faults = [ft.value for ft in FaultType]

    X_list = []
    y_list = []
    seq_len = 16
    horizon_steps = 60  # 60 * 0.5s subsampled = 30s ahead

    print(f"Generating {episodes} thermal sequences from Digital Twin...")
    for ep in range(episodes):
        eng = DigitalTwinEngine(preset=presets[ep % len(presets)])
        eng.production_loop = False
        eng.auto_dock_enabled = False
        eng.reset(controller_mode="pid" if ep % 2 == 0 else "eco_mpc")
        ft = faults[ep % len(faults)]
        sev = 0.0 if ft == FaultType.NONE.value else float(rng.uniform(0.3, 1.0))
        eng.set_fault(ft, sev)

        trace = []
        for s in range(950):
            snap = eng.step()
            if s % 10 == 0:  # 0.5 s sampling
                rf = snap["raw_features"]
                trace.append(
                    [
                        rf["motor_temp_c"] / 100.0,
                        rf["batt_temp_c"] / 60.0,
                        rf["copper_loss_w"] / 400.0,
                        abs(rf["batt_i"]) / 60.0,
                    ]
                )
            if eng.arrived and s > 200:
                break

        if len(trace) <= seq_len + horizon_steps:
            continue
        arr = np.array(trace, dtype=np.float32)
        for i in range(0, len(arr) - seq_len - horizon_steps, 4):
            X_list.append(arr[i : i + seq_len])
            y_list.append(arr[i + seq_len + horizon_steps, :2])

    X = np.stack(X_list)
    y = np.stack(y_list)
    print(f"Training LSTM on {len(X)} sequences...")

    class ThermalLSTM(nn.Module):
        def __init__(self) -> None:
            super().__init__()
            self.lstm = nn.LSTM(input_size=4, hidden_size=32, num_layers=1, batch_first=True)
            self.head = nn.Linear(32, 2)

        def forward(self, x):
            out, _ = self.lstm(x)
            return self.head(out[:, -1, :])

    dataset = TensorDataset(torch.from_numpy(X), torch.from_numpy(y))
    loader = DataLoader(dataset, batch_size=64, shuffle=True)

    model = ThermalLSTM()
    opt = torch.optim.Adam(model.parameters(), lr=1e-3)
    loss_fn = nn.MSELoss()

    for epoch in range(1, epochs + 1):
        model.train()
        total = 0.0
        for bx, by in loader:
            opt.zero_grad()
            loss = loss_fn(model(bx), by)
            loss.backward()
            opt.step()
            total += float(loss.item()) * len(bx)
        if epoch % 3 == 0 or epoch == epochs:
            print(f"Epoch {epoch:02d}/{epochs} | MSE: {total / len(dataset):.6f}")

    ARTIFACTS_DIR.mkdir(parents=True, exist_ok=True)
    torch.save(model.state_dict(), str(LSTM_PATH))
    print(f"Saved PyTorch LSTM thermal forecaster to {LSTM_PATH}")
    return LSTM_PATH


def main() -> None:
    parser = argparse.ArgumentParser(description="Train PyTorch LSTM thermal forecaster.")
    parser.add_argument("--episodes", type=int, default=60)
    parser.add_argument("--epochs", type=int, default=18)
    args = parser.parse_args()
    train_lstm(episodes=args.episodes, epochs=args.epochs)


if __name__ == "__main__":
    main()
