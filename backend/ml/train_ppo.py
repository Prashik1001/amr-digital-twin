"""Train a PPO Reinforcement Learning eco-driving agent via Stable-Baselines3.

Usage (Codespaces or Google Colab):
    pip install -r requirements-dl.txt
    python -m ml.train_ppo --timesteps 60000
"""

from __future__ import annotations

import argparse
from pathlib import Path

ARTIFACTS_DIR = Path(__file__).resolve().parent / "artifacts"
PPO_PATH = ARTIFACTS_DIR / "ppo_eco_policy"


def train_ppo(timesteps: int = 60000) -> Path:
    try:
        from stable_baselines3 import PPO
    except ImportError as exc:
        raise RuntimeError(
            "stable-baselines3 and gymnasium are required. Run: pip install -r requirements-dl.txt"
        ) from exc

    from sim.rl_env import AMRPowertrainEnv

    ARTIFACTS_DIR.mkdir(parents=True, exist_ok=True)
    env = AMRPowertrainEnv(max_steps=240)

    model = PPO(
        "MlpPolicy",
        env,
        learning_rate=3e-4,
        n_steps=512,
        batch_size=64,
        n_epochs=8,
        gamma=0.99,
        gae_lambda=0.95,
        clip_range=0.2,
        verbose=1,
    )
    model.learn(total_timesteps=timesteps)
    model.save(str(PPO_PATH))
    print(f"Saved trained PPO policy to {PPO_PATH}.zip")
    return Path(f"{PPO_PATH}.zip")


def main() -> None:
    parser = argparse.ArgumentParser(description="Train PPO eco-driving controller.")
    parser.add_argument("--timesteps", type=int, default=60000, help="Total training timesteps.")
    args = parser.parse_args()
    train_ppo(timesteps=args.timesteps)


if __name__ == "__main__":
    main()
