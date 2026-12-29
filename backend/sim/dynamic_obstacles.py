"""Dynamic moving warehouse obstacles (forklifts / workers) for live DWA avoidance."""

from __future__ import annotations

import math
from dataclasses import dataclass
from typing import List


@dataclass
class DynamicObstacle:
    id: str
    kind: str  # "forklift" | "worker"
    x: float
    y: float
    vx: float
    vy: float
    radius: float
    ax: float  # patrol start x
    ay: float  # patrol start y
    bx: float  # patrol end x
    by: float  # patrol end y
    speed: float
    direction: float = 1.0

    def step(self, dt: float) -> None:
        tx, ty = (self.bx, self.by) if self.direction > 0 else (self.ax, self.ay)
        dx, dy = tx - self.x, ty - self.y
        dist = math.hypot(dx, dy)
        if dist < 0.25:
            self.direction *= -1.0
            tx, ty = (self.bx, self.by) if self.direction > 0 else (self.ax, self.ay)
            dx, dy = tx - self.x, ty - self.y
            dist = max(1e-6, math.hypot(dx, dy))

        ux, uy = dx / dist, dy / dist
        self.vx = ux * self.speed
        self.vy = uy * self.speed
        self.x += self.vx * dt
        self.y += self.vy * dt

    def to_dict(self) -> dict:
        heading = math.atan2(self.vy, self.vx) if (abs(self.vx) + abs(self.vy)) > 0.01 else 0.0
        return {
            "id": self.id,
            "kind": self.kind,
            "x": round(self.x, 2),
            "y": round(self.y, 2),
            "vx": round(self.vx, 2),
            "vy": round(self.vy, 2),
            "heading": round(heading, 3),
            "radius": round(self.radius, 2),
        }


def build_dynamic_obstacles(preset_name: str) -> List[DynamicObstacle]:
    """Create realistic patrolling forklifts and workers per arena preset."""
    if preset_name == "warehouse":
        return [
            DynamicObstacle("forklift_1", "forklift", 15.2, 5.2, 0.0, 0.9, 0.85, 15.2, 3.8, 15.2, 19.6, 1.05),
            DynamicObstacle("worker_1", "worker", 24.0, 19.0, 0.0, -0.7, 0.55, 24.0, 4.5, 24.0, 19.8, 0.78),
        ]
    if preset_name == "grade_test":
        return [
            DynamicObstacle("forklift_1", "forklift", 19.8, 6.5, 0.0, 0.9, 0.82, 19.8, 4.2, 19.8, 12.2, 0.95),
            DynamicObstacle("worker_1", "worker", 30.2, 17.5, 0.0, -0.7, 0.55, 30.2, 6.0, 30.2, 18.8, 0.75),
        ]
    return [
        DynamicObstacle("worker_1", "worker", 12.6, 4.5, 0.0, 0.8, 0.55, 12.6, 4.0, 12.6, 20.0, 0.85),
        DynamicObstacle("forklift_1", "forklift", 25.1, 19.0, 0.0, -0.85, 0.82, 25.1, 4.0, 25.1, 20.0, 0.92),
    ]
