"""FastAPI REST + WebSocket server for the AMR / Traction-Drive Digital Twin."""

from __future__ import annotations

import asyncio
import csv
import io
from pathlib import Path
from typing import Literal, Optional

from fastapi import FastAPI, HTTPException, WebSocket, WebSocketDisconnect
from fastapi.middleware.cors import CORSMiddleware
from fastapi.responses import FileResponse, StreamingResponse
from fastapi.staticfiles import StaticFiles
from pydantic import BaseModel, Field

from ml.fault_detector import FaultDetector
from ml.forecaster import ThermalRULForecaster
from sim.doe_rd import run_doe_sweep
from sim.engine import DigitalTwinEngine
from sim.faults import FAULT_LABELS, FaultType
from sim.lidar_map import PRESETS

app = FastAPI(
    title="AMR / Traction-Drive Digital Twin API",
    version="2.0.0",
    description="Dual EKF • Dynamic DWA & CC-CV Dock • PID vs Eco-MPC vs RL (PPO) • AI Diagnostics & Thermal Forecasting",
)

app.add_middleware(
    CORSMiddleware,
    allow_origins=["*"],
    allow_credentials=True,
    allow_methods=["*"],
    allow_headers=["*"],
)

engine = DigitalTwinEngine(preset="warehouse")
detector = FaultDetector()
forecaster = ThermalRULForecaster(config=engine.cfg)
last_doe_result: dict | None = None


def _public_snapshot(snap: dict) -> dict:
    payload = {k: v for k, v in snap.items() if k != "raw_features"}
    window = list(engine.feature_buffer)
    payload["ai_health"] = detector.predict(window)
    payload["forecast"] = forecaster.forecast(window, horizon_s=30.0)
    return payload


class ControlRequest(BaseModel):
    action: Optional[Literal["play", "pause", "step", "reset", "replan", "dock", "drain_soc"]] = None
    controller: Optional[Literal["pid", "eco_mpc", "ppo_rl"]] = None
    preset: Optional[str] = None
    speed_multiplier: Optional[int] = Field(default=None, ge=1, le=6)
    dynamic_enabled: Optional[bool] = None
    goal_x: Optional[float] = None
    goal_y: Optional[float] = None


class FaultRequest(BaseModel):
    fault_type: str = FaultType.NONE.value
    severity: float = Field(default=0.0, ge=0.0, le=1.0)


class ObstacleRequest(BaseModel):
    x: float
    y: float
    w: float = Field(default=2.2, ge=0.8, le=8.0)
    h: float = Field(default=2.2, ge=0.8, le=8.0)


class RampRequest(BaseModel):
    x: float
    y: float
    grade_deg: float = Field(default=9.0, ge=-15.0, le=15.0)
    w: float = Field(default=4.8, ge=2.0, le=10.0)
    h: float = Field(default=4.4, ge=2.0, le=10.0)


class EraseRequest(BaseModel):
    x: float
    y: float
    radius: float = Field(default=2.0, ge=0.5, le=6.0)


@app.get("/api/health")
def health() -> dict:
    return {
        "status": "ok",
        "version": "2.0.0",
        "model_mode": detector.mode,
        "forecaster_mode": forecaster.mode,
        "ppo_policy_source": engine.controller.ppo_policy_source,
        "preset": engine.arena.preset_name,
        "controller": engine.controller.mode,
    }


@app.get("/api/presets")
def list_presets() -> dict:
    return {
        "presets": [
            {"name": p.name, "label": p.label, "description": p.description}
            for p in PRESETS.values()
        ],
        "fault_types": [{"id": k, "label": v} for k, v in FAULT_LABELS.items()],
    }


@app.get("/api/state")
def get_state() -> dict:
    return {
        "map": engine.arena.to_dict(),
        "telemetry": _public_snapshot(engine.last_telemetry),
        "model_mode": detector.mode,
        "model_metrics": detector.metrics,
    }


@app.get("/api/ml/metrics")
def get_ml_metrics() -> dict:
    return {
        "model_mode": detector.mode,
        "forecaster_mode": forecaster.mode,
        "ppo_policy_source": engine.controller.ppo_policy_source,
        "metrics": detector.metrics,
    }


@app.post("/api/control")
def control(req: ControlRequest) -> dict:
    if req.preset is not None:
        if req.preset not in PRESETS:
            raise HTTPException(status_code=400, detail=f"Unknown preset: {req.preset}")
        engine.reset(preset=req.preset, controller_mode=req.controller, keep_fault=True, keep_edits=False)

    if req.controller is not None:
        engine.controller.mode = req.controller

    if req.speed_multiplier is not None:
        engine.speed_multiplier = req.speed_multiplier

    if req.dynamic_enabled is not None:
        engine.dynamic_enabled = req.dynamic_enabled

    if req.goal_x is not None and req.goal_y is not None:
        engine.set_goal(req.goal_x, req.goal_y)

    if req.action == "play":
        if engine.arrived:
            engine.reset(keep_fault=True, keep_edits=True)
        engine.running = True
    elif req.action == "pause":
        engine.running = False
    elif req.action == "step":
        engine.running = False
        engine.step()
    elif req.action == "reset":
        engine.reset(keep_fault=True, keep_edits=True)
    elif req.action == "replan":
        engine.replan()
    elif req.action == "dock":
        engine.send_to_dock()
    elif req.action == "drain_soc":
        engine.trigger_low_soc_demo()

    return {
        "map": engine.arena.to_dict(),
        "telemetry": _public_snapshot(engine.last_telemetry),
    }


@app.post("/api/fault")
def inject_fault(req: FaultRequest) -> dict:
    engine.set_fault(req.fault_type, req.severity)
    return {
        "fault": engine.fault.to_dict(),
        "telemetry": _public_snapshot(engine.last_telemetry),
    }


@app.post("/api/map/obstacle")
def add_obstacle(req: ObstacleRequest) -> dict:
    obs = engine.arena.add_obstacle(req.x, req.y, req.w, req.h)
    engine.replan()
    return {"obstacle": obs.to_dict(), "map": engine.arena.to_dict(), "path": engine.last_telemetry["path"]}


@app.post("/api/map/ramp")
def add_ramp(req: RampRequest) -> dict:
    ramp = engine.arena.add_ramp(req.x, req.y, req.grade_deg, req.w, req.h)
    return {"ramp": ramp.to_dict(), "map": engine.arena.to_dict()}


@app.post("/api/map/erase")
def erase_map_item(req: EraseRequest) -> dict:
    removed = engine.arena.erase_near(req.x, req.y, req.radius)
    if removed:
        engine.replan()
    return {"removed": removed, "map": engine.arena.to_dict()}


@app.delete("/api/map/edits")
def reset_map_edits() -> dict:
    engine.arena.clear_user_edits()
    engine.reset(keep_fault=True, keep_edits=True)
    return {"map": engine.arena.to_dict(), "telemetry": _public_snapshot(engine.last_telemetry)}


@app.post("/api/benchmark")
def run_benchmark() -> dict:
    return engine.run_controller_benchmark()


@app.post("/api/ml/train")
def train_ml_model() -> dict:
    metrics = detector.train(episodes=72)
    return {"status": "trained", "model_mode": detector.mode, "metrics": metrics}


class AckRequest(BaseModel):
    alarm_id: Optional[int] = None


class DoERequest(BaseModel):
    num_samples: int = Field(default=24, ge=12, le=48)
    preset: Optional[str] = None


@app.post("/api/safety/estop")
def trigger_estop() -> dict:
    engine.safety.trigger_estop(engine.sim_time_s)
    engine.mission_state = "ESTOP"
    engine.last_telemetry["mission_state"] = "ESTOP"
    engine.last_telemetry["safety"] = engine.safety.to_dict()
    return {"safety": engine.safety.to_dict(), "telemetry": _public_snapshot(engine.last_telemetry)}


@app.post("/api/safety/reset")
def reset_safety() -> dict:
    ok = engine.safety.reset_interlocks(engine.sim_time_s, engine.motor.temp_c, engine.battery.temp_c)
    if ok:
        engine.mission_state = "NAVIGATE"
        engine.running = True
    engine.last_telemetry["safety"] = engine.safety.to_dict()
    return {"ok": ok, "safety": engine.safety.to_dict(), "telemetry": _public_snapshot(engine.last_telemetry)}


@app.post("/api/safety/ack")
def ack_alarm(req: AckRequest) -> dict:
    engine.safety.acknowledge(req.alarm_id)
    engine.last_telemetry["safety"] = engine.safety.to_dict()
    return {"safety": engine.safety.to_dict()}


@app.post("/api/rd/doe")
def run_rd_doe(req: DoERequest) -> dict:
    global last_doe_result
    preset = req.preset if req.preset in PRESETS else engine.arena.preset_name
    last_doe_result = run_doe_sweep(preset=preset, num_samples=req.num_samples, base_cfg=engine.cfg)
    return last_doe_result


@app.get("/api/rd/doe/latest")
def get_latest_doe() -> dict:
    return last_doe_result if last_doe_result is not None else {"runs": [], "pareto_front": [], "sensitivities": []}


@app.get("/api/export/telemetry.csv")
def export_telemetry_csv():
    rows = list(engine.telemetry_log)
    buf = io.StringIO()
    if rows:
        writer = csv.DictWriter(buf, fieldnames=list(rows[0].keys()))
        writer.writeheader()
        writer.writerows(rows)
    else:
        buf.write("t,mission_state,controller\n")
    buf.seek(0)
    return StreamingResponse(
        iter([buf.getvalue()]),
        media_type="text/csv",
        headers={"Content-Disposition": 'attachment; filename="amr_telemetry.csv"'},
    )


@app.get("/api/export/doe.csv")
def export_doe_csv():
    if last_doe_result is None or not last_doe_result.get("runs"):
        raise HTTPException(status_code=404, detail="Run an R&D DoE sweep first.")
    rows = last_doe_result["runs"]
    buf = io.StringIO()
    writer = csv.DictWriter(buf, fieldnames=list(rows[0].keys()))
    writer.writeheader()
    writer.writerows(rows)
    buf.seek(0)
    return StreamingResponse(
        iter([buf.getvalue()]),
        media_type="text/csv",
        headers={"Content-Disposition": 'attachment; filename="amr_doe_study.csv"'},
    )


@app.websocket("/ws/sim")
async def websocket_sim(ws: WebSocket) -> None:
    await ws.accept()
    try:
        await ws.send_json({"type": "init", "map": engine.arena.to_dict(), "telemetry": _public_snapshot(engine.last_telemetry)})

        while True:
            try:
                msg = await asyncio.wait_for(ws.receive_json(), timeout=0.05)
                if msg.get("type") == "ping":
                    await ws.send_json({"type": "pong"})
            except asyncio.TimeoutError:
                pass

            if engine.running and (not engine.arrived or engine.mission_state == "CC_CV_CHARGE"):
                for _ in range(engine.speed_multiplier):
                    if engine.arrived and engine.mission_state != "CC_CV_CHARGE":
                        break
                    engine.step()

            await ws.send_json({"type": "telemetry", "telemetry": _public_snapshot(engine.last_telemetry)})
    except WebSocketDisconnect:
        return
    except Exception:
        return


# Serve built React frontend in single-container / production mode
FRONTEND_DIST = Path(__file__).resolve().parent.parent / "frontend" / "dist"
if FRONTEND_DIST.exists():
    assets_dir = FRONTEND_DIST / "assets"
    if assets_dir.exists():
        app.mount("/assets", StaticFiles(directory=str(assets_dir)), name="assets")

    @app.get("/{full_path:path}")
    def serve_spa(full_path: str):
        candidate = FRONTEND_DIST / full_path
        if full_path and candidate.exists() and candidate.is_file():
            return FileResponse(str(candidate))
        return FileResponse(str(FRONTEND_DIST / "index.html"))
