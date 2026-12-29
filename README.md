# AMR / Traction-Drive Digital Twin Simulator

A full-stack, **100% open-source** Autonomous Electric Mobile Robot (AMR) and Traction-Drive Digital Twin combining **Mechanical Dynamics**, **Electrical Powertrain (PMSM + FOC + Li-ion BMS)**, **Robotics Navigation (LiDAR + A\* + PID / Eco-MPC)**, and **CSE/AI (Real-Time Fault Diagnostics + FastAPI/WebSocket + Interactive 2D/3D Web Studio)**.

Designed as a portfolio-ready simulation platform—no paid licenses (MATLAB/ANSYS) required—with optional CSV import hooks for motor/efficiency lookup tables.

---

## System Architecture

```mermaid
flowchart LR
    subgraph UI["Interactive Web Studio (React + TypeScript)"]
        MAP["2D Top-Down / 3D Three.js Arena"]
        EDIT["Map Editor & Fault Injector"]
        CHARTS["Live Telemetry & PID vs Eco-MPC Benchmark"]
    end

    subgraph BE["FastAPI + WebSocket Backend (20 Hz)"]
        ENG["Closed-Loop Simulation Engine"]
        AI["Hybrid Fault Detector (RF + Physics Residuals)"]
    end

    subgraph SIM["Coupled Multi-Domain Physics"]
        ROB["2D LiDAR + A* + PID / Eco-MPC"]
        ELEC["PMSM dq-axis FOC + Regen Braking + 1-RC Li-ion ECM"]
        MECH["Longitudinal Dynamics + Grade + Thermal ODEs"]
    end

    UI <-->|"REST + WS /ws/sim"| BE
    BE --> ENG
    ENG --> ROB --> ELEC --> MECH --> ROB
    ENG --> AI
```

---

## Engineering Models

### 1. Mechanical & Thermal (`backend/sim/dynamics.py`)
- Longitudinal traction force with terrain grade $\theta$, rolling resistance, and aerodynamic drag:
  $$F_{\text{trac}} = ma + mg\sin(\theta) + C_r mg\cos(\theta) + \tfrac{1}{2}\rho C_d A v^2$$
- Lumped thermal ODEs for motor windings and battery pack:
  $$C_{\text{th}}\frac{dT}{dt} = P_{\text{loss}} - \frac{T - T_{\text{amb}}}{R_{\text{th}}}$$

### 2. Electrical Powertrain (`backend/sim/pmsm_foc.py`, `backend/sim/battery_ecm.py`)
- **PMSM Traction Drive (dq-axis FOC)** with MTPA-style current allocation, voltage/current saturation, temperature-adjusted copper losses ($3 I_{\text{rms}}^2 R_s(T)$), core/iron losses, inverter loss model, and **regenerative braking** clamped by SOC and charge-current limits:
  $$v_d = R_s i_d - \omega_e L_q i_q, \qquad v_q = R_s i_q + \omega_e(L_d i_d + \lambda_m)$$
  $$T_e = \tfrac{3}{2}p\left[\lambda_m i_q + (L_d - L_q)i_d i_q\right]$$
- **Li-ion Battery Pack (1-RC Thevenin ECM)** with nonlinear OCV-SOC curve, temperature-dependent internal resistance $R_0(T)$, voltage sag, Coulomb-counting SOC, and SOH fade.

### 3. Robotics Navigation & Control (`backend/sim/lidar_map.py`, `backend/sim/planner.py`)
- Configurable `40 m × 24 m` arena with obstacles, positive/negative slope ramps, and 3 presets (`warehouse`, `grade_test`, `slalom`).
- Vectorized **36-ray 2D LiDAR** scanner and inflated occupancy costmap.
- **A\*** global planner with clearance-aware cost + path smoothing.
- Side-by-side local controllers:
  - **Baseline (`pid`):** Pure Pursuit steering + aggressive PID speed tracking.
  - **Smart (`eco_mpc`):** Receding-horizon **Eco-MPC** optimizing tracking error, energy consumption (Wh/km), regenerative descent capture, jerk, and obstacle clearance.

### 4. AI Fault Injection & Health Monitoring (`backend/sim/faults.py`, `backend/ml/`)
- Injectable live faults with `0–100%` severity:
  - `battery_aging` — elevated internal resistance $R_0$ and capacity fade
  - `winding_fault` — stator resistance rise $R_s$ and efficiency drop
  - `brake_drag` — excess mechanical rolling drag
  - `payload_overload` — added cargo mass
  - `sensor_drift` — current/speed measurement bias and noise
- Real-time hybrid fault detector using sliding-window **physics residuals** (`RandomForestClassifier` + `IsolationForest` when trained; physics-residual fallback out of the box so alerts work immediately on first launch).

---

## Quick Start (Local)

### Option A: One-Click Launcher (Windows)
Double-click `start.bat` (or run `.\start.bat` in PowerShell). It checks Python/Node, installs dependencies, runs the FastAPI server, and opens the simulator.

### Option B: Manual Setup

**1. Backend (Python 3.10+)**
```bash
cd backend
python -m venv .venv
.venv\Scripts\activate      # macOS/Linux: source .venv/bin/activate
pip install -r requirements.txt

# Optional: generate synthetic fault dataset & train Random Forest model
python -m ml.generate_data --episodes 120
python -m ml.fault_detector --train

# Run tests
pytest -q

# Start FastAPI server (http://localhost:8000)
uvicorn main:app --reload --port 8000
```

**2. Frontend (Node.js 18+)**
```bash
cd frontend
npm install
npm run dev                 # Opens Vite dev server at http://localhost:5173
```

---

## Docker & Free Cloud Deployment

Build and run the entire simulator (React UI + FastAPI WebSocket API) as a single container:

```bash
docker build -t amr-digital-twin .
docker run -p 8000:8000 amr-digital-twin
```

Open `http://localhost:8000`. The same `Dockerfile` deploys directly on **Render**, **Railway**, or **Hugging Face Spaces (Docker SDK)**.

---

## Optional Future Validation Hooks
If you later regain access to MATLAB/Simulink or ANSYS, drop exported motor parameter overrides as a CSV into `backend/sim/config.py` using `load_motor_params_from_csv(path)`—no architecture changes needed.

---

## Project Structure

```text
amr-digital-twin/
├── backend/
│   ├── sim/
│   │   ├── config.py          # Physical AMR, PMSM, battery, thermal params + CSV hook
│   │   ├── faults.py          # Live fault injection state & multipliers
│   │   ├── battery_ecm.py     # 1-RC Thevenin Li-ion pack + thermal ODE
│   │   ├── pmsm_foc.py        # dq-axis PMSM FOC drive, losses & regen braking
│   │   ├── dynamics.py        # Vehicle longitudinal + unicycle kinematics
│   │   ├── lidar_map.py       # Arena presets, ramps, obstacles, 2D LiDAR
│   │   ├── planner.py         # A* global planner + PID vs Eco-MPC controllers
│   │   └── engine.py          # Coupled closed-loop engine & benchmark runner
│   ├── ml/
│   │   ├── features.py        # Physics-informed sliding-window feature extractor
│   │   ├── generate_data.py   # Automated Monte Carlo fault sweep generator
│   │   └── fault_detector.py  # RandomForest + IsolationForest + physics fallback
│   ├── tests/test_sim.py      # Physics, regen, planner, and benchmark tests
│   ├── main.py                # FastAPI REST + WebSocket server + static hosting
│   └── requirements.txt
├── frontend/                  # React + Vite + TypeScript + Recharts + Three.js
│   ├── src/
│   │   ├── components/
│   │   │   ├── ArenaCanvas2D.tsx
│   │   │   ├── ArenaScene3D.tsx
│   │   │   ├── TelemetryCharts.tsx
│   │   │   └── BenchmarkModal.tsx
│   │   ├── types.ts
│   │   ├── App.tsx
│   │   ├── main.tsx
│   │   └── styles.css
│   ├── index.html
│   ├── package.json
│   ├── tsconfig.json
│   └── vite.config.ts
├── Dockerfile
├── start.bat
└── README.md
```

---

## Suggested CV Bullets (Replace Placeholders with Your Benchmark Run)
- *Engineered a full-stack **Autonomous Mobile Robot (AMR) Digital Twin** coupling longitudinal vehicle dynamics, **PMSM dq-axis FOC traction drive with regenerative braking**, **1-RC Li-ion BMS (SOC/SOH & thermal ODEs)**, and **2D LiDAR + A\* navigation**.*
- *Implemented and benchmarked a receding-horizon **Eco-MPC** speed controller against a **PID + Pure Pursuit** baseline across sloped obstacle arenas, reducing energy consumption by **XX%** while recovering **XX Wh** via regenerative braking.*
- *Built a real-time **FastAPI/WebSocket + React/Three.js** simulation studio with interactive obstacle/ramp editing, live fault injection, and a **Random Forest + physics-residual** anomaly monitor achieving **XX%** fault-classification F1.*
