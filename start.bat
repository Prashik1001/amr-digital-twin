@echo off
setlocal enabledelayedexpansion

echo ========================================================
echo   AMR / Traction-Drive Digital Twin Simulator Launcher
echo ========================================================

cd /d "%~dp0"

where python >nul 2>nul
if errorlevel 1 (
    echo [ERROR] Python is not installed or not in PATH.
    echo Please install Python 3.10+ from https://www.python.org/downloads/
    pause
    exit /b 1
)

if not exist "backend\.venv\Scripts\python.exe" (
    echo [1/4] Creating Python virtual environment...
    python -m venv backend\.venv
)

echo [2/4] Installing backend dependencies...
backend\.venv\Scripts\python.exe -m pip install --upgrade pip -q
backend\.venv\Scripts\python.exe -m pip install -r backend\requirements.txt -q

where npm >nul 2>nul
if not errorlevel 1 (
    if not exist "frontend\dist\index.html" (
        echo [3/4] Installing frontend packages and building production UI...
        pushd frontend
        if not exist "node_modules" call npm install
        call npm run build
        popd
    ) else (
        echo [3/4] Production frontend build found. Skipping npm build.
    )
) else (
    echo [WARN] Node.js/npm not found. API will start at http://localhost:8000/docs
)

echo [4/4] Starting FastAPI Digital Twin server on http://localhost:8000 ...
start "" "http://localhost:8000"
pushd backend
.venv\Scripts\python.exe -m uvicorn main:app --host 127.0.0.1 --port 8000
popd

endlocal
