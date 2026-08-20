"""
Web Server — Simple UI with only 5 controls:
  1. Enable Drive
  2. Emergency Stop
  3. Restart
  4. Position Calibration
  5. Settings (view/edit settings.json)

Uses FastAPI + WebSocket for live telemetry.
"""

import json
import time
import asyncio
import threading
import os
import uvicorn
from fastapi import FastAPI, WebSocket, Request
from fastapi.responses import HTMLResponse, JSONResponse
from fastapi.staticfiles import StaticFiles
from pydantic import BaseModel

from src.config import load_settings, save_settings, load_calibration

BASE_DIR = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))

app = FastAPI(title="SDW Control")

# Mount static files
static_dir = os.path.join(BASE_DIR, "static")
if os.path.exists(static_dir):
    app.mount("/static", StaticFiles(directory=static_dir), name="static")

shared_state = None


class CommandReq(BaseModel):
    command: str
    value: float = 0
    input_val: float = 0 # Specific value for wizards (e.g. mm, kg)


# ═══════════════════════════════════════════════════════
# ROUTES
# ═══════════════════════════════════════════════════════

@app.get("/", response_class=HTMLResponse)
async def get_dashboard():
    """Serve the single-page dashboard."""
    html_path = os.path.join(BASE_DIR, "templates", "index.html")
    with open(html_path, "r") as f:
        return HTMLResponse(content=f.read())


@app.post("/api/command")
async def send_command(req: CommandReq):
    """Handle UI commands: enable, estop, restart, calibrate."""
    global shared_state
    if shared_state is None:
        return {"status": "error", "msg": "State not linked"}

    print(f"\n🚀 [CMD] {req.command.upper()} | Value: {req.value} | Input: {req.input_val}")

    with shared_state.get_lock():
        if req.command == "enable":
            shared_state.cmd_enable = True
            shared_state.cmd_estop = False
        elif req.command == "disable":
            shared_state.cmd_enable = False
        elif req.command == "estop":
            shared_state.cmd_estop = True
            shared_state.cmd_enable = False
        elif req.command == "restart":
            shared_state.cmd_restart = True
        elif req.command == "set_center":
            shared_state.virtual_center_target = req.value
        elif req.command == "calibrate_hw":
            shared_state.cmd_calibrate_hw = int(req.value)
            shared_state.hw_cal_input_val = req.input_val
        elif req.command == "save_hw_cal":
            # Save the currently held results in hw_calibrator
            # Note: The calibrator object is in the main process, 
            # so we use a flag in shared memory for the main loop to perform the save.
            shared_state.cmd_save_hw_cal = True
        elif req.command == "tune":
            # Expecting a JSON-like value or using pre-defined fields
            pass # We'll handle specific tuning commands if needed, 
                 # but usually we want a dedicated endpoint for settings


    return {"status": "ok"}


@app.post("/api/tare")
async def tare_sensor():
    """Trigger an asynchronous tare of the load cell."""
    with shared_state.get_lock():
        shared_state.cmd_tare = 1
    return {"status": "Tare requested"}


@app.get("/api/settings")
async def get_settings():
    """Return current settings.json."""
    return JSONResponse(content=load_settings())


@app.post("/api/settings")
@app.post("/api/tune")
async def update_settings(new_settings: dict):
    """Update settings.json and live tuning params."""
    settings = load_settings()
    
    # Merge new settings into existing settings safely
    for k, v in new_settings.items():
        if isinstance(v, dict) and isinstance(settings.get(k), dict):
            settings[k].update(v)
        else:
            settings[k] = v
            
    save_settings(settings)
    
    # Update live tuning fields in shared state
    imp = settings.get("impedance", {})
    with shared_state.get_lock():
        shared_state.tune_stiffness = imp.get("stiffness", 0)
        shared_state.tune_damping = imp.get("damping", 0)
        shared_state.tune_mass = imp.get("mass", 0)
        shared_state.tune_inertia_comp = imp.get("inertia_comp_gain", 1.0)
        shared_state.tune_gravity_comp = imp.get("gravity_comp_gain", 1.0)
        shared_state.tune_friction_comp = imp.get("friction_comp_gain", 1.0) # 🎯 FIX: Added live sync
        shared_state.tune_fric_coulomb = settings.get("friction", {}).get("coulomb_n", 0.0)
        shared_state.tune_stribeck_ratio = settings.get("friction", {}).get("stribeck_ratio", 1.8)
        
        shared_state.tune_tracking_kp = imp.get("tracking_kp", 4000.0)
        shared_state.tune_tracking_kd = imp.get("tracking_kd", 60.0)
        # 🎯 FIX: Ensure correct key lookup for force controller
        shared_state.tune_force_kp = settings.get("force_controller", {}).get("kp", 1.0) 
        if "force_controller_kp" in imp:
             shared_state.tune_force_kp = imp["force_controller_kp"]

        shared_state.tune_slew_rate = settings.get("slew_rate", {}).get("max_force_change_per_second", 800.0)
        shared_state.tune_force_deadband = settings.get("load_cell", {}).get("deadband_n", 0.05)
        shared_state.tune_invert_lc = bool(settings.get("load_cell", {}).get("invert", False))
        shared_state.tune_coasting_decay = imp.get("coasting_decay_ms", 150.0)
        shared_state.tune_enable_grounding = imp.get("enable_grounding", True)
        shared_state.tune_enable_drift_clamp = imp.get("enable_drift_clamp", True)
        shared_state.tune_enable_coasting = imp.get("enable_coasting", True)
        
        fp = settings.get("force_profile", {})
        shared_state.tune_fp_hs_k = fp.get("hardstop_stiffness", 8000.0)
        shared_state.tune_fp_enabled = fp.get("enabled", True)
        cPos = fp.get("curve_pos", [0]*9)
        cNeg = fp.get("curve_neg", [0]*9)
        for i in range(9):
            shared_state.tune_fp_curve_pos[i] = cPos[i] if i < len(cPos) else 0
            shared_state.tune_fp_curve_neg[i] = cNeg[i] if i < len(cNeg) else 0
        
        sys = settings.get("system", {})
        shared_state.tune_output_gain = sys.get("output_gain", 1.0)
        shared_state.tune_max_force = sys.get("max_force_n", 200.0)
        shared_state.tune_max_vel = sys.get("max_velocity_ms", 0.12)
        shared_state.virtual_center_target = settings.get("virtual_center_target", 0.0)
        
    return {"status": "ok"}


@app.get("/api/calibration")
async def get_calibration():
    """Return current calibration data from settings.json."""
    return JSONResponse(content=load_calibration())


# ═══════════════════════════════════════════════════════
# LOAD CELL PRO CALIBRATION
# ═══════════════════════════════════════════════════════

CAL_POINTS_FILE = os.path.join(BASE_DIR, "loadcell_points.json")

@app.get("/api/loadcell/points")
async def get_lc_points():
    if os.path.exists(CAL_POINTS_FILE):
        with open(CAL_POINTS_FILE, "r") as f:
             return json.load(f)
    return []

@app.post("/api/loadcell/snap")
async def snap_lc_point(req: dict):
    # Expected: {"force_n": float, "raw_val": float}
    points = await get_lc_points()
    points.append(req)
    with open(CAL_POINTS_FILE, "w") as f:
        json.dump(points, f)
    return points

@app.post("/api/loadcell/clear")
async def clear_lc_points():
    if os.path.exists(CAL_POINTS_FILE):
        os.remove(CAL_POINTS_FILE)
    return []

@app.post("/api/loadcell/compute")
async def compute_lc_calibration():
    points = await get_lc_points()
    if len(points) < 2:
        return {"status": "error", "msg": "Need at least 2 points"}
    
    # Linear Regression: Force = (Raw - Offset) * Scale
    # Let y = Force, x = Raw
    # y = Scale * x - Scale * Offset
    # y = m*x + c  => m = Scale, c = -Scale * Offset
    
    n = len(points)
    sum_x = sum(p['raw_val'] for p in points)
    sum_y = sum(p['force_n'] for p in points)
    sum_xy = sum(p['raw_val'] * p['force_n'] for p in points)
    sum_x2 = sum(p['raw_val']**2 for p in points)
    
    denominator = (n * sum_x2 - sum_x**2)
    if denominator == 0:
        return {"status": "error", "msg": "Calculation error (zero denominator)"}
        
    m = (n * sum_xy - sum_x * sum_y) / denominator
    c = (sum_y - m * sum_x) / n
    
    # Now convert back to Offset and Scale
    # Scale = m
    # c = -Scale * Offset => Offset = -c / Scale
    scale = m
    offset = -c / scale if scale != 0 else 0
    
    # Update settings.json
    settings = load_settings()
    settings.setdefault("load_cell", {})["scale"] = float(scale)
    # We'll save the offset too, although the runtime manager might overwrite it on Tare
    # But for a "Pro" calibration, we should probably store it.
    save_settings(settings)
    
    return {
        "status": "ok",
        "scale": scale,
        "offset": offset,
        "points_count": n
    }



# ═══════════════════════════════════════════════════════
# WEBSOCKET — Live Telemetry
# ═══════════════════════════════════════════════════════

@app.websocket("/ws")
async def websocket_endpoint(websocket: WebSocket):
    await websocket.accept()
    if shared_state is None:
        await websocket.close()
        return

    try:
        while True:
            with shared_state.get_lock():
                snapshot = {
                    "pos": shared_state.pos,
                    "vel": round(shared_state.vel_est, 1),
                    "torque": round(shared_state.torque, 1),
                    "force": round(shared_state.force_val, 2),
                    "force_kg": round(shared_state.force_kg, 2),
                    "running": shared_state.is_running,
                    "enabled": shared_state.is_enabled,
                    "faulted": shared_state.is_faulted,
                    # Load Cell Specifics
                    "lc_raw": shared_state.force_raw,
                    "lc_n": shared_state.force_val,
                    # Impedance debug
                    "f_impedance": round(shared_state.impedance_force, 2),
                    "f_profile": round(shared_state.profile_force, 2),
                    "f_friction": round(shared_state.friction_force, 2),
                    "f_total": round(shared_state.total_force, 2),
                    "torque_cmd": round(shared_state.torque_cmd, 1),
                    "virtual_center": round(shared_state.virtual_center, 4),
                    # Calibration
                    "cal_state": shared_state.cal_state,
                    "cal_limit_right": shared_state.cal_limit_right,
                    "cal_limit_left": shared_state.cal_limit_left,
                    "cal_center": shared_state.cal_center,
                    "cal_status": shared_state.cal_status_msg.decode('utf-8', errors='ignore').strip('\x00'),
                    # Hardware Calibration
                    "hw_cal_step": shared_state.hw_cal_step,
                    "hw_cal_progress": shared_state.hw_cal_progress,
                    "hw_cal_val_1": shared_state.hw_cal_val_1,
                    "hw_cal_val_2": shared_state.hw_cal_val_2,
                    "hw_cal_val_3": shared_state.hw_cal_val_3,
                    "hw_cal_val_4": shared_state.hw_cal_val_4,
                    "hw_cal_done": shared_state.hw_cal_done,
                    "hw_cal_status": shared_state.hw_cal_status_msg.decode('utf-8', errors='ignore').strip('\x00'),
                    # Safety
                    "end_limit_stop": shared_state.end_limit_stop,
                    "actual_current": shared_state.actual_current,
                    "current_safety_fault": shared_state.current_safety_fault,
                }


            await websocket.send_text(json.dumps(snapshot))
            await asyncio.sleep(0.05)
    except Exception:
        pass


# ═══════════════════════════════════════════════════════
# HELPERS
# ═══════════════════════════════════════════════════════


def run_server_process(shared_val):
    """Entry point for the Server Process."""
    try:
        global shared_state
        shared_state = shared_val

        settings = load_settings()
        ws = settings.get("webserver", {})
        port = ws.get("port", 80)
        fallback = ws.get("fallback_port", 8080)

        for p in [port, fallback]:
            try:
                print(f"  [SERVER] Starting on port {p}...")
                config = uvicorn.Config(
                    app,
                    host="0.0.0.0",
                    port=p,
                    log_level="error",
                    access_log=False,
                    use_colors=False,
                    workers=1
                )
                server = uvicorn.Server(config)
                server.run()
                break
            except Exception as e:
                print(f"  [SERVER] ❌ Port {p} failed: {e}")
                time.sleep(1)
    except Exception as outer_e:
        import traceback
        try:
            with open("/tmp/server_error.log", "w") as f:
                f.write(f"Process outer crash: {outer_e}\n")
                traceback.print_exc(file=f)
        except:
            pass

