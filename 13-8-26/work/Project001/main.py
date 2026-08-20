"""
SDW — Simplified Impedance Control System
=========================================
Clean control loop with:
  - All settings from settings.json
  - Position calibration from position_calibration.json
  - Simple UI: Enable | E-Stop | Restart | Calibrate | Settings

Uses the same EtherCAT hardware interface (pysoem) as the original.
Reuses src/constants.py, src/master.py, src/drive.py, src/network.py from
the Impedance Control project.
"""

import sys
import os
import time
import signal
import platform
import struct

# Add parent path for shared src modules
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

import pysoem
import threading
import copy
from multiprocessing import Process

from src.config import load_settings, load_calibration, save_calibration, save_settings
from src.shared_memory import create_shared_state
from src.impedance import ImpedanceController
from src.server import run_server_process
from src.force_input import run_force_process
from src.calibration import PositionCalibrator
from src.hw_calibration import HardwareCalibrator



# ═══════════════════════════════════════════════════════
# Import hardware modules from the original project
# We copy them into our src/ folder during deployment
# ═══════════════════════════════════════════════════════
from src import constants
from src.master import EtherCATMaster
from src.drive import HCFAX3EDrive
from src.network import NetworkManager

# ═══════════════════════════════════════════════════════
# SIGNAL HANDLING
# ═══════════════════════════════════════════════════════

running = True
shutdown_in_progress = False


def signal_handler(sig, frame):
    global running, shutdown_in_progress
    if shutdown_in_progress:
        return
    print("\n🛑 Interrupt received, shutting down...")
    running = False


signal.signal(signal.SIGINT, signal_handler)


def graceful_shutdown(master, drive, shared_state, pdo_mapped=False):
    """Safe shutdown: disable motor → SAFE-OP → PRE-OP → close."""
    global shutdown_in_progress
    shutdown_in_progress = True
    print("\n" + "=" * 60 + "\n  GRACEFUL SHUTDOWN\n" + "=" * 60)

    if not master or not hasattr(master, 'slave') or not master.slave:
        if master:
            master.close()
        return

    try:
        if pdo_mapped:
            print("  [SHUTDOWN] Disabling motor...")
            disable_cmd = drive.pack_outputs(constants.CONTROLWORD_DISABLE_VOLTAGE, 0, 0, 10, 0)
            for _ in range(20):
                try:
                    master.slave.output = disable_cmd
                    master.send_process_data()
                    master.receive_process_data()
                except:
                    pass
                time.sleep(0.01)

        print("  [SHUTDOWN] → SAFE-OP...")
        try:
            master._master.state = pysoem.SAFEOP_STATE
            master._master.write_state()
            for _ in range(20):
                master.send_process_data()
                master.receive_process_data()
                time.sleep(0.01)
        except:
            pass

        print("  [SHUTDOWN] → PRE-OP...")
        try:
            master._master.state = pysoem.PREOP_STATE
            master._master.write_state()
        except:
            pass
    except Exception as e:
        print(f"  [SHUTDOWN] Warning: {e}")
    finally:
        master.close()
        print("  [SHUTDOWN] Port closed. Done.")
        shutdown_in_progress = False


# ═══════════════════════════════════════════════════════
# MAIN
# ═══════════════════════════════════════════════════════

def main():
    global running

    print("\n" + "█" * 60)
    print("█  SDW — IMPEDANCE CONTROL SYSTEM")
    print("█" * 60 + "\n")

    # ─── Load Configuration ───
    settings = load_settings()
    
    # 🎯 Auto-upgrade physics limits for 5mm lead screw mechanical advantage
    settings_upgraded = False
    # (Removed forceful auto-upgrades so UI settings are respected)

    cal_data = load_calibration()

    sys_cfg = settings.get("system", {})
    imp_cfg = settings.get("impedance", {})
    cal_cfg = settings.get("calibration", {})
    fp_cfg = settings.get("force_profile", {})
    obs_cfg = settings.get("observer", {})
    
    # 🛡️ SANITY CHECK: Handle potential 1000x mm/m errors for screw_lead
    raw_lead = sys_cfg.get("screw_lead", -0.014046)
    if abs(raw_lead) > 0.5: # If it's in mm (e.g., 14.0) instead of meters (0.014)
        print(f"  [STARTUP] ⚠️ Correcting screw_lead scaling: {raw_lead} -> {raw_lead/1000.0}")
        raw_lead /= 1000.0
        sys_cfg["screw_lead"] = raw_lead
    
    # Respect user settings for sign and resolution if they exist
    if "torque_sign" not in sys_cfg: sys_cfg["torque_sign"] = 1.0
    if "encoder_resolution" not in sys_cfg: sys_cfg["encoder_resolution"] = 131072.0
    safety_cfg = settings.get("safety", {})
    ecat_cfg = settings.get("ethercat", {})

    FREQ = sys_cfg.get("loop_frequency", 1000)
    CYCLE_TIME = 1.0 / FREQ

    # ─── OS Setup ───
    if platform.system() == 'Linux':
        default_ifname = ecat_cfg.get("interface", "eth0")
        try:
            import subprocess
            subprocess.run(["sudo", "systemctl", "stop", "rbethercat.service"], capture_output=True)
        except:
            pass
    else:
        default_ifname = r'\Device\NPF_test'

    # ─── Create Shared State + Server Process ───
    shared_state = create_shared_state()
    server_process = Process(target=run_server_process, args=(shared_state,), daemon=True)
    server_process.start()

    # ─── Start Force Input Process (ADS1263 Load Cell at 1200Hz) ───
    if sys_cfg.get("load_cell_enabled", True):
        force_process = Process(target=run_force_process, args=(shared_state, 32, 1200), daemon=True)
        force_process.start()
    else:
        print("  [FORCE INPUT] Load Cell DISABLED via settings.")
        
    # ─── Initialize Tuning Params from Settings ───
    imp_cfg = settings.get("impedance", {})
    with shared_state.get_lock():
        shared_state.tune_stiffness = imp_cfg.get("stiffness", 0.0)
        shared_state.tune_damping = imp_cfg.get("damping", 35.0)
        shared_state.tune_mass = imp_cfg.get("mass", 0.4)
        shared_state.tune_friction_comp = imp_cfg.get("friction_comp_gain", 1.0)
        shared_state.tune_fric_coulomb = settings.get("friction", {}).get("coulomb_n", 0.0)
        shared_state.tune_stribeck_ratio = settings.get("friction", {}).get("stribeck_ratio", 1.8)
        shared_state.tune_inertia_comp = imp_cfg.get("inertia_comp_gain", 1.0)
        shared_state.tune_gravity_comp = imp_cfg.get("gravity_comp_gain", 1.0)
        
        shared_state.tune_tracking_kp = imp_cfg.get("tracking_kp", 4000.0)
        shared_state.tune_tracking_kd = imp_cfg.get("tracking_kd", 60.0)
        shared_state.tune_force_kp = settings.get("force_controller", {}).get("kp", 1.0)
        shared_state.tune_slew_rate = settings.get("slew_rate", {}).get("max_force_change_per_second", 800.0)
        shared_state.tune_force_deadband = settings.get("load_cell", {}).get("deadband_n", 0.05)
        shared_state.tune_invert_lc = bool(settings.get("load_cell", {}).get("invert", False))
        shared_state.tune_coasting_decay = imp_cfg.get("coasting_decay_ms", 150.0)
        shared_state.tune_enable_grounding = imp_cfg.get("enable_grounding", True)
        shared_state.tune_enable_drift_clamp = imp_cfg.get("enable_drift_clamp", True)
        shared_state.tune_enable_coasting = imp_cfg.get("enable_coasting", True)
        
        shared_state.tune_fp_hs_k = fp_cfg.get("hardstop_stiffness", 8000.0)
        shared_state.tune_fp_deadzone = fp_cfg.get("deadzone_m", 0.005)
        shared_state.tune_fp_enabled = fp_cfg.get("enabled", True)

        shared_state.virtual_center_target = settings.get("virtual_center_target", 0.0)
        cPos = fp_cfg.get("curve_pos", [0]*9)
        cNeg = fp_cfg.get("curve_neg", [0]*9)
        for i in range(9):
            shared_state.tune_fp_curve_pos[i] = cPos[i] if i < len(cPos) else 0
            shared_state.tune_fp_curve_neg[i] = cNeg[i] if i < len(cNeg) else 0
        
        shared_state.tune_output_gain = sys_cfg.get("output_gain", 1.0)
        shared_state.tune_max_force = sys_cfg.get("max_force_n", 200.0)
        shared_state.tune_max_vel = sys_cfg.get("max_velocity_ms", 0.12)
        
        if not sys_cfg.get("load_cell_enabled", True):
            shared_state.lc_mode = 0 # Force to Virtual



    time.sleep(1.0)

    # ─── Instantiate Controllers ───
    impedance = ImpedanceController(settings)
    calibrator = PositionCalibrator()
    hw_calibrator = HardwareCalibrator()



    # Load previous calibration if available
    spring_center_pos = 0
    if cal_data.get("calibrated", False):
        spring_center_pos = cal_data.get("center", 0)
        print(f"  📐 Loaded calibration: C={spring_center_pos}")

    while running:
        # ─── Network Scan ───
        net = NetworkManager()
        scanned_ifname, _ = net.scan_for_slaves(default_ifname)
        if not scanned_ifname:
            time.sleep(2.0)
            continue

        pdo_mapped = False
        try:
            master = EtherCATMaster(scanned_ifname)
            drive = HCFAX3EDrive()

            if not master.open() or not master.config_init():
                continue

            if not master.deep_reset():
                print("  ❌ Deep Reset Failed. Power cycle the drive.")
                continue

            if not master.setup_drive_parameters():
                continue

            mapping = ecat_cfg.get("mapping", "max_control")
            if master.configure_mapping(mapping):
                constants.CURRENT_MAPPING = constants.PDO_MAPPINGS[mapping]
                if not master.map_pdo():
                    continue
                pdo_mapped = True
            else:
                continue

            # ─── Observer State ───
            obs_x = 0.0
            obs_v = 0.0
            obs_initialized = False
            OBS_ALPHA = obs_cfg.get("alpha", 0.15)
            OBS_BETA = obs_cfg.get("beta", 0.005)

            vel_est = 0.0
            prev_vel_est = 0.0
            accel_est = 0.0
            user_torque = 0
            user_enable = False
            prev_user_enable = False
            sync_counter = 0
            estop_active = False

            # 🛡️ END-LIMIT SAFETY STATE
            end_limit_stop = False  # Latched flag — requires re-enable to clear
            end_limit_torque_accumulator = 0  # Counts consecutive high-torque ticks near limits
            END_LIMIT_CUSHION_PCT = safety_cfg.get("soft_limit_cushion_pct", 0.15)  # 15% cushion zone from each end
            END_LIMIT_CONTACT_PCT = safety_cfg.get("end_limit_contact_pct", 0.03)  # 3% strict collision zone at mechanical stop
            END_LIMIT_TORQUE_THRESH = safety_cfg.get("end_limit_torque_thresh", 150)  # Actual torque threshold (permille)
            END_LIMIT_CONFIRM_TICKS = safety_cfg.get("end_limit_confirm_ticks", 50)  # 50ms confirmation window

            # 🛡️ CURRENT-BASED OVERCURRENT SAFETY STATE
            curr_safety_cfg = safety_cfg.get("current_safety", {})
            curr_safety_enabled = curr_safety_cfg.get("enabled", True)
            curr_safety_thresh = curr_safety_cfg.get("threshold_amps", 8.0)
            curr_safety_debounce_ms = curr_safety_cfg.get("debounce_ms", 30.0)
            curr_safety_source = curr_safety_cfg.get("source", "SDO")  # "PDO" or "SDO"
            curr_safety_auto_recover = curr_safety_cfg.get("auto_recover", True)
            curr_safety_sdo_interval_ms = curr_safety_cfg.get("sdo_interval_ms", 10.0)
            curr_safety_recovery_debounce_ms = curr_safety_cfg.get("recovery_debounce_ms", 100.0)

            # Local persistent safety loops state
            overcurrent_ticks = 0
            normal_current_ticks = 0
            current_safety_fault = False
            measured_current_amps = 0.0
            raw_current_permille = 0
            last_sdo_read_time = 0.0
            rated_current_ma = getattr(master, 'rated_current_ma', 4600)

            if not master.transition_to_safeop() or not master.transition_to_op():
                continue

            # Clear stale commands
            with shared_state.get_lock():
                shared_state.cmd_enable = False
                shared_state.cmd_estop = False
                shared_state.cmd_restart = False

            print("\n✅ SYSTEM ONLINE")
            next_cycle = time.perf_counter() + CYCLE_TIME
            ctrl_running = True

            # ══════════════════════════════════
            # MAIN CONTROL LOOP
            # ══════════════════════════════════
            while running and ctrl_running:

                # 1. Read UI commands
                with shared_state.get_lock():
                    if shared_state.cmd_restart:
                        shared_state.cmd_restart = False
                        ctrl_running = False

                    if shared_state.cmd_estop:
                        estop_active = True
                        user_enable = False
                        shared_state.cmd_enable = False
                        shared_state.is_enabled = False

                    # 🛡️ End-limit stop and overcurrent safety fault block enable
                    user_enable = shared_state.cmd_enable and not estop_active and not end_limit_stop and not current_safety_fault

                    # Clear estop/end-limit/overcurrent lockout when user re-enables
                    if shared_state.cmd_enable and (estop_active or end_limit_stop or current_safety_fault):
                        if end_limit_stop:
                            print("\n  [SAFETY] 🔓 End-limit lockout CLEARED by user re-enable.")
                        if current_safety_fault:
                            print("\n  [SAFETY] 🔓 Overcurrent safety lockout CLEARED by user re-enable.")
                        estop_active = False
                        end_limit_stop = False
                        current_safety_fault = False
                        overcurrent_ticks = 0
                        end_limit_torque_accumulator = 0
                        shared_state.cmd_estop = False
                        shared_state.end_limit_stop = False
                        shared_state.current_safety_fault = False

                    # Handle Position Calibration Command
                    if shared_state.cmd_calibrate_pos and calibrator.state == 0 and not user_enable:
                        shared_state.cmd_calibrate_pos = False
                        calibrator.start(int(pos) if 'pos' in locals() else 0)

                    # Handle Hardware Calibration Command
                    if shared_state.cmd_calibrate_hw != 0:
                        hw_cal_idx = shared_state.cmd_calibrate_hw
                        shared_state.cmd_calibrate_hw = 0
                        hw_calibrator.start_step(hw_cal_idx, settings)
                    
                    if shared_state.cmd_save_hw_cal:
                        shared_state.cmd_save_hw_cal = False
                        
                        # Handle specific step saves
                        sys_cfg = settings.setdefault("system", {})
                        cal_cfg = settings.setdefault("calibration", {})
                        fric_cfg = settings.setdefault("friction", {})
                        
                        if hw_calibrator.step_idx == 2: # Lead
                            sys_cfg["screw_lead"] = round(hw_calibrator.res_val_4 / 1000.0, 6)
                            
                            # Also save the discovered limits to the calibration block
                            cal_cfg["calibrated"] = True
                            limit_left = int(hw_calibrator.res_val_1)
                            limit_right = int(hw_calibrator.res_val_2)
                            travel_range = int(abs(limit_right - limit_left))
                            margin_pct = settings.get("safety", {}).get("safety_margin_pct", 0.05)
                            margin = int(travel_range * margin_pct)
                            
                            cal_cfg["limit_left"] = limit_left
                            cal_cfg["limit_right"] = limit_right
                            cal_cfg["safety_limit_left"] = limit_left + margin
                            cal_cfg["safety_limit_right"] = limit_right - margin
                            cal_cfg["center"] = int((limit_left + limit_right) / 2)
                            cal_cfg["travel_range"] = travel_range
                            
                            print(f"  [HW CAL] ✅ Lead, Limits & Safety Limits Saved: {hw_calibrator.res_val_4:.4f} mm/rev")
                        
                        elif hw_calibrator.step_idx == 3: # Friction
                            fric_cfg["coulomb_n"] = round(hw_calibrator.res_val_2, 2)
                            print(f"  [HW CAL] ✅ Friction Saved: {hw_calibrator.res_val_2:.2f} N")
                            
                        elif hw_calibrator.step_idx == 4: # Efficiency
                            sys_cfg["efficiency"] = round(hw_calibrator.res_val_1 / 100.0, 2)
                            print(f"  [HW CAL] ✅ Efficiency Saved: {hw_calibrator.res_val_1:.1f}%")
                            
                        elif hw_calibrator.step_idx == 5: # Inertia
                            sys_cfg["physical_mass"] = round(hw_calibrator.res_val_1, 4)
                            print(f"  [HW CAL] ✅ Inertia Saved: {hw_calibrator.res_val_1:.3f} kg")
                            
                        elif hw_calibrator.step_idx == 6: # Gravity Sweep
                            settings.setdefault("gravity", {})["map"] = hw_calibrator.samples
                            settings["gravity"]["enabled"] = True
                            print(f"  [HW CAL] ✅ Gravity Map Saved: {len(hw_calibrator.samples)} points")
                        
                        # Perform the save in a background thread to prevent loop jitter (Error 077)
                        settings_snapshot = copy.deepcopy(settings)
                        def bg_save():
                            save_settings(settings_snapshot)
                            print("  [HW CAL] 💾 Configuration persisted to settings.json")
                        
                        threading.Thread(target=bg_save, daemon=True).start()
                        
                        # Update local state immediately without blocking
                        hw_calibrator.settings = settings
                        hw_calibrator.step_idx = 0
                        hw_calibrator.status_msg = "Calibration Saved."

                    # Apply Live Tuning (Allow sync to 0)
                    with shared_state.get_lock():
                        # We apply these every loop, which is fine for impedance params
                        impedance.K = shared_state.tune_stiffness
                        impedance.B = shared_state.tune_damping
                        impedance.M = shared_state.tune_mass
                        impedance.fric_comp_gain = shared_state.tune_friction_comp
                        impedance.coulomb = shared_state.tune_fric_coulomb
                        impedance.stribeck_ratio = shared_state.tune_stribeck_ratio
                        impedance.inertia_comp_gain = shared_state.tune_inertia_comp
                        impedance.gravity_comp_gain = shared_state.tune_gravity_comp
                        
                        impedance.fp_curve_pos = list(shared_state.tune_fp_curve_pos)
                        impedance.fp_curve_neg = list(shared_state.tune_fp_curve_neg)
                        impedance.fp_hardstop_K = shared_state.tune_fp_hs_k
                        impedance.fp_deadzone = shared_state.tune_fp_deadzone
                        impedance.fp_enabled = shared_state.tune_fp_enabled
                        
                        impedance.output_gain = shared_state.tune_output_gain
                        impedance.max_force = shared_state.tune_max_force
                        impedance.max_virtual_vel = shared_state.tune_max_vel
                        impedance.tracking_kp = shared_state.tune_tracking_kp
                        impedance.tracking_kd = shared_state.tune_tracking_kd
                        impedance.max_slew = shared_state.tune_slew_rate
                        impedance.force_deadband = shared_state.tune_force_deadband
                        impedance.coasting_decay_ms = shared_state.tune_coasting_decay
                        impedance.enable_grounding = shared_state.tune_enable_grounding
                        impedance.enable_drift_clamp = shared_state.tune_enable_drift_clamp
                        impedance.enable_coasting = shared_state.tune_enable_coasting

                    # Periodically re-read settings manually in case of file edits (every 2s)
                    if sync_counter % 2000 == 0:
                        settings = load_settings()
                        _sys = settings.get("system", {})
                        _safety = settings.get("safety", {})
                        with shared_state.get_lock():
                            shared_state.tune_output_gain = _sys.get("output_gain", 1.0)
                            shared_state.tune_max_force = _sys.get("max_force_n", 200.0)
                            shared_state.tune_max_vel = _sys.get("max_velocity_ms", 0.12)
                        
                        # Live update current safety settings from file
                        _curr = _safety.get("current_safety", {})
                        curr_safety_enabled = _curr.get("enabled", curr_safety_enabled)
                        curr_safety_thresh = _curr.get("threshold_amps", curr_safety_thresh)
                        curr_safety_debounce_ms = _curr.get("debounce_ms", curr_safety_debounce_ms)
                        curr_safety_source = _curr.get("source", curr_safety_source)
                        curr_safety_auto_recover = _curr.get("auto_recover", curr_safety_auto_recover)
                        curr_safety_sdo_interval_ms = _curr.get("sdo_interval_ms", curr_safety_sdo_interval_ms)
                        curr_safety_recovery_debounce_ms = _curr.get("recovery_debounce_ms", curr_safety_recovery_debounce_ms)




                if not ctrl_running:
                    break

                # 2. EtherCAT IO
                master.send_process_data()
                wkc = master.receive_process_data()

                # 3. Process sensor data
                if master.slave and master.slave.input and len(master.slave.input) >= 11:
                    status, pos, mode_disp, act_torque, error_code, act_vel = drive.unpack_inputs(bytes(master.slave.input))

                    # ═══════════════════════════════════════════
                    # 🛡️ MOTOR CURRENT-BASED SAFETY SUPERVISOR
                    # ═══════════════════════════════════════════
                    if curr_safety_enabled:
                        if curr_safety_source.upper() == "SDO":
                            # Read SDO at timer interval (seconds)
                            current_time = time.perf_counter()
                            sdo_interval_sec = curr_safety_sdo_interval_ms / 1000.0
                            if (current_time - last_sdo_read_time) >= sdo_interval_sec:
                                try:
                                    # 0x6078: Actual Current Value (INT16) in permille of rated current
                                    c_bytes = master.slave.sdo_read(0x6078, 0, 2)
                                    raw_current_permille = struct.unpack('<h', c_bytes)[0]
                                    last_sdo_read_time = current_time
                                except Exception:
                                    # Fail-safe: keep previous reading or set to 0. We'll set to previous.
                                    pass
                        else:  # "PDO"
                            # In CiA402, actual torque (act_torque) maps directly to actual current permille
                            raw_current_permille = act_torque

                        # Convert from permille of rated current to absolute Amperes
                        measured_current_amps = abs(raw_current_permille) * rated_current_ma / 1000000.0

                        # Debounce limits
                        debounce_ticks = int(curr_safety_debounce_ms / (CYCLE_TIME * 1000.0))
                        recovery_ticks = int(curr_safety_recovery_debounce_ms / (CYCLE_TIME * 1000.0))

                        if measured_current_amps > curr_safety_thresh:
                            overcurrent_ticks += 1
                            normal_current_ticks = 0
                        else:
                            normal_current_ticks += 1
                            # Smoothly decay fault accumulator to avoid latching slowly on transient events
                            overcurrent_ticks = max(0, overcurrent_ticks - 1)

                        # Trigger Lockout Fault
                        if not current_safety_fault and overcurrent_ticks >= debounce_ticks:
                            current_safety_fault = True
                            user_enable = False
                            with shared_state.get_lock():
                                shared_state.cmd_enable = False
                                shared_state.is_enabled = False
                                shared_state.current_safety_fault = True
                            
                            print(f"\n🚨 [SAFETY] OVERCURRENT FAULT: Motor Current ({measured_current_amps:.2f} A) exceeded threshold ({curr_safety_thresh:.2f} A) for {curr_safety_debounce_ms} ms.")
                            # Command zero torque and disable drive via SDO immediately
                            try:
                                master.slave.sdo_write(0x6040, 0, struct.pack('<H', constants.CONTROLWORD_DISABLE_VOLTAGE))
                                time.sleep(0.005)
                                master.slave.sdo_write(0x6071, 0, struct.pack('<h', 0))
                            except Exception as sdo_write_err:
                                print(f"  ⚠️ SDO disable write failed: {sdo_write_err}")

                        # Auto-Recovery logic
                        elif current_safety_fault and curr_safety_auto_recover:
                            if measured_current_amps <= curr_safety_thresh and normal_current_ticks >= recovery_ticks:
                                current_safety_fault = False
                                overcurrent_ticks = 0
                                print(f"\n✅ [SAFETY] Current returned to normal ({measured_current_amps:.2f} A). Automatically re-enabling drive...")
                                try:
                                    # Reset lockout state in shared memory
                                    with shared_state.get_lock():
                                        shared_state.current_safety_fault = False
                                        shared_state.cmd_enable = True
                                        shared_state.is_enabled = True
                                    user_enable = True
                                    
                                    # Write enable sequence via SDO
                                    master.slave.sdo_write(0x6040, 0, struct.pack('<H', constants.CONTROLWORD_SHUTDOWN))
                                    time.sleep(0.01)
                                    master.slave.sdo_write(0x6040, 0, struct.pack('<H', constants.CONTROLWORD_SWITCH_ON))
                                    time.sleep(0.01)
                                    master.slave.sdo_write(0x6040, 0, struct.pack('<H', constants.CONTROLWORD_ENABLE_OP))
                                except Exception as sdo_enable_err:
                                    print(f"  ⚠️ SDO re-enable write failed: {sdo_enable_err}")

                        # Sync values to shared memory
                        with shared_state.get_lock():
                            shared_state.actual_current = measured_current_amps
                            shared_state.current_safety_fault = current_safety_fault
                    else:
                        # If disabled, we still want to compute and show actual current telemetry
                        raw_current_permille = act_torque
                        measured_current_amps = abs(raw_current_permille) * rated_current_ma / 1000000.0
                        with shared_state.get_lock():
                            shared_state.actual_current = measured_current_amps
                            shared_state.current_safety_fault = False

                    # Alpha-Beta Observer
                    if not obs_initialized:
                        obs_x = float(pos)
                        obs_v = 0.0
                        obs_initialized = True

                    obs_x_pred = obs_x + obs_v * CYCLE_TIME
                    residual = float(pos) - obs_x_pred
                    obs_x = obs_x_pred + OBS_ALPHA * residual
                    obs_v = obs_v + (OBS_BETA / CYCLE_TIME) * residual

                    enc_res = float(sys_cfg.get("encoder_resolution", 8388608.0))
                    vel_est = obs_v * 60.0 / enc_res  # counts/s → RPM

                    # 🎯 STANDSTILL VELOCITY DEADBAND:
                    # Suppress encoder quantization LSB jitter (< 0.5 RPM) so stationary motor reads 0.0 RPM
                    if abs(vel_est) < 0.5:
                        vel_est = 0.0

                    raw_accel = (vel_est - prev_vel_est) / CYCLE_TIME
                    accel_est = 0.05 * raw_accel + 0.95 * accel_est
                    prev_vel_est = vel_est

                    sync_counter += 1

                    # ─── Normal Operation ───
                    if user_enable:
                        ctrl_word, _ = drive.get_next_controlword(status, 0)
                        current_mode = ecat_cfg.get("mode", 4)

                        if status & constants.STATUS_FAULT:
                            ctrl_word = constants.CONTROLWORD_FAULT_RESET if (sync_counter % 100 < 50) else constants.CONTROLWORD_DISABLE_VOLTAGE
                            user_torque = 0
                            with shared_state.get_lock():
                                shared_state.is_faulted = True
                        elif wkc < 3:
                            user_torque = 0
                        else:
                            with shared_state.get_lock():
                                shared_state.is_faulted = False

                            # Track enable transitions
                            if user_enable and not prev_user_enable:
                                spring_center_pos = pos
                                obs_x = float(pos)
                                obs_v = 0.0
                                impedance.reset_state()
                                
                                # 🎯 AUTO-TARE on Enable: Wait 250ms for motor current/EMI to settle
                                def delayed_auto_tare():
                                    time.sleep(0.25)
                                    with shared_state.get_lock():
                                        shared_state.cmd_tare = 1
                                threading.Thread(target=delayed_auto_tare, daemon=True).start()
                                    
                                print(f"\n  [CTRL] Motor ENABLED — Center: {spring_center_pos} (Auto-Tare scheduled in 250ms)")

                            # ─── CONVERT TO PHYSICAL METERS ───
                            screw_lead = sys_cfg.get("screw_lead", 0.005)
                            torque_sign = sys_cfg.get("torque_sign", 1.0)
                            enc_res = float(sys_cfg.get("encoder_resolution", 8388608.0))
                            x_m = ((pos - spring_center_pos) / enc_res) * screw_lead
                            v_ms = (vel_est / 60.0) * screw_lead if vel_est != 0.0 else 0.0

                            # Read load cell force from shared memory
                            f_loadcell = shared_state.force_val

                            # Update virtual center target from UI
                            impedance.set_center_target(shared_state.virtual_center_target)

                            # Run impedance controller with load cell feedback
                            user_torque = impedance.step(x_m, v_ms, f_loadcell)

                            # Runaway watchdog (Over-speed detection)
                            # 🎯 ULTRA-HIGH LIMIT (4500 RPM) for frictionless glide tests
                            runaway_vel = safety_cfg.get("runaway_velocity_rpm", 4500.0)
                            if abs(vel_est) > runaway_vel:
                                end_limit_stop = True
                                user_torque = 0
                                user_enable = False
                                print(f"\n\n🛡️ OVER-SPEED / RUNAWAY WATCHDOG TRIGGERED! Vel: {vel_est:.1f} RPM (Threshold: {runaway_vel} RPM)")
                                print(f"   Motor torque REMOVED IMMEDIATELY. Drive LOCKED. Re-enable from dashboard to resume.\n")
                                with shared_state.get_lock():
                                    shared_state.cmd_enable = False
                                    shared_state.cmd_estop = True
                                    shared_state.is_enabled = False
                                    shared_state.end_limit_stop = True

                            # 🎯 FINAL SAFETY: Ensure integer and clamp
                            user_torque = int(max(-3000, min(3000, user_torque)))

                            # ═══════════════════════════════════════════
                            # 🛡️ ABSOLUTE SAFETY BOUNDARY LIMITS (Enforces safety margin)
                            # ═══════════════════════════════════════════
                            python_end_limit_safety_enabled = settings.get("safety", {}).get("python_end_limit_safety_enabled", True)
                            cal_cfg_live = settings.get("calibration", {})
                            if user_enable and python_end_limit_safety_enabled and cal_cfg_live.get("calibrated", False):
                                limit_left = cal_cfg_live.get("limit_left", -999999999)
                                limit_right = cal_cfg_live.get("limit_right", 999999999)
                                travel_range = abs(limit_right - limit_left)
                                
                                if travel_range > 0:
                                    margin_pct = settings.get("safety", {}).get("safety_margin_pct", 0.05)
                                    margin = int(travel_range * margin_pct)
                                    safety_limit_left = limit_left + margin
                                    safety_limit_right = limit_right - margin
                                    
                                    if pos < safety_limit_left or pos > safety_limit_right:
                                        end_limit_stop = True
                                        user_torque = 0
                                        user_enable = False
                                        wall_side = "RIGHT" if pos > safety_limit_right else "LEFT"
                                        print(f"\n\n🛡️ SAFETY BOUNDARY LIMIT BREACHED ({wall_side})! Pos: {pos} | Limit: {safety_limit_right if wall_side == 'RIGHT' else safety_limit_left} (Physical: {limit_right if wall_side == 'RIGHT' else limit_left}) with safety margin.")
                                        print(f"   Motor torque REMOVED IMMEDIATELY. Drive LOCKED. Re-enable from dashboard to resume.\n")
                                        with shared_state.get_lock():
                                            shared_state.cmd_enable = False
                                            shared_state.cmd_estop = True
                                            shared_state.is_enabled = False
                                            shared_state.end_limit_stop = True

                            # ═══════════════════════════════════════════
                            # 🛡️ END-LIMIT SAFETY GUARD
                            # Detects when motor is near physical wall limits
                            # and torque is building up (stalling against wall).
                            # Immediately kills all torque and locks the drive.
                            # ═══════════════════════════════════════════
                            python_end_limit_safety_enabled = settings.get("safety", {}).get("python_end_limit_safety_enabled", True)
                            cal_cfg_live = settings.get("calibration", {})
                            if python_end_limit_safety_enabled and cal_cfg_live.get("calibrated", False):
                                limit_left = cal_cfg_live.get("limit_left", -999999999)
                                limit_right = cal_cfg_live.get("limit_right", 999999999)
                                travel_range = abs(limit_right - limit_left)
                                
                                if travel_range > 0:
                                    cushion_counts = int(travel_range * END_LIMIT_CUSHION_PCT)
                                    contact_counts = int(travel_range * END_LIMIT_CONTACT_PCT)
                                    
                                    # Cushion zone checks (Runaway protection)
                                    near_right_cushion = pos > (limit_right - cushion_counts)
                                    near_left_cushion = pos < (limit_left + cushion_counts)
                                    
                                    # Strict physical contact/boundary zone checks
                                    at_right_wall = pos > (limit_right - contact_counts)
                                    at_left_wall = pos < (limit_left + contact_counts)
                                    
                                    if near_right_cushion or near_left_cushion:
                                        # Case A: Motor actively commanding/runaway pushing INTO the wall
                                        pushing_toward_wall = False
                                        if near_right_cushion and user_torque * sys_cfg.get("torque_sign", 1.0) > 0:
                                            pushing_toward_wall = True
                                        if near_left_cushion and user_torque * sys_cfg.get("torque_sign", 1.0) < 0:
                                            pushing_toward_wall = True
                                        
                                        high_actual_torque = abs(act_torque) > END_LIMIT_TORQUE_THRESH
                                        
                                        # Case B: Hardware is physically stalled at the mechanical stop under load (e.g. against spring stiffness)
                                        stalled_at_wall = (at_right_wall or at_left_wall) and high_actual_torque
                                        
                                        if (pushing_toward_wall and high_actual_torque) or stalled_at_wall:
                                            end_limit_torque_accumulator += 1
                                        else:
                                            # Decay slowly
                                            end_limit_torque_accumulator = max(0, end_limit_torque_accumulator - 1)
                                        
                                        # 🛡️ TRIGGER: Sustained high load near/at wall
                                        if end_limit_torque_accumulator >= END_LIMIT_CONFIRM_TICKS:
                                            end_limit_stop = True
                                            user_torque = 0
                                            user_enable = False
                                            wall_side = "RIGHT" if (at_right_wall or near_right_cushion) else "LEFT"
                                            trigger_reason = "STALL/COLLISION" if stalled_at_wall else "RUNAWAY PUSH"
                                            print(f"\n\n🛡️ END-LIMIT SAFETY TRIGGERED ({trigger_reason})! Wall: {wall_side} | Pos: {pos} | Torque: {act_torque}")
                                            print(f"   Motor torque REMOVED. Drive LOCKED. Re-enable from dashboard to resume.\n")
                                            with shared_state.get_lock():
                                                shared_state.cmd_enable = False
                                                shared_state.cmd_estop = True
                                                shared_state.is_enabled = False
                                                shared_state.end_limit_stop = True
                                    else:
                                        # Outside safety zones — reset accumulator
                                        end_limit_torque_accumulator = max(0, end_limit_torque_accumulator - 2)

                    # ─── Calibration Mode ───
                    elif calibrator.state != 0:
                        ctrl_word, _ = drive.get_next_controlword(status, 0)
                        user_torque = calibrator.step(pos, vel_est, act_torque, sync_counter)

                        # If calibration just finished, update the spring center
                        if calibrator.state == 4:
                            spring_center_pos = calibrator.center
                            calibrator.state = 0 # Reset to idle

                    # ─── Hardware Calibration Mode ───
                    elif hw_calibrator.step_idx != 0:
                        ctrl_word, _ = drive.get_next_controlword(status, 0)
                        user_torque = hw_calibrator.tick(pos, vel_est, act_torque, shared_state.force_val, shared_state, sync_counter, settings, drive_status=status)

                    # ─── Disabled ───

                    else:
                        ctrl_word = constants.CONTROLWORD_DISABLE_VOLTAGE
                        user_torque = 0


                    prev_user_enable = user_enable

                    # ─── Update shared state ───
                    with shared_state.get_lock():
                        shared_state.pos = int(pos)
                        shared_state.vel_est = float(vel_est)
                        shared_state.torque = float(act_torque)
                        shared_state.wkc = int(wkc)
                        shared_state.is_enabled = user_enable
                        shared_state.torque_cmd = float(user_torque)
                        shared_state.virtual_center = impedance.x0

                        dbg = impedance.get_debug_info()
                        shared_state.impedance_force = dbg["f_impedance"]
                        shared_state.profile_force = dbg["f_profile"]
                        shared_state.friction_force = dbg["f_friction"]
                        shared_state.total_force = dbg["f_total"]

                        calibrator.update_shared_state(shared_state)
                        hw_calibrator.update_shared_state(shared_state)



                    # 5. Output - Strict integer casting for PLC/Struct safety
                    user_velocity = int(16666)
                    current_mode = int(ecat_cfg.get("mode", 4))
                    master.slave.output = drive.pack_outputs(int(ctrl_word), int(pos), int(user_torque), current_mode, user_velocity)

                    # Console telemetry
                    if sync_counter % 50 == 0:
                        t_pct = (user_torque / 1000.0) * 100.0  # Real % of rated torque
                        f_lc = shared_state.force_val
                        lc_rate = shared_state.lc_read_rate
                        f_lc = shared_state.force_val
                        lc_rate = shared_state.lc_read_rate
                        status_str = "ENABLED" if user_enable else ("CAL" if calibrator.state in (1,2,3) else "READY")
                        print(f"\r[{status_str}] POS:{pos:9d} | RPM:{vel_est:6.1f} | TQ:{t_pct:5.1f}% | LC:{f_lc:6.1f}N@{lc_rate:.0f}Hz | x0:{impedance.x0:.4f}", end="")


                    # Detailed Physics breakdown (every 1.5s)
                    if sync_counter % 1500 == 0 and user_enable:
                        dbg = impedance.get_debug_info()
                        x_v = impedance.x_virtual
                        err = x_v - x_m
                        v_mms = vel_est * (impedance.screw_lead / 60.0) * 1000.0  # RPM to mm/s
                        print(f"\n  [PHYSICS] x:{x_m*1000:.1f}mm | xv:{x_v*1000:.1f}mm | v:{v_mms:.1f}mm/s | err:{err*1000:.1f}mm | IMP:{dbg['f_impedance']:5.1f}N | TOTAL:{dbg['f_total']:5.1f}N")


                # Timing
                next_cycle += CYCLE_TIME
                wait_time = next_cycle - time.perf_counter()
                if wait_time > 0.001:
                    time.sleep(wait_time - 0.0005)
                while time.perf_counter() < next_cycle:
                    pass

        except Exception as e:
            print(f"\n🛑 Error: {e}")
            import traceback
            traceback.print_exc()
            time.sleep(1.0)
        finally:
            if 'master' in locals():
                graceful_shutdown(master, drive, shared_state, pdo_mapped=pdo_mapped)
        
        if not running:
            break


if __name__ == "__main__":
    main()
