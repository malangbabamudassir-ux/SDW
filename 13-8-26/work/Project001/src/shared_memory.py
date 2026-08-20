"""
Shared System State — SDW.
Includes all fields needed for control loop, UI, AND load cell process.
"""

import ctypes
import multiprocessing


class SharedSystemState(ctypes.Structure):
    _pack_ = 1
    _fields_ = [
        # Drive State
        ("status", ctypes.c_uint16),
        ("error_code", ctypes.c_uint16),
        ("pos", ctypes.c_int32),
        ("vel_est", ctypes.c_float),
        ("accel_est", ctypes.c_float),
        ("torque", ctypes.c_float),
        ("wkc", ctypes.c_int32),

        # Load Cell (written by Force Process)
        ("force_val", ctypes.c_float),
        ("force_kg", ctypes.c_float),
        ("force_raw", ctypes.c_float),
        ("lc_read_rate", ctypes.c_float),
        ("lc_calibrated", ctypes.c_bool),
        ("lc_mode", ctypes.c_int32),

        # Load Cell Commands (UI → Force Process)
        ("cmd_tare", ctypes.c_bool),
        ("cmd_calibrate", ctypes.c_bool),
        ("calibrate_weight_kg", ctypes.c_float),

        # Commands (UI → Control Loop)
        ("cmd_enable", ctypes.c_bool),
        ("cmd_estop", ctypes.c_bool),
        ("cmd_restart", ctypes.c_bool),
        ("cmd_calibrate_pos", ctypes.c_bool),
        ("cmd_calibrate_hw", ctypes.c_int32), # 0=None, 1=Tare, 2=Lead, 3=Fric, 4=Eff, 5=Inertia, 6=Gravity
        ("cmd_save_hw_cal", ctypes.c_bool), # Signal to save results
        
        # Live Tuning (UI → Control Loop)
        ("tune_stiffness", ctypes.c_float),
        ("tune_damping", ctypes.c_float),
        ("tune_mass", ctypes.c_float),
        ("tune_friction_comp", ctypes.c_float),
        ("tune_fric_coulomb", ctypes.c_float),
        ("tune_stribeck_ratio", ctypes.c_float),
        ("tune_inertia_comp", ctypes.c_float),
        ("tune_gravity_comp", ctypes.c_float),
        # Tracking & Stability Tuning
        ("tune_tracking_kp", ctypes.c_float),
        ("tune_tracking_kd", ctypes.c_double),
        ("tune_slew_rate", ctypes.c_float),
        ("tune_force_deadband", ctypes.c_float),
        ("tune_invert_lc", ctypes.c_bool),
        ("tune_coasting_decay", ctypes.c_float),
        ("tune_enable_grounding", ctypes.c_bool),
        ("tune_enable_drift_clamp", ctypes.c_bool),
        ("tune_enable_coasting", ctypes.c_bool),
        # Force Profile Tuning
        ("tune_fp_curve_pos", ctypes.c_float * 9),
        ("tune_fp_curve_neg", ctypes.c_float * 9),
        ("tune_fp_hs_k", ctypes.c_float),
        ("tune_fp_deadzone", ctypes.c_double),
        ("tune_force_kp", ctypes.c_double),
        ("tune_fp_enabled", ctypes.c_bool),
        # Global Gains & Safety
        ("tune_output_gain", ctypes.c_float),
        ("tune_max_force", ctypes.c_float),
        ("tune_max_vel", ctypes.c_float),

        # Position Calibration State (Control Loop → UI)
        ("cal_state", ctypes.c_int32),
        ("cal_limit_right", ctypes.c_int32),
        ("cal_limit_left", ctypes.c_int32),
        ("cal_center", ctypes.c_int32),
        ("cal_status_msg", ctypes.c_char * 64),

        # Hardware Calibration State
        ("hw_cal_step", ctypes.c_int32),
        ("hw_cal_progress", ctypes.c_float),
        ("hw_cal_input_val", ctypes.c_float), 
        ("hw_cal_val_1", ctypes.c_float), 
        ("hw_cal_val_2", ctypes.c_float), 
        ("hw_cal_val_3", ctypes.c_float), 
        ("hw_cal_val_4", ctypes.c_float), 
        ("hw_cal_done", ctypes.c_bool),
        ("hw_cal_status_msg", ctypes.c_char * 64),

        # Live impedance outputs (for telemetry)
        ("impedance_force", ctypes.c_float),
        ("profile_force", ctypes.c_float),
        ("friction_force", ctypes.c_float),
        ("total_force", ctypes.c_float),
        ("torque_cmd", ctypes.c_float),
        ("virtual_center", ctypes.c_float),
        ("virtual_center_target", ctypes.c_double),

        # System flags
        ("is_running", ctypes.c_bool),
        ("is_enabled", ctypes.c_bool),
        ("is_faulted", ctypes.c_bool),
        ("end_limit_stop", ctypes.c_bool),  # 🛡️ True when end-limit safety triggered
        ("actual_current", ctypes.c_float), # Motor current in Amps
        ("current_safety_fault", ctypes.c_bool), # Lockout flag
    ]


def create_shared_state():
    """Create and initialize shared state with defaults."""
    val = multiprocessing.Value(SharedSystemState)
    with val.get_lock():
        val.cal_state = 0
        val.cal_status_msg = b"Ready"
        val.is_running = True
        val.is_enabled = False
        val.is_faulted = False
        val.lc_mode = 0
        val.calibrate_weight_kg = 0.0
        val.actual_current = 0.0
        val.current_safety_fault = False
    return val
