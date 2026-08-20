import time
import sys
import math
import os
import json
from src.master import EtherCATMaster
from src.drive import HCFAX3EDrive
from src.shared_memory import create_shared_state
from src.force_input import run_force_process
from src.config import load_settings
from multiprocessing import Process


def save_settings(settings):
    with open("settings.json", "w") as f:
        json.dump(settings, f, indent=4)
    print("\n[CONFIG] settings.json updated successfully!")

def drive_to_limit(master, drive, torque_permille):
    vel_zero_count = 0
    last_pos = 0
    while True:
        # Use simple CSP/CST logic from drive.py
        # For calibration we typically just want to push until stalled
        # We'll use 0 for status since we are just getting the controlword
        ctrl_word, _ = drive.get_next_controlword(0, 0)
        
        # In CST mode (4), we send torque. 
        # pack_outputs(controlword, target_position, target_torque, mode, velocity)
        # We'll pass 0 for position and velocity.
        master.slave.output = drive.pack_outputs(ctrl_word, 0, int(torque_permille), 4, 16666)
        
        master.send_process_data()
        if master.receive_process_data() > 0:
            status, pos, mode_disp, act_torque, error_code, act_vel = drive.unpack_inputs(bytes(master.slave.input))
            if abs(pos - last_pos) < 5:
                vel_zero_count += 1
            else:
                vel_zero_count = 0
            last_pos = pos
            if vel_zero_count > 50:
                return pos
        time.sleep(0.01)

def main():
    settings = load_settings()
    sys_cfg = settings.get("system", {})
    ecat_cfg = settings.get("ethercat", {})
    imp_cfg = settings.get("impedance", {})
    fric_cfg = settings.get("friction", {})
    
    rated_torque = sys_cfg.get("rated_torque_nm", 1.27)
    torque_sign = sys_cfg.get("torque_sign", -1.0)
    enc_res = sys_cfg.get("encoder_resolution", 8388608)
    
    print("\n" + "═" * 60)
    print("  SDW — HARDWARE CALIBRATION WIZARD")
    print("═" * 60)
    
    shared_state = create_shared_state()
    force_process = Process(target=run_force_process, args=(shared_state, 32, 1200), daemon=True)
    force_process.start()
    time.sleep(1.0)
    
    master = EtherCATMaster(ecat_cfg.get("interface", "eth0"))
    drive = HCFAX3EDrive()
    
    if not master.open() or not master.config_init():
        print("FAILED to initialize EtherCAT hardware!")
        return
        
    if not master.deep_reset() or not master.setup_drive_parameters():
        print("FAILED to configure drive!")
        return

    mapping = ecat_cfg.get("mapping", "max_control")
    if not master.configure_mapping(mapping) or not master.map_pdo():
        print("FAILED to map PDOs!")
        return

    master.transition_to_safeop()
    master.transition_to_op()
    
    print("\n[STEP 0] LOAD CELL CALIBRATION")
    input("Let go of the stick and press ENTER to TARE (Zero)...")
    with shared_state.get_lock():
        shared_state.cmd_tare = True
    time.sleep(2.0)
    print("✅ Load Cell Tared.")
    
    do_scale = input("Do you want to calibrate weight with a 5kg mass? (y/n) > ")
    if do_scale.lower() == 'y':
        input("Hang 5kg weight on the stick and press ENTER...")
        with shared_state.get_lock():
            shared_state.calibrate_weight_kg = 5.0
            shared_state.cmd_calibrate = True
        time.sleep(3.0)
        print("✅ Load Cell Scaled.")
    
    print("\n[STEP 1] LEAD DISCOVERY")
    print("Finding Right Limit...")
    r_pos = drive_to_limit(master, drive, 150 * torque_sign)
    print(f"  Right Limit: {r_pos}")
    print("Finding Left Limit...")
    l_pos = drive_to_limit(master, drive, -150 * torque_sign)
    print(f"  Left Limit: {l_pos}")
    
    total_revs = abs(l_pos - r_pos) / float(enc_res)
    dist_mm = float(input(f"Travel is {total_revs:.2f} revs. Enter physical distance (mm) > "))
    new_lead = (dist_mm / 1000.0) / total_revs
    sys_cfg["screw_lead"] = round(new_lead, 6)
    print(f"✅ Lead Set: {new_lead*1000.0:.4f} mm/rev")

    print("\n[STEP 2] FRICTION NUDGE")
    print("Testing for stiction (Keep hands off)...")
    detected_nm = 0
    t_perm = 0
    start_pos = l_pos
    while t_perm < 250:
        t_perm += 1
        ctrl_word, _ = drive.get_next_controlword(0, 0)
        master.slave.output = drive.pack_outputs(ctrl_word, 0, int(t_perm * torque_sign), 4, 16666)
        master.send_process_data()
        if master.receive_process_data() > 0:
            _, pos, _, _, _, _ = drive.unpack_inputs(bytes(master.slave.input))
            if abs(pos - start_pos) > 100:
                detected_nm = (t_perm / 1000.0) * rated_torque
                break
        time.sleep(0.01)
    new_fric = (detected_nm * 2.0 * math.pi * 0.9) / new_lead
    fric_cfg["coulomb_n"] = round(new_fric, 2)
    print(f"✅ Friction Set: {new_fric:.2f} N")

    print("\n[STEP 3] EFFICIENCY TEST")
    print("Motor will push with 20N. Push back and hold STILL.")
    time.sleep(1)
    target_n = 20.0
    test_tq_nm = (target_n * new_lead) / (2.0 * math.pi)
    test_perm = (test_tq_nm / rated_torque) * 1000.0
    samples = []
    ctrl_word, _ = drive.get_next_controlword(0, 0)
    for _ in range(100):
        master.slave.output = drive.pack_outputs(ctrl_word, 0, int(test_perm * torque_sign), 4, 16666)
        master.send_process_data()
        if master.receive_process_data() > 0:
            hand_n = abs(shared_state.force_val)
            if hand_n > 5.0: samples.append(hand_n)
        time.sleep(0.02)
    if samples:
        new_eff = target_n / (sum(samples)/len(samples))
        sys_cfg["efficiency"] = round(min(0.95, max(0.3, new_eff)), 3)
        print(f"✅ Efficiency Set: {new_eff*100:.1f}%")

    print("\n[STEP 4] INERTIA IDENTIFICATION")
    print("Performing 3 acceleration pulses...")
    p_n = 30.0
    eff = sys_cfg.get("efficiency", 0.8)
    p_nm = (p_n * new_lead) / (2.0 * math.pi * eff)
    p_perm = (p_nm / rated_torque) * 1000.0
    masses = []
    for _ in range(3):
        # Pulse Start
        master.slave.output = drive.pack_outputs(ctrl_word, 0, int(p_perm * torque_sign), 4, 16666)
        master.send_process_data()
        time.sleep(0.05)
        if master.receive_process_data() > 0:
            _, _, _, _, _, v0_rpm = drive.unpack_inputs(bytes(master.slave.input))
        
        time.sleep(0.1) # Accelerated for 100ms
        
        if master.receive_process_data() > 0:
            _, _, _, _, _, v1_rpm = drive.unpack_inputs(bytes(master.slave.input))
        
        # Stop
        master.slave.output = drive.pack_outputs(ctrl_word, 0, 0, 4, 16666)
        master.send_process_data()
        
        v0, v1 = (v0_rpm/60.0)*new_lead, (v1_rpm/60.0)*new_lead
        accel = (v1-v0)/0.1
        if abs(accel) > 0.001: 
            masses.append(p_n / abs(accel))
        time.sleep(1.0)
        
    if masses:
        new_mass = sum(masses)/len(masses)
        sys_cfg["physical_mass"] = round(new_mass, 3)
        print(f"✅ Physical Mass Set: {new_mass:.2f} kg")

    print("\n[STEP 5] GRAVITY SWEEP")
    do_grav = input("Perform Gravity Sweep for handle balance? (y/n) > ")
    if do_grav.lower() == 'y':
        print("Sweeping... Keep hands OFF.")
        grav_map = []
        for i in range(11): # 11 checkpoints
            ratio = i/10.0
            target_pos = l_pos + (r_pos - l_pos) * ratio
            
            # Simple P-loop to move to target for sweep
            for _ in range(100):
                master.send_process_data()
                if master.receive_process_data() > 0:
                    _, p, _, t, _, _ = drive.unpack_inputs(bytes(master.slave.input))
                    err = target_pos - p
                    t_cmd = int(err * 0.01) # Very soft P
                    t_cmd = max(-100, min(100, t_cmd))
                    master.slave.output = drive.pack_outputs(ctrl_word, 0, t_cmd, 4, 16666)
                time.sleep(0.01)
            
            # Settle and sample
            t_sum = 0
            for _ in range(50):
                master.send_process_data()
                if master.receive_process_data() > 0:
                    _, p, _, t, _, _ = drive.unpack_inputs(bytes(master.slave.input))
                    t_sum += t
                time.sleep(0.01)
            
            grav_map.append([round(target_pos, 0), int(t_sum/50)])
            print(f"  Point {i}: Pos={target_pos:.0f} Tq={int(t_sum/50)}")
        
        settings.setdefault("gravity", {})["map"] = grav_map
        settings["gravity"]["enabled"] = True
        print(f"✅ Gravity Map Generated ({len(grav_map)} points).")

    print("\n" + "═" * 60)
    save_settings(settings)
    print("  CALIBRATION COMPLETE. You can now run run_master.sh")
    print("═" * 60)

    master.close()
    force_process.terminate()

if __name__ == "__main__":
    main()
