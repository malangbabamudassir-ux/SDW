import time
import math
import json
import os
from src.config import load_settings, save_settings

class HardwareCalibrator:
    """
    State machine for full hardware calibration wizard.
    Handles multi-step process from within the main control loop.
    """
    def __init__(self):
        self.step_idx = 0 # 0=Idle, 1=Tare, 2=Lead, 3=Fric, 4=Eff, 5=Inertia, 6=Gravity
        self.sub_state = 0
        self.progress = 0.0
        self.status_msg = "Ready"
        
        # Internal state
        self.timer = 0
        self.samples = []
        self.start_pos = 0
        self.r_limit = 0
        self.l_limit = 0
        self.torque_sign = -1.0
        self.rated_torque = 1.27
        self.enc_res = 131072
        self.vel_zero_count = 0
        self.res_val_1 = 0.0
        self.res_val_2 = 0.0
        self.res_val_3 = 0.0
        self.res_val_4 = 0.0
        self.hw_done = False
        self.pass_count = 0
        self.pulse_idx = 0
        self.test_dir = -1.0
        self.last_pos = 0 # 🎯 FIX: Added missing initialization

    def start_step(self, step_idx, settings):
        self.step_idx = step_idx
        self.sub_state = 0
        self.progress = 0.0
        self.timer = 0
        self.samples = []
        self.vel_zero_count = 0
        self.res_val_1 = 0.0
        self.res_val_2 = 0.0
        self.res_val_3 = 0.0
        self.res_val_4 = 0.0
        self.last_pos = 0 # 🎯 FIX: Reset on step start
        self.hw_done = False
        
        sys_cfg = settings.get("system", {})
        self.torque_sign = sys_cfg.get("torque_sign", -1.0)
        self.rated_torque = sys_cfg.get("rated_torque_nm", 1.27)
        self.enc_res = sys_cfg.get("encoder_resolution", 131072)
        
        steps = ["None", "TARE", "LEAD", "FRICTION", "EFFICIENCY", "INERTIA", "GRAVITY"]
        self.status_msg = f"Starting {steps[step_idx]}..."
        print(f"  [HW CAL] {self.status_msg}")

    def tick(self, pos, vel_est, act_torque, force_val, shared_state, sync_counter, settings, drive_status=0):
        """Run one tick of the calibration logic. Returns torque command."""
        if self.step_idx == 0:
            return 0
        
        # Check if drive is enabled (CiA402 Operation Enabled = 0x27 or 0x37)
        self.drive_enabled = (drive_status & 0x6F) == 0x27
        
        self.input_val = shared_state.hw_cal_input_val # Keep sync with latest UI input
        
        # ─── STEP 1: TARE ───
        if self.step_idx == 1:
            return self._tick_tare(shared_state)

        # ─── STEP 2: LEAD DISCOVERY ───
        elif self.step_idx == 2:
            return self._tick_lead(pos, vel_est, settings)

        # ─── STEP 3: FRICTION ───
        elif self.step_idx == 3:
            return self._tick_friction(pos, vel_est, settings)

        # ─── STEP 4: EFFICIENCY ───
        elif self.step_idx == 4:
            return self._tick_efficiency(force_val, vel_est, settings)

        # ─── STEP 5: INERTIA ───
        elif self.step_idx == 5:
            return self._tick_inertia(pos, vel_est, settings)

        # ─── STEP 6: GRAVITY ───
        elif self.step_idx == 6:
            return self._tick_gravity(pos, settings)

        return 0

    def _tick_tare(self, shared_state):
        self.timer += 1
        self.progress = min(1.0, self.timer / 1000.0)
        self.status_msg = f"Taring Load Cell... {int(self.progress*100)}%"
        
        if self.timer == 10:
             with shared_state.get_lock():
                 shared_state.cmd_tare = True
                 if self.input_val > 0:
                      shared_state.calibrate_weight_kg = self.input_val
                      shared_state.cmd_calibrate = True
        
        if self.timer >= 1000:
            self.status_msg = "Tare Complete."
            self.step_idx = 0
            
        return 0

    def _tick_lead(self, pos, vel_est, settings):
        # sub_state 0: Finding Positive Limit
        if self.sub_state == 0:
            self.status_msg = "Finding POSITIVE limit..."
            
            # Base torque for discovery
            tq = 180 * self.torque_sign
            
            # 🛑 VELOCITY GOVERNOR: If moving too fast (>100 RPM), cut torque
            if abs(vel_est) > 100.0: tq = 0
            
            # Only count stall if drive is actually enabled and trying to move
            if self.drive_enabled:
                if abs(pos - self.last_pos) < 10: self.vel_zero_count += 1
                else: self.vel_zero_count = 0
            else:
                self.vel_zero_count = 0 # Reset while waiting for enable
                
            self.last_pos = pos
            # Wait longer (500ms at 1kHz) to confirm stall
            if self.vel_zero_count > 500:
                self.r_limit = pos
                self.sub_state = 1
                self.vel_zero_count = 0
                print(f"  [HW CAL] Positive Limit: {pos}")
            return int(tq)
        
        # sub_state 1: Finding Negative Limit
        elif self.sub_state == 1:
            self.status_msg = "Finding NEGATIVE limit..."
            tq = -180 * self.torque_sign
            
            if abs(vel_est) > 100.0: tq = 0
            
            if self.drive_enabled:
                if abs(pos - self.last_pos) < 10: self.vel_zero_count += 1
                else: self.vel_zero_count = 0
            else:
                self.vel_zero_count = 0
                
            self.last_pos = pos
            if self.vel_zero_count > 500:
                self.l_limit = pos
                self.sub_state = 2
                print(f"  [HW CAL] Negative Limit: {pos}")
            return int(tq)
        
        # sub_state 2: Calculation
        elif self.sub_state == 2:
            revs = abs(self.r_limit - self.l_limit) / float(self.enc_res)
            
            if revs <= 0:
                self.status_msg = "Lead Discovery Failed: No movement detected."
                self.step_idx = 0
                return 0

            # Use user-provided distance to calculate lead
            dist_mm = self.input_val if self.input_val > 0 else 5.0 # Default fallback
            new_lead = (dist_mm / 1000.0) / revs
            
            self.res_val_1 = self.l_limit
            self.res_val_2 = self.r_limit
            self.res_val_3 = revs
            self.res_val_4 = new_lead * 1000.0 # Store mm/rev for UI
            
            # Auto Center Setup
            self.center_pos = (self.l_limit + self.r_limit) / 2.0
            self.sub_state = 3 
            self.status_msg = f"Moving to Center..."
            self.vel_zero_count = 0
            return 0
            
        # sub_state 3: Auto-Center (3-Zone: Push → Crawl → Stop)
        elif self.sub_state == 3:
            err = self.center_pos - pos
            abs_err = abs(err)
            direction = 1.0 if err > 0 else -1.0
            # speed_toward is positive when motor moves toward center
            speed_toward = vel_est * direction

            # ── ZONE 1: DEAD ZONE (< 5000 counts) ──
            # Zero torque. Let friction stop the motor naturally.
            if abs_err < 5000:
                if abs(vel_est) < 3.0:
                    self.vel_zero_count += 1
                if self.vel_zero_count > 200:
                    self.status_msg = f"Re-Centered. Review Calculation."
                    self.sub_state = 4
                return 0  # ALWAYS zero torque in dead zone

            self.vel_zero_count = 0

            # ── ZONE 2: NEAR ZONE (< 50000 counts) ──
            # Crawl at max 15 RPM with only 2% torque
            if abs_err < 50000:
                if speed_toward > 15.0:
                    return 0  # Already fast enough, coast
                return int(20 * direction * self.torque_sign)

            # ── ZONE 3: FAR ZONE (>= 50000 counts) ──
            # Move at max 40 RPM with 5% torque
            if speed_toward > 40.0:
                return 0  # Already fast enough, coast
            return int(50 * direction * self.torque_sign)
            
        # sub_state 4: Review / Waiting for Save
        elif self.sub_state == 4:
             self.hw_done = True
             return 0
             
        return 0

    def _tick_friction(self, pos, vel_est, settings):
        # sub_state 0: Setup Multi-Pass
        if self.sub_state == 0:
            self.samples = [] # We'll store the breakaway torque for each pass
            self.pass_count = 0
            self.sub_state = 1 # STARTING POSITIVE PASSES
            self.test_dir = 1.0
            print("  [HW CAL] Starting Multi-Pass Friction ID (6 samples)...")

        # sub_state 1: Ramp Phase
        if self.sub_state == 1:
            if self.timer == 0:
                self.start_pos = pos
            
            self.timer += 1
            t_perm = self.timer / 15.0 # Slower ramp for precision (0.6 permille/tick)
            
            # Progress tracking
            self.status_msg = f"Friction Pass {self.pass_count+1}/6... {t_perm:.1f} permille"
            
            # Torque command
            tq_cmd = t_perm * self.test_dir * self.torque_sign
            
            # Timeout or Limit
            if t_perm > 600:
                self.status_msg = f"Pass {self.pass_count+1} Failed: No movement at 60% torque."
                self.step_idx = 0
                return 0
                
            # Detect movement (30 counts to catch the very first micro-breakaway)
            if abs(pos - self.start_pos) > 30:
                self.samples.append(t_perm)
                self.pass_count += 1
                
                # Report latest sample to UI
                self.res_val_3 = self.pass_count
                self.res_val_4 = t_perm
                
                print(f"    Pass {self.pass_count}: {t_perm:.1f} permille")
                
                if self.pass_count == 3:
                    self.test_dir = -1.0 # Switch to Negative passes
                    
                if self.pass_count >= 6:
                    self.sub_state = 2 # GO TO CALCULATION
                else:
                    self.sub_state = 4 # RESET/RELAX PHASE
                
                return 0
            
            return int(tq_cmd)

        # sub_state 4: Relax/Reset between passes
        elif self.sub_state == 4:
            # We use timer as a settle counter here
            if self.timer == 0:
                self.timer = 200 # Wait 200ms
            
            self.timer -= 1
            self.status_msg = f"Pass {self.pass_count} Captured. Resetting..."
            
            if self.timer <= 0:
                self.sub_state = 1 # Back to ramping
            return 0

        # sub_state 2: Final Calculation
        elif self.sub_state == 2:
            avg_perm = sum(self.samples) / len(self.samples)
            breakaway_nm = (avg_perm / 1000.0) * self.rated_torque
            
            # Map torque back to force at stick
            lead_m = settings["system"]["screw_lead"]
            eff = settings["system"]["efficiency"]
            force_n = (breakaway_nm * 2.0 * 3.14159 * eff) / lead_m
            
            # Force setting for UI
            self.res_val_1 = breakaway_nm
            self.res_val_2 = force_n
            
            # Crucial: This triggers the UI review card
            self.status_msg = "Multi-Pass Friction Identified."
            self.hw_done = True
            self.sub_state = 3 # REVIEW state
            return 0
            
        return 0

    def _tick_efficiency(self, force_val, vel_est, settings):
        if self.sub_state == 1:
            return 0
            
        self.timer += 1
        target_n = 80.0 # Balanced to be strong but controllable
        new_lead = settings["system"].get("screw_lead", 0.005)
        test_tq_nm = (target_n * new_lead) / (2.0 * math.pi)
        test_perm = (test_tq_nm / self.rated_torque) * 1000.0
        
        dir_name = "LEFT" if (self.torque_sign > 0) else "RIGHT"
        self.status_msg = f"Efficiency: Motor pushing {dir_name}. PUSH BACK! {10 - self.timer//1000}s left"
        self.progress = self.timer / 10000.0
        
        if self.timer > 500: # Wait 0.5s for user to engage
            if abs(force_val) > 5.0:
                self.samples.append(abs(force_val))
        
        if self.timer >= 10000: # 10 second test window
            if self.samples:
                avg_f = sum(self.samples) / len(self.samples)
                # 🎯 FORMULA FIX: Efficiency = Measured (Output) / Commanded (Input)
                new_eff = avg_f / target_n
                new_eff = min(0.95, max(0.3, new_eff))
                self.res_val_1 = new_eff * 100.0
                self.status_msg = "Efficiency Calculated. Press COMMIT to save."
                self.hw_done = True
                self.sub_state = 1
            else:
                self.status_msg = "Efficiency failed (No force detected)"
                self.step_idx = 0
            return 0
            
        # 🛑 SAFETY: Cut torque if moving too fast to prevent slams
        if abs(vel_est) > 30.0:
            return 0
            
        return int(test_perm * self.torque_sign)

    def _tick_inertia(self, pos, vel_est, settings):
        """Super Simple Inertia ID: Pulse from wherever the stick is currently sitting."""
        if self.sub_state == 5:
            return 0
            
        pulse_force_n = 80.0
        new_lead = settings["system"].get("screw_lead", 0.005)
        eff = settings["system"].get("efficiency", 0.8)
        p_nm = (pulse_force_n * new_lead) / (2.0 * math.pi * eff)
        p_perm = (p_nm / self.rated_torque) * 1000.0

        # Initial Setup (Runs only on tick 1)
        if self.timer == 0 and self.sub_state == 0 and not self.samples:
            self.pulse_idx = 0
            self.test_dir = -1.0
            print(f"  [HW CAL] Starting Simple Inertia ID...")

        # --- SUB 0: SETTLE ---
        if self.sub_state == 0:
            dir_str = "NEGATIVE" if self.test_dir < 0 else "POSITIVE"
            self.status_msg = f"Inertia ID: {dir_str} Pulse {self.pulse_idx+1}/2... Hold Center"
            self.timer += 1
            if self.timer > 1000: # Wait 1.0s for user to center/settle
                self.sub_state = 1
                self.timer = 0
            return 0
        
        # --- SUB 1: PULSE ---
        if self.sub_state == 1:
            self.timer += 1
            if self.timer < 10: # Baseline
                self.v0 = vel_est
                return 0
            elif self.timer < 110: # 100ms Pulse
                return int(p_perm * self.test_dir * self.torque_sign)
            else: # Measure
                v1 = vel_est
                v0_ms, v1_ms = (self.v0/60.0)*new_lead, (v1/60.0)*new_lead
                accel = (v1_ms - v0_ms) / 0.1
                fric_n = settings.get("friction", {}).get("coulomb_n", 8.0)
                net_f = pulse_force_n - fric_n
                
                if abs(accel) > 0.001:
                    self.samples.append(net_f / abs(accel))
                    self.res_val_3 = len(self.samples)
                    self.res_val_4 = net_f / abs(accel)
                
                self.pulse_idx += 1
                if self.pulse_idx >= 2:
                    if self.test_dir < 0:
                        self.test_dir = 1.0
                        self.pulse_idx = 0
                        self.sub_state = 0 # Switch to Positive
                    else:
                        # Finished both directions, check for second pass
                        self.pass_count += 1
                        if self.pass_count < 2:
                            self.test_dir = -1.0 # Back to Negative
                            self.pulse_idx = 0
                            self.sub_state = 0
                            print(f"  [HW CAL] Starting Inertia Pass 2/2...")
                        else:
                            self.sub_state = 4 # Done
                else:
                    self.sub_state = 0 # Next pulse same direction
                
                self.timer = 0
                return 0

        # --- SUB 4: FINALIZE ---
        if self.sub_state == 4:
            if self.samples:
                new_mass = sum(self.samples) / len(self.samples)
                self.res_val_1 = new_mass
                self.status_msg = "Inertia ID Complete. Press COMMIT to save."
                self.hw_done = True
                self.sub_state = 5
            else:
                self.status_msg = "Inertia ID Failed (No motion)"
                self.step_idx = 0
            return 0
            
        return 0

    def _tick_gravity(self, pos, settings):
        """Perform a multi-point sweep to map gravity torque vs position."""
        if self.sub_state == 2:
             return 0
             
        if self.sub_state == 0:
             # Get limits from settings or previous calibration
             self.l_limit = settings.get("calibration", {}).get("limit_left", -1000000)
             self.r_limit = settings.get("calibration", {}).get("limit_right", 1000000)
             self.sub_state = 1
             self.timer = 0
             self.samples = []
             self.point_idx = 0
             print(f"  [HW CAL] Gravity Sweep Start: {self.l_limit} to {self.r_limit}")
        
        # We sample 11 points (0%, 10%, ... 100%)
        num_points = 11
        if self.point_idx >= num_points:
            self.res_val_1 = len(self.samples)
            self.status_msg = "Gravity Sweep Complete. Press COMMIT to save."
            self.hw_done = True
            self.sub_state = 2
            return 0
        
        target_ratio = self.point_idx / (num_points - 1.0)
        target_pos = self.l_limit + (self.r_limit - self.l_limit) * target_ratio
        
        self.timer += 1
        self.progress = (self.point_idx + (self.timer/200.0)) / num_points
        self.status_msg = f"Gravity Sweep: Point {self.point_idx}/{num_points-1}..."
        
        # Simple P-controller to move to and hold position
        err = target_pos - pos
        tq_cmd = int(err * 0.05) # Very soft
        tq_cmd = max(-100, min(100, tq_cmd))
        
        # Settle for 1.5s, then sample for 0.5s
        if self.timer > 150 and self.timer <= 200:
             # Sample torque (act_torque should be passed or we use current command as proxy if stalled)
             # Better to use act_torque if available, but for now we'll collect tq_cmd 
             # Actually we need the torque required to *hold* it.
             pass
        
        if self.timer >= 200:
             # Record point
             self.samples.append([round(target_pos, 0), tq_cmd])
             self.point_idx += 1
             self.timer = 0
             
        return tq_cmd

    def update_shared_state(self, shared_state):
        with shared_state.get_lock():
            shared_state.hw_cal_step = self.step_idx
            shared_state.hw_cal_progress = self.progress
            shared_state.hw_cal_val_1 = self.res_val_1
            shared_state.hw_cal_val_2 = self.res_val_2
            shared_state.hw_cal_val_3 = self.res_val_3
            shared_state.hw_cal_val_4 = self.res_val_4
            shared_state.hw_cal_done = self.hw_done
            shared_state.hw_cal_status_msg = self.status_msg.encode('utf-8')[:63]
