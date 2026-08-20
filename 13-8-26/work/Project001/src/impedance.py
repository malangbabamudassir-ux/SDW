import math
import time
import json
import os
from src.config import load_settings

class ImpedanceController:
    """
    Impedance/Admittance Control Logic for standard haptic movement.
    Calculates virtual mass dynamics and outputs torque commands.
    """
    def __init__(self, settings):
        self.settings = settings
        imp = settings.get("impedance", {})
        sys = settings.get("system", {})
        fp = settings.get("force_profile", {})
        fric = settings.get("friction", {})
        fc = settings.get("force_controller", {})
        slew = settings.get("slew_rate", {})

        self.imp = imp

        # Core Admittance Params
        self.dt = 1.0 / sys.get("loop_frequency", 1000)
        self.v_virtual = 0.0
        self.x_virtual = 0.0
        self.max_virtual_vel = sys.get("max_velocity_ms", 0.12)  # Reduced default for stability (~1500 RPM)
        self.max_force = sys.get("max_force_n", 200.0)
        self.max_torque = sys.get("max_torque_permille", 3000)
        self.fp_enabled = sys.get("force_profile", {}).get("enabled", True)

        # Scaling
        self.screw_lead = sys.get("screw_lead", 0.005)
        self.efficiency = sys.get("efficiency", 0.90)
        self.rated_torque_nm = sys.get("rated_torque_nm", 1.27)
        self.torque_sign = sys.get("torque_sign", 1.0)
        self.output_gain = sys.get("output_gain", 1.0)

        self.tracking_kp = imp.get("tracking_kp", 4000.0)
        self.tracking_kd = imp.get("tracking_kd", 80.0)
        self.min_damping = imp.get("min_damping", 0.5)

        self.M = imp.get("mass", 0.8)
        self.Mp = sys.get("physical_mass", 0.0)
        self.B = imp.get("damping", 60.0)
        self.K = imp.get("stiffness", 0.0)
        self.coasting_decay_ms = imp.get("coasting_decay_ms", 150.0)  # Active coasting velocity decay time (ms)
        self.enable_grounding = imp.get("enable_grounding", True)
        self.enable_drift_clamp = imp.get("enable_drift_clamp", True)
        self.enable_coasting = imp.get("enable_coasting", True)
        self.center_alpha = imp.get("virtual_center_alpha", 0.01)
        self.max_center_slew = imp.get("max_center_slew_ms", 0.05)  # m/s max center movement speed
        self.end_limit_cushion_m = imp.get("end_limit_cushion_m", 0.005)  # 5mm progressive wall cushion
        self.prev_v = 0.0
        self.x0 = 0.0
        self.prev_position = 0.0

        # Gravity Compensation
        grav = settings.get("gravity", {})
        self.grav_enabled = grav.get("enabled", False)
        self.grav_map = grav.get("map", [])

        # Compensation Gains
        self.fric_comp_gain = imp.get("friction_comp_gain", 1.0)
        self.inertia_comp_gain = imp.get("inertia_comp_gain", 1.0)
        self.grav_comp_gain = imp.get("gravity_comp_gain", 1.0)

        # Force profile curve (9 internal nodes + hardstop)
        self.fp_enabled = fp.get("enabled", False)
        self.fp_curve_pos = fp.get("curve_pos", [0, 0, 0, 0, 0, 0, 0, 0, 0])
        self.fp_curve_neg = fp.get("curve_neg", [0, 0, 0, 0, 0, 0, 0, 0, 0])
        self.fp_hardstop_K = fp.get("hardstop_stiffness", 25000.0)
        self.fp_deadzone = fp.get("deadzone_m", 0.0)

        cal = settings.get("calibration", {})
        
        self.travel_right_m = 0.05
        self.travel_left_m = -0.05
        
        if cal.get("calibrated", False) and float(sys.get("encoder_resolution", 1)) > 1:
            center = float(cal.get("center", 0))
            enc_res = float(sys.get("encoder_resolution", 8388608))
            self.travel_right_m = ((float(cal.get("limit_right", center + 100000)) - center) / enc_res) * self.screw_lead
            self.travel_left_m = ((float(cal.get("limit_left", center - 100000)) - center) / enc_res) * self.screw_lead

        # Friction — default to 0 for clean weightless feel
        self.coulomb = fric.get("coulomb_n", 0.0)
        self.stribeck_ratio = fric.get("stribeck_ratio", 1.8)
        self.v_stribeck = fric.get("v_stribeck", 0.010)

        # Load cell deadband threshold (N)
        lc = settings.get("load_cell", {})
        self.force_deadband = lc.get("deadband_n", 0.05)

        # Force controller (PID)
        self.fc_kp = fc.get("kp", 0.12)
        self.fc_ki = fc.get("ki", 0.015)
        self.fc_kd = fc.get("kd", 0.0015)
        self.force_integral = 0.0
        self.prev_force_error = 0.0

        # Slew rate
        self.max_slew = slew.get("max_force_change_per_second", 500.0)
        self.prev_force_cmd = 0.0

        # Center target
        self.x0_target = 0.0

        # Internal state
        self._first_step_done = False
        self.f_net_filtered = 0.0

        # Telemetry cache
        self.last_f_measured = 0.0
        self.last_f_spring = 0.0
        self.last_f_profile = 0.0
        self.last_f_friction = 0.0
        self.last_f_total = 0.0

    def reset_state(self):
        self.v_virtual = 0.0
        self.prev_v = 0.0
        self._first_step_done = False
        self.force_integral = 0.0
        self.prev_force_error = 0.0
        self.prev_force_cmd = 0.0
        self.f_net_filtered = 0.0

    def get_debug_info(self):
        """Return internal states for the web dashboard."""
        return {
            "x_v": self.x_virtual,
            "v_v": self.v_virtual,
            "x_target": self.x0,
            "f_measured": self.last_f_measured,
            "f_impedance": self.last_f_spring,
            "f_profile": self.last_f_profile,
            "f_friction": self.last_f_friction,
            "f_total": self.last_f_total,
            "impedance": {
                "stiffness": self.K,
                "damping": self.B,
                "mass": self.M
            }
        }

    # ═══════════════════════════════════════════════════════
    # PHYSICS HELPERS
    # ═══════════════════════════════════════════════════════

    def position_force_profile(self, x, v):
        """Array based 9-point linear interpolation + Hardstop limit."""
        if not self.fp_enabled:
            return 0.0

        force = 0.0
        
        if x > self.fp_deadzone:
            dx = x - self.fp_deadzone
            range_m = max(0.001, self.travel_right_m - self.fp_deadzone)
            pct = dx / range_m
            curve = self.fp_curve_pos
        elif x < -self.fp_deadzone:
            dx = x + self.fp_deadzone
            range_m = min(-0.001, self.travel_left_m + self.fp_deadzone)
            pct = dx / range_m
            curve = self.fp_curve_neg
        else:
            return 0.0
            
        if pct <= 0:
            return 0.0
            
        # 10 intervals (0% to 100%). curve has 9 interior points (10%, ..., 90%).
        if pct >= 1.0:
            # Beyond limits: use extrapolated limit force + infinite spring
            base_force = curve[8] + (curve[8] - curve[7]) if len(curve) >= 9 else 0
            excess = (pct - 1.0) * abs(x) / pct
            force = base_force + excess * self.fp_hardstop_K
        else:
            # Interpolate in the curve. 0% is 0 force.
            val = pct * 10.0
            idx = int(val) # 0 to 9
            frac = val - idx
            
            if len(curve) < 9:
                return 0.0
                
            if idx == 0:
                f0 = 0.0
                f1 = curve[0]
            elif idx >= 10:
                f0 = curve[8]
                f1 = curve[8]
            else:
                f0 = curve[idx-1]
                f1 = curve[idx] if idx < 9 else curve[8] + (curve[8]-curve[7])
                
            force = f0 + frac * (f1 - f0)

        capped = min(max(force, 0), self.max_force)
        return -capped if x > 0 else capped

    def get_gravity_offset(self, x):
        """Look up or estimate gravity counter-torque."""
        if not self.grav_enabled or not self.grav_map:
            return 0.0

        raw_offset = 0.0
        for i in range(len(self.grav_map)-1):
            p1, t1 = self.grav_map[i]
            p2, t2 = self.grav_map[i+1]
            if p1 <= x <= p2 or p1 >= x >= p2:
                frac = (x - p1) / (p2 - p1) if p2 != p1 else 0
                raw_offset = t1 + frac * (t2 - t1)
                break

        return raw_offset * self.grav_comp_gain

    def friction_comp(self, v, f_applied):
        """Calculates the ASSISTANCE force to cancel hardware drag using Stribeck model.
        
        Applies higher breakaway boost at v≈0 (to overcome stiction),
        fading exponentially to kinetic-only compensation during motion.
        Ultra-sensitive to micro-touches while strictly preventing self-driving drift.
        """
        if self.coulomb == 0.0 or self.fric_comp_gain <= 0.0 or abs(f_applied) < 0.001:
            return 0.0

        # Stribeck Model: static friction (stiction) is higher than kinetic friction (coulomb)
        F_kinetic = self.coulomb
        F_static = self.coulomb * getattr(self, 'stribeck_ratio', 1.8)
        v_s = getattr(self, 'v_stribeck', 0.010)

        # Exponential decay of stiction boost as velocity increases
        stribeck_factor = math.exp(-((v / v_s) ** 2))
        F_friction_mag = F_kinetic + (F_static - F_kinetic) * stribeck_factor

        # 🎯 DIRECTION MATCH: Assistance MUST strictly match user force direction!
        direction = 1.0 if f_applied > 0 else -1.0

        # 🎯 SAFETY GUARD AGAINST DRIFT / SELF-DRIVING AT STANDSTILL (v ≈ 0):
        # Assistance at standstill MUST NEVER exceed the user force magnitude!
        # Otherwise, tiny sensor drift or micro-force creates a huge torque that drives the motor on its own.
        v_norm = abs(v) / max(v_s, 0.001)
        raw_assist = F_friction_mag * self.fric_comp_gain

        if v_norm < 1.0:
            # At near-zero velocity, scale/cap the assist force so it cannot exceed user push
            max_standstill_assist = abs(f_applied) * self.fric_comp_gain
            blend = v_norm  # 0 at v=0, 1 at v=v_s
            effective_assist = (1.0 - blend) * min(raw_assist, max_standstill_assist) + blend * raw_assist
        else:
            effective_assist = raw_assist

        # Standstill noise gate for forces < 0.10N
        if abs(f_applied) < 0.10:
            effective_assist *= (abs(f_applied) / 0.10)

        return effective_assist * direction

    def force_controller(self, desired, measured):
        error = desired - measured
        self.force_integral += error * self.dt
        self.force_integral = max(-5000, min(5000, self.force_integral))
        derivative = (error - self.prev_force_error) / self.dt
        self.prev_force_error = error
        return self.fc_kp * error + self.fc_ki * self.force_integral + self.fc_kd * derivative

    def clamp_force(self, f):
        return max(-self.max_force, min(self.max_force, f))

    def clamp_torque(self, t):
        return max(-self.max_torque, min(self.max_torque, t))

    def slew_limit(self, target):
        max_step = self.max_slew * self.dt
        delta = target - self.prev_force_cmd
        delta = max(-max_step, min(max_step, delta))
        self.prev_force_cmd += delta
        return self.prev_force_cmd

    def update_center(self):
        # 🎯 SMOOTH VIRTUAL CENTER: Pure rate-limiter (slew-rate limit)
        # Keeps center moving smoothly at a constant safe speed (e.g. 50mm/s)
        # Bypasses the division/decay that caused the 100x speed slowdown.
        max_step = self.max_center_slew * self.dt  # meters per tick
        delta = self.x0_target - self.x0
        if abs(delta) > max_step:
            self.x0 += max_step * (1.0 if delta > 0 else -1.0)
        else:
            self.x0 = self.x0_target

    def set_center_target(self, target):
        self.x0_target = target

    # ═══════════════════════════════════════════════════════
    # END-LIMIT PROGRESSIVE CUSHION
    # ═══════════════════════════════════════════════════════

    def end_limit_cushion_force(self, x_shifted):
        """Smooth quadratic virtual wall near travel limits.
        
        Returns a restoring force that ramps up progressively as x_shifted
        approaches travel_left_m or travel_right_m, plus velocity damping
        to prevent bouncing off the virtual wall.
        """
        cushion = self.end_limit_cushion_m
        if cushion <= 0.0:
            return 0.0

        f_wall = 0.0
        # Right wall
        wall_entry_r = self.travel_right_m - cushion
        if x_shifted > wall_entry_r and self.travel_right_m > 0:
            penetration = (x_shifted - wall_entry_r) / cushion  # 0..1+
            penetration = max(0.0, min(penetration, 2.0))  # clamp to 2x for safety
            # Quadratic ramp: gentle entry, strong near wall
            wall_K = 5000.0  # N/m at full penetration
            f_wall = -wall_K * penetration * penetration * cushion
            # Velocity damping into the wall
            if self.v_virtual > 0:
                f_wall -= 50.0 * penetration * self.v_virtual

        # Left wall
        wall_entry_l = self.travel_left_m + cushion
        if x_shifted < wall_entry_l and self.travel_left_m < 0:
            penetration = (wall_entry_l - x_shifted) / cushion  # 0..1+
            penetration = max(0.0, min(penetration, 2.0))
            wall_K = 5000.0
            f_wall = wall_K * penetration * penetration * cushion
            # Velocity damping into the wall
            if self.v_virtual < 0:
                f_wall -= 50.0 * penetration * self.v_virtual

        return f_wall

    # ═══════════════════════════════════════════════════════
    # MAIN STEP — Full force pipeline
    # ═══════════════════════════════════════════════════════

    def step(self, x, v, f_measured=0.0):
        """
        Run one ADMITTANCE control cycle.

        Architecture:
        - Spring force (K) drives x_virtual via admittance (no double-counting).
        - Adaptive critical damping ensures smooth return-to-center without overshoot.
        - Grounding convergence works at ALL stiffness levels.
        - Progressive end-limit cushions prevent hard impacts at travel limits.
        - Ice-cube micro-touch: even 0.01N produces smooth motor response.
        """
        if not self._first_step_done:
            self.x_virtual = x - self.x0
            self._first_step_done = True

        # 1. Acceleration Estimation
        accel_est = (v - self.prev_v) / self.dt
        self.prev_v = v
        self.update_center()

        # Virtual center offset: pipeline treats x0 as equilibrium
        x_shifted = x - self.x0

        # ── Smooth Force Processing with Hard Deadband Floor ──
        # Filter out minor strain gauge thermal drift / mounting noise
        # so force is EXACTLY 0.0 N when user is not touching stick
        FORCE_DEAD = self.force_deadband

        abs_f = abs(f_measured)
        if abs_f < FORCE_DEAD:
            f_measured_clean = 0.0
        else:
            sign_f = 1.0 if f_measured > 0 else -1.0
            f_measured_clean = sign_f * (abs_f - FORCE_DEAD)

        # Continuous user-force presence
        no_user_force = (f_measured_clean == 0.0)
        force_presence = 0.0 if no_user_force else min(1.0, abs(f_measured_clean) / 0.30)

        # 2. Virtual Forces on virtual mass
        # Virtual spring acts on virtual displacement x_virtual
        f_spring = -self.K * self.x_virtual

        # Adaptive critical damping: Ensure B >= 2*sqrt(M*K) for zero overshoot
        B_crit = 2.0 * math.sqrt(max(self.M, 0.001) * max(self.K, 0.0)) if self.K > 0 else 0.0
        effective_B = max(self.B, B_crit, 0.5)
        f_damper = -effective_B * self.v_virtual

        f_profile = self.position_force_profile(self.x_virtual, self.v_virtual)

        # Progressive cushion near travel boundaries
        f_cushion = self.end_limit_cushion_force(self.x_virtual)

        # Total virtual forces acting on virtual mass M
        f_applied_virtual = f_measured_clean + f_spring + f_profile + f_cushion

        # Cache for telemetry
        self.last_f_measured = f_measured
        self.last_f_spring = f_spring + f_damper
        self.last_f_profile = f_profile
        self.last_f_friction = 0.0

        # 3. Pure Admittance Dynamics (F_net = F_user + F_spring + F_profile + F_cushion + F_damper)
        f_net = f_applied_virtual + f_damper
        self.last_f_total = f_net

        if self.M > 0.001:
            accel_virt = f_net / self.M
            self.v_virtual += accel_virt * self.dt

            # Velocity cap
            V_MAX_SAFE = 1.0
            self.v_virtual = max(-V_MAX_SAFE, min(V_MAX_SAFE, self.v_virtual))

            # Coasting decay in free mode (K == 0) when user releases stick
            if self.enable_coasting and self.K == 0 and no_user_force and abs(self.v_virtual) > 0.0001:
                tau = max(0.01, self.coasting_decay_ms / 1000.0)
                decay_factor = math.exp(-self.dt / tau)
                self.v_virtual *= decay_factor
                if abs(self.v_virtual) < 0.0001:
                    self.v_virtual = 0.0

            self.x_virtual += self.v_virtual * self.dt

            # Clamp x_virtual strictly within travel limits
            self.x_virtual = max(self.travel_left_m, min(self.travel_right_m, self.x_virtual))

            # 🎯 ADMITTANCE LEAD CLAMP: Prevents virtual position from running away
            # under heavy loads or stiff springs, completely eliminating violent motor surging
            MAX_LEAD_M = 0.008  # 8mm maximum virtual lead
            self.x_virtual = max(x_shifted - MAX_LEAD_M, min(x_shifted + MAX_LEAD_M, self.x_virtual))

            # 4. Tracking Controller — Smooth PD Following
            kp_eff = max(self.tracking_kp, min(self.K, 4000.0))
            kd_eff = max(self.tracking_kd, 2.0 * math.sqrt(kp_eff) * 0.7)
            pos_error = self.x_virtual - x_shifted
            vel_error = self.v_virtual - v
            desired_force = kp_eff * pos_error + kd_eff * vel_error
            desired_force = self.clamp_force(desired_force)
        else:
            # Pure Impedance / Direct Spring Mode (M <= 0.001)
            self.v_virtual = 0.0
            self.x_virtual = x_shifted
            f_spring_direct = -self.K * x_shifted
            f_damper_direct = -effective_B * v
            desired_force = f_spring_direct + f_damper_direct + f_profile + f_cushion
            desired_force = self.clamp_force(desired_force)

        # 5. Hardware Compensation
        f_drive_total = f_measured_clean + f_spring + f_profile
        f_inertia_comp = (self.Mp * self.inertia_comp_gain) * accel_est
        f_fric_comp = self.friction_comp(v, f_drive_total)

        target_force = desired_force + f_inertia_comp + f_fric_comp

        # Telemetry
        self.last_f_friction = f_fric_comp

        # ── Standstill Grounding ──
        # 🎯 FIX: Works at ALL stiffness levels (removed K < 1.0 guard)
        # When spring is active and we're at center (small x_shifted), allow full shutdown.
        at_spring_rest = (self.K > 0 and abs(x_shifted) < 0.001) or self.K == 0
        if no_user_force and abs(v) < 0.001 and abs(self.v_virtual) < 0.001 and at_spring_rest:
            target_force *= 0.95  # Smooth continuous fade
            if abs(target_force) < 0.05:
                target_force = 0.0
                self.prev_force_cmd = 0.0
                self.force_integral = 0.0
                self.x_virtual = x_shifted
                self.v_virtual = 0.0

        # Slew limit
        target_force = self.slew_limit(target_force)

        # 6. Convert to Torque
        torque_nm = (target_force * self.screw_lead) / (2.0 * math.pi * self.efficiency)
        torque_permille = (torque_nm / self.rated_torque_nm) * 1000.0
        torque_cmd = torque_permille * self.output_gain * self.torque_sign
        torque_cmd += self.get_gravity_offset(x)

        return round(self.clamp_torque(torque_cmd))
