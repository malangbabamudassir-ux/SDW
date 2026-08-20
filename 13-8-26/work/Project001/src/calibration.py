"""
Position Calibration Engine — Automatic endpoint + center calibration.

Extracted from the original Impedance Control main.py calibration state machine.
This module runs inside the main control loop and manages the full auto sequence:
  State 1: Find RIGHT wall (positive direction)
  State 2: Reverse and find LEFT wall (negative direction)
  State 3: Move to calculated center
  State 4: Done — calibration data saved to position_calibration.json

All calibration parameters are loaded from position_calibration.json at startup.
"""

from src.config import load_calibration, save_calibration


class PositionCalibrator:
    """
    Automatic position calibration state machine.
    Finds both endpoints by driving into walls, then centers.
    """

    def __init__(self, params=None):
        # Load calibration parameters from JSON (or use defaults)
        if params is None:
            params = {}

        self.torque = params.get("torque_permille", 70)
        self.damping = params.get("damping", 2.0)
        self.stall_pos_thresh = params.get("stall_position_threshold", 500)
        self.stall_tq_thresh = params.get("stall_torque_threshold", 60)
        self.stall_confirm = params.get("stall_confirm_cycles", 100)
        self.centering_p = params.get("centering_p_gain", 0.001)
        self.centering_d = params.get("centering_d_gain", 4.0)
        self.settle_dist = params.get("settle_distance", 200000)
        self.settle_vel = params.get("settle_velocity_rpm", 1.0)
        self.settle_hold = params.get("settle_hold_cycles", 500)
        self.min_range = params.get("min_valid_range", 200000)
        self.ramp_cycles = params.get("ramp_cycles", 200)

        # State
        self.state = 0  # 0=idle, 1=right, 2=left, 3=centering, 4=done, -1=error
        self.direction = 1
        self.limit_right = 0
        self.limit_left = 0
        self.center = 0
        self.ramp = 0
        self.stall_counter = 0
        self.last_pos = 0
        self.settle_counter = 0
        self.filt_current = 0.0
        self.status_msg = "Ready"

    def start(self, current_pos):
        """Begin full auto calibration sequence (right wall first)."""
        self.state = 1
        self.direction = 1  # Start moving right
        self.stall_counter = -50  # Grace period for startup
        self.last_pos = current_pos
        self.limit_right = 0
        self.limit_left = 0
        self.center = 0
        self.filt_current = 0.0
        self.ramp = 0
        self.settle_counter = 0
        self.status_msg = "Finding RIGHT wall..."
        print("\n  📐 FULL AUTO POSITION CALIBRATION STARTED")

    def step(self, pos, vel_est, act_torque, sync_counter):
        """
        Run one calibration cycle. Returns torque command (int).
        Must be called every control loop iteration when calibration is active.
        """
        if self.state == 0 or self.state == 4 or self.state == -1:
            return 0

        # Filter current for stall detection
        self.filt_current = 0.05 * act_torque + 0.95 * self.filt_current

        # ─── STATE 1: Find RIGHT wall ───
        if self.state == 1:
            return self._find_wall(pos, vel_est, sync_counter, "RIGHT", 1)

        # ─── STATE 2: Find LEFT wall ───
        elif self.state == 2:
            return self._find_wall(pos, vel_est, sync_counter, "LEFT", -1)

        # ─── STATE 3: Move to center ───
        elif self.state == 3:
            return self._move_to_center(pos, vel_est, sync_counter)

        return 0

    def _find_wall(self, pos, vel_est, sync_counter, wall_name, direction):
        """Common wall-finding logic for both directions."""
        # Ramp up torque gently
        self.ramp = min(self.ramp + 1, self.ramp_cycles)
        ramp_factor = min(self.ramp / float(self.ramp_cycles), 1.0)

        # Base creep torque with damping
        base_torque = int(direction * self.torque * ramp_factor)
        damp_torque = int(vel_est * self.damping)
        user_torque = base_torque - damp_torque

        # Stall detection (every 10 cycles)
        if sync_counter % 10 == 0:
            pd = abs(pos - self.last_pos)
            stalled = pd < self.stall_pos_thresh
            loaded = abs(self.filt_current) > self.stall_tq_thresh

            if stalled and loaded:
                self.stall_counter += 10
            elif not stalled:
                self.stall_counter = max(0, self.stall_counter - 5)

            self.last_pos = pos

        # Wall confirmed?
        if self.stall_counter >= self.stall_confirm:
            if direction > 0:
                self.limit_right = pos
                print(f"\n  📐 RIGHT WALL at {pos}")
                # Now find left wall
                self.direction = -1
                self.state = 2
                self.stall_counter = -100  # Grace for reversal
                self.ramp = 0
                self.last_pos = pos
                self.status_msg = "Finding LEFT wall..."
                print("  Reversing to find LEFT wall...")
            else:
                self.limit_left = pos
                print(f"\n  📐 LEFT WALL at {pos}")

                # Ensure right > left
                if self.limit_right < self.limit_left:
                    self.limit_right, self.limit_left = self.limit_left, self.limit_right

                rng = abs(self.limit_right - self.limit_left)
                if rng < self.min_range:
                    print(f"\n  ❌ CALIBRATION REJECTED: Range too small ({rng})")
                    self.state = -1
                    self.status_msg = "Error: Range too small"
                    return 0

                self.center = (self.limit_right + self.limit_left) // 2
                print(f"\n  📐 BOTH WALLS FOUND | Range: {rng} | Center: {self.center}")
                self.state = 3
                self.settle_counter = 0
                self.status_msg = "Moving to center..."

        if sync_counter % 50 == 0:
            print(f"  [CAL] Finding {wall_name} | Pos:{pos:>8d} | Stall:{self.stall_counter}/{self.stall_confirm} | Tq:{int(self.filt_current)}")

        return max(-2000, min(2000, user_torque))

    def _move_to_center(self, pos, vel_est, sync_counter):
        """Proportional centering with damping."""
        err = self.center - pos

        p_out = err * self.centering_p
        d_out = vel_est * self.centering_d

        user_torque = int(p_out - d_out)
        user_torque = max(-self.torque, min(self.torque, user_torque))

        if sync_counter % 50 == 0:
            print(f"  [CAL] Centering... Dist: {err:>8d} | Vel: {vel_est:.1f} | Tq: {user_torque}")

        # Settle zone
        if abs(err) < self.settle_dist and abs(vel_est) < self.settle_vel:
            self.settle_counter += 1
            user_torque = int(-vel_est * 10.0)  # Pure damping

            if self.settle_counter >= self.settle_hold:
                self.state = 4
                self.status_msg = "DONE! Calibration complete."
                print(f"\n  ✅ CALIBRATION COMPLETE! Center={self.center}")

                # Save to JSON
                cal_data = load_calibration()
                cal_data["calibrated"] = True
                cal_data["limit_right"] = self.limit_right
                cal_data["limit_left"] = self.limit_left
                cal_data["center"] = self.center
                
                travel_range = abs(self.limit_right - self.limit_left)
                cal_data["travel_range"] = travel_range
                
                # Calculate and store safety limits with a default 5% margin
                from src.config import load_settings
                settings = load_settings()
                safety_cfg = settings.get("safety", {})
                margin_pct = safety_cfg.get("safety_margin_pct", 0.05)
                margin = int(travel_range * margin_pct)
                
                cal_data["safety_limit_left"] = self.limit_left + margin
                cal_data["safety_limit_right"] = self.limit_right - margin
                
                save_calibration(cal_data)

                return 0
        else:
            self.settle_counter = 0

        return max(-2000, min(2000, user_torque))

    def update_shared_state(self, shared_state):
        """Push calibration state to shared memory for UI."""
        with shared_state.get_lock():
            shared_state.cal_state = self.state
            shared_state.cal_limit_right = self.limit_right
            shared_state.cal_limit_left = self.limit_left
            shared_state.cal_center = self.center
            shared_state.cal_status_msg = self.status_msg.encode('utf-8')[:63]
