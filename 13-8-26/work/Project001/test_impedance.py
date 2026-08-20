import sys
import os
import math

# Add parent path to allow imports
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

from src.impedance import ImpedanceController

def test_impedance_conversion():
    """Verify spring force uses direct K (no 10x multiplier).
    K=1000 N/m at x=0.05m → F = -50N (not -500N like the old 10x code).
    """
    settings = {
        "system": {
            "loop_frequency": 1000,
            "max_torque_permille": 3000,
            "max_force_n": 200.0,
            "rated_torque_nm": 1.27,
            "output_gain": 1.0,
            "screw_lead": 0.005,
            "efficiency": 0.90
        },
        "impedance": {
            "mass": 0.0,       # Pure impedance mode (direct spring)
            "damping": 0.0,
            "stiffness": 1000.0,  # 1000 N/m
            "virtual_center_alpha": 1.0,
            "enable_grounding": False,
            "enable_drift_clamp": False,
            "enable_coasting": False,
            "end_limit_cushion_m": 0.0  # Disable cushions for clean test
        },
        "force_profile": { "enabled": False },
        "detents": { "enabled": False },
        "friction": { "coulomb_n": 0.0, "viscous_coeff": 0.0 },
        "force_controller": { "kp": 0.0, "ki": 0.0, "kd": 0.0 },
        "slew_rate": { "max_force_change_per_second": 500000.0 }
    }

    controller = ImpedanceController(settings)
    
    # x = 0.05m, K = 1000 N/m → F_spring = -1000 * 0.05 = -50 N (direct, no 10x)
    torque_cmd = controller.step(x=0.05, v=0.0, f_measured=0.0)
    
    expected_force = -50.0  # -K * x = -1000 * 0.05
    expected_nm = (expected_force * 0.005) / (2.0 * math.pi * 0.9)
    expected_permille = round((expected_nm / 1.27) * 1000.0)
    
    print(f"Torque Cmd: {torque_cmd}")
    print(f"Expected: {expected_permille}")
    
    assert torque_cmd == expected_permille, f"Mismatch: {torque_cmd} != {expected_permille}"

    print("[OK] Impedance Conversion Test Passed")

def test_virtual_center():
    settings = {
        "system": {"loop_frequency": 1000},
        "impedance": {
            "stiffness": 1000.0,
            "virtual_center_alpha": 1.0,
            "enable_grounding": False,
            "enable_drift_clamp": False,
            "enable_coasting": False,
            "end_limit_cushion_m": 0.0
        },
        "force_profile": { "enabled": False },
        "detents": { "enabled": False },
        "friction": { "coulomb_n": 0.0, "viscous_coeff": 0.0 },
        "slew_rate": {"max_force_change_per_second": 500000.0}
    }
    controller = ImpedanceController(settings)
    
    controller.x0 = 0.02
    controller.x0_target = 0.02
    controller.reset_state()
    torque_cmd = controller.step(x=0.02, v=0.0) # at center, should be 0
    assert torque_cmd == 0, f"Expected 0 torque at center, got {torque_cmd}"
    
    print("[OK] Virtual Center Test Passed")

def test_smooth_friction_breakaway():
    settings = {
        "system": {
            "loop_frequency": 1000,
            "screw_lead": 0.014049,
            "rated_torque_nm": 1.27,
            "efficiency": 0.4
        },
        "impedance": {
            "mass": 1.0,
            "damping": 50.0,
            "stiffness": 0.0,
            "friction_comp_gain": 1.0,
            "tracking_kp": 450.0,
            "tracking_kd": 110.0,
            "end_limit_cushion_m": 0.0
        },
        "friction": { "coulomb_n": 0.35, "viscous_coeff": 0.0 },
        "load_cell": { "deadband_n": 0.02 },
        "slew_rate": { "max_force_change_per_second": 50000.0 }
    }
    controller = ImpedanceController(settings)

    # Test 1: Micro-touch force (0.15N) gives non-zero friction compensation assist
    t_cmd_small = controller.step(x=0.0, v=0.0, f_measured=0.15)
    fric_small = controller.last_f_friction
    assert abs(fric_small) > 0, "Micro-touch 0.15N force should generate friction compensation!"

    # Test 2: Moderate force (0.50N) generates proportionally larger friction assist
    controller2 = ImpedanceController(settings)
    t_cmd_05 = controller2.step(x=0.0, v=0.0, f_measured=0.50)
    fric_large = controller2.last_f_friction
    assert abs(fric_large) > abs(fric_small), f"0.50N friction comp ({fric_large:.4f}) should exceed 0.15N ({fric_small:.4f})!"

    print("[OK] Smooth Friction Breakaway Test Passed")

def test_smooth_centering_return():
    """Verify that with stiffness active, x_virtual returns to 0 smoothly
    without overshoot (adaptive critical damping).
    Simulates displacing to 20mm and releasing — spring + damping should
    bring the virtual mass back to center monotonically.
    """
    settings = {
        "system": {
            "loop_frequency": 1000,
            "screw_lead": 0.014049,
            "rated_torque_nm": 1.27,
            "efficiency": 0.4
        },
        "impedance": {
            "mass": 0.15,       # Light virtual mass
            "damping": 10.0,    # User damping (adaptive will raise this)
            "stiffness": 100.0, # 100 N/m spring
            "tracking_kp": 200.0,
            "tracking_kd": 30.0,
            "enable_grounding": True,
            "enable_drift_clamp": True,
            "enable_coasting": True,
            "end_limit_cushion_m": 0.0
        },
        "force_profile": { "enabled": False },
        "friction": { "coulomb_n": 0.0 },
        "slew_rate": { "max_force_change_per_second": 50000.0 },
        "load_cell": { "deadband_n": 0.03 }
    }
    controller = ImpedanceController(settings)

    # B_crit = 2*sqrt(M*K) = 2*sqrt(0.15*100) = 2*sqrt(15) ≈ 7.75
    # User B=10 > B_crit, so effective_B = max(10, 7.75, 0.5) = 10  (OK, overdamped)
    B_crit = 2.0 * math.sqrt(0.15 * 100.0)
    print(f"  B_crit = {B_crit:.2f}, user B = 10.0, effective_B = {max(10.0, B_crit, 0.5):.2f}")

    # Initialize at 20mm displacement
    controller.step(x=0.020, v=0.0, f_measured=0.0)
    controller.x_virtual = 0.020  # Force displaced state

    # Simulate 500 steps (500ms) of free return with no user force
    # The motor position (x) tracks virtual position; for simulation assume x ≈ x_virtual
    overshoot_detected = False
    prev_abs_x = abs(controller.x_virtual)
    
    for i in range(500):
        x_sim = controller.x_virtual  # Simplified: assume motor tracks perfectly
        controller.step(x=x_sim, v=controller.v_virtual, f_measured=0.0)
        
        current_abs_x = abs(controller.x_virtual)
        # After initial settling (first 10 ticks), position should monotonically decrease
        if i > 10 and current_abs_x > prev_abs_x + 0.0001:
            overshoot_detected = True
            print(f"  ⚠ Overshoot at tick {i}: |x_virtual| went from {prev_abs_x:.6f} to {current_abs_x:.6f}")
            break
        prev_abs_x = current_abs_x

    final_x = controller.x_virtual
    print(f"  Final x_virtual after 500ms: {final_x*1000:.3f} mm (started at 20.000 mm)")
    
    assert not overshoot_detected, "x_virtual overshot center — adaptive damping failed!"
    assert abs(final_x) < 0.005, f"x_virtual should be near center after 500ms, got {final_x*1000:.2f} mm"
    
    print("[OK] Smooth Centering Return Test Passed")

def test_end_limit_cushion():
    """Verify progressive end-limit cushion produces restoring force near travel limits."""
    settings = {
        "system": {
            "loop_frequency": 1000,
            "screw_lead": 0.014049,
            "rated_torque_nm": 1.27,
            "efficiency": 0.4,
            "encoder_resolution": 131072
        },
        "impedance": {
            "mass": 0.0,  # Pure impedance mode
            "damping": 0.0,
            "stiffness": 0.0,
            "enable_grounding": False,
            "enable_drift_clamp": False,
            "end_limit_cushion_m": 0.005  # 5mm cushion
        },
        "force_profile": { "enabled": False },
        "friction": { "coulomb_n": 0.0 },
        "slew_rate": { "max_force_change_per_second": 500000.0 },
        "calibration": {
            "calibrated": True,
            "limit_right": 65536,
            "limit_left": -65536,
            "center": 0
        }
    }
    controller = ImpedanceController(settings)
    
    # Test cushion force at position near the right travel limit
    # travel_right_m = ((65536 - 0) / 131072) * 0.014049 ≈ 0.00702m
    right_limit = controller.travel_right_m
    cushion = controller.end_limit_cushion_m
    
    # Position well inside cushion zone (2mm from wall)
    test_x = right_limit - 0.002
    f_cushion = controller.end_limit_cushion_force(test_x)
    
    print(f"  Travel right: {right_limit*1000:.2f} mm, cushion: {cushion*1000:.1f} mm")
    print(f"  Test position: {test_x*1000:.2f} mm, cushion force: {f_cushion:.2f} N")
    
    # Should produce a negative (restoring) force pushing away from right wall
    assert f_cushion < 0, f"Expected negative cushion force near right wall, got {f_cushion:.4f}"
    
    # Position at center: no cushion force
    f_center = controller.end_limit_cushion_force(0.0)
    assert abs(f_center) < 0.001, f"Expected ~0 cushion force at center, got {f_center:.4f}"
    
    print("[OK] End Limit Cushion Test Passed")

def test_heavy_impedance():
    """Verify high spring stiffness K=10,000 N/m generates high opposing torque."""
    settings = {
        "system": {
            "loop_frequency": 1000,
            "screw_lead": 0.014049,
            "rated_torque_nm": 1.27,
            "efficiency": 0.4,
            "max_force_n": 1000.0,
            "max_torque_permille": 3000
        },
        "impedance": {
            "mass": 50.0,
            "damping": 2000.0,
            "stiffness": 10000.0,
            "tracking_kp": 200.0,
            "tracking_kd": 30.0,
            "enable_grounding": False,
            "enable_drift_clamp": False,
            "enable_coasting": False,
            "end_limit_cushion_m": 0.0
        },
        "force_profile": { "enabled": False },
        "friction": { "coulomb_n": 0.0 },
        "slew_rate": { "max_force_change_per_second": 500000.0 }
    }
    controller = ImpedanceController(settings)
    
    # Step at x = 0.020m (20mm displacement) over 100 steps (100ms) to allow slew rate to ramp
    for _ in range(100):
        torque_cmd = controller.step(x=0.020, v=0.0, f_measured=0.0)
    
    print(f"  Heavy Mode K=10000 at x=20mm after 100ms -> Torque Cmd: {torque_cmd} permille ({torque_cmd/10:.1f}%)")
    
    # 20mm displacement with K=10000 N/m yields strong restoring torque in negative direction
    assert abs(torque_cmd) >= 100, f"Expected strong torque >= 100 permille for K=10000, got {torque_cmd}"
    assert torque_cmd < 0, f"Expected restoring torque to be negative for positive displacement, got {torque_cmd}"
    
    print("[OK] Heavy Impedance Stiffness Test Passed")

def test_no_force_zero_drift():
    """Verify that a small load cell zero offset (-0.1N) at v=0 does NOT generate -23.0 permille negative torque."""
    settings = {
        "system": {
            "loop_frequency": 1000,
            "screw_lead": 0.014049,
            "rated_torque_nm": 1.27,
            "efficiency": 0.4,
            "max_force_n": 1000.0,
            "max_torque_permille": 3000
        },
        "impedance": {
            "mass": 0.15,
            "damping": 10.0,
            "stiffness": 0.0,
            "friction_comp_gain": 0.75,
            "tracking_kp": 200.0,
            "tracking_kd": 30.0,
            "enable_grounding": True
        },
        "friction": { "coulomb_n": 5.0, "stribeck_ratio": 1.4, "v_stribeck": 0.01 },
        "load_cell": { "deadband_n": 0.08 },
        "slew_rate": { "max_force_change_per_second": 50000.0 }
    }
    controller = ImpedanceController(settings)
    
    # Step at x=0.0, v=0.0 with f_measured = -0.1N (typical zero drift offset)
    torque_cmd = controller.step(x=0.0, v=0.0, f_measured=-0.1)
    
    print(f"  Loadcell drift f=-0.1N at v=0.0 -> Torque Cmd: {torque_cmd} permille")
    
    # Torque should be ~0 permille (<= 1 permille), NOT -23.0 permille!
    assert abs(torque_cmd) <= 1, f"Expected zero torque drift (<= 1 permille), got {torque_cmd} permille!"
    
    print("[OK] No Force Zero Drift Test Passed")

if __name__ == "__main__":
    test_impedance_conversion()
    test_virtual_center()
    test_smooth_friction_breakaway()
    test_smooth_centering_return()
    test_end_limit_cushion()
    test_heavy_impedance()
    test_no_force_zero_drift()
    print("\n[OK] ALL TESTS PASSED")
