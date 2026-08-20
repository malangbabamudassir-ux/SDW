import time
import math
import threading
import json
import os
from src.config import load_settings


class ForceInputMode:
    VIRTUAL = 0
    ADS1263 = 2     # High Precision SPI ADC

class ForceInputManager:
    """
    Manages the Force Input (F_ext) for the Impedance Controller using ADS1263.
    """
    def __init__(self):
        settings = load_settings()
        self.mode = ForceInputMode.VIRTUAL

        
        # --- Virtual Force Gen ---
        self.virtual_force = 0.0
        self.wave_enabled = False
        self.wave_amp = 0.0
        self.wave_freq = 1.0
        self.start_time = time.perf_counter()

        # --- Hardware ---
        self._ads1263 = None
        self._reader_thread = None
        self._reader_running = False
        self.raw_force = 0.0
        self.offset = 0.0

        # Load scale from settings
        lc_cfg = settings.get("load_cell", {})
        self.scale = lc_cfg.get("scale", 1.353e-06)
        self.deadband_n = lc_cfg.get("deadband_n", 0.0)  # Default 0: let impedance layer handle deadband
        self.invert_lc = lc_cfg.get("invert", False)
        
        self.filtered_force = 0.0   
        self.filter_alpha = 0.85  # 🎯 ULTRA-LOW-LAG for Frictionless response
        
        self.is_calibrated = True 
        self.capacity_kg = 200.0
        self.capacity_n = self.capacity_kg * 9.81  
        
        # Stats
        self.lc_read_count = 0
        self.lc_error_count = 0
        self.lc_read_rate = 0.0  
        self._lc_rate_counter = 0
        self._lc_rate_time = time.perf_counter()
        
        # Async Calibration State
        self._cal_state = 0  # 0=Idle, 1=Tare, 2=Calibrate
        self._cal_buffer = []
        self._cal_target_kg = 0.0
        
        # Simulation Mode
        self.simulation_mode = False
        self._sim_t = 0.0
        self._sim_baseline = 1000000.0
        self._last_motor_pos = 0  
        
        # Startup Settling
        self._first_reading_done = False
        self._startup_settle_count = 0    
        self._startup_settle_samples = 2400  # 2 seconds at 1200Hz for precise tare
        self._startup_settle_buffer = []  
        
        # Multi-Point Calibration Wizard
        self.cal_points = []  
        self.cal_wizard_active = False
        self.cal_wizard_step = 0 
        
        self.load_calibration()
        
    def init_ads1263(self, gain=32, rate=1200):
        """Initialize the ADS1263 high-precision ADC."""
        try:
            from src.ads1263_lib import ADS1263
            self._ads1263 = ADS1263()
            if self._ads1263.init_adc1(gain=gain, rate=rate):
                self.mode = ForceInputMode.ADS1263
                self.simulation_mode = False
                self._first_reading_done = False
                
                # Start reader thread
                self._start_reader_thread()
                print("  [FORCE INPUT] ✅ ADS1263 Initialized successfully (HX711 Removed).")
                return True
            else:
                print("  [FORCE INPUT] ❌ ADS1263 Initialization failed.")
                return False
        except Exception as e:
            print(f"  [FORCE INPUT] ❌ Critical Error during ADS1263 Initialization: {e}")
            return False

    def _start_reader_thread(self):
        if self._reader_thread and self._reader_thread.is_alive():
            return
        self._reader_running = True
        self._reader_thread = threading.Thread(target=self._reader_loop, daemon=True)
        self._reader_thread.start()
        print("  [FORCE INPUT] ADS1263 reader thread started (1200Hz)")

    def _reader_loop(self):
        import random
        import math
        
        # 🎯 FIX: Increased from 7 to 15 to reject motor EMI buzz
        median_buffer = []
        MEDIAN_WINDOW = 3 # 🎯 ULTRA-LOW-LAG
        
        while self._reader_running:
            try:
                raw = None
                if self.simulation_mode:
                    self._sim_t += 0.05 
                    raw = self._sim_baseline + random.randint(-5, 5) + 10 * math.sin(self._sim_t * 0.2)
                    time.sleep(0.05) 
                else:
                    if self.mode == ForceInputMode.ADS1263:
                        raw = self._ads1263.read_adc1()
                
                if raw is not None:
                    self.raw_force = float(raw)
                    self.lc_read_count += 1
                    self._lc_rate_counter += 1
                    
                    now_rate = time.perf_counter()
                    elapsed_rate = now_rate - self._lc_rate_time
                    if elapsed_rate >= 1.0:
                        self.lc_read_rate = self._lc_rate_counter / elapsed_rate
                        self._lc_rate_counter = 0
                        self._lc_rate_time = now_rate
                    
                    # Reject absolute garbage near 32-bit limits
                    abs_raw = abs(raw)
                    if abs_raw >= 2140000000.0:
                         self.lc_error_count += 1
                         continue
                    
                    # Store for debug display
                    self.raw_force = float(raw)
                    
                    # STARTUP AUTO-TARE
                    if not self._first_reading_done:
                        self._startup_settle_buffer.append(self.raw_force)
                        self._startup_settle_count += 1
                        
                        if self._startup_settle_count >= self._startup_settle_samples:
                            sorted_buf = sorted(self._startup_settle_buffer)
                            mid = len(sorted_buf) // 2
                            self.offset = sorted_buf[mid]
                            self._first_reading_done = True
                            print(f"  [FORCE INPUT] ✅ Auto-Tare complete. Offset: {self.offset:.0f}")
                        else:
                            self.filtered_force = 0.0
                            continue
                            
                    # ASYNC MANUAL TARE & CALIBRATION
                    if self._cal_state > 0:
                        self._cal_buffer.append(self.raw_force)
                        
                        # 🎯 FIX: Increased to 300 samples (0.25s at 1200Hz) for ultra-stable median baseline
                        if len(self._cal_buffer) >= 300:
                            sorted_cal = sorted(self._cal_buffer)
                            mid = len(sorted_cal) // 2
                            median_val = sorted_cal[mid]
                            
                            if self._cal_state == 1:
                                self.offset = median_val
                                self.filtered_force = 0.0
                                print(f"  [FORCE INPUT] ✅ TARE complete! Offset: {self.offset:.0f}")
                            
                            elif self._cal_state == 2:
                                delta = median_val - self.offset
                                if abs(delta) < 10000:
                                    print(f"  [FORCE INPUT] ❌ Calibration failed! Delta too small ({delta:.0f} counts). Did you hang the weight?")
                                else:
                                    known_weight_n = self._cal_target_kg * 9.81
                                    self.scale = known_weight_n / delta
                                    self.calibration_known_weight_n = known_weight_n
                                    self.is_calibrated = True
                                    print(f"  [FORCE INPUT] ✅ Calibration complete! Scale: {self.scale:.8f}")
                                    self.save_calibration()
                            
                            self._cal_state = 0
                            self._cal_buffer = []
                        else:
                            self.filtered_force = 0.0
                            continue
                    
                    # 🎯 FIX: Median filter on RAW COUNTS (before scaling)
                    # This kills EMI spikes BEFORE they get amplified by the scale factor
                    # STRICT FILTER: Discard blatantly corrupted SPI readings (e.g., exactly 0 or way out of reasonable bounds)
                    # Only reject readings that are exactly 0 (SPI bus error)
                    if self.raw_force == 0.0:
                        self.lc_error_count += 1
                        continue
                        
                    median_buffer.append(self.raw_force)
                    if len(median_buffer) > MEDIAN_WINDOW:
                        median_buffer.pop(0)
                    
                    if len(median_buffer) >= 3:
                        sorted_raw = sorted(median_buffer)
                        clean_raw = sorted_raw[len(sorted_raw) // 2]
                    else:
                        clean_raw = self.raw_force
                    
                    # NOW apply calibration to the CLEAN raw value
                    measured_n = (clean_raw - self.offset) * self.scale
                    if self.invert_lc:
                        measured_n = -measured_n
                    
                    # 🎯 NOISE DEADBAND FLOOR:
                    # Filter out minor strain-gauge thermal drift / mounting noise
                    # so dashboard reads exactly 0.0 N when user is not touching stick.
                    deadband = self.deadband_n
                    if deadband > 0.0 and abs(measured_n) < deadband:
                        clean_measured_n = 0.0
                    elif deadband > 0.0:
                        sign_m = 1.0 if measured_n > 0 else -1.0
                        clean_measured_n = sign_m * (abs(measured_n) - deadband)
                    else:
                        clean_measured_n = measured_n
                    
                    self.filtered_force = (self.filter_alpha * clean_measured_n) + \
                                          ((1.0 - self.filter_alpha) * self.filtered_force)
                else:
                    self.lc_error_count += 1
                
            except Exception as e:
                self.lc_error_count += 1
                time.sleep(0.01)

    def stop_load_cell(self):
        self._reader_running = False
        if self._reader_thread:
            self._reader_thread.join(timeout=2.0)
        if self._ads1263:
            self._ads1263.cleanup()

    def set_mode(self, mode):
        if mode in [ForceInputMode.VIRTUAL, ForceInputMode.ADS1263]:
            self.mode = mode
            if mode == ForceInputMode.ADS1263:
                self._first_reading_done = False
                self._startup_settle_count = 0
                self._startup_settle_buffer = []
                self.filtered_force = 0.0

    def process_input(self, dt, motor_pos):
        self._last_motor_pos = motor_pos

    def start_tare(self):
        if self.mode == ForceInputMode.VIRTUAL:
            return
        self._cal_buffer = []
        self._cal_state = 1
        print("  [FORCE INPUT] Starting Async Tare...")

    def start_calibration(self, weight_kg):
        self._cal_buffer = []
        self._cal_target_kg = weight_kg
        self._cal_state = 2
        print(f"  [FORCE INPUT] Starting Async Calibration ({weight_kg}kg)...")

    def set_scaling(self, scale):
        self.scale = scale

    def set_filter(self, alpha):
        self.filter_alpha = max(0.001, min(1.0, alpha))

    def set_deadband(self, deadband_n):
        self.deadband_n = max(0.0, deadband_n)

    def set_virtual_force(self, force):
        self.virtual_force = force
        self.wave_enabled = False

    def start_sine_wave(self, amplitude, frequency):
        self.wave_enabled = True
        self.wave_amp = amplitude
        self.wave_freq = frequency
        self.start_time = time.perf_counter()

    def get_force(self):
        if self.mode == ForceInputMode.ADS1263:
            return self.filtered_force
        else:
            if self.wave_enabled:
                t = time.perf_counter() - self.start_time
                return self.wave_amp * math.sin(2 * math.pi * self.wave_freq * t)
            return self.virtual_force

    def get_raw_force(self):
        return self.raw_force

    def get_force_kg(self):
        return self.get_force() / 9.81

    def get_stats(self):
        return {
            'mode': 'ADS1263' if self.mode == 2 else 'VIRTUAL',
            'force_n': round(self.get_force(), 2),
            'force_kg': round(self.get_force() / 9.81, 2),
            'raw': round(self.raw_force, 0),
            'offset': round(self.offset, 0),
            'scale': self.scale,
            'calibrated': self.is_calibrated,
            'read_rate': round(self.lc_read_rate, 1),
            'read_count': self.lc_read_count,
            'error_count': self.lc_error_count,
            'filter_alpha': self.filter_alpha,
            'deadband_n': self.deadband_n,
        }

    def save_calibration(self):
        try:
            data = {
                "scale": self.scale,
                "is_calibrated": self.is_calibrated,
                "timestamp": time.time()
            }
            with open("calibration_ads1263.json", "w") as f:
                json.dump(data, f, indent=4)
        except Exception as e:
            pass

    def load_calibration(self):
        try:
            if os.path.exists("calibration_ads1263.json"):
                with open("calibration_ads1263.json", "r") as f:
                    data = json.load(f)
                    loaded_scale = data.get("scale", self.scale)
                    if abs(loaded_scale) > 0.0005:
                        print(f"  [FORCE INPUT] ⚠️ Loaded scale ({loaded_scale}) is absurdly high (likely from a bad calibration). Ignoring!")
                    elif abs(loaded_scale) < 1e-07:
                        print(f"  [FORCE INPUT] ⚠️ Loaded scale ({loaded_scale}) is absurdly low (likely from a bad calibration). Ignoring!")
                    else:
                        self.scale = loaded_scale
                        self.is_calibrated = data.get("is_calibrated", False)
        except Exception:
            pass

def run_force_process(shared_state, gain=32, rate=1200):
    """
    Entry point for the dedicated Force Input Process.
    Runs on a separate CPU core to avoid GIL contention with the motor loop.
    """
    import signal
    import sys
    
    # 🎯 FORCE INPUT MANAGER
    manager = ForceInputManager()
    
    # Handle graceful exit
    def exit_handler(sig, frame):
        print("\n  [FORCE PROCESS] Shutting down...")
        manager._reader_running = False
        sys.exit(0)
    
    signal.signal(signal.SIGINT, exit_handler)
    
    print(f"\n  [FORCE PROCESS] Starting dedicated ADS1263 process (Gain={gain}, Rate={rate}Hz)...")
    
    # Initialize hardware (this will start the internal reader thread, which is fine within this process)
    if manager.init_ads1263(gain=gain, rate=rate):
        print("  [FORCE PROCESS] Hardware online. Synchronizing with Shared Memory...")
        with shared_state.get_lock():
            shared_state.lc_mode = 2
        
        while True:
            # Sync local manager state to shared memory
            with shared_state.get_lock():
                shared_state.force_val = manager.filtered_force
                shared_state.force_raw = manager.raw_force
                shared_state.force_kg = manager.filtered_force / 9.81
                shared_state.lc_read_rate = manager.lc_read_rate
                shared_state.lc_calibrated = 1 if manager.is_calibrated else 0
                shared_state.lc_mode = 2 # Keep it locked to 2
                
                # Dynamic update of settings from shared memory
                manager.deadband_n = shared_state.tune_force_deadband
                manager.invert_lc = bool(shared_state.tune_invert_lc)
                
                # Check for commands from shared memory
                if shared_state.cmd_tare:
                    shared_state.cmd_tare = 0
                    manager.start_tare()
                
                if shared_state.cmd_calibrate:
                    shared_state.cmd_calibrate = 0
                    manager.start_calibration(shared_state.calibrate_weight_kg)
                
            # Yield CPU slightly to avoid 100% core usage if manager doesn't block
            time.sleep(0.001) 
    else:
        print("  [FORCE PROCESS] ❌ Hardware initialization failed. Exiting.")
        with shared_state.get_lock():
            shared_state.lc_mode = 0 # Fallback to Virtual in main
