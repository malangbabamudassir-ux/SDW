import sys
import time
import struct
import pysoem
from src import constants

class EtherCATMaster:
    def __init__(self, ifname):
        self.ifname = ifname
        self._master = pysoem.Master()
        self._master.in_op = False
        self._master.do_check_state = False
        self.slave = None 
        self.slave_count = 0

    def open(self):
        """Open the network interface."""
        try:
            print(f"Opening interface {self.ifname}...")
            self._master.open(self.ifname)
            print("Interface opened successfully.")
            return True
        except Exception as e:
            print(f"Failed to open interface: {e}")
            return False

    def close(self):
        """Close the master."""
        if self._master:
            self._master.close()

    def config_init(self):
        """Initialize configuration and find slaves."""
        self.slave_count = self._master.config_init()
        if self.slave_count > 0:
            print(f"Found {self.slave_count} slave(s).")
            self.slave = self._master.slaves[0]
            print(f"Slave 0: {self.slave.name} (Man ID: {hex(self.slave.man)}, ID: {hex(self.slave.id)})")
            time.sleep(1.0) # 🎯 Added delay AFTER config_init to let state machine settle
            return True
        else:
            print("No slaves found.")
            return False

    def config_dc(self):
        """Configure Distributed Clocks (Force Disable for Stability)."""
        print("  [DC] Explicitly disabling Distributed Clocks...")
        try:
             # Force disable DC loop (0,0) on all slaves
             for slave in self._master.slaves:
                 slave.dc_sync(0, 0)
        except Exception as e:
            print(f"  [DC] Warning during DC disable: {e}")

    # Error Ack flag (bit 4) - some pysoem versions don't expose STATE_ERROR_ACK
    _ERROR_ACK = 0x10

    def _force_preop(self, max_attempts=10):
        """Force the slave into PREOP using per-slave write_state (proven method)."""
        for attempt in range(max_attempts):
            self._master.read_state()
            current_raw = self.slave.state
            current_state = current_raw & 0x0F

            if current_state == pysoem.PREOP_STATE:
                return True

            # If error bit is set, ack it first
            if current_raw & self._ERROR_ACK:
                print(f"  [PREOP] Acking error (raw state 0x{current_raw:02X})...")
                self.slave.state = current_state | self._ERROR_ACK
                self.slave.write_state()
                time.sleep(0.5)

            # Request PREOP (per-slave, not broadcast)
            self.slave.state = pysoem.PREOP_STATE
            self.slave.write_state()
            time.sleep(1.0)  # HCFA X3E needs ~1s to transition

        # Final check
        self._master.read_state()
        return (self.slave.state & 0x0F) == pysoem.PREOP_STATE

    def deep_reset(self):
        """Force clear errors and move slave to PREOP state - PREVENTS 077!"""
        try:
            print("  [DEEP RESET] Clearing hardware errors...")
            
            # Stage 0: Request INIT (clean baseline)
            self.slave.state = pysoem.INIT_STATE
            self.slave.write_state()
            time.sleep(0.5)

            # Stage 1: INIT with Error Ack (clears any latched error)
            self._master.read_state()
            self.slave.state = pysoem.INIT_STATE | self._ERROR_ACK
            self.slave.write_state()
            time.sleep(0.5)
            
            # Verify we're in INIT
            self._master.read_state()
            init_state = self.slave.state & 0x0F
            print(f"  [DEEP RESET] After INIT+ACK: state=0x{self.slave.state:02X}")

            # Stage 2: Transition to PREOP
            print("  [DEEP RESET] Requesting PREOP...")
            self.slave.state = pysoem.PREOP_STATE
            self.slave.write_state()
            time.sleep(1.5)  # HCFA X3E needs time for mailbox init
            
            self._master.read_state()
            current_state = self.slave.state & 0x0F
            
            if current_state != pysoem.PREOP_STATE:
                # Retry with longer wait
                print(f"  [DEEP RESET] First PREOP attempt: 0x{self.slave.state:02X}, retrying...")
                for retry in range(5):
                    self.slave.state = pysoem.PREOP_STATE
                    self.slave.write_state()
                    time.sleep(1.0)
                    self._master.read_state()
                    if (self.slave.state & 0x0F) == pysoem.PREOP_STATE:
                        break
                
                self._master.read_state()
                current_state = self.slave.state & 0x0F
                if current_state != pysoem.PREOP_STATE:
                    print(f"  [DEEP RESET] ❌ Failed to reach PREOP (state=0x{self.slave.state:02X})")
                    try:
                        al = self.slave.al_status
                        print(f"      ↳ AL Status Code: 0x{al:04X}")
                    except: pass
                    return False
            
            print("  [DEEP RESET] ✓ PREOP Stable")

            # Stage 3: Clear CiA402 fault via SDO
            try:
                # Read current error
                error_code = struct.unpack('<H', self.slave.sdo_read(0x603F, 0, 2))[0]
                if error_code != 0:
                    print(f"  [DEEP RESET] Drive Error Code: 0x{error_code:04X} — Clearing...")
                
                # Fault Reset (rising edge on bit 7)
                self.slave.sdo_write(0x6040, 0, struct.pack('<H', 0x0000))
                time.sleep(0.05)
                self.slave.sdo_write(0x6040, 0, struct.pack('<H', 0x0080))
                time.sleep(0.2)
                # Shutdown (Ready to Switch On)
                self.slave.sdo_write(0x6040, 0, struct.pack('<H', 0x0006))
                time.sleep(0.1)
                
                # Verify error cleared
                error_code = struct.unpack('<H', self.slave.sdo_read(0x603F, 0, 2))[0]
                status = struct.unpack('<H', self.slave.sdo_read(0x6041, 0, 2))[0]
                print(f"  [DEEP RESET] After clear: Error=0x{error_code:04X}, Status=0x{status:04X}")
            except Exception as e:
                print(f"  [DEEP RESET] SDO Reset Issue (non-fatal): {e}")
            
            print("  [DEEP RESET] ✅ Complete")
            return True
        except Exception as e:
            print(f"  [DEEP RESET] Error: {e}")
            return False

    def setup_drive_parameters(self):
        """Minimal SDO configuration in PRE-OP."""
        print("Ensuring Drive is in PRE-OP for configuration...")
        
        # Robust PREOP enforcement
        if not self._force_preop(max_attempts=10):
            print("  ❌ Cannot reach PREOP for SDO config!")
            return False
        time.sleep(0.2)
        print(f"  [SDO] Drive in PREOP (state 0x{self.slave.state:02X}). Proceeding...")
        
        print("Configuring Drive Parameters via SDO...")
        try:
            print("  [ HAPTIC LOADER CONFIG v6.1 ]")
            print("  1. Unlocking Drive Permissions...")
            # P07.10 (0x2007:11): User Password (Unlock)
            try: 
                self.slave.sdo_write(0x2007, 11, struct.pack('<H', 0))
                time.sleep(0.05)
            except Exception: 
                try: 
                    self.slave.sdo_write(0x200D, 1, struct.pack('<H', 0))
                    time.sleep(0.05)
                except: pass

            # 2. Set HAPTIC Mode (Profile Torque)
            print("  2. Setting Mode 4 (Profile Torque)...")
            try:
                self.slave.sdo_write(constants.SDO_MODE_OF_OPERATION, 0, struct.pack('b', 4))
                time.sleep(0.1) 
                mode = struct.unpack('b', self.slave.sdo_read(constants.SDO_MODE_OF_OPERATION, 0, 1))[0]
                if mode != 4:
                    print(f"      ⚠️ Mode Mismatch! Read {mode}, expected 4. Retrying...")
                    self.slave.sdo_write(constants.SDO_MODE_OF_OPERATION, 0, struct.pack('b', 4))
                    time.sleep(0.2)
                    mode = struct.unpack('b', self.slave.sdo_read(constants.SDO_MODE_OF_OPERATION, 0, 1))[0]
                
                if mode == 4:
                    print("      ✓ Mode 4 Confirmed.")
                else:
                    print(f"      ❌ Mode set failed (Current: {mode}).")
            except Exception as e:
                print(f"      ❌ Failed to set Mode 4: {e}")

            # Safety torque limits
            try:
                self.slave.sdo_write(constants.SDO_MAX_TORQUE, 0, struct.pack('<H', 1000)) 
                time.sleep(0.02)
                self.slave.sdo_write(0x6087, 0, struct.pack('<I', 2000))
                time.sleep(0.02)
            except: pass

            print("  3. REMOVING TORQUE MODE SPEED LIMITS (0x8400 Prevention)...")
            for idx in [0x2003, 0x200D]:
                for sub, val in [(27, 65535), (28, 65535), (10, 1000), (11, 1000)]:
                    try: 
                        self.slave.sdo_write(idx, sub, struct.pack('<H', val))
                        time.sleep(0.02)
                    except: pass

            print("  4. DISABLING INDUSTRIAL TRIPS...")
            try: self.slave.sdo_write(0x200D, 1, struct.pack('<H', 0x6666))
            except: pass
            
            for idx in [0x200D, 0x2003]:
                for sub, val in [(30, 0), (31, 0), (32, 0), (25, 0), (26, 5000), (27, 0)]:
                    try: self.slave.sdo_write(idx, sub, struct.pack('<H', val))
                    except: pass
            
            # Position Deviation -> MAX
            try: self.slave.sdo_write(0x2000, 19, struct.pack('<I', 2147483647))
            except: pass
            try: self.slave.sdo_write(0x2000, 20, struct.pack('<I', 2147483647))
            except: pass
            try: self.slave.sdo_write(0x6065, 0, struct.pack('<I', 4294967295))
            except: pass

            # 4b. Read Motor Rated Current via SDO (0x6075: Motor Rated Current)
            print("  4b. Reading Motor Rated Current (0x6075)...")
            try:
                # Standard CiA402: 0x6075 is Unsigned32 (4 bytes) in mA
                rated_current_data = self.slave.sdo_read(0x6075, 0, 4)
                self.rated_current_ma = struct.unpack('<I', rated_current_data)[0]
                print(f"      ✓ Motor Rated Current: {self.rated_current_ma} mA")
            except Exception:
                try:
                    # Some drives implement it as Unsigned16 (2 bytes)
                    rated_current_data = self.slave.sdo_read(0x6075, 0, 2)
                    self.rated_current_ma = struct.unpack('<H', rated_current_data)[0]
                    print(f"      ✓ Motor Rated Current (2-byte): {self.rated_current_ma} mA")
                except:
                    self.rated_current_ma = 4600  # Default fallback 4.6A
                    print(f"      ⚠️ Failed to read 0x6075. Using fallback: {self.rated_current_ma} mA")

            # Watchdog settings
            print("  5. Configuring EtherCAT Watchdog Tolerance...")
            try:
                # 0x2006:47 - User Watchdog (increased to 20s for maximum persistence)
                self.slave.sdo_write(0x2006, 47, struct.pack('<H', 20000)) 
                # Disable SM Watchdog (prevent 0x1b trips)
                self.slave.sdo_write(0x10f1, 2, struct.pack('<I', 0)) 
                print("      ✓ Watchdog tolerance increased to 20s (SM Watchdog Disabled)")
            except: pass

            print("  ✅ Drive Configuration Sequence Complete.\n")
            return True
        except Exception as e:
            print(f"  ⚠ Haptic Config encountered non-fatal issues: {e}")
            return True



    def configure_mapping(self, mapping_name='max_control'):
        """Apply PDO mapping in PRE-OP."""
        if mapping_name not in constants.PDO_MAPPINGS:
            print(f"Unknown mapping: {mapping_name}")
            return False
            
        cfg = constants.PDO_MAPPINGS[mapping_name]
        try:
            print(f"Applying PDO Mapping: {mapping_name}...")
            
            # 0. Ensure PREOP (required for PDO mapping)
            self._master.read_state()
            current_state = self.slave.state & 0x0F
            if current_state != pysoem.PREOP_STATE:
                print(f"  [PDO] ⚠️ Drive not in PREOP (State: 0x{current_state:02X}). Forcing...")
                if not self._force_preop(max_attempts=10):
                    print("  [PDO] ❌ Fatal: Drive still not in PREOP. Aborting PDO mapping.")
                    return False
                print(f"  [PDO] ✓ PREOP reached.")

            # 1. Clear Sync Managers
            try:
                self.slave.sdo_write(0x1C12, 0, struct.pack('B', 0))
                self.slave.sdo_write(0x1C13, 0, struct.pack('B', 0))
            except Exception as e:
                print(f"  [PDO] Warning during clear: {e}")
            
            # 2. Assign RxPDO
            self.slave.sdo_write(0x1C12, 1, struct.pack('<H', cfg['rx_map_idx']))
            self.slave.sdo_write(0x1C12, 0, struct.pack('B', 1))
            
            # 3. Assign TxPDO
            self.slave.sdo_write(0x1C13, 1, struct.pack('<H', cfg['tx_map_idx']))
            self.slave.sdo_write(0x1C13, 0, struct.pack('B', 1))
            
            # 4. Configure Sync Managers - Free Run (HCFA X3E rejects SM-Synchronous)
            # Error 077 prevention relies on the 20s watchdog SDO (0x2006:47)
            for sm_idx in [0x1C32, 0x1C33]:
                try:
                    self.slave.sdo_write(sm_idx, 1, struct.pack('<H', 0)) # Free Run
                    time.sleep(0.01)
                except Exception as e:
                    pass  # Non-critical, drive may not support this register

            constants.CURRENT_MAPPING = cfg
            return True
        except Exception as e:
            import traceback
            error_details = traceback.format_exc().splitlines()[-1]
            print(f"  ❌ PDO Mapping failed: {error_details}")
            return False

    def map_pdo(self):
        """Map PDOs to process data buffer."""
        print("Mapping PDOs...")
        map_size = self._master.config_map()
        if map_size > 0:
            print(f"  PDO mapping successful. Size: {map_size} bytes")
            actual_rx = len(self.slave.output) if self.slave.output else 0
            actual_tx = len(self.slave.input) if self.slave.input else 0
            print(f"  Shared Buffers: Rx={actual_rx}, Tx={actual_tx}")
            return True
        else:
            print("  ❌ PDO mapping failed (config_map returned 0)")
            return False

    def transition_to_safeop(self):
        print("Transitioning to SAFEOP...")
        self._master.state = pysoem.SAFEOP_STATE
        self._master.write_state()
        
        for attempt in range(60):
            self._master.read_state()
            raw_state = self.slave.state
            state = raw_state & 0x0F
            
            if state == pysoem.SAFEOP_STATE:
                print(f"Reached SAFEOP. (raw: 0x{raw_state:02X})")
                return True
            
            # If error bit is set, ack it and re-request SAFEOP
            if raw_state & self._ERROR_ACK:
                self.slave.state = pysoem.SAFEOP_STATE | self._ERROR_ACK
                self.slave.write_state()
            
            time.sleep(0.05)
        
        print(f"Failed to reach SAFEOP. State: {hex(self.slave.state)}")
        return False

    def transition_to_op(self):
        """
        Critical Transition to OP with BURSTABLE Packet Transmission.
        Avoids time.sleep() to prevent Watchdog timeouts (Error 077).
        """
        print("Transitioning to OP...")
        
        out_size = len(self.slave.output) if self.slave.output else 0
        if out_size >= 2:
            payload = struct.pack('<H', 0x0006) + b'\x00' * (out_size - 2)
        else:
            payload = b'\x00' * out_size

        self.slave.output = payload
        
        print("  Starting BURST PDO stream (2ms cycle) to prime Watchdog...")
        for i in range(200):
            self._master.send_processdata()
            self._master.receive_processdata(timeout=1000)
            t = time.perf_counter() + 0.002
            while time.perf_counter() < t:
                pass
        
        print("  Requesting OP State...")
        self._master.state = pysoem.OP_STATE
        self._master.write_state()
        
        print("  Sending Keep-Alive packets while waiting for OP...")
        
        start_time = time.time()
        loops = 0
        while time.time() - start_time < 5.0:
             self._master.send_processdata()
             wkc = self._master.receive_processdata(timeout=1000)
             
             if loops % 100 == 0:
                 self._master.read_state()
                 if self.slave.state == pysoem.OP_STATE:
                     print(f"  ✓ Reached OP state! Final WKC: {wkc}")
                     return True
                 
                 if self.slave.al_status != 0 and self.slave.al_status != 0x0012:
                     print(f"  ⚠ AL Status detected: {hex(self.slave.al_status)}")
             
             t = time.perf_counter() + 0.002
             while time.perf_counter() < t: pass
             loops += 1
             
        print(f"Failed to reach OP. Slave State: {hex(self.slave.state)}, AL Status: {hex(self.slave.al_status)}")
        return False

    def transition_to_preop(self):
        """Transition from SAFEOP to PREOP."""
        print("Transitioning to PREOP...")
        self._master.state = pysoem.PREOP_STATE
        self._master.write_state()
        
        for _ in range(40):
            self._master.read_state()
            if self.slave.state == pysoem.PREOP_STATE:
                print("Reached PREOP.")
                return True
            time.sleep(0.05)
        print(f"Failed to reach PREOP. State: {hex(self.slave.state)}")
        return False

    def shutdown(self):
        """Safe shutdown sequence: OP -> SAFEOP -> PREOP -> INIT."""
        print("\n[Safe Shutdown] Initiating sequence...")
        
        if self.slave and self.slave.state == pysoem.OP_STATE:
            print("[Safe Shutdown] Moving to SAFEOP (Keeping Alive)...")
            self._master.state = pysoem.SAFEOP_STATE
            self._master.write_state()
            for _ in range(20):
                self._master.send_processdata()
                self._master.receive_processdata(timeout=1000)
                time.sleep(0.01)
                self._master.read_state()
                if self.slave.state == pysoem.SAFEOP_STATE: break
            
        if self.slave and self.slave.state == pysoem.SAFEOP_STATE:
             print("[Safe Shutdown] Moving to PREOP...")
             self.transition_to_preop()
            
        print("[Safe Shutdown] Closing connection (INIT)...")
        self.close()

    def send_process_data(self):
        self._master.send_processdata()

    def receive_process_data(self, timeout=2000):
        """Receive data with a 2ms default timeout (prevents cycle drift)"""
        return self._master.receive_processdata(timeout=timeout)
