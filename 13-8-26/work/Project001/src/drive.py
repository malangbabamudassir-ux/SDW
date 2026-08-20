import struct
from src import constants

class HCFAX3EDrive:
    def __init__(self):
        self.current_status = 0
        self.current_position = 0
        self.current_torque = 0
        self.current_mode_disp = 0
        self.current_error = 0
        self.current_velocity = 0
        self.last_controlword = 0

    def unpack_inputs(self, raw_bytes):
        """
        Unpack TxPDO based on active mapping configuration.
        """
        cfg = constants.CURRENT_MAPPING
        fmt = cfg['tx_fmt']
        offset = cfg.get('tx_offset', 0)
        
        required_size = struct.calcsize(fmt) + offset
        
        # DEBUG PRINT
        # print(f"DEBUG: Unpack | Len: {len(raw_bytes) if raw_bytes else 0} | Req: {required_size} | Fmt: {fmt} | Offset: {offset}")

        if not raw_bytes or len(raw_bytes) < required_size:
            # Only print if significantly wrong to avoid spam on shut down
            if raw_bytes and len(raw_bytes) > 0:
                 print(f"Buffer Underflow! Len: {len(raw_bytes)} < Req: {required_size}") 
            return 0, 0, 0, 0, 0, 0
            
        try:
            unpacked = struct.unpack_from(fmt, raw_bytes, offset=offset)
            
            mapping_name = cfg.get('name', '')

            # Map unpacked values to standard variables based on known structure
            if mapping_name == 'basic_custom': # Basic: Status, Pos, Mode, Torque (Error NOT in PDO)
                self.current_status = unpacked[0]
                self.current_position = unpacked[1]
                self.current_mode_disp = unpacked[2]
                self.current_torque = unpacked[3]
                self.current_error = 0  # Not mapped in basic_custom PDO
                
            elif mapping_name == 'advanced': 
                # Advanced: Error(H), Stat(H), Mode(b), Pos(i), Vel(i), Tq(h)
                self.current_error = unpacked[0]
                self.current_status = unpacked[1] # Index 1 is Status
                self.current_mode_disp = unpacked[2]
                self.current_position = unpacked[3]
                self.current_torque = unpacked[5]
                
            elif mapping_name == 'max_control':
                # Max: Error(H), Stat(H), Pos(i), Tq(h), Mode(b), FollowErr(i), ProbeSt(H), Probe1(i), Probe2(i), Vel(i), DI(I)
                self.current_error = unpacked[0]
                self.current_status = unpacked[1]
                self.current_position = unpacked[2]
                self.current_torque = unpacked[3]
                self.current_mode_disp = unpacked[4]
                self.current_velocity = unpacked[9]
                
            elif mapping_name == 'mapping_1603':
                # Tx (25 Bytes): Err(H), Stat(H), Mode(b), Pos(i), Vel(i), Tq(h), ProbeSt(H), ProbePos(i), DI(I)
                self.current_error = unpacked[0]
                self.current_status = unpacked[1]
                self.current_mode_disp = unpacked[2]
                self.current_position = unpacked[3]
                # vel = unpacked[4]
                self.current_torque = unpacked[5]
                
            elif mapping_name == 'cst_pure':
                # Tx (12 Bytes): Stat(H), Err(H), Pos(i), Tq(h), Mode(H)
                self.current_status = unpacked[0]
                self.current_error = unpacked[1]
                self.current_position = unpacked[2]
                self.current_torque = unpacked[3]
                self.current_mode_disp = unpacked[4]

            return self.current_status, self.current_position, self.current_mode_disp, self.current_torque, self.current_error, self.current_velocity
        except struct.error as e:
            print(f"Unpack error: {e}")
            return 0, 0, 0, 0, 0, 0

    def pack_outputs(self, controlword, target_position=0, target_torque=0, mode=constants.MODE_CST, target_velocity=0):
        """
        Pack RxPDO based on active mapping configuration.
        """
        cfg = constants.CURRENT_MAPPING
        fmt = cfg['rx_fmt']
        mapping_name = cfg.get('name', '')
        
        # Prepare data tuple based on mapping type
        if mapping_name == 'basic_custom':
            # Rx: Ctrl, Pos, Torque, Mode
            args = (controlword, target_position, target_torque, mode)
            
        elif mapping_name == 'advanced':
            # Rx: Ctrl(H), Mode(b), Tq(h), Pos(i), MaxSpd(I), Probe(H), Vel(i)
            # We map our 4 args to this larger structure, filling defaults for others
            max_spd = constants.LIMIT_VELOCITY_MAX
            probe = 0
            args = (controlword, mode, target_torque, target_position, max_spd, probe, target_velocity)
            
        elif mapping_name == 'max_control':
             # Rx (23 Bytes): Control(H), Pos(i), Vel(i), Tq(h), Mode(b), Probe(H), PosTqLim(H), NegTqLim(H), MaxProfVel(I)
             defaults = cfg.get('defaults', {})
             
             probe = defaults.get('probe', 0)
             pos_tq_lim = defaults.get('pos_tq_lim', 1000)
             neg_tq_lim = defaults.get('neg_tq_lim', 1000)
             max_prof_vel = defaults.get('max_prof_vel', 200000)
             
             # Override defaults if we want (not implemented yet for Limits, but could be passed as args)
             
             args = (controlword, target_position, target_velocity, target_torque, mode, probe, pos_tq_lim, neg_tq_lim, max_prof_vel)
        
        elif mapping_name == 'mapping_1603':
             # Rx (21 Bytes): Ctrl(H), Mode(b), Tq(h), MaxTq(H), Pos(i), MaxSpd(I), Probe(H), Vel(i)
             defaults = cfg.get('defaults', {})
             max_torque = defaults.get('max_torque', 1000)
             max_spd = defaults.get('max_spd', 200000)
             probe = defaults.get('probe', 0)
             
             args = (controlword, mode, target_torque, max_torque, target_position, max_spd, probe, target_velocity)

        elif mapping_name == 'cst_pure':
             # Rx (5 Bytes): Control(H), Mode(b), TargetTorque(h)
             # NO Position, NO Velocity.
             args = (controlword, mode, target_torque)
        
        try:
            packed = struct.pack(fmt, *args)
            self.last_controlword = controlword
            return packed
        except Exception as e:
            print(f"Pack error: {e}")
            return b'\x00' * 9

    def get_next_controlword(self, status, target_torque_req):
        """
        CiA 402 State Machine Logic.
        Determines the appropriate Controlword to traverse to 'Operation Enabled'.
        
        Args:
            status: Current Statusword from drive
            target_torque_req: The torque the user *wants* to send (only sent if active)
            
        Returns:
            (controlword, effective_torque)
        """
        masked_status = status & constants.STATUS_MASK_STATE
        
        # Default safety: 0 torque unless we decide otherwise
        effective_torque = 0
        next_cw = constants.CONTROLWORD_DISABLE_VOLTAGE # Default safe fallback

        # 1. Fault State?
        if (status & constants.STATUS_FAULT):
            # If faulted, try to reset
            next_cw = constants.CONTROLWORD_FAULT_RESET
            # Note: Real logic might need a rising edge (0 -> 0x80), 
            # effectively handled by alternating this with 0 in main loop or logic,
            # but for simple "get next", we request reset.
        
        # 2. Switch On Disabled? -> Request Shutdown (to go to ReadyToSwitchOn)
        elif masked_status == constants.STATUS_SWITCH_ON_DISABLED:
            next_cw = constants.CONTROLWORD_SHUTDOWN

        # 3. Ready To Switch On? -> Request Switch On
        elif masked_status == constants.STATUS_READY_TO_SWITCH_ON:
            next_cw = constants.CONTROLWORD_SWITCH_ON

        # 4. Switched On? -> Request Enable Operation
        elif masked_status == constants.STATUS_SWITCHED_ON:
            next_cw = constants.CONTROLWORD_ENABLE_OP

        # 5. Operation Enabled? -> STAY Enabled and send torque!
        elif masked_status == constants.STATUS_OPERATION_ENABLED:
            next_cw = constants.CONTROLWORD_ENABLE_OP
            effective_torque = target_torque_req

        # 6. Quick Stop?
        elif masked_status == 0x07: # Quick stop active
            next_cw = constants.CONTROLWORD_DISABLE_VOLTAGE

        else:
            # Unknown state, try Shutdown to re-sync
            next_cw = constants.CONTROLWORD_SHUTDOWN

        return next_cw, effective_torque
