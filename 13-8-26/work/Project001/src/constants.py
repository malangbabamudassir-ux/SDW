"""
Constants for HCFA X3E Control Loader
This file serves as the Single Source of Truth for all drive parameters,
PDO offsets, and EtherCAT commands.

Based on extracted knowledge from Resources/Code/constants.py
"""

# ==============================================================================
# CiA 402 Command Codes (Controlword - 0x6040)
# ==============================================================================
CONTROLWORD_SHUTDOWN       = 0x0006  # Transition to Ready to Switch On
CONTROLWORD_SWITCH_ON      = 0x0007  # Transition to Switched On
CONTROLWORD_ENABLE_OP      = 0x000F  # Transition to Operation Enabled
CONTROLWORD_DISABLE_VOLTAGE= 0x0000  # Cut power immediately
CONTROLWORD_QUICK_STOP     = 0x0002  # Emergency stop ramp
CONTROLWORD_FAULT_RESET    = 0x0080  # Clear fault (rising edge)

# ==============================================================================
# CiA 402 Status Masks (Statusword - 0x6041)
# ==============================================================================
# We mask the statusword to ignore "don't care" bits (like bit 4: Voltage Enabled) when checking states
STATUS_MASK_STATE          = 0x006F 

# Expected values after masking:
STATUS_NOT_READY           = 0x0000
STATUS_SWITCH_ON_DISABLED  = 0x0040
STATUS_READY_TO_SWITCH_ON  = 0x0021
STATUS_SWITCHED_ON         = 0x0023
STATUS_OPERATION_ENABLED   = 0x0027
STATUS_FAULT               = 0x0008
STATUS_FAULT_REACTION      = 0x000F

# ==============================================================================
# PDO Configuration (Detailed Presets)
# ==============================================================================

# Mapping Definition Structure:
# 'rx_map': Index for Output Mapping (Master -> Slave)
# 'tx_map': Index for Input Mapping (Slave -> Master)
# 'rx_fmt': Python struct format for packing outputs
# 'tx_fmt': Python struct format for unpacking inputs (Skip padding manually)
# 'tx_offset': Byte offset to start unpacking (Handling padding)

PDO_MAPPINGS = {
    # The default simple mapping (Torque & Position focused)
    # RX: Ctrl(H), Pos(i), Torque(h), Mode(B) -> 9 Bytes (Custom/Simulated)
    # TX: Stat(H), Pos(i), Mode(i), Torque(h) -> 25 Bytes (Verified)
    'basic_custom': {
        'name': 'basic_custom',
        'rx_map_idx': 0x1600, 
        'tx_map_idx': 0x1A00,
        'rx_fmt': '<H i h B',
        # TX: Stat(H), Pos(i), Mode(i), Torque(h) -> 12 Bytes (Verified Working)
        'tx_fmt': '<H i i h',
        'tx_offset': 2,
        'defaults': {
            'mode': 10,  # CST Mode (Kept as requested)
            'target_torque': 0,
            'target_position': 0 
        }
    },

    # The Power User Mapping (RxPDO 0x1601 / TxPDO 0x1A01)
    'advanced': {
        'name': 'advanced',
        'rx_map_idx': 0x1601,
        'tx_map_idx': 0x1A01,
        'rx_fmt': '<H b h i I H i',
        'tx_fmt': '<H H b i i h', 
        'tx_offset': 0,
        'defaults': {
            'mode': 4, # Torque
            'max_spd': 420000000, 
            'probe': 0,
            'target_vel': 0,
            'target_torque': 0
        }
    },

    # MAXIMUM CONTROL MAPPING (RxPDO 0x1604 / TxPDO 0x1A04)
    # This provides the absolute maximum number of controllable and readable parameters.
    # Rx (23 Bytes): Control(H), Pos(i), Vel(i), Tq(h), Mode(b), Probe(H), PosTqLim(H), NegTqLim(H), MaxProfVel(I)
    # Tx (33 Bytes): Error(H), Stat(H), Pos(i), Tq(h), Mode(b), FollowErr(i), ProbeSt(H), Probe1(i), Probe2(i), Vel(i), DI(I)
    'max_control': {
        'name': 'max_control',
        'rx_map_idx': 0x1604,
        'tx_map_idx': 0x1A04,
        # H(2)+i(4)+i(4)+h(2)+b(1)+H(2)+H(2)+H(2)+I(4) = 23 Bytes
        'rx_fmt': '<H i i h b H H H I',
        
        # H(2)+H(2)+i(4)+h(2)+b(1)+i(4)+H(2)+i(4)+i(4)+i(4)+I(4) = 33 Bytes
        'tx_fmt': '<H H i h b i H i i i I',
        'tx_offset': 0,
        'defaults': {
            'mode': 4, # Torque
            'pos_tq_lim': 3000, 
            'neg_tq_lim': 3000, 
            'max_prof_vel': 420000000, 
            'target_vel': 0,
            'probe': 0
        }
    },

    # PRECISE CONTROL MAPPING (RxPDO 0x1603 / TxPDO 0x1A03)
    # Requested by USER. Includes specific Max Torque field.
    # Rx (21 Bytes): Ctrl(H), Mode(b), Tq(h), MaxTq(H), Pos(i), MaxSpd(I), Probe(H), Vel(i)
    # Tx (25 Bytes): Err(H), Stat(H), Mode(b), Pos(i), Vel(i), Tq(h), ProbeSt(H), ProbePos(i), DI(I)
    'mapping_1603': {
        'name': 'mapping_1603',
        'rx_map_idx': 0x1603,
        'tx_map_idx': 0x1A03,
        'rx_fmt': '<H b h H i I H i',
        'tx_fmt': '<H H b i i h H i I',
        'tx_offset': 0,
        'defaults': {
            'mode': 4,
            'max_torque': 1000, # 100%
            'max_spd': 420000000,
            'target_vel': 0,
            'probe': 0,
            'target_torque': 0
        }
    },
    'cst_pure': {
         'name': 'cst_pure',
         # Rx (Outputs to Drive): Control(H), Mode(b), TargetTorque(h)
         'rx_map_idx': 0x1600, # Reuse default slot but change contents
         'tx_map_idx': 0x1A00,
         
         # Note: We will dynamically map these in master.py
         'rx_fmt': '<H b h', # 5 Bytes
         'tx_fmt': '<H H i h B', # Stat(H), Err(H), Pos(i), Tq(h), Mode(B)
         'tx_offset': 0,
         'defaults': {
             'mode': 10
         }
    }
}

# Active Configuration Pointer (Default updated to MAX CONTROL as requested)
CURRENT_MAPPING = PDO_MAPPINGS['max_control']

# Legacy Constants (Updated to match max_control default mapping)
# These are kept for backward compatibility but now use max_control sizes
TXPDO_SIZE = 33 # Max Control TxPDO size
TXPDO_OFFSET_STATUSWORD = 2
TXPDO_UNPACK_FORMAT = '<H i i h'  # Legacy format (basic_custom)
RXPDO_SIZE = 23 # Max Control RxPDO size
RXPDO_PACK_FORMAT = '<H i h B'  # Legacy format (basic_custom)

# ==============================================================================
# Drive Parameters (SDO Indices)
# ==============================================================================
SDO_MODE_OF_OPERATION   = 0x6060
SDO_MODE_DISPLAY        = 0x6061
SDO_MAX_TORQUE          = 0x6072
SDO_TORQUE_SLOPE        = 0x6087
SDO_ERROR_CODE        = 0x603F
SDO_MOTOR_RATED_TORQUE  = 0x6076

# Operation Modes
MODE_PROFILE_POSITION   = 1  # Profile Position Mode
MODE_PROFILE_VELOCITY   = 3  # Profile Velocity Mode
MODE_PROFILE_TORQUE     = 4  # Profile Torque Mode
MODE_HOMING             = 6  # Homing Mode
MODE_CSP                = 8  # Cyclic Sync Position
MODE_CSV                = 9  # Cyclic Sync Velocity
MODE_CST                = 10 # Cyclic Sync Torque
MODE_NO_MODE            = 0

# ==============================================================================
# RxPDO Offsets (Output) - For multi-mode packing
# ==============================================================================
# We can map these dynamically, but based on ESI, standard mapping is:
RXPDO_OFFSET_TARGET_VEL = 6 # Note: Overlaps with Torque in some mappings, but X3E usually has specific mapping.
# WAIT: In our `pdo_mapping_reference.md`, RxPDO was:
# 0-1: Controlword
# 2-5: Target Position (INT32)
# 6-7: Target Torque (INT16)
# 8:   Mode (INT8)
#
# Check ESI Documentation again implicitly: 
# PDO Index 0x1601 (2nd Mapping) often has Vel + Pos + Torque.
# The current constants.py assumes the simple mapping (0x1600 or custom).
# For full multi-mode, we assume the mapping supports Pos(4B), Torque(2B).
# Note: Target Velocity is often at 0x60FF. If it's not in the PDO, we can't control Velocity in real-time easily without remapping.
# Let's check `pdo_mapping_reference.md` again.
# It says: RxPDO 0x1601 has Target Velocity at 0x60FF.
# References:
# RxPDO_SIZE = 9
# RXPDO_OFFSET_CONTROLWORD = 0
# RXPDO_OFFSET_TARGET_POS = 2  (0x607A)
# RXPDO_OFFSET_TARGET_TORQUE = 6 (0x6071)
# RXPDO_OFFSET_MODE = 8 (0x6060)
#
# Issue: Target Velocity (0x60FF) is NOT in the default RxPDO defined in constants.py (only 9 bytes).
# To control Velocity, we must ensure the drive is mapped to include it, 
# OR use Position Mode (which generates velocity internally).
# However, for now, let's define the Constants for the Modes.

# ==============================================================================
# Safety & Limits
# ==============================================================================
# Torque is in 0.1% units of rated torque (1000 = 100%)
LIMIT_TORQUE_MAX        = 1000   # Max commandable torque (0.1% units)
LIMIT_TORQUE_SLOPE      = 10000  # Ramp rate (units/sec)

# Velocity Limits (counts/sec)
LIMIT_VELOCITY_MAX      = 420000000 # Absolute max speed (counts/sec)


# Cycle Timing
CYCLE_TIME_NS           = 10000000 # 10ms in nanoseconds (Balanced for stability)
