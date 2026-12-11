/**
 * balance_state_logic.h
 * 
 * Balance controller state machine and decision logic.
 * This header is included by teensy_balance_cascaded.ino and tested in
 * tests/firmware/test_balance_logic.c without hardware dependencies.
 * 
 * CONSTRAINTS:
 * - Do NOT change tuned values
 * - Do NOT change behavior on the robot
 * - Behavior must be IDENTICAL to what it was inline in the .ino
 */

#ifndef BALANCE_STATE_LOGIC_H
#define BALANCE_STATE_LOGIC_H

#include <stdbool.h>
#include <stdint.h>
#include <math.h>
#include <string.h>
#include <stdlib.h>

// Configuration constants (from firmware - do not change these)
#define SETTINGS_MAGIC 0xC45C4DF1
#define IMU_SETTLE_MS 500
#define MOTOR_ARM_MAX_ERROR_DEG 1.0f
#define MOTOR_ARM_RAMP_MS 750

/**
 * Balance state structure
 * Represents the robot's current state for decision logic
 */
typedef struct {
    // IMU state
    bool imu_working;
    bool imu_data_fresh;
    bool first_imu_data_received;
    unsigned long first_imu_data_time;  // milliseconds
    unsigned long current_time;         // milliseconds
    
    // Angle state
    float roll;              // degrees
    float angle_input;       // filtered angle, degrees
    float angle_setpoint;    // degrees
    
    // Safety state
    bool safety_cutoff_active;
    bool motor_output_enabled;
    unsigned long motor_arm_start_time;  // milliseconds
    
    // Control state
    bool pid_frozen;
} BalanceState;

/**
 * Check if IMU has settled after startup or reset
 */
static inline bool imu_is_settled(const BalanceState* state) {
    return state->imu_data_fresh && 
           state->first_imu_data_received &&
           (state->current_time - state->first_imu_data_time >= IMU_SETTLE_MS);
}

/**
 * Check if robot angle is within balanceable range
 */
static inline bool angle_is_balanceable(float roll_deg) {
    return fabsf(roll_deg) < 25.0f;
}

/**
 * Check if robot is in a balanceable state
 */
static inline bool is_balanceable(const BalanceState* state) {
    return imu_is_settled(state) && angle_is_balanceable(state->roll);
}

/**
 * Determine if safety cutoff should be active
 * Safety cutoff disables motors when robot cannot balance
 */
static inline bool should_safety_cutoff(const BalanceState* state) {
    return !is_balanceable(state);
}

/**
 * Check if PID should be frozen (held in MANUAL mode)
 * PID is frozen when IMU not working or safety cutoff active
 */
static inline bool should_freeze_pid(const BalanceState* state) {
    return !state->imu_working || state->safety_cutoff_active;
}

/**
 * Check if PID should be rearmed (transitioned to AUTOMATIC mode)
 * PID is rearmed when it was frozen and conditions are now good
 */
static inline bool should_rearm_pid(const BalanceState* state) {
    return state->pid_frozen && state->imu_working && 
           state->imu_data_fresh && !state->safety_cutoff_active;
}

/**
 * Motor arming decision logic
 * Returns true if motor arming should be allowed, false if rejected
 */
typedef enum {
    ARM_OK,
    ARM_REJECT_IMU_NOT_WORKING,
    ARM_REJECT_IMU_NOT_SETTLED,
    ARM_REJECT_SAFETY_CUTOFF,
    ARM_REJECT_ANGLE_ERROR
} ArmRejectionReason;

static inline ArmRejectionReason check_motor_arm_allowed(const BalanceState* state) {
    if (!state->imu_working) {
        return ARM_REJECT_IMU_NOT_WORKING;
    }
    
    if (!imu_is_settled(state)) {
        return ARM_REJECT_IMU_NOT_SETTLED;
    }
    
    if (state->safety_cutoff_active) {
        return ARM_REJECT_SAFETY_CUTOFF;
    }
    
    float angle_error = fabsf(state->angle_input - state->angle_setpoint);
    if (angle_error > MOTOR_ARM_MAX_ERROR_DEG) {
        return ARM_REJECT_ANGLE_ERROR;
    }
    
    return ARM_OK;
}

/**
 * Calculate motor arm ramp scale factor
 * Returns scale from 0.0 to 1.0 during the ramp period
 */
static inline float get_motor_arm_ramp_scale(const BalanceState* state) {
    if (state->motor_arm_start_time == 0) {
        return 1.0f;
    }
    
    unsigned long elapsed = state->current_time - state->motor_arm_start_time;
    if (elapsed >= MOTOR_ARM_RAMP_MS) {
        return 1.0f;
    }
    
    float scale = (float)elapsed / (float)MOTOR_ARM_RAMP_MS;
    
    if (scale < 0.0f) scale = 0.0f;
    if (scale > 1.0f) scale = 1.0f;
    
    return scale;
}

/**
 * Determine if motor commands should be sent
 * Returns true if motors should output current, false if forced to zero
 */
static inline bool should_send_motor_commands(const BalanceState* state) {
    return state->imu_working && 
           state->imu_data_fresh && 
           !state->safety_cutoff_active && 
           state->motor_output_enabled;
}

/**
 * Balance state transition structure
 * Tracks state changes for detecting edges (transitions)
 */
typedef struct {
    bool was_not_balanceable;
} BalanceStateTransition;

/**
 * Initialize balance state transition tracker
 */
static inline void init_balance_transition(BalanceStateTransition* transition) {
    transition->was_not_balanceable = true;
}

/**
 * Check if we just transitioned into balanceable state
 * Returns true on the rising edge (not balanceable → balanceable)
 */
static inline bool is_balance_state_rising_edge(
    const BalanceState* state,
    BalanceStateTransition* transition
) {
    bool currently_balanceable = is_balanceable(state);
    bool is_rising_edge = transition->was_not_balanceable && currently_balanceable;
    
    transition->was_not_balanceable = !currently_balanceable;
    
    return is_rising_edge;
}

// ═══════════════════════════════════════════════════════════════════
// SAFETY FAILSAFES (Added for PBI-3 tip-over safety)
// ═══════════════════════════════════════════════════════════════════

/**
 * Command timeout thresholds
 * 
 * If motors armed and no valid motion command within timeout:
 * - Short timeout: drop velocity to zero
 * - Long timeout: disable motor output entirely
 * 
 * Values chosen as multiples of expected Jetson command rate (20 Hz = 50ms):
 * - 250ms = 5× expected rate (tolerate occasional missed packets)
 * - 1000ms = 20× expected rate (obvious link loss)
 */
#define CMD_TIMEOUT_SHORT_MS 250
#define CMD_TIMEOUT_LONG_MS 1000

/**
 * Command timeout state
 */
typedef struct {
    unsigned long last_valid_cmd_ms;    // millis() of last valid motion command
    bool timeout_short_active;          // true when 250ms timeout fired
    bool motion_commands_received;       // true if motion commands sent since arming
} CommandTimeoutState;

/**
 * Initialize command timeout state
 */
static inline void cmd_timeout_init(CommandTimeoutState* state, unsigned long now_ms) {
    state->last_valid_cmd_ms = now_ms;
    state->timeout_short_active = false;
    state->motion_commands_received = false;
}

/**
 * Update command timeout state
 * Call every loop() with current time and motor arm status
 * 
 * Only enforces timeout if motion commands were received since arming.
 * On timeout: zeros velocity/yaw setpoints but keeps balancing (no motor disable).
 * 
 * Returns true if timeout state changed (for logging)
 */
static inline bool cmd_timeout_update(CommandTimeoutState* state, unsigned long now_ms,
                                       bool motors_armed) {
    if (!motors_armed) {
        // Motors disarmed — reset state
        state->timeout_short_active = false;
        state->motion_commands_received = false;
        return false;
    }
    
    // Only enforce timeout if motion source has been active
    if (!state->motion_commands_received) {
        return false;
    }
    
    unsigned long elapsed = now_ms - state->last_valid_cmd_ms;
    bool changed = false;
    
    // 250ms timeout: zero velocity/yaw setpoints (keep balancing)
    bool should_fire = (elapsed >= CMD_TIMEOUT_SHORT_MS);
    if (should_fire != state->timeout_short_active) {
        state->timeout_short_active = should_fire;
        changed = true;
    }
    
    return changed;
}

/**
 * Record valid motion command received
 * Marks motion source as active and resets timeout
 */
static inline void cmd_timeout_record_command(CommandTimeoutState* state, unsigned long now_ms) {
    state->last_valid_cmd_ms = now_ms;
    state->timeout_short_active = false;
    state->motion_commands_received = true;
}

/**
 * Should velocity/yaw setpoints be forced to zero due to timeout?
 */
static inline bool cmd_timeout_should_zero_setpoints(const CommandTimeoutState* state) {
    return state->timeout_short_active;
}

/**
 * Tip-over latch state
 * 
 * Once motors armed and safety cutoff fires (|roll| > 25°), latch stays
 * active until explicit re-arm command. Prevents auto-rearm oscillations.
 */
typedef struct {
    bool latch_active;      // true when tip-over latch fired
} TipOverLatchState;

/**
 * Initialize tip-over latch state
 */
static inline void tipover_latch_init(TipOverLatchState* state) {
    state->latch_active = false;
}

/**
 * Update tip-over latch state
 * Call when safety cutoff state changes
 * 
 * Once motors armed + tipped, latch stays active until explicit clear
 * Returns true if latch state changed (for logging)
 */
static inline bool tipover_latch_update(TipOverLatchState* state,
                                         bool motors_armed,
                                         bool safety_cutoff) {
    // Latch fires when armed AND cutoff active
    if (motors_armed && safety_cutoff && !state->latch_active) {
        state->latch_active = true;
        return true;
    }
    return false;
}

/**
 * Clear tip-over latch
 * Called when user sends explicit re-arm command
 */
static inline void tipover_latch_clear(TipOverLatchState* state) {
    state->latch_active = false;
}

/**
 * Should motor arming be blocked due to tip-over latch?
 */
static inline bool tipover_latch_should_block_arm(const TipOverLatchState* state) {
    return state->latch_active;
}

/**
 * Remote kill state
 * 
 * Emergency stop via PS3 controller button
 */
typedef struct {
    bool kill_active;      // true when kill button pressed
} RemoteKillState;

/**
 * Initialize remote kill state
 */
static inline void remote_kill_init(RemoteKillState* state) {
    state->kill_active = false;
}

/**
 * Update remote kill state from button input
 * Returns true if state changed (for logging)
 */
static inline bool remote_kill_update(RemoteKillState* state, bool button_pressed) {
    if (button_pressed != state->kill_active) {
        state->kill_active = button_pressed;
        return true;
    }
    return false;
}

/**
 * Clear remote kill (called on deliberate motor arm that passes upright checks)
 */
static inline void remote_kill_clear(RemoteKillState* state) {
    state->kill_active = false;
}

/**
 * Should motor output be disabled due to remote kill?
 */
static inline bool remote_kill_should_disable_motors(const RemoteKillState* state) {
    return state->kill_active;
}

// ═══════════════════════════════════════════════════════════════════
// LINE COMMAND PARSER (For #VEL and #KILL commands)
// ═══════════════════════════════════════════════════════════════════

#define LINE_CMD_MAX_LEN 64

typedef enum {
    LINE_CMD_NONE = 0,
    LINE_CMD_VEL,       // #VEL=<vel>,STEER=<steer>
    LINE_CMD_KILL       // #KILL
} LineCommandType;

typedef struct {
    LineCommandType type;
    float vel_mps;
    float steer_rads;
} ParsedLineCommand;

/**
 * Parse a line command from buffer
 * 
 * Supported formats:
 *   #VEL=<vel>,STEER=<steer>  → LINE_CMD_VEL with vel_mps, steer_rads
 *   #KILL                      → LINE_CMD_KILL
 * 
 * Returns parsed command type (LINE_CMD_NONE if unrecognized)
 */
static inline ParsedLineCommand parse_line_command(const char* line) {
    ParsedLineCommand result = {.type = LINE_CMD_NONE, .vel_mps = 0.0f, .steer_rads = 0.0f};
    
    if (line[0] != '#') {
        return result;
    }
    
    // Check for #KILL
    if (strcmp(line, "#KILL") == 0) {
        result.type = LINE_CMD_KILL;
        return result;
    }
    
    // Check for #VEL=<vel>,STEER=<steer>
    if (strncmp(line, "#VEL=", 5) == 0) {
        float vel = 0.0f, steer = 0.0f;
        // Parse: #VEL=<vel>,STEER=<steer>
        const char* vel_start = line + 5;
        char* comma = strchr(vel_start, ',');
        if (comma) {
            vel = atof(vel_start);
            const char* steer_start = strstr(comma, "STEER=");
            if (steer_start) {
                steer = atof(steer_start + 6);
                result.type = LINE_CMD_VEL;
                result.vel_mps = vel;
                result.steer_rads = steer;
            }
        }
    }
    
    return result;
}

#endif // BALANCE_STATE_LOGIC_H
