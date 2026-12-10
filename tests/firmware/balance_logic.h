/**
 * balance_logic.h
 * 
 * Testable balance controller logic extracted from teensy_balance_cascaded.ino
 * This header contains the core state machine and decision logic without hardware
 * dependencies, allowing it to be tested on a host computer.
 * 
 * CONSTRAINTS FROM USER:
 * - Do NOT change tuned values (gains, SETTINGS_MAGIC, maxCurrent, etc.)
 * - Do NOT change behavior on the robot
 * - Extract ONLY for testing, behavior must be identical
 */

#ifndef BALANCE_LOGIC_H
#define BALANCE_LOGIC_H

#include <stdbool.h>
#include <stdint.h>
#include <math.h>

// Configuration constants (from firmware)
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
 * Sets rejection_reason if rejected (output parameter)
 */
typedef enum {
    ARM_OK,
    ARM_REJECT_IMU_NOT_WORKING,
    ARM_REJECT_IMU_NOT_SETTLED,
    ARM_REJECT_SAFETY_CUTOFF,
    ARM_REJECT_ANGLE_ERROR
} ArmRejectionReason;

static inline ArmRejectionReason check_motor_arm_allowed(const BalanceState* state) {
    // Check IMU working
    if (!state->imu_working) {
        return ARM_REJECT_IMU_NOT_WORKING;
    }
    
    // Check IMU settled
    if (!imu_is_settled(state)) {
        return ARM_REJECT_IMU_NOT_SETTLED;
    }
    
    // Check safety cutoff
    if (state->safety_cutoff_active) {
        return ARM_REJECT_SAFETY_CUTOFF;
    }
    
    // Check angle error (within 1 degree of setpoint)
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
        return 1.0f;  // No ramping
    }
    
    unsigned long elapsed = state->current_time - state->motor_arm_start_time;
    if (elapsed >= MOTOR_ARM_RAMP_MS) {
        return 1.0f;  // Ramp complete
    }
    
    // Linear ramp from 0.0 to 1.0
    float scale = (float)elapsed / (float)MOTOR_ARM_RAMP_MS;
    
    // Clamp to [0.0, 1.0]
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
    
    // Update transition state for next call
    transition->was_not_balanceable = !currently_balanceable;
    
    return is_rising_edge;
}

#endif // BALANCE_LOGIC_H
