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
// SAFETY CONTAINMENT: FAULT LATCHES, TIP-OVER LATCH, STOP RETRIES
// ═══════════════════════════════════════════════════════════════════

#define MOTOR_STOP_RETRY_COUNT 3
#define IMU_DATA_TIMEOUT_MS_LIMIT 100UL
#define LOOP_STALL_THRESHOLD_MS 50UL

typedef uint32_t FaultReasonMask;
enum {
    FAULT_NONE               = 0u,
    FAULT_TIPOVER            = (1u << 0),
    FAULT_IMU_STALE_RV       = (1u << 1),
    FAULT_IMU_STALE_GYRO     = (1u << 2),
    FAULT_IMU_RESET          = (1u << 3),
    FAULT_IMU_INVALID_SAMPLE = (1u << 4),
    FAULT_REMOTE_KILL        = (1u << 5),
    FAULT_MOTOR_LINK_LEFT    = (1u << 6),
    FAULT_MOTOR_LINK_RIGHT   = (1u << 7),
    FAULT_LOOP_STALL         = (1u << 8)
};

typedef struct {
    bool latch_active;
} TipOverLatchState;

static inline void tipover_latch_init(TipOverLatchState* state) {
    state->latch_active = false;
}

static inline bool tipover_latch_update(TipOverLatchState* state,
                                        bool motors_armed,
                                        bool safety_cutoff) {
    if (motors_armed && safety_cutoff && !state->latch_active) {
        state->latch_active = true;
        return true;
    }
    return false;
}

static inline void tipover_latch_clear(TipOverLatchState* state) {
    state->latch_active = false;
}

static inline bool tipover_latch_should_block_arm(const TipOverLatchState* state) {
    return state->latch_active;
}

typedef struct {
    bool kill_active;
} RemoteKillState;

static inline void remote_kill_init(RemoteKillState* state) {
    state->kill_active = false;
}

static inline bool remote_kill_update(RemoteKillState* state, bool button_pressed) {
    if (button_pressed != state->kill_active) {
        state->kill_active = button_pressed;
        return true;
    }
    return false;
}

static inline void remote_kill_clear(RemoteKillState* state) {
    state->kill_active = false;
}

static inline bool remote_kill_should_disable_motors(const RemoteKillState* state) {
    return state->kill_active;
}

typedef struct {
    uint32_t active_faults;
    uint32_t last_fault_reason;
} FaultLatchState;

static inline void fault_latch_init(FaultLatchState* state) {
    state->active_faults = FAULT_NONE;
    state->last_fault_reason = FAULT_NONE;
}

static inline void fault_latch_set(FaultLatchState* state, uint32_t reason) {
    if (reason != FAULT_NONE) {
        state->active_faults |= reason;
        state->last_fault_reason = reason;
    }
}

static inline bool fault_latch_is_active(const FaultLatchState* state) {
    return state->active_faults != FAULT_NONE;
}

static inline void fault_latch_clear(FaultLatchState* state) {
    state->active_faults = FAULT_NONE;
}

typedef struct {
    uint8_t zero_retries_remaining;
    bool last_was_authorized;
} MotorStopState;

static inline void motor_stop_init(MotorStopState* state) {
    state->zero_retries_remaining = 0;
    state->last_was_authorized = false;
}

static inline void motor_stop_request_retries(MotorStopState* state) {
    state->zero_retries_remaining = MOTOR_STOP_RETRY_COUNT;
}

typedef struct {
    const BalanceState* balance;
    bool gyro_data_fresh;
    bool motor_link_faulted;
    bool loop_stalled;
    float requested_left_a;
    float requested_right_a;
} MotorAuthInput;

typedef struct {
    bool safety_cutoff_active;
    bool allow_motor_output;
    bool tipover_newly_latched;
    bool fault_triggered;
    bool should_transmit;
    float tx_left_a;
    float tx_right_a;
    uint32_t fault_mask;
} MotorAuthDecision;

static inline MotorAuthDecision evaluate_motor_output_authorization(
    const MotorAuthInput* in,
    bool* motor_output_enabled,
    TipOverLatchState* tipover,
    RemoteKillState* remote_kill,
    FaultLatchState* fault_latch,
    MotorStopState* stop_state
) {
    MotorAuthDecision decision = {
        .safety_cutoff_active = true,
        .allow_motor_output = false,
        .tipover_newly_latched = false,
        .fault_triggered = false,
        .should_transmit = false,
        .tx_left_a = 0.0f,
        .tx_right_a = 0.0f,
        .fault_mask = FAULT_NONE
    };

    bool cutoff = should_safety_cutoff(in->balance) || !in->gyro_data_fresh;
    decision.safety_cutoff_active = cutoff;

    bool tipped = cutoff && !angle_is_balanceable(in->balance->roll);
    if (tipover_latch_update(tipover, *motor_output_enabled, tipped)) {
        decision.tipover_newly_latched = true;
        fault_latch_set(fault_latch, FAULT_TIPOVER);
    }

    if (remote_kill_should_disable_motors(remote_kill)) {
        fault_latch_set(fault_latch, FAULT_REMOTE_KILL);
    }

    if (in->loop_stalled) {
        fault_latch_set(fault_latch, FAULT_LOOP_STALL);
    }

    bool any_inhibit = cutoff ||
                       tipover_latch_should_block_arm(tipover) ||
                       remote_kill_should_disable_motors(remote_kill) ||
                       fault_latch_is_active(fault_latch) ||
                       in->motor_link_faulted ||
                       in->loop_stalled;

    if (any_inhibit && *motor_output_enabled) {
        *motor_output_enabled = false;
        motor_stop_request_retries(stop_state);
        decision.fault_triggered = true;
    }

    bool allow = in->balance->imu_working &&
                 in->balance->imu_data_fresh &&
                 in->gyro_data_fresh &&
                 !cutoff &&
                 *motor_output_enabled &&
                 !tipover_latch_should_block_arm(tipover) &&
                 !remote_kill_should_disable_motors(remote_kill) &&
                 !fault_latch_is_active(fault_latch) &&
                 !in->motor_link_faulted &&
                 !in->loop_stalled;

    decision.allow_motor_output = allow;
    decision.fault_mask = fault_latch->active_faults;

    if (allow) {
        float arm_scale = get_motor_arm_ramp_scale(in->balance);
        float left = in->requested_left_a * arm_scale;
        float right = in->requested_right_a * arm_scale;
        decision.tx_left_a = isfinite(left) ? left : 0.0f;
        decision.tx_right_a = isfinite(right) ? right : 0.0f;
        decision.should_transmit = true;
        stop_state->last_was_authorized = true;
        stop_state->zero_retries_remaining = 0;
    } else {
        decision.tx_left_a = 0.0f;
        decision.tx_right_a = 0.0f;
        if (stop_state->last_was_authorized) {
            stop_state->last_was_authorized = false;
            motor_stop_request_retries(stop_state);
        }
        if (stop_state->zero_retries_remaining > 0) {
            decision.should_transmit = true;
            stop_state->zero_retries_remaining--;
        } else {
            decision.should_transmit = false;
        }
    }

    return decision;
}

// ═══════════════════════════════════════════════════════════════════
// IMU FRESHNESS, SAMPLE VALIDATION & BOUNDED RECOVERY
// ═══════════════════════════════════════════════════════════════════

typedef struct {
    unsigned long last_rv_arrival_ms;
    uint64_t last_rv_sensor_ts_us;
    bool rv_received;
    unsigned long last_gyro_arrival_ms;
    uint64_t last_gyro_sensor_ts_us;
    bool gyro_received;
    unsigned long invalid_sample_count;
    unsigned long replayed_sample_count;
} ImuFreshnessState;

static inline void imu_freshness_init(ImuFreshnessState* state) {
    state->last_rv_arrival_ms = 0;
    state->last_rv_sensor_ts_us = 0;
    state->rv_received = false;
    state->last_gyro_arrival_ms = 0;
    state->last_gyro_sensor_ts_us = 0;
    state->gyro_received = false;
    state->invalid_sample_count = 0;
    state->replayed_sample_count = 0;
}

static inline void imu_freshness_invalidate(ImuFreshnessState* state) {
    state->rv_received = false;
    state->gyro_received = false;
}

static inline bool imu_validate_quaternion(float qw, float qx, float qy, float qz) {
    if (!isfinite(qw) || !isfinite(qx) || !isfinite(qy) || !isfinite(qz)) {
        return false;
    }
    float norm_sq = qw * qw + qx * qx + qy * qy + qz * qz;
    return (norm_sq >= 0.25f) && (norm_sq <= 2.25f);
}

static inline bool imu_validate_gyro(float gx, float gy, float gz) {
    if (!isfinite(gx) || !isfinite(gy) || !isfinite(gz)) {
        return false;
    }
    return (fabsf(gx) <= 50.0f) && (fabsf(gy) <= 50.0f) && (fabsf(gz) <= 50.0f);
}

static inline bool imu_record_rv_sample(ImuFreshnessState* state,
                                        unsigned long arrival_ms,
                                        uint64_t sensor_ts_us) {
    if (state->rv_received && sensor_ts_us != 0 && sensor_ts_us == state->last_rv_sensor_ts_us) {
        state->replayed_sample_count++;
        return false;
    }
    state->last_rv_arrival_ms = arrival_ms;
    state->last_rv_sensor_ts_us = sensor_ts_us;
    state->rv_received = true;
    return true;
}

static inline bool imu_record_gyro_sample(ImuFreshnessState* state,
                                          unsigned long arrival_ms,
                                          uint64_t sensor_ts_us) {
    if (state->gyro_received && sensor_ts_us != 0 && sensor_ts_us == state->last_gyro_sensor_ts_us) {
        state->replayed_sample_count++;
        return false;
    }
    state->last_gyro_arrival_ms = arrival_ms;
    state->last_gyro_sensor_ts_us = sensor_ts_us;
    state->gyro_received = true;
    return true;
}

static inline bool imu_is_rv_fresh(const ImuFreshnessState* state,
                                   unsigned long now_ms,
                                   unsigned long timeout_ms) {
    return state->rv_received && ((now_ms - state->last_rv_arrival_ms) <= timeout_ms);
}

static inline bool imu_is_gyro_fresh(const ImuFreshnessState* state,
                                     unsigned long now_ms,
                                     unsigned long timeout_ms) {
    return state->gyro_received && ((now_ms - state->last_gyro_arrival_ms) <= timeout_ms);
}

#define IMU_RECOVERY_IDLE 0u
#define IMU_RECOVERY_ENABLE_RV 1u
#define IMU_RECOVERY_ENABLE_GYRO 2u
#define IMU_RECOVERY_MAX_ATTEMPTS 3u
#define IMU_RECOVERY_MAX_ELAPSED_MS 1500UL
#define IMU_RECOVERY_STEP_INTERVAL_MS 50UL

typedef struct {
    uint8_t step;
    uint8_t attempts;
    unsigned long start_ms;
    unsigned long last_step_ms;
    bool exhausted;
} ImuRecoveryState;

static inline void imu_recovery_init(ImuRecoveryState* state) {
    state->step = IMU_RECOVERY_IDLE;
    state->attempts = 0;
    state->start_ms = 0;
    state->last_step_ms = 0;
    state->exhausted = false;
}

static inline void imu_recovery_request(ImuRecoveryState* state,
                                        bool restart,
                                        unsigned long now_ms) {
    if (!restart && state->step != IMU_RECOVERY_IDLE) {
        return;
    }
    state->step = IMU_RECOVERY_ENABLE_RV;
    state->attempts = 0;
    state->start_ms = now_ms;
    state->last_step_ms = 0;
    state->exhausted = false;
}

static inline bool imu_recovery_can_step(ImuRecoveryState* state,
                                         unsigned long now_ms,
                                         bool hint_low) {
    if (state->step == IMU_RECOVERY_IDLE || state->exhausted) {
        return false;
    }
    if (state->attempts >= IMU_RECOVERY_MAX_ATTEMPTS ||
        (now_ms - state->start_ms) >= IMU_RECOVERY_MAX_ELAPSED_MS) {
        state->exhausted = true;
        state->step = IMU_RECOVERY_IDLE;
        return false;
    }
    if (hint_low) {
        return false;
    }
    if (state->last_step_ms != 0 &&
        (now_ms - state->last_step_ms) < IMU_RECOVERY_STEP_INTERVAL_MS) {
        return false;
    }
    return true;
}

static inline void imu_recovery_record_result(ImuRecoveryState* state,
                                              bool ok,
                                              unsigned long now_ms) {
    state->last_step_ms = now_ms;
    state->attempts++;
    if (ok) {
        if (state->step == IMU_RECOVERY_ENABLE_RV) {
            state->step = IMU_RECOVERY_ENABLE_GYRO;
        } else if (state->step == IMU_RECOVERY_ENABLE_GYRO) {
            state->step = IMU_RECOVERY_IDLE;
        }
    } else if (state->attempts >= IMU_RECOVERY_MAX_ATTEMPTS) {
        state->exhausted = true;
        state->step = IMU_RECOVERY_IDLE;
    }
}

#endif // BALANCE_STATE_LOGIC_H
