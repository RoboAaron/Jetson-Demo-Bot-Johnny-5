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
#include <stdio.h>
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
    FAULT_LOOP_STALL         = (1u << 8),
    FAULT_VESC_REPORTED      = (1u << 9),  /* a VESC answered with a nonzero fault code */
    FAULT_OVERSPEED          = (1u << 10)  /* a wheel exceeded WHEEL_OVERSPEED_LIMIT_MPS while armed */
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
    if (state->rv_received && sensor_ts_us != 0 && state->last_rv_sensor_ts_us != 0) {
        if (sensor_ts_us == state->last_rv_sensor_ts_us) {
            state->replayed_sample_count++;
            return false;
        }
        /* Wrap-safe backwards check: allow legitimate 32-bit micros() wraparound */
        if (sensor_ts_us < state->last_rv_sensor_ts_us &&
            (state->last_rv_sensor_ts_us - sensor_ts_us) < 1000000000ULL) {
            state->replayed_sample_count++;
            return false;
        }
    }
    state->last_rv_arrival_ms = arrival_ms;
    state->last_rv_sensor_ts_us = sensor_ts_us;
    state->rv_received = true;
    return true;
}

static inline bool imu_record_gyro_sample(ImuFreshnessState* state,
                                          unsigned long arrival_ms,
                                          uint64_t sensor_ts_us) {
    if (state->gyro_received && sensor_ts_us != 0 && state->last_gyro_sensor_ts_us != 0) {
        if (sensor_ts_us == state->last_gyro_sensor_ts_us) {
            state->replayed_sample_count++;
            return false;
        }
        /* Wrap-safe backwards check: allow legitimate 32-bit micros() wraparound */
        if (sensor_ts_us < state->last_gyro_sensor_ts_us &&
            (state->last_gyro_sensor_ts_us - sensor_ts_us) < 1000000000ULL) {
            state->replayed_sample_count++;
            return false;
        }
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

/* Re-enable only the gyro report (its rate changed). A recovery already under
 * way enables the gyro too, so leave it alone. */
static inline void imu_recovery_request_gyro(ImuRecoveryState* state, unsigned long now_ms) {
    if (state->step != IMU_RECOVERY_IDLE) {
        return;
    }
    imu_recovery_request(state, true, now_ms);
    state->step = IMU_RECOVERY_ENABLE_GYRO;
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

// ═══════════════════════════════════════════════════════════════════
// BOUNDED NONBLOCKING LINE PARSER, JETSON TIMEOUT, LINK LOSS & GUARD
// ═══════════════════════════════════════════════════════════════════

#define LINE_CMD_MAX_LEN 64
#define LINE_FRAME_TIMEOUT_MS 100UL
#define LINE_VEL_LIMIT_MPS 2.0f
#define LINE_STEER_LIMIT_RADS 3.0f
#define CMD_TIMEOUT_MS 250UL
#define MOTOR_LINK_MAX_CONSECUTIVE_FAILS 5u
#define HOST_CONNECT_ARM_GUARD_MS 500UL

typedef enum {
    LINE_CMD_NONE = 0,
    LINE_CMD_VEL,       // #VEL=<vel>,STEER=<steer>
    LINE_CMD_KILL,      // #KILL
    LINE_CMD_ARM,       // #ARM
    LINE_CMD_DISARM,    // #DISARM
    LINE_CMD_CLEAR,     // #CLEAR
    LINE_CMD_IMU_RESET, // #IMU_RESET (disarmed-only hardware RST pulse + re-init)
    LINE_CMD_REC_HOLD,  // #REC_HOLD: freeze the newest 20 s of the 500 Hz recorder
    LINE_CMD_REC_GET,   // #REC_GET: download it (sent only while disarmed)
    LINE_CMD_REC_CLEAR, // #REC_CLEAR: discard it
    LINE_CMD_INVALID    // malformed, non-finite, out-of-range, or overflow
} LineCommandType;

typedef struct {
    LineCommandType type;
    float vel_mps;
    float steer_rads;
} ParsedLineCommand;

typedef struct {
    char buf[LINE_CMD_MAX_LEN];
    size_t len;
    bool in_frame;
    bool overflow;
} LineParserState;

static inline void line_parser_init(LineParserState* p) {
    p->buf[0] = '\0';
    p->len = 0;
    p->in_frame = false;
    p->overflow = false;
}

static inline bool parse_strict_float(const char* s, const char** end_out, float* val_out) {
    if (!s || *s == '\0') {
        return false;
    }
    /* Reject leading whitespace or non-numeric prefixes (strtof skips whitespace). */
    char c = *s;
    bool ok_start = (c == '-' || c == '+' || c == '.' || (c >= '0' && c <= '9'));
    if (!ok_start) {
        return false;
    }
    char* end = NULL;
    float val = strtof(s, &end);
    if (end == s || !isfinite(val)) {
        return false;
    }
    *end_out = end;
    *val_out = val;
    return true;
}

static inline ParsedLineCommand parse_line_command(const char* line) {
    ParsedLineCommand result = {
        .type = LINE_CMD_NONE,
        .vel_mps = 0.0f,
        .steer_rads = 0.0f
    };

    if (!line || line[0] != '#') {
        return result;
    }
    if (strcmp(line, "#KILL") == 0) {
        result.type = LINE_CMD_KILL;
        return result;
    }
    if (strcmp(line, "#ARM") == 0) {
        result.type = LINE_CMD_ARM;
        return result;
    }
    if (strcmp(line, "#DISARM") == 0) {
        result.type = LINE_CMD_DISARM;
        return result;
    }
    if (strcmp(line, "#CLEAR") == 0) {
        result.type = LINE_CMD_CLEAR;
        return result;
    }
    if (strcmp(line, "#IMU_RESET") == 0) {
        result.type = LINE_CMD_IMU_RESET;
        return result;
    }
    if (strcmp(line, "#REC_HOLD") == 0) {
        result.type = LINE_CMD_REC_HOLD;
        return result;
    }
    if (strcmp(line, "#REC_GET") == 0) {
        result.type = LINE_CMD_REC_GET;
        return result;
    }
    if (strcmp(line, "#REC_CLEAR") == 0) {
        result.type = LINE_CMD_REC_CLEAR;
        return result;
    }

    if (strncmp(line, "#VEL=", 5) == 0) {
        const char* p = line + 5;
        const char* after_vel = NULL;
        float vel = 0.0f;
        if (!parse_strict_float(p, &after_vel, &vel)) {
            result.type = LINE_CMD_INVALID;
            return result;
        }
        if (strncmp(after_vel, ",STEER=", 7) != 0) {
            result.type = LINE_CMD_INVALID;
            return result;
        }
        const char* after_steer = NULL;
        float steer = 0.0f;
        if (!parse_strict_float(after_vel + 7, &after_steer, &steer)) {
            result.type = LINE_CMD_INVALID;
            return result;
        }
        if (*after_steer != '\0') {
            result.type = LINE_CMD_INVALID;
            return result;
        }
        if (fabsf(vel) > LINE_VEL_LIMIT_MPS || fabsf(steer) > LINE_STEER_LIMIT_RADS) {
            result.type = LINE_CMD_INVALID;
            return result;
        }
        result.type = LINE_CMD_VEL;
        result.vel_mps = vel;
        result.steer_rads = steer;
        return result;
    }

    result.type = LINE_CMD_INVALID;
    return result;
}

static inline bool line_parser_feed_char(LineParserState* p, char ch, ParsedLineCommand* out) {
    if (out) {
        out->type = LINE_CMD_NONE;
        out->vel_mps = 0.0f;
        out->steer_rads = 0.0f;
    }
    /* '#' always starts a new frame, so a truncated frame can never swallow a
     * following #KILL or #DISARM. */
    if (ch == '#') {
        p->in_frame = true;
        p->overflow = false;
        p->buf[0] = '#';
        p->len = 1;
        return false;
    }
    if (!p->in_frame) {
        return false;
    }
    if (ch == '\r' || ch == '\n') {
        if (p->overflow) {
            if (out) out->type = LINE_CMD_INVALID;
        } else {
            p->buf[p->len] = '\0';
            if (out) *out = parse_line_command(p->buf);
        }
        p->in_frame = false;
        p->overflow = false;
        p->len = 0;
        return true;
    }
    if (p->overflow) {
        return false;
    }
    /* Reject embedded NUL and unexpected control characters inside a frame. */
    if ((unsigned char)ch < 0x20u || (unsigned char)ch == 0x7Fu) {
        p->overflow = true;
        return false;
    }
    if (p->len >= (size_t)(LINE_CMD_MAX_LEN - 1)) {
        p->overflow = true;
        return false;
    }
    p->buf[p->len++] = ch;
    return false;
}

typedef struct {
    unsigned long last_cmd_time_ms;
    bool cmd_received;
    bool timeout_short_active;
} CommandTimeoutState;

static inline void cmd_timeout_init(CommandTimeoutState* s) {
    s->last_cmd_time_ms = 0;
    s->cmd_received = false;
    s->timeout_short_active = false;
}

static inline void cmd_timeout_feed(CommandTimeoutState* s, unsigned long now_ms) {
    s->last_cmd_time_ms = now_ms;
    s->cmd_received = true;
    s->timeout_short_active = false;
}

static inline bool cmd_timeout_update(CommandTimeoutState* s,
                                      unsigned long now_ms,
                                      bool motors_armed) {
    if (!motors_armed || !s->cmd_received) {
        return false;
    }
    if (!s->timeout_short_active && (now_ms - s->last_cmd_time_ms >= CMD_TIMEOUT_MS)) {
        s->timeout_short_active = true;
        return true;
    }
    return false;
}

static inline bool cmd_timeout_should_zero_setpoints(const CommandTimeoutState* s) {
    return s->timeout_short_active;
}

/* ── Wheel overspeed cutoff ──────────────────────────────────────────
 * Checked per wheel, because opposite wheel speeds cancel in the average.
 * Eight consecutive replies (~160 ms at 50 Hz) are required so brief
 * single-wheel slip or an odd ERPM reading cannot drop the robot (each wheel
 * is polled every VESC_POLL_INTERVAL_MS). */
#define WHEEL_OVERSPEED_LIMIT_MPS 2.0f
#define WHEEL_OVERSPEED_CONFIRM_SAMPLES 8u

static inline bool wheel_overspeed_update(uint8_t* count, float speed_mps, bool motors_armed) {
    if (!motors_armed || !(fabsf(speed_mps) > WHEEL_OVERSPEED_LIMIT_MPS)) {
        *count = 0u;
        return false;
    }
    if (*count < WHEEL_OVERSPEED_CONFIRM_SAMPLES) (*count)++;
    return *count >= WHEEL_OVERSPEED_CONFIRM_SAMPLES;
}

#define MOTOR_LINK_TIMEOUT_MS 350UL
#define VESC_POLL_INTERVAL_MS 20UL   /* per wheel: 50 Hz */
#define VESC_REPLY_WAIT_MS 60UL      /* re-ask only after a reply, or after this long */

/* Paces one VESC. Waiting for the reply means a slow controller lowers the rate
 * instead of having every partial frame thrown away by the next request. */
typedef struct {
    unsigned long last_request_ms;
    bool awaiting_reply;
} VescPollState;

static inline bool vesc_poll_due(VescPollState* s, unsigned long now_ms) {
    const unsigned long wait = s->awaiting_reply ? VESC_REPLY_WAIT_MS : VESC_POLL_INTERVAL_MS;
    if (now_ms - s->last_request_ms < wait) return false;
    s->last_request_ms = now_ms;
    s->awaiting_reply = true;
    return true;
}

/* ── Wheel match ─────────────────────────────────────────────────────
 * One wheel can drag more than the other, so equal current turns the robot.
 * diff_a is subtracted from the left command and added to the right (forward
 * positive), so the total balancing current is unchanged.
 *   trim_a : learned drag difference, applied in the direction of travel.
 *            Positive means the right wheel needs more current.
 *   KP     : damps any wheel speed difference while trim_a is being learned.
 * Learning runs only while rolling straight on purpose (see allow_learn). */
#define WHEEL_MATCH_KP 0.5f          /* A per m/s of (left - right) */
#define WHEEL_MATCH_LEARN 0.3f       /* A per metre of left/right travel difference */
#define WHEEL_MATCH_TRIM_MAX 0.4f    /* A */
#define WHEEL_MATCH_OUT_MAX 0.5f     /* A */
#define WHEEL_MATCH_MIN_MPS 0.05f    /* both wheels must exceed this to learn */
#define WHEEL_MATCH_MAX_MPS 0.8f     /* faster than this is not normal rolling */
#define WHEEL_MATCH_FADE_MPS 0.10f   /* trim fades in up to this speed */
#define WHEEL_MATCH_FILTER_S 0.05f

typedef struct {
    float trim_a;
    float diff_mps;   /* filtered left - right */
    float diff_a;     /* output */
} WheelMatchState;

static inline float wheel_match_clamp(float v, float limit) {
    if (!(v == v)) return 0.0f;  /* NaN */
    return v > limit ? limit : (v < -limit ? -limit : v);
}

static inline void wheel_match_rest(WheelMatchState* s) {
    s->diff_mps = 0.0f;
    s->diff_a = 0.0f;
}

static inline void wheel_match_update(WheelMatchState* s, float left_mps, float right_mps,
                                      float dt_s, bool allow_learn) {
    if (!(dt_s > 0.0f)) return;
    if (dt_s > 0.1f) dt_s = 0.1f;
    s->diff_mps += (dt_s / (WHEEL_MATCH_FILTER_S + dt_s)) * ((left_mps - right_mps) - s->diff_mps);

    const bool forward = left_mps > WHEEL_MATCH_MIN_MPS && right_mps > WHEEL_MATCH_MIN_MPS;
    const bool backward = left_mps < -WHEEL_MATCH_MIN_MPS && right_mps < -WHEEL_MATCH_MIN_MPS;
    const bool normal_speed = fabsf(left_mps) < WHEEL_MATCH_MAX_MPS && fabsf(right_mps) < WHEEL_MATCH_MAX_MPS;
    if (allow_learn && normal_speed && (forward || backward)) {
        s->trim_a += WHEEL_MATCH_LEARN * dt_s * (forward ? s->diff_mps : -s->diff_mps);
    }
    s->trim_a = wheel_match_clamp(s->trim_a, WHEEL_MATCH_TRIM_MAX);

    const float dir = wheel_match_clamp(0.5f * (left_mps + right_mps) / WHEEL_MATCH_FADE_MPS, 1.0f);
    s->diff_a = wheel_match_clamp(s->trim_a * dir + WHEEL_MATCH_KP * s->diff_mps, WHEEL_MATCH_OUT_MAX);
}

/* Position hold: remembers where the robot was armed and leans it back there.
 * lean = kv * (speed error) - KP * (distance from the spot) + trim, and trim slowly learns the
 * lean the floor needs. A travel command moves the spot, so driving and holding are one law. */
#define POS_HOLD_KP 2.0f            /* deg of lean per metre from the spot. Was 1.0: settling took about 20 s */
#define POS_HOLD_KI 0.05f           /* deg per second per metre: learns slope and setpoint error. Was 0.1: swung past */
#define POS_HOLD_LEAN_MAX_DEG 2.5f  /* was 1.5, which held firm pushes back for 4-7 s and could not hold a 2 deg slope */
#define POS_HOLD_TOLERANCE_M 0.012f /* two wheel-sensor steps: do not hunt inside this */
#define POS_HOLD_LEASH_M 1.5f       /* carried or shoved further than this: the spot follows */
/* Wheel friction can hold the robot away from its spot. Letting trim grow until it broke loose sent
 * it rolling past the spot (2026-12-29 floor test). While stuck, trim is now frozen and a separate
 * nudge grows instead. Once it moves the nudge is dropped, except the part beyond ordinary
 * friction, which is lean a slope really needs. */
#define POS_HOLD_STUCK_S 0.4f         /* no wheel movement for this long counts as stuck */
#define POS_HOLD_NUDGE_ZONE_M 0.10f   /* closer than this: leave it standing still */
#define POS_HOLD_NUDGE_RATE 0.3f      /* deg per second */
#define POS_HOLD_NUDGE_MAX 1.0f       /* deg: limits the lurch if something was blocking the wheels */
/* deg of nudge blamed on friction and thrown away. Was 0.4: Johnny-5 breaks loose at about 1 deg of
 * command both ways on level floor, so 0.4 learned friction as slope and it rolled through its spot
 * for 1-2 minutes (2026-12-29 23:26 test; tests/firmware/measured_robot/settle.py). */
#define POS_HOLD_NUDGE_FRICTION 0.7f
/* Driving. Blocked wheels must not store up travel, so the spot stays close ahead. */
#define POS_DRIVE_LEAD_M 0.10f        /* the spot never gets further ahead than this */
#define POS_DRIVE_ROLL_DEG 0.35f      /* lean that keeps the wheels rolling (0.30-0.45 in the 2026-12-29 logs) */
#define POS_DRIVE_ROLL_FULL_MPS 0.04f /* that lean fades in up to this commanded speed */
#define POS_DRIVE_STUCK_S 0.25f
#define POS_DRIVE_NUDGE_RATE 0.8f     /* deg per second, to break loose after a press */

typedef struct {
    float target_m;
    float trim_deg;
    float error_m;   /* for telemetry */
    float nudge_deg; /* extra lean while stuck */
    float still_at_m;
    float still_s;
} PositionHold;

static inline float pos_hold_clamp(float v, float limit) {
    if (!(v == v)) return 0.0f;  /* NaN */
    return v > limit ? limit : (v < -limit ? -limit : v);
}

static inline void pos_hold_reset(PositionHold* h, float position_m) {
    h->target_m = position_m;
    h->trim_deg = 0.0f;
    h->error_m = 0.0f;
    h->nudge_deg = 0.0f;
    h->still_at_m = position_m;
    h->still_s = 0.0f;
}

/* The drive button was let go: stop here, and forget any push that was building. */
static inline void pos_hold_stop_here(PositionHold* h, float position_m) {
    h->target_m = position_m;
    h->nudge_deg = 0.0f;
    h->still_at_m = position_m;
    h->still_s = 0.0f;
}

/* The lean this floor needs: trim, plus any nudge too big to be ordinary friction. */
static inline float pos_hold_learned(const PositionHold* h, float limit_deg) {
    const float keep = fabsf(h->nudge_deg) - POS_HOLD_NUDGE_FRICTION;
    if (!(keep > 0.0f)) return h->trim_deg;
    return pos_hold_clamp(h->trim_deg + (h->nudge_deg > 0.0f ? keep : -keep), limit_deg);
}

static inline float pos_hold_step(PositionHold* h, float position_m, float speed_cmd_mps, float speed_mps,
                                  float kv, float dt_s, float limit_deg) {
    const bool driving = speed_cmd_mps != 0.0f;
    const float way = speed_cmd_mps > 0.0f ? 1.0f : -1.0f;
    h->target_m += speed_cmd_mps * dt_s;
    if (driving && (h->target_m - position_m) * way > POS_DRIVE_LEAD_M) h->target_m = position_m + way * POS_DRIVE_LEAD_M;
    float e = position_m - h->target_m;
    if (!(e == e)) { pos_hold_reset(h, 0.0f); return 0.0f; }
    if (fabsf(e) > POS_HOLD_LEASH_M) {
        e = pos_hold_clamp(e, POS_HOLD_LEASH_M);
        h->target_m = position_m - e;
    }
    h->error_m = e;
    const float outside = fabsf(e) <= POS_HOLD_TOLERANCE_M ? 0.0f
                        : (e > 0.0f ? e - POS_HOLD_TOLERANCE_M : e + POS_HOLD_TOLERANCE_M);
    float raw = kv * (speed_cmd_mps - speed_mps) - POS_HOLD_KP * outside + h->trim_deg;
    if (driving) raw += POS_DRIVE_ROLL_DEG * pos_hold_clamp(speed_cmd_mps / POS_DRIVE_ROLL_FULL_MPS, 1.0f);
    /* Do not wind up while already leaning as far as allowed in the same direction. */
    const bool saturated = fabsf(raw) > limit_deg && raw * outside < 0.0f;
    const float moved = position_m - h->still_at_m;
    if (fabsf(moved) > POS_HOLD_TOLERANCE_M) {
        /* Moved against the nudge: a push freed the wheels, so the nudge taught us nothing. */
        if (moved * h->nudge_deg < 0.0f) h->nudge_deg = 0.0f;
        h->still_at_m = position_m;
        h->still_s = 0.0f;
    } else if (h->still_s <= POS_HOLD_STUCK_S) {
        h->still_s += dt_s;
    }
    if (driving) {
        /* Lean harder until the wheels break loose. Nothing is learned from it: it may be a wall. */
        if (h->still_s > POS_DRIVE_STUCK_S) {
            h->nudge_deg = pos_hold_clamp(h->nudge_deg + way * POS_DRIVE_NUDGE_RATE * dt_s, POS_HOLD_NUDGE_MAX);
        } else {
            h->nudge_deg = 0.0f;
            if (!saturated) h->trim_deg = pos_hold_clamp(h->trim_deg - POS_HOLD_KI * outside * dt_s, limit_deg);
        }
    } else if (h->still_s > POS_HOLD_STUCK_S) {
        if (fabsf(e) > POS_HOLD_NUDGE_ZONE_M) {
            const float step = POS_HOLD_NUDGE_RATE * dt_s;
            h->nudge_deg = pos_hold_clamp(h->nudge_deg + (e > 0.0f ? -step : step), POS_HOLD_NUDGE_MAX);
        } else {
            h->nudge_deg = 0.0f;
        }
    } else {
        h->trim_deg = pos_hold_learned(h, limit_deg);
        h->nudge_deg = 0.0f;
        if (!saturated) {
            h->trim_deg = pos_hold_clamp(h->trim_deg - POS_HOLD_KI * outside * dt_s, limit_deg);
        }
    }
    return pos_hold_clamp(raw + h->nudge_deg, limit_deg);
}

/* One wheel's distance from the controller's step counter (6 steps per electrical turn).
 * The distance is checked against the measured speed over short stretches of travel, because one
 * reply at walking pace is only a step or two. This catches a counter that runs backwards,
 * freezes or restarts, and also a frozen speed reading. */
#define WHEEL_COUNT_MAX_MPS 6.0f        /* faster than any real wheel here: the counter restarted */
#define WHEEL_COUNT_CHECK_M 0.05f       /* compare after this much travel by either measure */
#define WHEEL_COUNT_MIN_RATIO 0.4f      /* the smaller must be at least this share of the larger */
#define WHEEL_COUNT_CHECK_MS 1000UL     /* slower travel than this is not compared */
#define WHEEL_COUNT_DISAGREE_MAX 2u

typedef struct {
    int32_t last_count;
    bool seen;
    float distance_m;
    uint8_t disagree;
    unsigned long last_ms;
    unsigned long check_start_ms;
    float counted_m;
    float expected_m;
} WheelOdometer;

/* Forget old evidence, for example at arming. Keeps the distance. */
static inline void wheel_odometer_clear_check(WheelOdometer* o, unsigned long now_ms) {
    o->disagree = 0u;
    o->counted_m = o->expected_m = 0.0f;
    o->check_start_ms = now_ms;
}

/* Returns false when the distance cannot be trusted. Holding position on it could then
 * drive the robot away from its spot. A restarted counter is never counted as motion: one jump
 * loses at most one reply of travel, so the hold carries on, but repeated jumps fail it. */
static inline bool wheel_odometer_update(WheelOdometer* o, int32_t count, float metres_per_count,
                                         float speed_mps, unsigned long now_ms) {
    const int32_t d = (int32_t)((uint32_t)count - (uint32_t)o->last_count);
    const float dt_s = (float)(now_ms - o->last_ms) / 1000.0f;
    const bool first = !o->seen;
    o->last_count = count;
    o->last_ms = now_ms;
    o->seen = true;
    if (first) {
        wheel_odometer_clear_check(o, now_ms);
        return true;
    }
    const float step_m = (float)d * metres_per_count;
    /* 20 ms of slack for replies that arrive bunched together. */
    if (!(fabsf(step_m) <= WHEEL_COUNT_MAX_MPS * (dt_s + 0.02f))) {
        const uint8_t strikes = (uint8_t)(o->disagree + 1u);
        wheel_odometer_clear_check(o, now_ms);
        o->disagree = strikes > WHEEL_COUNT_DISAGREE_MAX ? (uint8_t)WHEEL_COUNT_DISAGREE_MAX : strikes;
        return o->disagree < WHEEL_COUNT_DISAGREE_MAX;
    }
    o->distance_m += step_m;
    o->counted_m += step_m;
    if (speed_mps == speed_mps) o->expected_m += speed_mps * dt_s;

    const float a = fabsf(o->counted_m), b = fabsf(o->expected_m);
    const float larger = a > b ? a : b, smaller = a > b ? b : a;
    if (larger >= WHEEL_COUNT_CHECK_M) {
        const bool agree = o->counted_m * o->expected_m > 0.0f && smaller >= WHEEL_COUNT_MIN_RATIO * larger;
        if (agree) o->disagree = 0u;
        else if (o->disagree < WHEEL_COUNT_DISAGREE_MAX) o->disagree++;
        o->counted_m = o->expected_m = 0.0f;
        o->check_start_ms = now_ms;
    } else if (now_ms - o->check_start_ms >= WHEEL_COUNT_CHECK_MS) {
        o->counted_m = o->expected_m = 0.0f;
        o->check_start_ms = now_ms;
    }
    return o->disagree < WHEEL_COUNT_DISAGREE_MAX;
}

/* 30% of the limit, as before, but held at the floor-tested 0.9 A when the limit goes above 3 A. */
#define TURN_CURRENT_MAX_A 0.9f
static inline float turn_current_cap(float limit_a) {
    const float cap = 0.3f * limit_a;
    return cap > TURN_CURRENT_MAX_A ? TURN_CURRENT_MAX_A : cap;
}

/* Balancing gets the current first: turning only uses what is left under the limit. */
static inline float limit_turn_current(float turn_a, float balance_a, float extra_a, float limit_a) {
    float room = limit_a - fabsf(balance_a) - fabsf(extra_a);
    if (!(room > 0.0f)) room = 0.0f;
    if (!(turn_a == turn_a)) return 0.0f;
    return turn_a > room ? room : (turn_a < -room ? -room : turn_a);
}

/* Keys that change a balance, speed or heading gain, or a filter. Blocked while armed. */
static inline bool is_gain_key(char c) {
    return c != '\0' && strchr("pPiIjJDaAnwWeEyYuUhH", c) != NULL;
}

/* A tilt filter near 0 would freeze the angle the balance loop sees. */
#define ANGLE_FILTER_ALPHA_MIN 0.10f

#define VESC_RX_MAX_PAYLOAD 128u
#define VESC_COMM_GET_VALUES 4u

typedef struct {
    uint16_t left_consec_fails;
    uint16_t right_consec_fails;
    bool left_faulted;
    bool right_faulted;
    bool left_ok_seen;
    bool right_ok_seen;
    unsigned long left_last_rx_ms;
    unsigned long right_last_rx_ms;
    unsigned long left_first_ok_ms;
    unsigned long right_first_ok_ms;
    uint8_t left_vesc_fault;
    uint8_t right_vesc_fault;
    bool require_link_to_arm;
} MotorLinkState;

static inline void motor_link_init(MotorLinkState* s) {
    s->left_consec_fails = 0;
    s->right_consec_fails = 0;
    s->left_faulted = false;
    s->right_faulted = false;
    s->left_ok_seen = false;
    s->right_ok_seen = false;
    s->left_last_rx_ms = 0;
    s->right_last_rx_ms = 0;
    s->left_first_ok_ms = 0;
    s->right_first_ok_ms = 0;
    s->left_vesc_fault = 0u;
    s->right_vesc_fault = 0u;
    s->require_link_to_arm = false;
}

static inline uint16_t vesc_crc16(const uint8_t* data, size_t len) {
    uint16_t cksum = 0u;
    for (size_t i = 0; i < len; i++) {
        cksum ^= (uint16_t)data[i] << 8;
        for (int bit = 0; bit < 8; bit++) {
            if (cksum & 0x8000u) {
                cksum = (uint16_t)((cksum << 1) ^ 0x1021u);
            } else {
                cksum = (uint16_t)(cksum << 1);
            }
        }
    }
    return cksum;
}

typedef struct {
    uint8_t state;
    uint8_t expected_len;
    uint8_t pos;
    uint16_t crc_rx;
    uint8_t payload[VESC_RX_MAX_PAYLOAD];
    uint32_t rx_bytes;
    uint32_t valid_frames;
    uint32_t crc_errors;
    uint32_t len_errors;
    uint32_t frame_resets;
} VescRxParser;

static inline void vesc_rx_init(VescRxParser* p) {
    p->state = 0u;
    p->expected_len = 0u;
    p->pos = 0u;
    p->crc_rx = 0u;
    p->rx_bytes = 0u;
    p->valid_frames = 0u;
    p->crc_errors = 0u;
    p->len_errors = 0u;
    p->frame_resets = 0u;
}

static inline void vesc_rx_reset_frame(VescRxParser* p) {
    if (p->state != 0u) {
        p->frame_resets++;
    }
    p->state = 0u;
    p->expected_len = 0u;
    p->pos = 0u;
    p->crc_rx = 0u;
}

static inline bool vesc_rx_feed_byte(VescRxParser* p, uint8_t b, size_t* out_len) {
    p->rx_bytes++;
    switch (p->state) {
        case 0u: /* WAIT_START */
            if (b == 0x02u) {
                p->state = 1u;
            }
            return false;
        case 1u: /* WAIT_LEN */
            if (b == 0u || b > VESC_RX_MAX_PAYLOAD) {
                p->len_errors++;
                p->state = (b == 0x02u) ? 1u : 0u;
                return false;
            }
            p->expected_len = b;
            p->pos = 0u;
            p->state = 2u;
            return false;
        case 2u: /* PAYLOAD */
            p->payload[p->pos++] = b;
            if (p->pos >= p->expected_len) {
                p->state = 3u;
            }
            return false;
        case 3u: /* CRC_HI */
            p->crc_rx = (uint16_t)((uint16_t)b << 8);
            p->state = 4u;
            return false;
        case 4u: /* CRC_LO */
            p->crc_rx |= (uint16_t)b;
            p->state = 5u;
            return false;
        case 5u: /* WAIT_END */
            if (b == 0x03u && vesc_crc16(p->payload, p->expected_len) == p->crc_rx) {
                p->valid_frames++;
                if (out_len) *out_len = (size_t)p->expected_len;
                p->state = 0u;
                return true;
            }
            p->crc_errors++;
            p->state = (b == 0x02u) ? 1u : 0u;
            return false;
        default:
            p->state = 0u;
            return false;
    }
}

static inline bool vesc_parse_get_values_erpm(const uint8_t* payload, size_t len, float* out_erpm) {
    if (!payload || !out_erpm || len < 56u || payload[0] != VESC_COMM_GET_VALUES) {
        return false;
    }
    uint32_t raw = ((uint32_t)payload[23] << 24) |
                   ((uint32_t)payload[24] << 16) |
                   ((uint32_t)payload[25] << 8)  |
                   ((uint32_t)payload[26]);
    *out_erpm = (float)((int32_t)raw);
    return true;
}

/* Same COMM_GET_VALUES reply: signed step counter [45..48]. */
static inline bool vesc_parse_get_values_tachometer(const uint8_t* payload, size_t len, int32_t* out_count) {
    if (!payload || !out_count || len < 56u || payload[0] != VESC_COMM_GET_VALUES) {
        return false;
    }
    *out_count = (int32_t)(((uint32_t)payload[45] << 24) | ((uint32_t)payload[46] << 16) |
                           ((uint32_t)payload[47] << 8) | (uint32_t)payload[48]);
    return true;
}

typedef struct {
    float motor_a;
    float vin_v;
    uint8_t fault;
} VescStatus;

/* Same COMM_GET_VALUES reply: avg motor current [5..8] x100, Vin [27..28] x10, fault code [53]. */
static inline bool vesc_parse_get_values_status(const uint8_t* payload, size_t len, VescStatus* out) {
    if (!payload || !out || len < 56u || payload[0] != VESC_COMM_GET_VALUES) {
        return false;
    }
    const uint32_t rawI = ((uint32_t)payload[5] << 24) | ((uint32_t)payload[6] << 16) |
                          ((uint32_t)payload[7] << 8) | (uint32_t)payload[8];
    const uint16_t rawV = (uint16_t)(((uint16_t)payload[27] << 8) | (uint16_t)payload[28]);
    out->motor_a = (float)((int32_t)rawI) / 100.0f;
    out->vin_v = (float)((int16_t)rawV) / 10.0f;
    out->fault = payload[53];
    return true;
}

/* Battery, from the motor controllers' own voltage readings. Uses the LOWER of the two on purpose: each
 * controller limits power from its own reading (the saved configs start at 34 V and end at 30 V), so the one
 * reading low acts first. The right one reads about 1.1 V below a multimeter. 0 V means no reading yet. */
#define BATTERY_WARN_V 35.5f
#define BATTERY_WARN_CLEAR_V 36.0f
#define BATTERY_ARM_MIN_V 34.5f      /* also the "critical" level */
#define BATTERY_CRITICAL_CLEAR_V 35.0f
#define BATTERY_STALE_MS 2000u
#define BATTERY_VALID_MIN_V 5.0f
#define BATTERY_LOW_HOLD_MS 2000u
#define BATTERY_REPEAT_MS 10000u

typedef struct {
    float volts;
    bool below;
    bool low;
    bool warned;
    unsigned long below_since_ms;
    unsigned long last_warn_ms;
    bool critical_below;
    bool critical;
    unsigned long critical_since_ms;
} BatteryState;

typedef enum { BATTERY_UNKNOWN = 0, BATTERY_OK = 1, BATTERY_LOW = 2, BATTERY_CRITICAL = 3 } BatteryLevel;

static inline float battery_lower_reading(float left_v, float right_v) {
    const bool left_ok = left_v >= BATTERY_VALID_MIN_V;
    const bool right_ok = right_v >= BATTERY_VALID_MIN_V;
    if (left_ok && right_ok) return (left_v < right_v) ? left_v : right_v;
    if (left_ok) return left_v;
    return right_ok ? right_v : 0.0f;
}

static inline bool battery_blocks_arm(float volts) {
    return volts >= BATTERY_VALID_MIN_V && volts < BATTERY_ARM_MIN_V;
}

/* True when a warning is due. A dip must last BATTERY_LOW_HOLD_MS, so a hard push does not trigger it. */
static inline bool battery_update(BatteryState* b, float volts, unsigned long now_ms) {
    b->volts = volts;
    if (volts < BATTERY_VALID_MIN_V || volts >= BATTERY_WARN_CLEAR_V) {
        b->below = b->low = b->warned = false;
        b->critical_below = b->critical = false;
        return false;
    }
    if (volts < BATTERY_ARM_MIN_V) {
        if (!b->critical_below) {
            b->critical_below = true;
            b->critical_since_ms = now_ms;
        }
        if (now_ms - b->critical_since_ms >= BATTERY_LOW_HOLD_MS) b->critical = true;
    } else if (!b->critical || volts >= BATTERY_CRITICAL_CLEAR_V) {
        b->critical_below = b->critical = false;
    }
    if (volts < BATTERY_WARN_V) {
        if (!b->below) {
            b->below = true;
            b->below_since_ms = now_ms;
        }
        if (now_ms - b->below_since_ms >= BATTERY_LOW_HOLD_MS) b->low = true;
    } else if (!b->low) {
        b->below = false;
    }
    return b->low && (!b->warned || now_ms - b->last_warn_ms >= BATTERY_REPEAT_MS);
}

static inline void battery_warned(BatteryState* b, unsigned long now_ms) {
    b->warned = true;
    b->last_warn_ms = now_ms;
}

static inline BatteryLevel battery_level(const BatteryState* b) {
    if (b->volts < BATTERY_VALID_MIN_V) return BATTERY_UNKNOWN;
    if (b->critical) return BATTERY_CRITICAL;
    return b->low ? BATTERY_LOW : BATTERY_OK;
}

/* Low: one short beep every 5 s. Critical: rapid beeping. */
static inline bool battery_buzzer_on(BatteryLevel level, unsigned long now_ms) {
    if (level == BATTERY_CRITICAL) return now_ms % 400u < 200u;
    return level == BATTERY_LOW && now_ms % 5000u < 150u;
}

/* Status line for the ESP32: BAT,<volts>,<level>,<armed>*<XOR checksum>. Returns its length, 0 if it did not fit. */
static inline int battery_format_line(char* out, size_t cap, const BatteryState* b, bool armed) {
    int n = snprintf(out, cap, "BAT,%.1f,%d,%d", (double)b->volts, (int)battery_level(b), armed ? 1 : 0);
    if (n < 0 || (size_t)n + 5 > cap) return 0;
    uint8_t sum = 0;
    for (int i = 0; i < n; ++i) sum ^= (uint8_t)out[i];
    return n + snprintf(out + n, cap - (size_t)n, "*%02X\n", (unsigned)sum);
}

static inline void motor_link_record_fault(MotorLinkState* s, bool is_left, uint8_t fault_code) {
    if (is_left) {
        s->left_vesc_fault = fault_code;
    } else {
        s->right_vesc_fault = fault_code;
    }
}

static inline bool motor_link_has_vesc_fault(const MotorLinkState* s) {
    return (s->left_vesc_fault != 0u) || (s->right_vesc_fault != 0u);
}

static inline bool motor_link_is_fresh(const MotorLinkState* s,
                                       unsigned long now_ms,
                                       unsigned long timeout_ms) {
    if (s->require_link_to_arm && (!s->left_ok_seen || !s->right_ok_seen)) {
        return false;
    }
    if (s->left_ok_seen && (now_ms - s->left_last_rx_ms >= timeout_ms)) {
        return false;
    }
    if (s->right_ok_seen && (now_ms - s->right_last_rx_ms >= timeout_ms)) {
        return false;
    }
    return true;
}

static inline bool motor_link_can_recover(const MotorLinkState* s,
                                          unsigned long now_ms,
                                          unsigned long timeout_ms) {
    return s->left_ok_seen && s->right_ok_seen &&
           (now_ms - s->left_last_rx_ms) < timeout_ms &&
           (now_ms - s->right_last_rx_ms) < timeout_ms &&
           !motor_link_has_vesc_fault(s);
}

/* Called only from disarmed #CLEAR. Clears latched link faults only while BOTH
 * links are answering within timeout_ms and report fault == 0. */
static inline bool motor_link_try_recover(MotorLinkState* s,
                                          unsigned long now_ms,
                                          unsigned long timeout_ms) {
    if (!motor_link_can_recover(s, now_ms, timeout_ms)) {
        return false;
    }
    s->left_faulted = false;
    s->right_faulted = false;
    return true;
}

static inline void motor_link_record_rx(MotorLinkState* s, bool is_left, unsigned long now_ms) {
    if (is_left) {
        if (!s->left_ok_seen) {
            s->left_first_ok_ms = now_ms;
        }
        s->left_consec_fails = 0;
        s->left_ok_seen = true;
        s->left_last_rx_ms = now_ms;
    } else {
        if (!s->right_ok_seen) {
            s->right_first_ok_ms = now_ms;
        }
        s->right_consec_fails = 0;
        s->right_ok_seen = true;
        s->right_last_rx_ms = now_ms;
    }
}

static inline uint32_t motor_link_check_timeout(MotorLinkState* s,
                                                unsigned long now_ms,
                                                unsigned long timeout_ms) {
    uint32_t new_faults = FAULT_NONE;
    if (!s->left_faulted && s->left_ok_seen && (now_ms - s->left_last_rx_ms >= timeout_ms)) {
        s->left_faulted = true;
        new_faults |= FAULT_MOTOR_LINK_LEFT;
    }
    if (!s->right_faulted && s->right_ok_seen && (now_ms - s->right_last_rx_ms >= timeout_ms)) {
        s->right_faulted = true;
        new_faults |= FAULT_MOTOR_LINK_RIGHT;
    }
    if (s->left_ok_seen && !s->right_ok_seen && !s->right_faulted &&
        (now_ms - s->left_first_ok_ms >= timeout_ms)) {
        s->right_faulted = true;
        new_faults |= FAULT_MOTOR_LINK_RIGHT;
    }
    if (s->right_ok_seen && !s->left_ok_seen && !s->left_faulted &&
        (now_ms - s->right_first_ok_ms >= timeout_ms)) {
        s->left_faulted = true;
        new_faults |= FAULT_MOTOR_LINK_LEFT;
    }
    return new_faults;
}

static inline bool motor_link_record_left(MotorLinkState* s, bool ok) {
    if (ok) {
        s->left_consec_fails = 0;
        s->left_ok_seen = true;
        return false;
    }
    if (s->left_consec_fails < 0xFFFFu) s->left_consec_fails++;
    if (!s->left_faulted && s->left_consec_fails >= MOTOR_LINK_MAX_CONSECUTIVE_FAILS) {
        s->left_faulted = true;
        return true;
    }
    return false;
}

static inline bool motor_link_record_right(MotorLinkState* s, bool ok) {
    if (ok) {
        s->right_consec_fails = 0;
        s->right_ok_seen = true;
        return false;
    }
    if (s->right_consec_fails < 0xFFFFu) s->right_consec_fails++;
    if (!s->right_faulted && s->right_consec_fails >= MOTOR_LINK_MAX_CONSECUTIVE_FAILS) {
        s->right_faulted = true;
        return true;
    }
    return false;
}

static inline bool motor_link_is_faulted(const MotorLinkState* s) {
    return s->left_faulted || s->right_faulted;
}

static inline uint32_t motor_link_fault_mask(const MotorLinkState* s) {
    uint32_t mask = FAULT_NONE;
    if (s->left_faulted) mask |= FAULT_MOTOR_LINK_LEFT;
    if (s->right_faulted) mask |= FAULT_MOTOR_LINK_RIGHT;
    return mask;
}

typedef struct {
    unsigned long guard_start_ms;
} HostSessionGuard;

static inline void host_guard_init(HostSessionGuard* g, unsigned long now_ms) {
    g->guard_start_ms = now_ms;
}

static inline void host_guard_on_connect(HostSessionGuard* g, unsigned long now_ms) {
    g->guard_start_ms = now_ms;
}

static inline bool host_guard_allows_arm(const HostSessionGuard* g, unsigned long now_ms) {
    return (now_ms - g->guard_start_ms) >= HOST_CONNECT_ARM_GUARD_MS;
}

typedef enum {
    FULL_ARM_OK = 0,
    FULL_ARM_REJECT_IMU_NOT_WORKING,
    FULL_ARM_REJECT_IMU_NOT_SETTLED,
    FULL_ARM_REJECT_SAFETY_CUTOFF,
    FULL_ARM_REJECT_ANGLE_ERROR,
    FULL_ARM_REJECT_GYRO_STALE,
    FULL_ARM_REJECT_TIPOVER_LATCH,
    FULL_ARM_REJECT_REMOTE_KILL,
    FULL_ARM_REJECT_FAULT_LATCH,
    FULL_ARM_REJECT_MOTOR_LINK,
    FULL_ARM_REJECT_HOST_GUARD
} FullArmRejectionReason;

static inline FullArmRejectionReason check_full_arm_authorization(
    const BalanceState* balance,
    bool gyro_data_fresh,
    const TipOverLatchState* tipover,
    const RemoteKillState* remote_kill,
    const FaultLatchState* fault_latch,
    const MotorLinkState* motor_link,
    const HostSessionGuard* host_guard
) {
    if (!host_guard_allows_arm(host_guard, balance->current_time)) {
        return FULL_ARM_REJECT_HOST_GUARD;
    }
    if (tipover_latch_should_block_arm(tipover)) {
        return FULL_ARM_REJECT_TIPOVER_LATCH;
    }
    if (remote_kill_should_disable_motors(remote_kill)) {
        return FULL_ARM_REJECT_REMOTE_KILL;
    }
    if (motor_link_is_faulted(motor_link) || motor_link_has_vesc_fault(motor_link) ||
        !motor_link_is_fresh(motor_link, balance->current_time, MOTOR_LINK_TIMEOUT_MS)) {
        return FULL_ARM_REJECT_MOTOR_LINK;
    }
    if (fault_latch_is_active(fault_latch)) {
        return FULL_ARM_REJECT_FAULT_LATCH;
    }
    if (!gyro_data_fresh) {
        return FULL_ARM_REJECT_GYRO_STALE;
    }
    ArmRejectionReason base = check_motor_arm_allowed(balance);
    if (base == ARM_REJECT_IMU_NOT_WORKING) return FULL_ARM_REJECT_IMU_NOT_WORKING;
    if (base == ARM_REJECT_IMU_NOT_SETTLED) return FULL_ARM_REJECT_IMU_NOT_SETTLED;
    if (base == ARM_REJECT_SAFETY_CUTOFF) return FULL_ARM_REJECT_SAFETY_CUTOFF;
    if (base == ARM_REJECT_ANGLE_ERROR) return FULL_ARM_REJECT_ANGLE_ERROR;
    return FULL_ARM_OK;
}

static inline bool try_clear_fault_latches(
    const BalanceState* balance,
    bool gyro_data_fresh,
    TipOverLatchState* tipover,
    RemoteKillState* remote_kill,
    FaultLatchState* fault_latch,
    const MotorLinkState* motor_link
) {
    if (!balance->imu_working || !imu_is_settled(balance) ||
        should_safety_cutoff(balance) || !gyro_data_fresh ||
        motor_link_is_faulted(motor_link) || motor_link_has_vesc_fault(motor_link) ||
        !motor_link_is_fresh(motor_link, balance->current_time, MOTOR_LINK_TIMEOUT_MS)) {
        return false;
    }
    tipover_latch_clear(tipover);
    remote_kill_clear(remote_kill);
    fault_latch_clear(fault_latch);
    return true;
}

/* Notch filter: removes a band around one frequency and passes everything else.
 * Standard second-order notch, unity gain at DC. */
typedef struct {
    float b0, b1, a2;   /* b2 == b0 and a1 == b1 for a notch */
    float z1, z2;
} NotchFilter;

static inline void notch_init(NotchFilter* f, float hz, float q, float sample_hz) {
    const float w = 2.0f * 3.14159265f * hz / sample_hz;
    const float alpha = sinf(w) / (2.0f * q);
    f->b0 = 1.0f / (1.0f + alpha);
    f->b1 = -2.0f * cosf(w) * f->b0;
    f->a2 = (1.0f - alpha) * f->b0;
    f->z1 = f->z2 = 0.0f;
}

static inline float notch_step(NotchFilter* f, float x) {
    if (isnan(x) || isinf(x)) x = 0.0f;   /* one bad sample must not poison the state */
    const float y = f->b0 * x + f->z1;
    f->z1 = f->b1 * x - f->b1 * y + f->z2;
    f->z2 = f->b0 * x - f->a2 * y;
    return y;
}

#endif // BALANCE_STATE_LOGIC_H
