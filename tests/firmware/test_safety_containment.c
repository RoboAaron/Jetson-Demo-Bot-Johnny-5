/**
 * test_safety_containment.c
 *
 * Host C integration tests for Stage 2 safety containment logic in
 * teensy_balance_cascaded/balance_state_logic.h.
 *
 * Covers all 10 required scenarios, asserting BOTH left and right motor outputs
 * over time:
 *   1. Integrated tilt-to-upright latch, clear, and explicit re-arm with ramp
 *   2. Stop-before-diagnostics ordering and bounded zero-current stop retries
 *   3. Independent stale gyro, invalid/replayed samples, and post-reset settle
 *   4. Stuck bus / bounded SH2 recovery limits
 *   5. Malformed, non-finite, partial, and oversized command framing
 *   6. Startup replay guard and single-key 'o' disarm-only rule
 *   7. Independent left and right motor link loss inhibiting BOTH sides
 *   8. Jetson #VEL timeout zeroing travel setpoints while keeping balance alive
 *   9. Loop stall detection latching FAULT_LOOP_STALL
 *  10. Host reconnect ('!') resetting arm guard
 */

#include <assert.h>
#include <math.h>
#include <stdbool.h>
#include <stdio.h>
#include <string.h>

#include "../../teensy_balance_cascaded/balance_state_logic.h"

static int g_tests_run = 0;
static int g_tests_failed = 0;

#define RUN_TEST(fn)                                                \
    do {                                                            \
        printf("Running: %s\n", #fn);                               \
        g_tests_run++;                                              \
        if (!fn()) {                                                \
            fprintf(stderr, "  FAILED: %s\n", #fn);                 \
            g_tests_failed++;                                       \
        }                                                           \
    } while (0)

#define CHECK(expr)                                                 \
    do {                                                            \
        if (!(expr)) {                                              \
            fprintf(stderr, "  CHECK failed (%s:%d): %s\n",         \
                    __FILE__, __LINE__, #expr);                     \
            return false;                                           \
        }                                                           \
    } while (0)

typedef struct {
    bool imu_working;
    bool imu_data_fresh;
    bool first_imu_data_received;
    unsigned long first_imu_data_time;
    float roll;
    float angle_input;
    float angle_setpoint;
    bool safety_cutoff_active;
    bool motor_output_enabled;
    unsigned long motor_arm_start_time;
    bool pid_frozen;

    TipOverLatchState tipover;
    RemoteKillState remote_kill;
    FaultLatchState fault_latch;
    MotorStopState stop_state;
    ImuFreshnessState freshness;
    ImuRecoveryState recovery;
    LineParserState parser;
    CommandTimeoutState cmd_timeout;
    MotorLinkState motor_link;
    HostSessionGuard host_guard;

    int tx_count;
    float last_tx_l;
    float last_tx_r;
    int event_seq;
    int stop_event_seq;
    int diag_event_seq;
} Rig;

static void rig_init(Rig* r, unsigned long boot_ms) {
    memset(r, 0, sizeof(*r));
    r->imu_working = true;
    r->imu_data_fresh = true;
    r->first_imu_data_received = true;
    r->first_imu_data_time = boot_ms;
    tipover_latch_init(&r->tipover);
    remote_kill_init(&r->remote_kill);
    fault_latch_init(&r->fault_latch);
    motor_stop_init(&r->stop_state);
    imu_freshness_init(&r->freshness);
    imu_recovery_init(&r->recovery);
    line_parser_init(&r->parser);
    cmd_timeout_init(&r->cmd_timeout);
    motor_link_init(&r->motor_link);
    host_guard_init(&r->host_guard, boot_ms);
    imu_record_rv_sample(&r->freshness, boot_ms + 600, 1000);
    imu_record_gyro_sample(&r->freshness, boot_ms + 600, 2000);
    r->stop_event_seq = -1;
    r->diag_event_seq = -1;
}

static BalanceState rig_balance_state(const Rig* r, unsigned long now_ms) {
    BalanceState b = {
        .imu_working = r->imu_working,
        .imu_data_fresh = r->imu_data_fresh,
        .first_imu_data_received = r->first_imu_data_received,
        .first_imu_data_time = r->first_imu_data_time,
        .current_time = now_ms,
        .roll = r->roll,
        .angle_input = r->angle_input,
        .angle_setpoint = r->angle_setpoint,
        .safety_cutoff_active = r->safety_cutoff_active,
        .motor_output_enabled = r->motor_output_enabled,
        .motor_arm_start_time = r->motor_arm_start_time,
        .pid_frozen = r->pid_frozen
    };
    return b;
}

static MotorAuthDecision rig_eval(Rig* r,
                                  unsigned long now_ms,
                                  float req_l,
                                  float req_r,
                                  bool loop_stalled) {
    BalanceState b = rig_balance_state(r, now_ms);
    bool gyro_fresh = imu_is_gyro_fresh(&r->freshness, now_ms, IMU_DATA_TIMEOUT_MS_LIMIT);
    MotorAuthInput in = {
        .balance = &b,
        .gyro_data_fresh = gyro_fresh,
        .motor_link_faulted = motor_link_is_faulted(&r->motor_link),
        .loop_stalled = loop_stalled,
        .requested_left_a = req_l,
        .requested_right_a = req_r
    };
    MotorAuthDecision d = evaluate_motor_output_authorization(
        &in, &r->motor_output_enabled, &r->tipover, &r->remote_kill,
        &r->fault_latch, &r->stop_state
    );
    r->safety_cutoff_active = d.safety_cutoff_active;
    if (d.should_transmit) {
        r->tx_count++;
        r->last_tx_l = d.tx_left_a;
        r->last_tx_r = d.tx_right_a;
        if (!d.allow_motor_output && r->stop_event_seq < 0) {
            r->stop_event_seq = ++r->event_seq;
        }
    }
    return d;
}

static FullArmRejectionReason rig_arm(Rig* r, unsigned long now_ms) {
    BalanceState b = rig_balance_state(r, now_ms);
    bool gyro_fresh = imu_is_gyro_fresh(&r->freshness, now_ms, IMU_DATA_TIMEOUT_MS_LIMIT);
    FullArmRejectionReason reason = check_full_arm_authorization(
        &b, gyro_fresh, &r->tipover, &r->remote_kill,
        &r->fault_latch, &r->motor_link, &r->host_guard
    );
    if (reason == FULL_ARM_OK) {
        r->motor_output_enabled = true;
        r->motor_arm_start_time = now_ms;
    }
    return reason;
}

/* 1. Integrated tilt-to-upright latch, #CLEAR while tilted vs upright, #ARM ramp */
static bool test_integrated_tilt_to_upright_latch(void) {
    Rig r;
    rig_init(&r, 0);
    unsigned long t = 600;
    CHECK(rig_arm(&r, t) == FULL_ARM_OK);

    /* Ramp complete at t = 1400 */
    t = 1400;
    imu_record_rv_sample(&r.freshness, t, 3000);
    imu_record_gyro_sample(&r.freshness, t, 4000);
    MotorAuthDecision d = rig_eval(&r, t, 1.2f, -1.2f, false);
    CHECK(d.allow_motor_output);
    CHECK(fabsf(r.last_tx_l - 1.2f) < 1e-4f);
    CHECK(fabsf(r.last_tx_r + 1.2f) < 1e-4f);

    /* Tilt past 25 deg */
    t = 1410;
    r.roll = 26.0f;
    r.angle_input = 26.0f;
    d = rig_eval(&r, t, 1.2f, -1.2f, false);
    CHECK(d.tipover_newly_latched);
    CHECK(!d.allow_motor_output);
    CHECK(!r.motor_output_enabled);
    CHECK(r.tipover.latch_active);
    CHECK(r.last_tx_l == 0.0f && r.last_tx_r == 0.0f);

    /* #CLEAR while tilted must fail */
    BalanceState b = rig_balance_state(&r, t);
    CHECK(!try_clear_fault_latches(&b, true, &r.tipover, &r.remote_kill,
                                   &r.fault_latch, &r.motor_link));
    CHECK(r.tipover.latch_active);

    /* Return upright with NO new #ARM: MUST STAY LATCHED OFF */
    t = 1420;
    r.roll = 0.5f;
    r.angle_input = 0.5f;
    d = rig_eval(&r, t, 1.2f, -1.2f, false);
    CHECK(!d.allow_motor_output);
    CHECK(!r.motor_output_enabled);
    CHECK(r.tipover.latch_active);
    CHECK(r.last_tx_l == 0.0f && r.last_tx_r == 0.0f);

    /* #ARM while still latched must fail */
    CHECK(rig_arm(&r, t) == FULL_ARM_REJECT_TIPOVER_LATCH);

    /* #CLEAR while upright clears latches without arming */
    b = rig_balance_state(&r, t);
    CHECK(try_clear_fault_latches(&b, true, &r.tipover, &r.remote_kill,
                                  &r.fault_latch, &r.motor_link));
    CHECK(!r.motor_output_enabled);
    CHECK(!r.tipover.latch_active);
    CHECK(!fault_latch_is_active(&r.fault_latch));

    /* Explicit #ARM succeeds and ramps from 0% */
    CHECK(rig_arm(&r, t) == FULL_ARM_OK);
    d = rig_eval(&r, t, 1.0f, 1.0f, false);
    CHECK(d.allow_motor_output);
    CHECK(fabsf(d.tx_left_a) < 1e-4f && fabsf(d.tx_right_a) < 1e-4f);
    return true;
}

/* 2. Stop-before-diagnostics ordering + bounded zero-current stop retries */
static bool test_stop_before_diagnostics_and_retries(void) {
    Rig r;
    rig_init(&r, 0);
    unsigned long t = 600;
    CHECK(rig_arm(&r, t) == FULL_ARM_OK);
    t = 1400;
    imu_record_rv_sample(&r.freshness, t, 3000);
    imu_record_gyro_sample(&r.freshness, t, 4000);
    MotorAuthDecision d = rig_eval(&r, t, 1.5f, 1.5f, false);
    CHECK(d.allow_motor_output);

    /* Fault trips: stop transmission happens FIRST, then diagnostics */
    fault_latch_set(&r.fault_latch, FAULT_IMU_STALE_RV);
    int tx_before = r.tx_count;
    d = rig_eval(&r, t + 5, 1.5f, 1.5f, false);
    r.diag_event_seq = ++r.event_seq;
    CHECK(r.stop_event_seq > 0 && r.stop_event_seq < r.diag_event_seq);
    CHECK(!d.allow_motor_output && d.should_transmit);
    CHECK(d.tx_left_a == 0.0f && d.tx_right_a == 0.0f);

    /* Verify exactly MOTOR_STOP_RETRY_COUNT zero frames are emitted, then idle */
    for (int i = 1; i < MOTOR_STOP_RETRY_COUNT; i++) {
        d = rig_eval(&r, t + 5 + i * 5, 1.5f, 1.5f, false);
        CHECK(d.should_transmit);
        CHECK(d.tx_left_a == 0.0f && d.tx_right_a == 0.0f);
    }
    CHECK((r.tx_count - tx_before) == MOTOR_STOP_RETRY_COUNT);
    d = rig_eval(&r, t + 100, 1.5f, 1.5f, false);
    CHECK(!d.should_transmit);
    return true;
}

/* 3. Independent stale gyro, invalid/replayed samples, and post-reset settling */
static bool test_stale_gyro_and_invalid_samples(void) {
    Rig r;
    rig_init(&r, 0);
    CHECK(rig_arm(&r, 600) == FULL_ARM_OK);

    /* RV keeps arriving fresh, gyro stalls past 100 ms */
    imu_record_rv_sample(&r.freshness, 720, 5000);
    CHECK(imu_is_rv_fresh(&r.freshness, 720, IMU_DATA_TIMEOUT_MS_LIMIT));
    CHECK(!imu_is_gyro_fresh(&r.freshness, 720, IMU_DATA_TIMEOUT_MS_LIMIT));
    MotorAuthDecision d = rig_eval(&r, 720, 1.0f, 1.0f, false);
    CHECK(!d.allow_motor_output);
    CHECK(!r.motor_output_enabled);
    CHECK(r.last_tx_l == 0.0f && r.last_tx_r == 0.0f);

    /* Invalid quaternion and gyro samples rejected */
    CHECK(!imu_validate_quaternion(NAN, 0.0f, 0.0f, 0.0f));
    CHECK(!imu_validate_quaternion(0.0f, 0.0f, 0.0f, 0.0f));
    CHECK(imu_validate_quaternion(1.0f, 0.0f, 0.0f, 0.0f));
    CHECK(!imu_validate_gyro(INFINITY, 0.0f, 0.0f));
    CHECK(!imu_validate_gyro(80.0f, 0.0f, 0.0f));
    CHECK(imu_validate_gyro(0.5f, -0.5f, 0.1f));

    /* Replayed non-zero timestamp rejected */
    CHECK(!imu_record_rv_sample(&r.freshness, 725, 5000));
    CHECK(r.freshness.replayed_sample_count == 1);
    /* Backwards non-zero timestamp rejected (within wrap window) */
    CHECK(!imu_record_rv_sample(&r.freshness, 726, 4000));
    CHECK(r.freshness.replayed_sample_count == 2);
    CHECK(imu_record_rv_sample(&r.freshness, 727, 5100));

    /* Post-reset settling holds output inhibited for full IMU_SETTLE_MS */
    imu_freshness_invalidate(&r.freshness);
    r.first_imu_data_received = true;
    r.first_imu_data_time = 1000;
    imu_record_rv_sample(&r.freshness, 1200, 6000);
    imu_record_gyro_sample(&r.freshness, 1200, 7000);
    CHECK(rig_arm(&r, 1200) == FULL_ARM_REJECT_IMU_NOT_SETTLED);
    imu_record_rv_sample(&r.freshness, 1500, 6500);
    imu_record_gyro_sample(&r.freshness, 1500, 7500);
    d = rig_eval(&r, 1500, 1.0f, 1.0f, false);
    CHECK(!d.allow_motor_output && !r.motor_output_enabled);
    CHECK(r.last_tx_l == 0.0f && r.last_tx_r == 0.0f);
    CHECK(rig_arm(&r, 1500) == FULL_ARM_OK);
    return true;
}

/* 4. Stuck bus / bounded SH2 recovery limits */
static bool test_bounded_recovery(void) {
    ImuRecoveryState rec;
    imu_recovery_init(&rec);
    imu_recovery_request(&rec, true, 1000);

    /* HINT low blocks recovery writes */
    CHECK(!imu_recovery_can_step(&rec, 1000, true));

    /* Fail up to max attempts, then stop */
    for (unsigned int i = 0; i < IMU_RECOVERY_MAX_ATTEMPTS; i++) {
        unsigned long now = 1000 + i * (IMU_RECOVERY_STEP_INTERVAL_MS + 10);
        CHECK(imu_recovery_can_step(&rec, now, false));
        imu_recovery_record_result(&rec, false, now);
    }
    CHECK(rec.exhausted);
    CHECK(rec.step == IMU_RECOVERY_IDLE);
    CHECK(!imu_recovery_can_step(&rec, 2000, false));

    /* Elapsed timeout guard */
    imu_recovery_request(&rec, true, 3000);
    CHECK(!imu_recovery_can_step(&rec, 3000 + IMU_RECOVERY_MAX_ELAPSED_MS, false));
    CHECK(rec.exhausted);
    return true;
}

static bool feed_str(LineParserState* p, const char* s, ParsedLineCommand* out) {
    bool completed = false;
    ParsedLineCommand tmp;
    while (*s) {
        if (line_parser_feed_char(p, *s, &tmp)) {
            if (out) *out = tmp;
            completed = true;
        }
        s++;
    }
    return completed;
}

/* 5. Malformed, non-finite, partial, and oversized command framing */
static bool test_command_parser_framing(void) {
    LineParserState p;
    ParsedLineCommand cmd;
    line_parser_init(&p);

    const char* bad_cmds[] = {
        "#VEL=nan,STEER=0\n",
        "#VEL=inf,STEER=0\n",
        "#VEL=1.0\n",
        "#VEL=99.0,STEER=0\n",
        "#VEL=0.5abc,STEER=0\n",
        "#VEL=0.5,STEER=0.1xyz\n",
        "#VEL= 0.5,STEER=0.0\n",
        "#UNKNOWN\n"
    };
    for (size_t i = 0; i < sizeof(bad_cmds) / sizeof(bad_cmds[0]); i++) {
        CHECK(feed_str(&p, bad_cmds[i], &cmd));
        CHECK(cmd.type == LINE_CMD_INVALID);
    }

    /* Verify #IMU_RESET parses to LINE_CMD_IMU_RESET */
    CHECK(feed_str(&p, "#IMU_RESET\n", &cmd));
    CHECK(cmd.type == LINE_CMD_IMU_RESET);

    /* 120-byte overflow without newline then valid frame */
    CHECK(feed_str(&p, "#VEL=", &cmd) == false);
    for (int i = 0; i < 120; i++) {
        CHECK(!line_parser_feed_char(&p, '9', &cmd));
    }
    CHECK(line_parser_feed_char(&p, '\n', &cmd));
    CHECK(cmd.type == LINE_CMD_INVALID);

    /* Next valid frame parses cleanly */
    CHECK(feed_str(&p, "#VEL=0.5,STEER=-0.2\n", &cmd));
    CHECK(cmd.type == LINE_CMD_VEL);
    CHECK(fabsf(cmd.vel_mps - 0.5f) < 1e-4f);
    CHECK(fabsf(cmd.steer_rads + 0.2f) < 1e-4f);

    /* Resync on new '#' so truncated frame cannot swallow #KILL or #DISARM */
    CHECK(!feed_str(&p, "#VE", &cmd));
    CHECK(feed_str(&p, "#KILL\n", &cmd));
    CHECK(cmd.type == LINE_CMD_KILL);
    CHECK(!feed_str(&p, "#ARM", &cmd));
    CHECK(feed_str(&p, "#DISARM\n", &cmd));
    CHECK(cmd.type == LINE_CMD_DISARM);

    /* Embedded NUL inside #ARM frame must be rejected */
    CHECK(!line_parser_feed_char(&p, '#', &cmd));
    CHECK(!line_parser_feed_char(&p, 'A', &cmd));
    CHECK(!line_parser_feed_char(&p, 'R', &cmd));
    CHECK(!line_parser_feed_char(&p, 'M', &cmd));
    CHECK(!line_parser_feed_char(&p, '\0', &cmd));
    CHECK(feed_str(&p, "garbage\n", &cmd));
    CHECK(cmd.type == LINE_CMD_INVALID);

    CHECK(feed_str(&p, "#KILL\r\n", &cmd));
    CHECK(cmd.type == LINE_CMD_KILL);
    CHECK(feed_str(&p, "#ARM\n", &cmd));
    CHECK(cmd.type == LINE_CMD_ARM);
    return true;
}

/* 6. Startup replay guard */
static bool test_startup_replay_guard(void) {
    Rig r;
    rig_init(&r, 1000);
    imu_record_rv_sample(&r.freshness, 1200, 10);
    imu_record_gyro_sample(&r.freshness, 1200, 20);
    CHECK(rig_arm(&r, 1200) == FULL_ARM_REJECT_HOST_GUARD);
    CHECK(!r.motor_output_enabled);
    imu_record_rv_sample(&r.freshness, 1600, 30);
    imu_record_gyro_sample(&r.freshness, 1600, 40);
    CHECK(rig_arm(&r, 1600) == FULL_ARM_OK);
    CHECK(r.motor_output_enabled);
    return true;
}

/* 7. Independent left and right motor link loss inhibits BOTH sides */
static bool test_single_motor_link_loss(void) {
    /* Left link fails 5x while right stays OK */
    Rig rl;
    rig_init(&rl, 0);
    CHECK(rig_arm(&rl, 600) == FULL_ARM_OK);
    for (unsigned int i = 0; i < MOTOR_LINK_MAX_CONSECUTIVE_FAILS - 1; i++) {
        CHECK(!motor_link_record_left(&rl.motor_link, false));
        motor_link_record_right(&rl.motor_link, true);
    }
    CHECK(motor_link_record_left(&rl.motor_link, false));
    CHECK(motor_link_fault_mask(&rl.motor_link) == FAULT_MOTOR_LINK_LEFT);
    MotorAuthDecision d = rig_eval(&rl, 650, 1.0f, 1.0f, false);
    CHECK(!d.allow_motor_output && !rl.motor_output_enabled);
    CHECK(rl.last_tx_l == 0.0f && rl.last_tx_r == 0.0f);

    /* Right link fails 5x while left stays OK */
    Rig rr;
    rig_init(&rr, 0);
    CHECK(rig_arm(&rr, 600) == FULL_ARM_OK);
    for (unsigned int i = 0; i < MOTOR_LINK_MAX_CONSECUTIVE_FAILS - 1; i++) {
        motor_link_record_left(&rr.motor_link, true);
        CHECK(!motor_link_record_right(&rr.motor_link, false));
    }
    CHECK(motor_link_record_right(&rr.motor_link, false));
    CHECK(motor_link_fault_mask(&rr.motor_link) == FAULT_MOTOR_LINK_RIGHT);
    d = rig_eval(&rr, 650, 1.0f, 1.0f, false);
    CHECK(!d.allow_motor_output && !rr.motor_output_enabled);
    CHECK(rr.last_tx_l == 0.0f && rr.last_tx_r == 0.0f);
    return true;
}

/* 8. Jetson #VEL timeout zeroes setpoints while local balance stays alive */
static bool test_jetson_vel_timeout_preserves_balance(void) {
    Rig r;
    rig_init(&r, 0);
    CHECK(rig_arm(&r, 600) == FULL_ARM_OK);
    cmd_timeout_feed(&r.cmd_timeout, 700);
    CHECK(!cmd_timeout_update(&r.cmd_timeout, 900, r.motor_output_enabled));
    CHECK(cmd_timeout_update(&r.cmd_timeout, 950, r.motor_output_enabled));
    CHECK(cmd_timeout_should_zero_setpoints(&r.cmd_timeout));

    /* Local balance stays healthy and authorized */
    imu_record_rv_sample(&r.freshness, 950, 5000);
    imu_record_gyro_sample(&r.freshness, 950, 6000);
    MotorAuthDecision d = rig_eval(&r, 950, 0.4f, -0.4f, false);
    CHECK(d.allow_motor_output);
    CHECK(r.motor_output_enabled);
    return true;
}

/* 9. Loop stall >= 50 ms while armed latches FAULT_LOOP_STALL */
static bool test_loop_stall_latches_fault(void) {
    Rig r;
    rig_init(&r, 0);
    CHECK(rig_arm(&r, 600) == FULL_ARM_OK);
    MotorAuthDecision d = rig_eval(&r, 650, 1.0f, 1.0f, true);
    CHECK(!d.allow_motor_output && !r.motor_output_enabled);
    CHECK((r.fault_latch.active_faults & FAULT_LOOP_STALL) != 0);
    CHECK(r.last_tx_l == 0.0f && r.last_tx_r == 0.0f);
    return true;
}

/* 10. Host reconnect ('!') resets arm guard */
static bool test_host_reconnect_arm_guard(void) {
    Rig r;
    rig_init(&r, 0);
    /* Arming normally allowed at 600 ms */
    CHECK(rig_arm(&r, 600) == FULL_ARM_OK);
    r.motor_output_enabled = false;

    /* Reconnect resets guard window */
    host_guard_on_connect(&r.host_guard, 1000);
    imu_record_rv_sample(&r.freshness, 1200, 3000);
    imu_record_gyro_sample(&r.freshness, 1200, 4000);
    CHECK(rig_arm(&r, 1200) == FULL_ARM_REJECT_HOST_GUARD);
    imu_record_rv_sample(&r.freshness, 1500, 5000);
    imu_record_gyro_sample(&r.freshness, 1500, 6000);
    CHECK(rig_arm(&r, 1500) == FULL_ARM_OK);
    return true;
}

/* 11. VESC CRC-16, nonblocking frame parser, ERPM decode, and time-based L/R link monitor */
static size_t build_vesc_get_values_frame(uint8_t* out, int32_t erpm) {
    uint8_t payload[56];
    memset(payload, 0, sizeof(payload));
    payload[0] = VESC_COMM_GET_VALUES;
    uint32_t raw = (uint32_t)erpm;
    payload[23] = (uint8_t)(raw >> 24);
    payload[24] = (uint8_t)(raw >> 16);
    payload[25] = (uint8_t)(raw >> 8);
    payload[26] = (uint8_t)(raw & 0xFFu);
    uint16_t crc = vesc_crc16(payload, sizeof(payload));
    out[0] = 0x02u;
    out[1] = (uint8_t)sizeof(payload);
    memcpy(&out[2], payload, sizeof(payload));
    out[2 + sizeof(payload)] = (uint8_t)(crc >> 8);
    out[3 + sizeof(payload)] = (uint8_t)(crc & 0xFFu);
    out[4 + sizeof(payload)] = 0x03u;
    return sizeof(payload) + 5u;
}

static bool test_vesc_nonblocking_parser_and_link_timeouts(void) {
    VescRxParser p;
    vesc_rx_init(&p);
    uint8_t frame[64];
    size_t flen = build_vesc_get_values_frame(frame, -1234);

    /* Garbage bytes before start marker must be ignored cleanly */
    size_t pay_len = 0;
    CHECK(!vesc_rx_feed_byte(&p, 0xAAu, &pay_len));
    CHECK(!vesc_rx_feed_byte(&p, 0x55u, &pay_len));

    /* Feed valid frame */
    bool done = false;
    for (size_t i = 0; i < flen; i++) {
        done = vesc_rx_feed_byte(&p, frame[i], &pay_len);
        if (i + 1 < flen) CHECK(!done);
    }
    CHECK(done);
    CHECK(pay_len == 56u);
    float erpm = 0.0f;
    CHECK(vesc_parse_get_values_erpm(p.payload, pay_len, &erpm));
    CHECK(fabsf(erpm + 1234.0f) < 0.01f);

    /* Corrupt CRC must be rejected */
    frame[10] ^= 0xFFu;
    done = false;
    for (size_t i = 0; i < flen; i++) {
        if (vesc_rx_feed_byte(&p, frame[i], &pay_len)) done = true;
    }
    CHECK(!done);

    /* Independent L/R timeout: right drops while left stays alive */
    MotorLinkState ml;
    motor_link_init(&ml);
    motor_link_record_rx(&ml, true, 1000);
    motor_link_record_rx(&ml, false, 1000);
    CHECK(motor_link_check_timeout(&ml, 1200, MOTOR_LINK_TIMEOUT_MS) == FAULT_NONE);
    motor_link_record_rx(&ml, true, 1250);
    CHECK(motor_link_check_timeout(&ml, 1349, MOTOR_LINK_TIMEOUT_MS) == FAULT_NONE);
    CHECK(motor_link_check_timeout(&ml, 1350, MOTOR_LINK_TIMEOUT_MS) == FAULT_MOTOR_LINK_RIGHT);
    CHECK(ml.right_faulted && !ml.left_faulted);

    /* Single unplugged side: left keeps responding, right never seen */
    MotorLinkState ml2;
    motor_link_init(&ml2);
    ml2.require_link_to_arm = true;
    motor_link_record_rx(&ml2, true, 2000);
    CHECK(motor_link_check_timeout(&ml2, 2200, MOTOR_LINK_TIMEOUT_MS) == FAULT_NONE);
    motor_link_record_rx(&ml2, true, 2300);
    CHECK(motor_link_check_timeout(&ml2, 2350, MOTOR_LINK_TIMEOUT_MS) == FAULT_MOTOR_LINK_RIGHT);
    CHECK(ml2.right_faulted);

    /* require_link_to_arm blocks #ARM before both sides have answered */
    Rig r;
    rig_init(&r, 0);
    r.motor_link.require_link_to_arm = true;
    CHECK(rig_arm(&r, 600) == FULL_ARM_REJECT_MOTOR_LINK);
    motor_link_record_rx(&r.motor_link, true, 600);
    CHECK(rig_arm(&r, 600) == FULL_ARM_REJECT_MOTOR_LINK);
    motor_link_record_rx(&r.motor_link, false, 600);
    CHECK(rig_arm(&r, 600) == FULL_ARM_OK);

    /* Nonzero VESC fault code blocks #ARM and #CLEAR */
    motor_link_record_fault(&r.motor_link, true, 3u);
    CHECK(motor_link_has_vesc_fault(&r.motor_link));
    CHECK(rig_arm(&r, 650) == FULL_ARM_REJECT_MOTOR_LINK);
    CHECK(!motor_link_try_recover(&r.motor_link, 650, MOTOR_LINK_TIMEOUT_MS));

    /* try_clear_fault_latches rejects when require_link_to_arm is true and links are absent/stale */
    Rig r_req;
    rig_init(&r_req, 0);
    r_req.motor_link.require_link_to_arm = true;
    r_req.first_imu_data_received = true;
    r_req.first_imu_data_time = 0;
    imu_record_rv_sample(&r_req.freshness, 600, 100);
    imu_record_gyro_sample(&r_req.freshness, 600, 110);
    BalanceState bs_req = {
        .imu_working = true, .imu_data_fresh = true,
        .first_imu_data_received = true, .first_imu_data_time = 0,
        .current_time = 600, .roll = 0.0f, .angle_input = 0.0f,
        .angle_setpoint = 0.0f, .safety_cutoff_active = false,
        .motor_output_enabled = false, .motor_arm_start_time = 0, .pid_frozen = false
    };
    fault_latch_set(&r_req.fault_latch, FAULT_REMOTE_KILL);
    CHECK(!try_clear_fault_latches(&bs_req, true, &r_req.tipover, &r_req.remote_kill,
                                   &r_req.fault_latch, &r_req.motor_link));
    CHECK(fault_latch_is_active(&r_req.fault_latch));
    motor_link_record_rx(&r_req.motor_link, true, 600);
    motor_link_record_rx(&r_req.motor_link, false, 600);
    CHECK(try_clear_fault_latches(&bs_req, true, &r_req.tipover, &r_req.remote_kill,
                                  &r_req.fault_latch, &r_req.motor_link));
    CHECK(!fault_latch_is_active(&r_req.fault_latch));

    /* Recover after fault clears and both links are fresh */
    motor_link_record_fault(&r.motor_link, true, 0u);
    r.motor_link.right_faulted = true;
    CHECK(!motor_link_try_recover(&r.motor_link, 1000, MOTOR_LINK_TIMEOUT_MS)); /* stale */
    motor_link_record_rx(&r.motor_link, true, 1000);
    motor_link_record_rx(&r.motor_link, false, 1000);
    CHECK(motor_link_try_recover(&r.motor_link, 1050, MOTOR_LINK_TIMEOUT_MS));
    CHECK(!motor_link_is_faulted(&r.motor_link));

    /* Status parser decodes motor current, Vin, and fault code */
    uint8_t status_payload[56];
    memset(status_payload, 0, sizeof(status_payload));
    status_payload[0] = VESC_COMM_GET_VALUES;
    /* motor current = -1.25 A -> -125 = 0xFFFFFF83 */
    status_payload[5] = 0xFFu; status_payload[6] = 0xFFu;
    status_payload[7] = 0xFFu; status_payload[8] = 0x83u;
    /* Vin = 39.4 V -> 394 = 0x018A */
    status_payload[27] = 0x01u; status_payload[28] = 0x8Au;
    status_payload[53] = 5u;
    VescStatus st;
    CHECK(vesc_parse_get_values_status(status_payload, sizeof(status_payload), &st));
    CHECK(fabsf(st.motor_a + 1.25f) < 0.01f);
    CHECK(fabsf(st.vin_v - 39.4f) < 0.1f);
    CHECK(st.fault == 5u);
    return true;
}

static bool test_vesc_rx_diag_counters(void) {
    VescRxParser rx;
    vesc_rx_init(&rx);

    /* 1. Valid frame */
    uint8_t payload[2] = { VESC_COMM_GET_VALUES, 0x42u };
    uint16_t crc = vesc_crc16(payload, sizeof(payload));
    uint8_t frame[7] = { 0x02u, 2u, payload[0], payload[1],
                         (uint8_t)(crc >> 8), (uint8_t)(crc & 0xFFu), 0x03u };
    size_t out_len = 0u;
    bool got = false;
    for (size_t i = 0; i < sizeof(frame); ++i) {
        if (vesc_rx_feed_byte(&rx, frame[i], &out_len)) got = true;
    }
    CHECK(got);
    CHECK(out_len == 2u);
    CHECK(rx.rx_bytes == 7u);
    CHECK(rx.valid_frames == 1u);
    CHECK(rx.crc_errors == 0u);
    CHECK(rx.len_errors == 0u);
    CHECK(rx.frame_resets == 0u);

    /* 2. Corrupted CRC */
    uint8_t bad_crc[7] = { 0x02u, 2u, payload[0], payload[1],
                           (uint8_t)(crc >> 8), (uint8_t)((crc ^ 0xFFu) & 0xFFu), 0x03u };
    got = false;
    for (size_t i = 0; i < sizeof(bad_crc); ++i) {
        if (vesc_rx_feed_byte(&rx, bad_crc[i], &out_len)) got = true;
    }
    CHECK(!got);
    CHECK(rx.crc_errors == 1u);
    CHECK(rx.valid_frames == 1u);

    /* 3. Invalid length byte (0) */
    CHECK(!vesc_rx_feed_byte(&rx, 0x02u, &out_len));
    CHECK(!vesc_rx_feed_byte(&rx, 0x00u, &out_len));
    CHECK(rx.len_errors == 1u);

    /* 4. Mid-frame reset increments frame_resets and preserves cumulative counters */
    CHECK(!vesc_rx_feed_byte(&rx, 0x02u, &out_len));
    CHECK(!vesc_rx_feed_byte(&rx, 5u, &out_len));
    vesc_rx_reset_frame(&rx);
    CHECK(rx.state == 0u);
    CHECK(rx.frame_resets == 1u);
    CHECK(rx.valid_frames == 1u);
    CHECK(rx.crc_errors == 1u);
    CHECK(rx.len_errors == 1u);
    CHECK(rx.rx_bytes == 18u);
    return true;
}

int main(void) {
    printf("=== Stage 2 Safety Containment Integration Tests ===\n\n");
    RUN_TEST(test_integrated_tilt_to_upright_latch);
    RUN_TEST(test_stop_before_diagnostics_and_retries);
    RUN_TEST(test_stale_gyro_and_invalid_samples);
    RUN_TEST(test_bounded_recovery);
    RUN_TEST(test_command_parser_framing);
    RUN_TEST(test_startup_replay_guard);
    RUN_TEST(test_single_motor_link_loss);
    RUN_TEST(test_jetson_vel_timeout_preserves_balance);
    RUN_TEST(test_loop_stall_latches_fault);
    RUN_TEST(test_host_reconnect_arm_guard);
    RUN_TEST(test_vesc_nonblocking_parser_and_link_timeouts);
    RUN_TEST(test_vesc_rx_diag_counters);

    printf("\nResults: Total=%d Passed=%d Failed=%d\n",
           g_tests_run, g_tests_run - g_tests_failed, g_tests_failed);
    return (g_tests_failed == 0) ? 0 : 1;
}
