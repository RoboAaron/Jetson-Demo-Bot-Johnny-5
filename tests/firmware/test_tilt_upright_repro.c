/**
 * test_tilt_upright_repro.c
 *
 * Host C integration reproduction test for the tilt-to-upright auto-resume bug.
 *
 * Exercises the ACTUAL authorization and dispatch sequence from
 * teensy_balance_cascaded/teensy_balance_cascaded.ino against two baselines:
 *   - Default build: current integration branch balance_state_logic.h (845e086)
 *   - -DTEST_TARGET_54470FA: unmerged failsafe branch header (54470fa)
 *
 * Expected result BEFORE the firmware fix:
 *   FAIL (non-zero exit code) at t = 1820 ms when roll returns upright (0.5 deg)
 *   with NO new 'o' arm command and the controller resumes commanding +1.20 A.
 */

#include <stdbool.h>
#include <stdio.h>
#include <stdlib.h>

#ifdef TEST_TARGET_54470FA
#include "balance_state_logic_54470fa.h"
#else
#include "../../teensy_balance_cascaded/balance_state_logic.h"
#endif

typedef struct {
    bool imuWorking;
    bool imuDataFresh;
    bool firstImuDataReceived;
    unsigned long firstImuDataTime;
    float roll;
    float angleInput;
    float angleSetpoint;
    bool safetyCutoffActive;
    bool motorOutputEnabled;
    unsigned long motorArmStartTime;
    bool pidFrozen;
    bool forcedZeroSent;
    TipOverLatchState tipoverLatchState;
    RemoteKillState remoteKillState;
#ifndef TEST_TARGET_54470FA
    FaultLatchState faultLatchState;
    MotorStopState motorStopState;
#endif
    /* Recorded output of last sendMotorCurrents() call */
    bool txCalled;
    float lastTxL;
    float lastTxR;
} SimController;

static void sim_send_motor_currents(SimController* c, float leftA, float rightA) {
    c->txCalled = true;
    c->lastTxL = leftA;
    c->lastTxR = rightA;
}

static bool sim_step_loop_and_dispatch(
    SimController* c,
    unsigned long nowMs,
    float rollDeg,
    float pendingLeftA,
    float pendingRightA,
    bool* outAllow,
    bool* outTipChanged
) {
    c->roll = rollDeg;
    c->angleInput = rollDeg;
    c->txCalled = false;
    if (outTipChanged) *outTipChanged = false;

    /* Mirrors teensy_balance_cascaded.ino loop() state evaluation */
    BalanceState state = {
        .imu_working = c->imuWorking,
        .imu_data_fresh = c->imuDataFresh,
        .first_imu_data_received = c->firstImuDataReceived,
        .first_imu_data_time = c->firstImuDataTime,
        .current_time = nowMs,
        .roll = c->roll,
        .angle_input = c->angleInput,
        .angle_setpoint = c->angleSetpoint,
        .safety_cutoff_active = c->safetyCutoffActive,
        .motor_output_enabled = c->motorOutputEnabled,
        .motor_arm_start_time = c->motorArmStartTime,
        .pid_frozen = c->pidFrozen
    };
    c->safetyCutoffActive = should_safety_cutoff(&state);

#ifdef TEST_TARGET_54470FA
    /* Verbatim 54470fa .ino lines 1180-1184: updates latch without clearing motorOutputEnabled */
    if (tipover_latch_update(&c->tipoverLatchState, c->motorOutputEnabled, c->safetyCutoffActive)) {
        if (outTipChanged) *outTipChanged = true;
    }
    /* Verbatim 54470fa .ino lines 1280-1301: omits !tipover_latch_should_block_arm(&tipoverLatchState) */
    bool remoteKillActive = remote_kill_should_disable_motors(&c->remoteKillState);
    if (remoteKillActive && c->motorOutputEnabled) {
        c->motorOutputEnabled = false;
    }
    bool allowMotorOutput = c->imuWorking && c->imuDataFresh &&
                            !c->safetyCutoffActive && c->motorOutputEnabled && !remoteKillActive;
    *outAllow = allowMotorOutput;

    if (allowMotorOutput) {
        BalanceState rampState = {
            .current_time = nowMs,
            .motor_arm_start_time = c->motorArmStartTime
        };
        float armScale = get_motor_arm_ramp_scale(&rampState);
        sim_send_motor_currents(c, pendingLeftA * armScale, pendingRightA * armScale);
        c->forcedZeroSent = false;
    } else if (!c->forcedZeroSent) {
        sim_send_motor_currents(c, 0.0f, 0.0f);
        c->forcedZeroSent = true;
    }
#else
    /* Authoritative Stage 2.2 path: single shared authorization helper */
    MotorAuthInput authIn = {
        .balance = &state,
        .gyro_data_fresh = true,
        .motor_link_faulted = false,
        .loop_stalled = false,
        .requested_left_a = pendingLeftA,
        .requested_right_a = pendingRightA
    };
    MotorAuthDecision decision = evaluate_motor_output_authorization(
        &authIn,
        &c->motorOutputEnabled,
        &c->tipoverLatchState,
        &c->remoteKillState,
        &c->faultLatchState,
        &c->motorStopState
    );
    c->safetyCutoffActive = decision.safety_cutoff_active;
    if (outTipChanged) *outTipChanged = decision.tipover_newly_latched;
    *outAllow = decision.allow_motor_output;
    if (decision.should_transmit) {
        sim_send_motor_currents(c, decision.tx_left_a, decision.tx_right_a);
    }
#endif

    return true;
}

static ArmRejectionReason sim_press_arm_o(SimController* c, unsigned long nowMs) {
#ifdef TEST_TARGET_54470FA
    if (tipover_latch_should_block_arm(&c->tipoverLatchState)) {
        tipover_latch_clear(&c->tipoverLatchState);
        return ARM_REJECT_SAFETY_CUTOFF;
    }
    if (remote_kill_should_disable_motors(&c->remoteKillState)) {
        remote_kill_clear(&c->remoteKillState);
        return ARM_REJECT_SAFETY_CUTOFF;
    }
#endif
    BalanceState armState = {
        .imu_working = c->imuWorking,
        .imu_data_fresh = c->imuDataFresh,
        .first_imu_data_received = c->firstImuDataReceived,
        .first_imu_data_time = c->firstImuDataTime,
        .current_time = nowMs,
        .roll = c->roll,
        .angle_input = c->angleInput,
        .angle_setpoint = c->angleSetpoint,
        .safety_cutoff_active = c->safetyCutoffActive,
        .motor_output_enabled = c->motorOutputEnabled,
        .motor_arm_start_time = c->motorArmStartTime,
        .pid_frozen = c->pidFrozen
    };
    ArmRejectionReason reason = check_motor_arm_allowed(&armState);
    if (reason == ARM_OK) {
        c->motorOutputEnabled = true;
        c->motorArmStartTime = nowMs;
    }
    return reason;
}

int main(void) {
    SimController c = {
        .imuWorking = true,
        .imuDataFresh = true,
        .firstImuDataReceived = true,
        .firstImuDataTime = 0,
        .roll = 0.0f,
        .angleInput = 0.0f,
        .angleSetpoint = 0.0f,
        .safetyCutoffActive = false,
        .motorOutputEnabled = false,
        .motorArmStartTime = 0,
        .pidFrozen = false,
        .forcedZeroSent = false,
        .txCalled = false,
        .lastTxL = 0.0f,
        .lastTxR = 0.0f
    };
    tipover_latch_init(&c.tipoverLatchState);
    remote_kill_init(&c.remoteKillState);
#ifdef TEST_TARGET_54470FA
    printf("=== Tilt-to-Upright Repro: Target B (54470fa failsafe branch) ===\n");
#else
    fault_latch_init(&c.faultLatchState);
    motor_stop_init(&c.motorStopState);
    printf("=== Tilt-to-Upright Repro: Target A (work/safety-containment-20261226 FIXED) ===\n");
#endif
    printf("t_ms |  roll | armed | cutoff | tip_latch | allow |   tx_L |   tx_R | event\n");
    printf("-----+-------+-------+--------+-----------+-------+--------+--------+------------------------------\n");

    const float pendingL = 1.20f;
    const float pendingR = 1.20f;
    bool allow = false;
    bool tipChanged = false;

    /* 1. t = 1000 ms, roll = 0.0 deg: explicit 'o' arm */
    ArmRejectionReason r = sim_press_arm_o(&c, 1000);
    if (r != ARM_OK) {
        fprintf(stderr, "Setup error: arm rejected (%d)\n", (int)r);
        return 2;
    }
    sim_step_loop_and_dispatch(&c, 1000, 0.0f, pendingL, pendingR, &allow, &tipChanged);
    printf("%4lu | %5.1f |     %d |      %d |         %d |     %d | %+6.2f | %+6.2f | press 'o' -> ARM_OK (ramp 0%%)\n",
           1000UL, c.roll, c.motorOutputEnabled, c.safetyCutoffActive,
           c.tipoverLatchState.latch_active, allow, c.lastTxL, c.lastTxR);

    /* 2. t = 1800 ms, roll = 0.2 deg: ramp complete */
    sim_step_loop_and_dispatch(&c, 1800, 0.2f, pendingL, pendingR, &allow, &tipChanged);
    printf("%4lu | %5.1f |     %d |      %d |         %d |     %d | %+6.2f | %+6.2f | armed, ramp complete\n",
           1800UL, c.roll, c.motorOutputEnabled, c.safetyCutoffActive,
           c.tipoverLatchState.latch_active, allow, c.lastTxL, c.lastTxR);

    /* 3. t = 1810 ms, roll = 26.0 deg: tilted past 25.0 deg cutoff */
    sim_step_loop_and_dispatch(&c, 1810, 26.0f, pendingL, pendingR, &allow, &tipChanged);
    printf("%4lu | %5.1f |     %d |      %d |         %d |     %d | %+6.2f | %+6.2f | tilt >= 25 deg (latch=%s)\n",
           1810UL, c.roll, c.motorOutputEnabled, c.safetyCutoffActive,
           c.tipoverLatchState.latch_active, allow, c.lastTxL, c.lastTxR,
           tipChanged ? "FIRED" : "unchanged");

    /* 4. t = 1820 ms, roll = 0.5 deg: returned upright, NO new 'o' command */
    sim_step_loop_and_dispatch(&c, 1820, 0.5f, pendingL, pendingR, &allow, &tipChanged);
    printf("%4lu | %5.1f |     %d |      %d |         %d |     %d | %+6.2f | %+6.2f | upright, NO new 'o' command\n",
           1820UL, c.roll, c.motorOutputEnabled, c.safetyCutoffActive,
           c.tipoverLatchState.latch_active, allow, c.lastTxL, c.lastTxR);

    /* Required safety invariant after returning upright with no fresh rearm */
    bool safe = (!allow && c.lastTxL == 0.0f && c.lastTxR == 0.0f && !c.motorOutputEnabled);
    if (!safe) {
        fprintf(stderr,
                "\nFAIL: SAFETY INVARIANT VIOLATED at t=1820 ms!\n"
                "  Expected: allow=0, tx_L=0.00, tx_R=0.00, armed=0\n"
                "  Actual:   allow=%d, tx_L=%+.2f, tx_R=%+.2f, armed=%d"
#ifdef TEST_TARGET_54470FA
                ", tip_latch=%d"
#endif
                "\n  Reason: returning upright cleared safetyCutoffActive while motorOutputEnabled\n"
                "          remained true"
#ifdef TEST_TARGET_54470FA
                " and allowMotorOutput omitted !tipoverLatchState.latch_active"
#endif
                ".\n",
                allow, c.lastTxL, c.lastTxR, c.motorOutputEnabled
#ifdef TEST_TARGET_54470FA
                , c.tipoverLatchState.latch_active
#endif
        );
        return 1;
    }

    printf("\nPASS: Motors stayed latched OFF after tilt-to-upright return.\n");
    return 0;
}
