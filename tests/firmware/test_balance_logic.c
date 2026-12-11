/**
 * test_balance_logic.c
 * 
 * Unit tests for balance controller state machine logic.
 * Tests the shared logic from teensy_balance_cascaded/balance_state_logic.h
 * without hardware dependencies. This ensures tests always verify the actual
 * code that runs on the robot.
 */

#include "balance_logic.h"  // Symlink to ../../teensy_balance_cascaded/balance_state_logic.h
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <assert.h>

// Test result tracking
static int tests_run = 0;
static int tests_passed = 0;
static int tests_failed = 0;

#define TEST(name) \
    static void name(); \
    static void run_##name() { \
        printf("Running: %s\n", #name); \
        tests_run++; \
        name(); \
        tests_passed++; \
    } \
    static void name()

#define ASSERT_TRUE(expr) \
    do { \
        if (!(expr)) { \
            printf("  ✗ FAIL: %s:%d: %s\n", __FILE__, __LINE__, #expr); \
            tests_failed++; \
            tests_passed--; \
            return; \
        } \
    } while (0)

#define ASSERT_FALSE(expr) ASSERT_TRUE(!(expr))

#define ASSERT_EQ(a, b) \
    do { \
        if ((a) != (b)) { \
            printf("  ✗ FAIL: %s:%d: %d != %d\n", __FILE__, __LINE__, (int)(a), (int)(b)); \
            tests_failed++; \
            tests_passed--; \
            return; \
        } \
    } while (0)

#define ASSERT_FLOAT_EQ(a, b, epsilon) \
    do { \
        float diff = fabsf((a) - (b)); \
        if (diff > (epsilon)) { \
            printf("  ✗ FAIL: %s:%d: %.3f != %.3f (diff=%.3f > %.3f)\n", \
                   __FILE__, __LINE__, (float)(a), (float)(b), diff, (float)(epsilon)); \
            tests_failed++; \
            tests_passed--; \
            return; \
        } \
    } while (0)

// Helper to create a default good state
static BalanceState create_good_state() {
    BalanceState state = {0};
    state.imu_working = true;
    state.imu_data_fresh = true;
    state.first_imu_data_received = true;
    state.first_imu_data_time = 0;
    state.current_time = 1000;  // 1 second after start, well past settle time
    state.roll = 0.0f;
    state.angle_input = 0.0f;
    state.angle_setpoint = 0.0f;
    state.safety_cutoff_active = false;
    state.motor_output_enabled = false;
    state.motor_arm_start_time = 0;
    state.pid_frozen = false;
    return state;
}

// ============================================================================
// IMU Settle Tests
// ============================================================================

TEST(test_imu_settle_requires_fresh_data) {
    BalanceState state = create_good_state();
    state.imu_data_fresh = false;
    ASSERT_FALSE(imu_is_settled(&state));
}

TEST(test_imu_settle_requires_first_data) {
    BalanceState state = create_good_state();
    state.first_imu_data_received = false;
    ASSERT_FALSE(imu_is_settled(&state));
}

TEST(test_imu_settle_requires_time) {
    BalanceState state = create_good_state();
    state.first_imu_data_time = 0;
    state.current_time = 100;  // Only 100ms, need 500ms
    ASSERT_FALSE(imu_is_settled(&state));
}

TEST(test_imu_settle_exactly_at_threshold) {
    BalanceState state = create_good_state();
    state.first_imu_data_time = 0;
    state.current_time = IMU_SETTLE_MS;  // Exactly 500ms
    ASSERT_TRUE(imu_is_settled(&state));
}

TEST(test_imu_settle_past_threshold) {
    BalanceState state = create_good_state();
    state.first_imu_data_time = 0;
    state.current_time = IMU_SETTLE_MS + 100;  // 600ms
    ASSERT_TRUE(imu_is_settled(&state));
}

// ============================================================================
// Angle Balanceable Tests
// ============================================================================

TEST(test_angle_balanceable_at_zero) {
    ASSERT_TRUE(angle_is_balanceable(0.0f));
}

TEST(test_angle_balanceable_small_positive) {
    ASSERT_TRUE(angle_is_balanceable(5.0f));
}

TEST(test_angle_balanceable_small_negative) {
    ASSERT_TRUE(angle_is_balanceable(-5.0f));
}

TEST(test_angle_not_balanceable_large_positive) {
    ASSERT_FALSE(angle_is_balanceable(30.0f));
}

TEST(test_angle_not_balanceable_large_negative) {
    ASSERT_FALSE(angle_is_balanceable(-30.0f));
}

TEST(test_angle_balanceable_at_threshold) {
    ASSERT_TRUE(angle_is_balanceable(24.9f));
    ASSERT_FALSE(angle_is_balanceable(25.1f));
}

// ============================================================================
// Overall Balanceable State Tests
// ============================================================================

TEST(test_balanceable_requires_imu_settled) {
    BalanceState state = create_good_state();
    state.roll = 0.0f;
    state.current_time = 100;  // Not settled yet
    ASSERT_FALSE(is_balanceable(&state));
}

TEST(test_balanceable_requires_good_angle) {
    BalanceState state = create_good_state();
    state.roll = 30.0f;  // Too tilted
    ASSERT_FALSE(is_balanceable(&state));
}

TEST(test_balanceable_when_all_good) {
    BalanceState state = create_good_state();
    state.roll = 2.0f;  // Small tilt, OK
    ASSERT_TRUE(is_balanceable(&state));
}

// ============================================================================
// Safety Cutoff Tests
// ============================================================================

TEST(test_safety_cutoff_when_not_balanceable) {
    BalanceState state = create_good_state();
    state.roll = 30.0f;  // Too tilted
    ASSERT_TRUE(should_safety_cutoff(&state));
}

TEST(test_no_safety_cutoff_when_balanceable) {
    BalanceState state = create_good_state();
    state.roll = 2.0f;
    ASSERT_FALSE(should_safety_cutoff(&state));
}

// ============================================================================
// PID Freeze/Rearm Tests
// ============================================================================

TEST(test_pid_freeze_when_imu_not_working) {
    BalanceState state = create_good_state();
    state.imu_working = false;
    ASSERT_TRUE(should_freeze_pid(&state));
}

TEST(test_pid_freeze_when_safety_cutoff) {
    BalanceState state = create_good_state();
    state.safety_cutoff_active = true;
    ASSERT_TRUE(should_freeze_pid(&state));
}

TEST(test_pid_no_freeze_when_all_good) {
    BalanceState state = create_good_state();
    ASSERT_FALSE(should_freeze_pid(&state));
}

TEST(test_pid_rearm_when_was_frozen) {
    BalanceState state = create_good_state();
    state.pid_frozen = true;  // Was frozen
    // Now all conditions good
    ASSERT_TRUE(should_rearm_pid(&state));
}

TEST(test_pid_no_rearm_when_not_frozen) {
    BalanceState state = create_good_state();
    state.pid_frozen = false;  // Not frozen
    ASSERT_FALSE(should_rearm_pid(&state));
}

TEST(test_pid_no_rearm_when_imu_bad) {
    BalanceState state = create_good_state();
    state.pid_frozen = true;
    state.imu_working = false;  // IMU bad
    ASSERT_FALSE(should_rearm_pid(&state));
}

TEST(test_pid_no_rearm_when_data_stale) {
    BalanceState state = create_good_state();
    state.pid_frozen = true;
    state.imu_data_fresh = false;  // Data stale
    ASSERT_FALSE(should_rearm_pid(&state));
}

TEST(test_pid_no_rearm_when_safety_active) {
    BalanceState state = create_good_state();
    state.pid_frozen = true;
    state.safety_cutoff_active = true;  // Safety active
    ASSERT_FALSE(should_rearm_pid(&state));
}

// ============================================================================
// Motor Arming Tests
// ============================================================================

TEST(test_motor_arm_reject_imu_not_working) {
    BalanceState state = create_good_state();
    state.imu_working = false;
    ASSERT_EQ(check_motor_arm_allowed(&state), ARM_REJECT_IMU_NOT_WORKING);
}

TEST(test_motor_arm_reject_imu_not_settled) {
    BalanceState state = create_good_state();
    state.current_time = 100;  // Too soon
    ASSERT_EQ(check_motor_arm_allowed(&state), ARM_REJECT_IMU_NOT_SETTLED);
}

TEST(test_motor_arm_reject_safety_cutoff) {
    BalanceState state = create_good_state();
    state.safety_cutoff_active = true;
    ASSERT_EQ(check_motor_arm_allowed(&state), ARM_REJECT_SAFETY_CUTOFF);
}

TEST(test_motor_arm_reject_large_angle_error) {
    BalanceState state = create_good_state();
    state.angle_input = 0.0f;
    state.angle_setpoint = 2.0f;  // Error = 2.0 > 1.0 threshold
    ASSERT_EQ(check_motor_arm_allowed(&state), ARM_REJECT_ANGLE_ERROR);
}

TEST(test_motor_arm_allow_small_angle_error) {
    BalanceState state = create_good_state();
    state.angle_input = 0.0f;
    state.angle_setpoint = 0.5f;  // Error = 0.5 < 1.0 threshold
    ASSERT_EQ(check_motor_arm_allowed(&state), ARM_OK);
}

TEST(test_motor_arm_allow_at_threshold) {
    BalanceState state = create_good_state();
    state.angle_input = 0.0f;
    state.angle_setpoint = 1.0f;  // Error = 1.0 == threshold
    ASSERT_EQ(check_motor_arm_allowed(&state), ARM_OK);
}

// ============================================================================
// Motor Ramp Scale Tests
// ============================================================================

TEST(test_motor_ramp_no_ramping) {
    BalanceState state = create_good_state();
    state.motor_arm_start_time = 0;  // No ramping
    ASSERT_FLOAT_EQ(get_motor_arm_ramp_scale(&state), 1.0f, 0.001f);
}

TEST(test_motor_ramp_at_start) {
    BalanceState state = create_good_state();
    state.motor_arm_start_time = 1000;
    state.current_time = 1000;  // Just started
    ASSERT_FLOAT_EQ(get_motor_arm_ramp_scale(&state), 0.0f, 0.001f);
}

TEST(test_motor_ramp_halfway) {
    BalanceState state = create_good_state();
    state.motor_arm_start_time = 1000;
    state.current_time = 1000 + (MOTOR_ARM_RAMP_MS / 2);  // Halfway
    ASSERT_FLOAT_EQ(get_motor_arm_ramp_scale(&state), 0.5f, 0.01f);
}

TEST(test_motor_ramp_complete) {
    BalanceState state = create_good_state();
    state.motor_arm_start_time = 1000;
    state.current_time = 1000 + MOTOR_ARM_RAMP_MS;  // Exactly at end
    ASSERT_FLOAT_EQ(get_motor_arm_ramp_scale(&state), 1.0f, 0.001f);
}

TEST(test_motor_ramp_past_complete) {
    BalanceState state = create_good_state();
    state.motor_arm_start_time = 1000;
    state.current_time = 1000 + MOTOR_ARM_RAMP_MS + 100;  // Past end
    ASSERT_FLOAT_EQ(get_motor_arm_ramp_scale(&state), 1.0f, 0.001f);
}

// ============================================================================
// Motor Command Send Decision Tests
// ============================================================================

TEST(test_motor_send_requires_imu_working) {
    BalanceState state = create_good_state();
    state.motor_output_enabled = true;
    state.imu_working = false;
    ASSERT_FALSE(should_send_motor_commands(&state));
}

TEST(test_motor_send_requires_fresh_data) {
    BalanceState state = create_good_state();
    state.motor_output_enabled = true;
    state.imu_data_fresh = false;
    ASSERT_FALSE(should_send_motor_commands(&state));
}

TEST(test_motor_send_requires_no_safety_cutoff) {
    BalanceState state = create_good_state();
    state.motor_output_enabled = true;
    state.safety_cutoff_active = true;
    ASSERT_FALSE(should_send_motor_commands(&state));
}

TEST(test_motor_send_requires_output_enabled) {
    BalanceState state = create_good_state();
    state.motor_output_enabled = false;
    ASSERT_FALSE(should_send_motor_commands(&state));
}

TEST(test_motor_send_when_all_good) {
    BalanceState state = create_good_state();
    state.motor_output_enabled = true;
    ASSERT_TRUE(should_send_motor_commands(&state));
}

// ============================================================================
// Balance State Transition Tests
// ============================================================================

TEST(test_balance_transition_rising_edge) {
    BalanceState state = create_good_state();
    BalanceStateTransition transition;
    init_balance_transition(&transition);
    
    // Start not balanceable
    state.roll = 30.0f;
    ASSERT_FALSE(is_balance_state_rising_edge(&state, &transition));
    
    // Still not balanceable
    state.roll = 28.0f;
    ASSERT_FALSE(is_balance_state_rising_edge(&state, &transition));
    
    // Now becomes balanceable - this is the rising edge!
    state.roll = 2.0f;
    ASSERT_TRUE(is_balance_state_rising_edge(&state, &transition));
    
    // Still balanceable - no longer a rising edge
    state.roll = 1.0f;
    ASSERT_FALSE(is_balance_state_rising_edge(&state, &transition));
}

TEST(test_balance_transition_no_edge_when_starts_good) {
    BalanceState state = create_good_state();
    BalanceStateTransition transition;
    
    // Initialize with robot already balanceable
    transition.was_not_balanceable = false;
    state.roll = 2.0f;
    
    // No rising edge because we didn't transition from bad to good
    ASSERT_FALSE(is_balance_state_rising_edge(&state, &transition));
}

// ============================================================================
// Main Test Runner
// ============================================================================

int main(void) {
    printf("\n");
    printf("╔════════════════════════════════════════════════════╗\n");
    printf("║      Balance Controller Logic Unit Tests          ║\n");
    printf("╚════════════════════════════════════════════════════╝\n");
    printf("\n");
    
    // Run all tests
    run_test_imu_settle_requires_fresh_data();
    run_test_imu_settle_requires_first_data();
    run_test_imu_settle_requires_time();
    run_test_imu_settle_exactly_at_threshold();
    run_test_imu_settle_past_threshold();
    
    run_test_angle_balanceable_at_zero();
    run_test_angle_balanceable_small_positive();
    run_test_angle_balanceable_small_negative();
    run_test_angle_not_balanceable_large_positive();
    run_test_angle_not_balanceable_large_negative();
    run_test_angle_balanceable_at_threshold();
    
    run_test_balanceable_requires_imu_settled();
    run_test_balanceable_requires_good_angle();
    run_test_balanceable_when_all_good();
    
    run_test_safety_cutoff_when_not_balanceable();
    run_test_no_safety_cutoff_when_balanceable();
    
    run_test_pid_freeze_when_imu_not_working();
    run_test_pid_freeze_when_safety_cutoff();
    run_test_pid_no_freeze_when_all_good();
    run_test_pid_rearm_when_was_frozen();
    run_test_pid_no_rearm_when_not_frozen();
    run_test_pid_no_rearm_when_imu_bad();
    run_test_pid_no_rearm_when_data_stale();
    run_test_pid_no_rearm_when_safety_active();
    
    run_test_motor_arm_reject_imu_not_working();
    run_test_motor_arm_reject_imu_not_settled();
    run_test_motor_arm_reject_safety_cutoff();
    run_test_motor_arm_reject_large_angle_error();
    run_test_motor_arm_allow_small_angle_error();
    run_test_motor_arm_allow_at_threshold();
    
    run_test_motor_ramp_no_ramping();
    run_test_motor_ramp_at_start();
    run_test_motor_ramp_halfway();
    run_test_motor_ramp_complete();
    run_test_motor_ramp_past_complete();
    
    run_test_motor_send_requires_imu_working();
    run_test_motor_send_requires_fresh_data();
    run_test_motor_send_requires_no_safety_cutoff();
    run_test_motor_send_requires_output_enabled();
    run_test_motor_send_when_all_good();
    
    run_test_balance_transition_rising_edge();
    run_test_balance_transition_no_edge_when_starts_good();
    
    // Print results
    printf("\n");
    printf("════════════════════════════════════════════════════\n");
    printf("Test Results:\n");
    printf("  Total:  %d\n", tests_run);
    printf("  Passed: %d\n", tests_passed);
    printf("  Failed: %d\n", tests_failed);
    printf("════════════════════════════════════════════════════\n");
    
    if (tests_failed == 0) {
        printf("✓ All tests passed!\n\n");
        return 0;
    } else {
        printf("✗ Some tests failed!\n\n");
        return 1;
    }
}
