/**
 * test_safety_failsafes.c
 * 
 * Unit tests for safety failsafe logic (command timeout, tip-over latch, remote kill).
 * Tests the safety functions from teensy_balance_cascaded/balance_state_logic.h.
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

// ============================================================================
// Command Timeout Tests
// ============================================================================

TEST(test_cmd_timeout_init) {
    CommandTimeoutState state;
    cmd_timeout_init(&state, 1000);
    
    ASSERT_EQ(state.last_valid_cmd_ms, 1000);
    ASSERT_FALSE(state.timeout_short_active);
    ASSERT_FALSE(state.timeout_long_active);
}

TEST(test_cmd_timeout_no_timeout_when_disarmed) {
    CommandTimeoutState state;
    cmd_timeout_init(&state, 0);
    
    // Advance way past both thresholds, but motors disarmed
    bool changed = cmd_timeout_update(&state, 5000, false);
    
    ASSERT_FALSE(changed);
    ASSERT_FALSE(state.timeout_short_active);
    ASSERT_FALSE(state.timeout_long_active);
}

TEST(test_cmd_timeout_short_fires_at_250ms) {
    CommandTimeoutState state;
    cmd_timeout_init(&state, 1000);
    
    // 249ms: not yet
    bool changed = cmd_timeout_update(&state, 1249, true);
    ASSERT_FALSE(changed);
    ASSERT_FALSE(cmd_timeout_should_zero_velocity(&state));
    
    // 250ms: short timeout fires
    changed = cmd_timeout_update(&state, 1250, true);
    ASSERT_TRUE(changed);
    ASSERT_TRUE(cmd_timeout_should_zero_velocity(&state));
    ASSERT_FALSE(cmd_timeout_should_disable_motors(&state));
}

TEST(test_cmd_timeout_long_fires_at_1000ms) {
    CommandTimeoutState state;
    cmd_timeout_init(&state, 1000);
    
    // 999ms: short active, long not yet
    cmd_timeout_update(&state, 1999, true);
    ASSERT_TRUE(cmd_timeout_should_zero_velocity(&state));
    ASSERT_FALSE(cmd_timeout_should_disable_motors(&state));
    
    // 1000ms: long timeout fires
    bool changed = cmd_timeout_update(&state, 2000, true);
    ASSERT_TRUE(changed);
    ASSERT_TRUE(cmd_timeout_should_zero_velocity(&state));
    ASSERT_TRUE(cmd_timeout_should_disable_motors(&state));
}

TEST(test_cmd_timeout_clears_on_command) {
    CommandTimeoutState state;
    cmd_timeout_init(&state, 1000);
    
    // Fire both timeouts
    cmd_timeout_update(&state, 2000, true);
    ASSERT_TRUE(cmd_timeout_should_zero_velocity(&state));
    ASSERT_TRUE(cmd_timeout_should_disable_motors(&state));
    
    // Record new command at t=2500
    cmd_timeout_record_command(&state, 2500);
    
    // Both timeouts should clear
    ASSERT_EQ(state.last_valid_cmd_ms, 2500);
    ASSERT_FALSE(cmd_timeout_should_zero_velocity(&state));
    ASSERT_FALSE(cmd_timeout_should_disable_motors(&state));
}

// ============================================================================
// Tip-Over Latch Tests
// ============================================================================

TEST(test_tipover_latch_init) {
    TipOverLatchState state;
    tipover_latch_init(&state);
    
    ASSERT_FALSE(state.latch_active);
}

TEST(test_tipover_latch_does_not_fire_when_disarmed) {
    TipOverLatchState state;
    tipover_latch_init(&state);
    
    // Safety cutoff active, but motors disarmed
    bool changed = tipover_latch_update(&state, false, true);
    
    ASSERT_FALSE(changed);
    ASSERT_FALSE(tipover_latch_should_block_arm(&state));
}

TEST(test_tipover_latch_fires_when_armed_and_tipped) {
    TipOverLatchState state;
    tipover_latch_init(&state);
    
    // Motors armed, not tipped yet
    tipover_latch_update(&state, true, false);
    ASSERT_FALSE(tipover_latch_should_block_arm(&state));
    
    // Robot tips over
    bool changed = tipover_latch_update(&state, true, true);
    
    ASSERT_TRUE(changed);
    ASSERT_TRUE(tipover_latch_should_block_arm(&state));
}

TEST(test_tipover_latch_stays_latched_after_upright) {
    TipOverLatchState state;
    tipover_latch_init(&state);
    
    // Fire latch
    tipover_latch_update(&state, true, true);
    ASSERT_TRUE(tipover_latch_should_block_arm(&state));
    
    // Robot uprights (safety cutoff clears)
    bool changed = tipover_latch_update(&state, true, false);
    
    // Latch should STAY active
    ASSERT_FALSE(changed);
    ASSERT_TRUE(tipover_latch_should_block_arm(&state));
}

TEST(test_tipover_latch_clears_on_explicit_command) {
    TipOverLatchState state;
    tipover_latch_init(&state);
    
    // Fire latch
    tipover_latch_update(&state, true, true);
    ASSERT_TRUE(tipover_latch_should_block_arm(&state));
    
    // User sends explicit clear
    tipover_latch_clear(&state);
    
    ASSERT_FALSE(tipover_latch_should_block_arm(&state));
}

// ============================================================================
// Remote Kill Tests
// ============================================================================

TEST(test_remote_kill_init) {
    RemoteKillState state;
    remote_kill_init(&state);
    
    ASSERT_FALSE(state.kill_active);
}

TEST(test_remote_kill_activates_on_button_press) {
    RemoteKillState state;
    remote_kill_init(&state);
    
    // Button not pressed
    bool changed = remote_kill_update(&state, false);
    ASSERT_FALSE(changed);
    ASSERT_FALSE(remote_kill_should_disable_motors(&state));
    
    // Button pressed
    changed = remote_kill_update(&state, true);
    ASSERT_TRUE(changed);
    ASSERT_TRUE(remote_kill_should_disable_motors(&state));
}

TEST(test_remote_kill_deactivates_on_button_release) {
    RemoteKillState state;
    remote_kill_init(&state);
    
    // Press
    remote_kill_update(&state, true);
    ASSERT_TRUE(remote_kill_should_disable_motors(&state));
    
    // Release
    bool changed = remote_kill_update(&state, false);
    ASSERT_TRUE(changed);
    ASSERT_FALSE(remote_kill_should_disable_motors(&state));
}

// ============================================================================
// Integration Tests
// ============================================================================

TEST(test_all_safeties_can_disable_motors) {
    CommandTimeoutState cmd_state;
    TipOverLatchState tipover_state;
    RemoteKillState kill_state;
    
    cmd_timeout_init(&cmd_state, 0);
    tipover_latch_init(&tipover_state);
    remote_kill_init(&kill_state);
    
    // Initial: all clear
    ASSERT_FALSE(cmd_timeout_should_disable_motors(&cmd_state));
    ASSERT_FALSE(tipover_latch_should_block_arm(&tipover_state));
    ASSERT_FALSE(remote_kill_should_disable_motors(&kill_state));
    
    // Fire command timeout
    cmd_timeout_update(&cmd_state, CMD_TIMEOUT_LONG_MS, true);
    ASSERT_TRUE(cmd_timeout_should_disable_motors(&cmd_state));
    
    // Fire tip-over latch
    tipover_latch_update(&tipover_state, true, true);
    ASSERT_TRUE(tipover_latch_should_block_arm(&tipover_state));
    
    // Fire remote kill
    remote_kill_update(&kill_state, true);
    ASSERT_TRUE(remote_kill_should_disable_motors(&kill_state));
}

// ============================================================================
// Main
// ============================================================================

int main() {
    printf("\n");
    printf("╔════════════════════════════════════════════════════════════╗\n");
    printf("║  Safety Failsafe Tests                                     ║\n");
    printf("╚════════════════════════════════════════════════════════════╝\n");
    printf("\n");
    
    printf("Command Timeout Tests:\n");
    run_test_cmd_timeout_init();
    run_test_cmd_timeout_no_timeout_when_disarmed();
    run_test_cmd_timeout_short_fires_at_250ms();
    run_test_cmd_timeout_long_fires_at_1000ms();
    run_test_cmd_timeout_clears_on_command();
    
    printf("\nTip-Over Latch Tests:\n");
    run_test_tipover_latch_init();
    run_test_tipover_latch_does_not_fire_when_disarmed();
    run_test_tipover_latch_fires_when_armed_and_tipped();
    run_test_tipover_latch_stays_latched_after_upright();
    run_test_tipover_latch_clears_on_explicit_command();
    
    printf("\nRemote Kill Tests:\n");
    run_test_remote_kill_init();
    run_test_remote_kill_activates_on_button_press();
    run_test_remote_kill_deactivates_on_button_release();
    
    printf("\nIntegration Tests:\n");
    run_test_all_safeties_can_disable_motors();
    
    printf("\n");
    printf("════════════════════════════════════════════════════════════\n");
    if (tests_failed == 0) {
        printf("  ✓ ALL %d TESTS PASSED\n", tests_passed);
        printf("════════════════════════════════════════════════════════════\n");
        printf("\n");
        return 0;
    } else {
        printf("  ✗ %d/%d TESTS FAILED\n", tests_failed, tests_run);
        printf("════════════════════════════════════════════════════════════\n");
        printf("\n");
        return 1;
    }
}
