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

#define ASSERT_FLOAT_EQ(a, b) \
    do { \
        if (fabs((a) - (b)) > 0.001f) { \
            printf("  ✗ FAIL: %s:%d: %.3f != %.3f\n", __FILE__, __LINE__, (a), (b)); \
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
    ASSERT_FALSE(state.motion_commands_received);
}

TEST(test_cmd_timeout_no_timeout_when_disarmed) {
    CommandTimeoutState state;
    cmd_timeout_init(&state, 0);
    state.motion_commands_received = true;  // Simulate commands were sent
    
    // Advance way past threshold, but motors disarmed
    bool changed = cmd_timeout_update(&state, 5000, false);
    
    ASSERT_FALSE(changed);
    ASSERT_FALSE(state.timeout_short_active);
    ASSERT_FALSE(state.motion_commands_received);  // Reset when disarmed
}

TEST(test_cmd_timeout_no_enforce_before_motion_commands) {
    CommandTimeoutState state;
    cmd_timeout_init(&state, 1000);
    
    // Motors armed but no motion commands sent yet (bench balancing)
    // Should NOT enforce timeout even after 250ms
    bool changed = cmd_timeout_update(&state, 1250, true);
    ASSERT_FALSE(changed);
    ASSERT_FALSE(cmd_timeout_should_zero_setpoints(&state));
}

TEST(test_cmd_timeout_fires_after_motion_command_sent) {
    CommandTimeoutState state;
    cmd_timeout_init(&state, 1000);
    
    // Record a motion command (Jetson/teleop active)
    cmd_timeout_record_command(&state, 1000);
    ASSERT_TRUE(state.motion_commands_received);
    
    // 249ms: not yet
    bool changed = cmd_timeout_update(&state, 1249, true);
    ASSERT_FALSE(changed);
    ASSERT_FALSE(cmd_timeout_should_zero_setpoints(&state));
    
    // 250ms: timeout fires, zeros setpoints but keeps balancing
    changed = cmd_timeout_update(&state, 1250, true);
    ASSERT_TRUE(changed);
    ASSERT_TRUE(cmd_timeout_should_zero_setpoints(&state));
}

TEST(test_cmd_timeout_clears_on_new_command) {
    CommandTimeoutState state;
    cmd_timeout_init(&state, 1000);
    
    // Fire timeout
    cmd_timeout_record_command(&state, 1000);
    cmd_timeout_update(&state, 1250, true);
    ASSERT_TRUE(cmd_timeout_should_zero_setpoints(&state));
    
    // Record new command at t=2500
    cmd_timeout_record_command(&state, 2500);
    
    // Timeout should clear
    ASSERT_FALSE(cmd_timeout_should_zero_setpoints(&state));
    ASSERT_EQ(state.last_valid_cmd_ms, 2500);
}

// ============================================================================
// Tip-Over Latch Tests
// ============================================================================

TEST(test_tipover_latch_init) {
    TipOverLatchState state;
    tipover_latch_init(&state);
    
    ASSERT_FALSE(state.latch_active);
}

TEST(test_tipover_latch_no_trigger_when_disarmed) {
    TipOverLatchState state;
    tipover_latch_init(&state);
    
    // Safety cutoff active, but motors not armed
    bool triggered = tipover_latch_update(&state, false, true);
    
    ASSERT_FALSE(triggered);
    ASSERT_FALSE(tipover_latch_should_block_arm(&state));
}

TEST(test_tipover_latch_triggers_on_tip_while_armed) {
    TipOverLatchState state;
    tipover_latch_init(&state);
    
    // Motors armed + safety cutoff (tipped past 25°)
    bool triggered = tipover_latch_update(&state, true, true);
    
    ASSERT_TRUE(triggered);
    ASSERT_TRUE(tipover_latch_should_block_arm(&state));
}

TEST(test_tipover_latch_blocks_rearm) {
    TipOverLatchState state;
    tipover_latch_init(&state);
    
    // Trigger latch
    tipover_latch_update(&state, true, true);
    ASSERT_TRUE(tipover_latch_should_block_arm(&state));
    
    // Even if robot now upright, latch still blocks
    tipover_latch_update(&state, false, false);
    ASSERT_TRUE(tipover_latch_should_block_arm(&state));
}

TEST(test_tipover_latch_clears) {
    TipOverLatchState state;
    tipover_latch_init(&state);
    
    // Trigger and clear
    tipover_latch_update(&state, true, true);
    tipover_latch_clear(&state);
    
    ASSERT_FALSE(tipover_latch_should_block_arm(&state));
}

TEST(test_tipover_latch_no_trigger_when_upright) {
    TipOverLatchState state;
    tipover_latch_init(&state);
    
    // Motors armed but upright (no safety cutoff)
    bool triggered = tipover_latch_update(&state, true, false);
    
    ASSERT_FALSE(triggered);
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

TEST(test_remote_kill_clears_on_deliberate_clear) {
    RemoteKillState state;
    remote_kill_init(&state);
    
    // Activate kill
    remote_kill_update(&state, true);
    ASSERT_TRUE(remote_kill_should_disable_motors(&state));
    
    // Deliberate clear (on successful motor arm)
    remote_kill_clear(&state);
    ASSERT_FALSE(remote_kill_should_disable_motors(&state));
}

// ============================================================================
// Line Command Parser Tests
// ============================================================================

TEST(test_parse_line_cmd_kill) {
    ParsedLineCommand cmd = parse_line_command("#KILL");
    ASSERT_EQ(cmd.type, LINE_CMD_KILL);
}

TEST(test_parse_line_cmd_vel) {
    ParsedLineCommand cmd = parse_line_command("#VEL=1.500,STEER=0.250");
    ASSERT_EQ(cmd.type, LINE_CMD_VEL);
    ASSERT_FLOAT_EQ(cmd.vel_mps, 1.5f);
    ASSERT_FLOAT_EQ(cmd.steer_rads, 0.25f);
}

TEST(test_parse_line_cmd_vel_negative) {
    ParsedLineCommand cmd = parse_line_command("#VEL=-0.500,STEER=-0.100");
    ASSERT_EQ(cmd.type, LINE_CMD_VEL);
    ASSERT_FLOAT_EQ(cmd.vel_mps, -0.5f);
    ASSERT_FLOAT_EQ(cmd.steer_rads, -0.1f);
}

TEST(test_parse_line_cmd_unknown) {
    ParsedLineCommand cmd = parse_line_command("#UNKNOWN");
    ASSERT_EQ(cmd.type, LINE_CMD_NONE);
}

TEST(test_parse_line_cmd_no_hash) {
    ParsedLineCommand cmd = parse_line_command("VEL=1.0,STEER=0.0");
    ASSERT_EQ(cmd.type, LINE_CMD_NONE);
}

// ============================================================================
// Integration Tests
// ============================================================================

TEST(test_all_safeties_independent) {
    CommandTimeoutState cmd_state;
    TipOverLatchState tipover_state;
    RemoteKillState kill_state;
    
    cmd_timeout_init(&cmd_state, 0);
    tipover_latch_init(&tipover_state);
    remote_kill_init(&kill_state);
    
    // Initial: all clear
    ASSERT_FALSE(cmd_timeout_should_zero_setpoints(&cmd_state));
    ASSERT_FALSE(tipover_latch_should_block_arm(&tipover_state));
    ASSERT_FALSE(remote_kill_should_disable_motors(&kill_state));
    
    // Fire tip-over latch (independent)
    tipover_latch_update(&tipover_state, true, true);
    ASSERT_TRUE(tipover_latch_should_block_arm(&tipover_state));
    ASSERT_FALSE(cmd_timeout_should_zero_setpoints(&cmd_state));
    ASSERT_FALSE(remote_kill_should_disable_motors(&kill_state));
    
    // Fire remote kill (independent)
    remote_kill_update(&kill_state, true);
    ASSERT_TRUE(remote_kill_should_disable_motors(&kill_state));
    ASSERT_TRUE(tipover_latch_should_block_arm(&tipover_state));
    ASSERT_FALSE(cmd_timeout_should_zero_setpoints(&cmd_state));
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
    run_test_cmd_timeout_no_enforce_before_motion_commands();
    run_test_cmd_timeout_fires_after_motion_command_sent();
    run_test_cmd_timeout_clears_on_new_command();
    
    printf("\nTip-Over Latch Tests:\n");
    run_test_tipover_latch_init();
    run_test_tipover_latch_no_trigger_when_disarmed();
    run_test_tipover_latch_triggers_on_tip_while_armed();
    run_test_tipover_latch_blocks_rearm();
    run_test_tipover_latch_clears();
    run_test_tipover_latch_no_trigger_when_upright();
    
    printf("\nRemote Kill Tests:\n");
    run_test_remote_kill_init();
    run_test_remote_kill_activates_on_button_press();
    run_test_remote_kill_deactivates_on_button_release();
    run_test_remote_kill_clears_on_deliberate_clear();
    
    printf("\nLine Command Parser Tests:\n");
    run_test_parse_line_cmd_kill();
    run_test_parse_line_cmd_vel();
    run_test_parse_line_cmd_vel_negative();
    run_test_parse_line_cmd_unknown();
    run_test_parse_line_cmd_no_hash();
    
    printf("\nIntegration Tests:\n");
    run_test_all_safeties_independent();
    
    printf("\n");
    printf("╔════════════════════════════════════════════════════════════╗\n");
    printf("║  Test Summary                                              ║\n");
    printf("╚════════════════════════════════════════════════════════════╝\n");
    printf("  Tests run:    %d\n", tests_run);
    printf("  Tests passed: %d\n", tests_passed);
    printf("  Tests failed: %d\n", tests_failed);
    printf("\n");
    
    if (tests_failed > 0) {
        printf("❌ SOME TESTS FAILED\n\n");
        return 1;
    }
    
    printf("✅ ALL TESTS PASSED\n\n");
    return 0;
}
