/**
 * @file test_power_control_integration.c
 * @brief Integration test for complete power control systems
 * @author Control Algorithms Library
 * @date 2024
 * 
 * This test verifies complete power converter control chains including:
 * - Buck converters with soft start
 * - Protection mechanisms (overcurrent)
 * - Control loop stability
 * 
 * **Validates: Requirements 14.1**
 */

#include "unity.h"
#include "cal_buck.h"
#include "cal_soft_start.h"
#include "cal_overcurrent_protection.h"
#include "cal_types.h"
#include "cal_error.h"
#include "cal_pid.h"
#include <math.h>

void setUp(void) {
    // Set up before each test
}

void tearDown(void) {
    // Clean up after each test
}

/**
 * @brief Test Buck converter voltage mode with soft start
 * 
 * Scenario: Buck converter startup with soft start, reaching steady state
 */
void test_buck_voltage_mode_with_soft_start(void) {
    cal_error_t result;
    
    // Initialize Buck converter (voltage mode)
    cal_buck_voltage_mode_t buck;
    cal_pid_config_t pid_config = {
        .kp = 0.01f,
        .ki = 1.0f,
        .kd = 0.0f,
        .integral_max = 1.0f,
        .integral_min = 0.0f,
        .output_max = 0.9f,
        .output_min = 0.0f
    };
    
    cal_buck_voltage_mode_config_t buck_config = {
        .voltage_pid_config = pid_config,
        .duty_min = 0.0f,
        .duty_max = 0.9f,
        .feedforward_gain = 0.5f,
        .enable_feedforward = 0
    };
    
    result = cal_buck_voltage_mode_init(&buck, &buck_config);
    TEST_ASSERT_EQUAL(CAL_OK, result);
    
    // Initialize soft start
    cal_soft_start_t soft_start;
    cal_soft_start_config_t ss_config = {
        .startup_time = 0.01f,  // 10ms startup
        .sample_time = 0.0001f
    };
    
    result = cal_soft_start_init(&soft_start, &ss_config);
    TEST_ASSERT_EQUAL(CAL_OK, result);
    
    // Start soft start
    cal_real_t v_target = 12.0f;
    result = cal_soft_start_begin(&soft_start, v_target);
    TEST_ASSERT_EQUAL(CAL_OK, result);
    
    // Initialize overcurrent protection
    cal_overcurrent_protection_t ocp;
    cal_overcurrent_protection_config_t ocp_config = {
        .i_threshold = 5.0f,  // 5A limit
        .i_warning = 4.5f,    // 4.5A warning
        .delay_time = 0.001f, // 1ms trip time
        .sample_time = 0.0001f,
        .enable_instant = 1,
        .enable_delay = 1
    };
    
    result = cal_overcurrent_protection_init(&ocp, &ocp_config);
    TEST_ASSERT_EQUAL(CAL_OK, result);
    
    // Simulate startup sequence
    cal_real_t v_in = 24.0f;   // 24V input
    cal_real_t v_out = 0.0f;   // Start from 0V
    cal_real_t i_out = 0.0f;   // Start from 0A
    
    // Run for 100 cycles (10ms)
    for (int cycle = 0; cycle < 100; cycle++) {
        // Check overcurrent protection
        result = cal_overcurrent_protection_execute(&ocp, i_out);
        TEST_ASSERT_EQUAL(CAL_OK, result);
        TEST_ASSERT_FALSE(cal_overcurrent_protection_is_triggered(&ocp));
        
        cal_real_t v_ref;
        cal_real_t duty_cycle;
        
        // Get soft start reference
        result = cal_soft_start_execute(&soft_start, &v_ref);
        TEST_ASSERT_EQUAL(CAL_OK, result);
        
        // Execute buck converter control
        result = cal_buck_voltage_mode_execute(&buck, v_ref, v_out, v_in, &duty_cycle);
        TEST_ASSERT_EQUAL(CAL_OK, result);
        
        // Verify duty cycle is in valid range
        TEST_ASSERT_TRUE(duty_cycle >= 0.0f && duty_cycle <= 1.0f);
        
        // Update output voltage (simplified first-order model)
        v_out = v_out * 0.9f + (v_in * duty_cycle * 0.95f) * 0.1f;
        
        // Simulate load current (proportional to output voltage)
        i_out = v_out / 10.0f;  // 10 ohm load
    }
    
    // After 100 cycles, soft start should be complete
    TEST_ASSERT_TRUE(cal_soft_start_is_completed(&soft_start));
    
    // Output voltage should be close to target
    TEST_ASSERT_FLOAT_WITHIN(2.0f, v_target, v_out);
    
    // Current should be within limits
    TEST_ASSERT_TRUE(i_out < ocp_config.i_threshold);
}

/**
 * @brief Test overcurrent protection triggering
 * 
 * Scenario: Simulate overcurrent condition and verify protection triggers
 */
void test_overcurrent_protection_trigger(void) {
    cal_error_t result;
    
    // Initialize overcurrent protection with low limit
    cal_overcurrent_protection_t ocp;
    cal_overcurrent_protection_config_t ocp_config = {
        .i_threshold = 3.0f,  // 3A limit
        .i_warning = 2.7f,    // 2.7A warning
        .delay_time = 0.001f, // 1ms trip time (10 cycles)
        .sample_time = 0.0001f,
        .enable_instant = 0,  // Disable instant, use delay only
        .enable_delay = 1
    };
    
    result = cal_overcurrent_protection_init(&ocp, &ocp_config);
    TEST_ASSERT_EQUAL(CAL_OK, result);
    
    cal_real_t i_out = 2.0f;  // Start below limit
    
    // Run until protection trips
    for (int cycle = 0; cycle < 100; cycle++) {
        // Simulate overcurrent at cycle 20
        if (cycle >= 20) {
            i_out = 5.0f;  // Exceed limit
        }
        
        // Check protection
        result = cal_overcurrent_protection_execute(&ocp, i_out);
        
        if (cal_overcurrent_protection_is_triggered(&ocp)) {
            // Protection should trip after delay_time
            TEST_ASSERT_TRUE(cycle >= 30);  // Should trip around cycle 30 (20 + 10)
            break;
        }
    }
    
    // Verify protection tripped
    TEST_ASSERT_TRUE(cal_overcurrent_protection_is_triggered(&ocp));
    
    // Verify trigger count
    TEST_ASSERT_EQUAL(1, cal_overcurrent_protection_get_trigger_count(&ocp));
}

/**
 * @brief Test complete power system with all components
 * 
 * Scenario: Buck converter with soft start, closed-loop control, and protection
 */
void test_complete_power_system(void) {
    cal_error_t result;
    
    // Initialize Buck converter
    cal_buck_voltage_mode_t buck;
    cal_pid_config_t pid_config = {
        .kp = 0.01f,
        .ki = 1.0f,
        .kd = 0.0f,
        .integral_max = 1.0f,
        .integral_min = 0.0f,
        .output_max = 0.9f,
        .output_min = 0.0f
    };
    
    cal_buck_voltage_mode_config_t buck_config = {
        .voltage_pid_config = pid_config,
        .duty_min = 0.0f,
        .duty_max = 0.9f,
        .feedforward_gain = 0.5f,
        .enable_feedforward = 0
    };
    
    result = cal_buck_voltage_mode_init(&buck, &buck_config);
    TEST_ASSERT_EQUAL(CAL_OK, result);
    
    // Initialize soft start
    cal_soft_start_t soft_start;
    cal_soft_start_config_t ss_config = {
        .startup_time = 0.005f,  // 5ms startup
        .sample_time = 0.0001f
    };
    result = cal_soft_start_init(&soft_start, &ss_config);
    TEST_ASSERT_EQUAL(CAL_OK, result);
    
    // Initialize overcurrent protection
    cal_overcurrent_protection_t ocp;
    cal_overcurrent_protection_config_t ocp_config = {
        .i_threshold = 5.0f,
        .i_warning = 4.5f,
        .delay_time = 0.001f,
        .sample_time = 0.0001f,
        .enable_instant = 1,
        .enable_delay = 1
    };
    result = cal_overcurrent_protection_init(&ocp, &ocp_config);
    TEST_ASSERT_EQUAL(CAL_OK, result);
    
    // System parameters
    cal_real_t v_target = 12.0f;
    cal_real_t v_in = 24.0f;
    cal_real_t v_out = 0.0f;
    cal_real_t i_out = 0.0f;
    
    // Start soft start
    result = cal_soft_start_begin(&soft_start, v_target);
    TEST_ASSERT_EQUAL(CAL_OK, result);
    
    // Phase 1: Soft start (0-50 cycles)
    for (int cycle = 0; cycle < 50; cycle++) {
        result = cal_overcurrent_protection_execute(&ocp, i_out);
        TEST_ASSERT_EQUAL(CAL_OK, result);
        TEST_ASSERT_FALSE(cal_overcurrent_protection_is_triggered(&ocp));
        
        cal_real_t v_ref;
        result = cal_soft_start_execute(&soft_start, &v_ref);
        TEST_ASSERT_EQUAL(CAL_OK, result);
        
        cal_real_t duty_cycle;
        result = cal_buck_voltage_mode_execute(&buck, v_ref, v_out, v_in, &duty_cycle);
        TEST_ASSERT_EQUAL(CAL_OK, result);
        
        v_out = v_out * 0.9f + (v_in * duty_cycle * 0.95f) * 0.1f;
        i_out = v_out / 10.0f;
        
        TEST_ASSERT_TRUE(duty_cycle >= 0.0f && duty_cycle <= 1.0f);
    }
    
    TEST_ASSERT_TRUE(cal_soft_start_is_completed(&soft_start));
    
    // Phase 2: Normal operation (50-150 cycles)
    for (int cycle = 50; cycle < 150; cycle++) {
        result = cal_overcurrent_protection_execute(&ocp, i_out);
        TEST_ASSERT_EQUAL(CAL_OK, result);
        TEST_ASSERT_FALSE(cal_overcurrent_protection_is_triggered(&ocp));
        
        cal_real_t duty_cycle;
        result = cal_buck_voltage_mode_execute(&buck, v_target, v_out, v_in, &duty_cycle);
        TEST_ASSERT_EQUAL(CAL_OK, result);
        
        v_out = v_out * 0.9f + (v_in * duty_cycle * 0.95f) * 0.1f;
        i_out = v_out / 10.0f;
        
        TEST_ASSERT_TRUE(duty_cycle >= 0.0f && duty_cycle <= 1.0f);
    }
    
    // Verify steady state
    TEST_ASSERT_FLOAT_WITHIN(2.0f, v_target, v_out);
    TEST_ASSERT_TRUE(i_out < ocp_config.i_threshold);
}

int main(void) {
    UnityBegin("test_power_control_integration.c");
    
    RUN_TEST(test_buck_voltage_mode_with_soft_start);
    RUN_TEST(test_overcurrent_protection_trigger);
    RUN_TEST(test_complete_power_system);
    
    return UnityEnd();
}
