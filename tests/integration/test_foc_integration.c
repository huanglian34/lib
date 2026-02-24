/**
 * @file test_foc_integration.c
 * @brief Integration test for complete FOC control chain
 * @author Control Algorithms Library
 * @date 2024
 * 
 * This test verifies the complete FOC control chain:
 * Clarke → Park → Current Loop PI → Inverse Park → Inverse Clarke → SVPWM
 * 
 * **Validates: Requirements 14.1**
 */

#include "unity.h"
#include "cal_clarke.h"
#include "cal_park.h"
#include "cal_current_loop.h"
#include "cal_svpwm.h"
#include "cal_types.h"
#include "cal_error.h"
#include "cal_config.h"
#include <math.h>

void setUp(void) {
    // Set up before each test
}

void tearDown(void) {
    // Clean up after each test
}

#ifndef CAL_PI
#define CAL_PI 3.14159265358979323846f
#endif

/**
 * @brief Test complete FOC control chain with typical motor control scenario
 * 
 * Scenario: Motor running at steady state with constant speed
 * - Three-phase currents: balanced sinusoidal
 * - Rotor angle: 45 degrees
 * - Current references: Id_ref = 0, Iq_ref = 10A (typical torque current)
 */
void test_foc_chain_steady_state(void) {
    cal_error_t result;
    
    // Simulated three-phase currents (balanced, 10A amplitude)
    cal_real_t angle_elec = 45.0f * CAL_PI / 180.0f;  // 45 degrees
    cal_abc_t i_abc = {
        .a = 10.0f * cosf(angle_elec),
        .b = 10.0f * cosf(angle_elec - 2.0f * CAL_PI / 3.0f),
        .c = 10.0f * cosf(angle_elec + 2.0f * CAL_PI / 3.0f)
    };
    
    // Step 1: Clarke transform (abc → αβ)
    cal_alphabeta_t i_alphabeta;
    result = clarke_transform(&i_abc, &i_alphabeta);
    TEST_ASSERT_EQUAL(CAL_OK, result);
    
    // Step 2: Park transform (αβ → dq)
    cal_dq_t i_dq;
    result = park_transform(&i_alphabeta, angle_elec, &i_dq);
    TEST_ASSERT_EQUAL(CAL_OK, result);
    
    // Step 3: Current loop PI control
    cal_current_loop_t current_loop;
    cal_current_loop_config_t config = {
        .kp_d = 0.5f,
        .ki_d = 10.0f,
        .kp_q = 0.5f,
        .ki_q = 10.0f,
        .integral_max = 100.0f,
        .integral_min = -100.0f,
        .output_max = 100.0f,
        .output_min = -100.0f,
        .Ld = 0.001f,  // 1mH
        .Lq = 0.001f,
        .Rs = 0.1f,
        .flux_linkage = 0.1f,
        .sample_time = 0.0001f  // 100us
    };
    
    result = cal_current_loop_init(&current_loop, &config);
    TEST_ASSERT_EQUAL(CAL_OK, result);
    
    // Current references
    cal_real_t id_ref = 0.0f;
    cal_real_t iq_ref = 10.0f;
    cal_real_t omega_e = 100.0f;  // 100 rad/s
    cal_dq_t v_dq;
    
    result = cal_current_loop_execute(&current_loop, id_ref, iq_ref, 
                                      i_dq.d, i_dq.q, omega_e, &v_dq);
    TEST_ASSERT_EQUAL(CAL_OK, result);
    
    // Step 4: Inverse Park transform (dq → αβ)
    cal_alphabeta_t v_alphabeta;
    result = inverse_park_transform(&v_dq, angle_elec, &v_alphabeta);
    TEST_ASSERT_EQUAL(CAL_OK, result);
    
    // Step 5: Inverse Clarke transform (αβ → abc)
    cal_abc_t v_abc;
    result = inverse_clarke_transform(&v_alphabeta, &v_abc);
    TEST_ASSERT_EQUAL(CAL_OK, result);
    
    // Step 6: SVPWM modulation
    cal_real_t vdc = 300.0f;  // 300V DC bus
    cal_svpwm_config_t svpwm_config = {
        .vdc = vdc,
        .ts = 0.0001f,
        .overmodulation = 1  // Saturate on overmodulation
    };
    cal_svpwm_output_t svpwm_output;
    
    result = cal_svpwm_modulate(&v_alphabeta, &svpwm_config, &svpwm_output);
    TEST_ASSERT_EQUAL(CAL_OK, result);
    
    // Verify duty cycles are in valid range [0, 1]
    TEST_ASSERT_TRUE(svpwm_output.duty.a >= 0.0f && svpwm_output.duty.a <= 1.0f);
    TEST_ASSERT_TRUE(svpwm_output.duty.b >= 0.0f && svpwm_output.duty.b <= 1.0f);
    TEST_ASSERT_TRUE(svpwm_output.duty.c >= 0.0f && svpwm_output.duty.c <= 1.0f);
    
    // Verify voltage outputs are reasonable
    TEST_ASSERT_TRUE(fabsf(v_dq.d) < 200.0f);  // Should be within reasonable range
    TEST_ASSERT_TRUE(fabsf(v_dq.q) < 200.0f);
}

/**
 * @brief Test FOC chain during motor startup
 * 
 * Scenario: Motor starting from zero speed
 * - Initial currents: zero
 * - Rotor angle: 0 degrees
 * - Current references: Id_ref = 0, Iq_ref = 5A (startup torque)
 */
void test_foc_chain_startup(void) {
    cal_error_t result;
    
    // Zero initial currents
    cal_abc_t i_abc = {.a = 0.0f, .b = 0.0f, .c = 0.0f};
    cal_real_t angle_elec = 0.0f;
    
    // Clarke transform
    cal_alphabeta_t i_alphabeta;
    result = clarke_transform(&i_abc, &i_alphabeta);
    TEST_ASSERT_EQUAL(CAL_OK, result);
    TEST_ASSERT_FLOAT_WITHIN(0.001f, 0.0f, i_alphabeta.alpha);
    TEST_ASSERT_FLOAT_WITHIN(0.001f, 0.0f, i_alphabeta.beta);
    
    // Park transform
    cal_dq_t i_dq;
    result = park_transform(&i_alphabeta, angle_elec, &i_dq);
    TEST_ASSERT_EQUAL(CAL_OK, result);
    TEST_ASSERT_FLOAT_WITHIN(0.001f, 0.0f, i_dq.d);
    TEST_ASSERT_FLOAT_WITHIN(0.001f, 0.0f, i_dq.q);
    
    // Current loop control with startup current reference
    cal_current_loop_t current_loop;
    cal_current_loop_config_t config = {
        .kp_d = 0.5f,
        .ki_d = 10.0f,
        .kp_q = 0.5f,
        .ki_q = 10.0f,
        .integral_max = 100.0f,
        .integral_min = -100.0f,
        .output_max = 100.0f,
        .output_min = -100.0f,
        .Ld = 0.001f,
        .Lq = 0.001f,
        .Rs = 0.1f,
        .flux_linkage = 0.1f,
        .sample_time = 0.0001f
    };
    
    result = cal_current_loop_init(&current_loop, &config);
    TEST_ASSERT_EQUAL(CAL_OK, result);
    
    cal_real_t id_ref = 0.0f;
    cal_real_t iq_ref = 5.0f;  // Startup torque
    cal_real_t omega_e = 0.0f;  // Zero speed
    cal_dq_t v_dq;
    
    result = cal_current_loop_execute(&current_loop, id_ref, iq_ref,
                                      i_dq.d, i_dq.q, omega_e, &v_dq);
    TEST_ASSERT_EQUAL(CAL_OK, result);
    
    // At startup with zero current, controller should output voltage
    // to drive current towards reference
    TEST_ASSERT_TRUE(fabsf(v_dq.q) > 0.0f);  // Should have q-axis voltage
    
    // Inverse Park
    cal_alphabeta_t v_alphabeta;
    result = inverse_park_transform(&v_dq, angle_elec, &v_alphabeta);
    TEST_ASSERT_EQUAL(CAL_OK, result);
    
    // SVPWM
    cal_real_t vdc = 300.0f;
    cal_svpwm_config_t svpwm_config = {
        .vdc = vdc,
        .ts = 0.0001f,
        .overmodulation = 1
    };
    cal_svpwm_output_t svpwm_output;
    result = cal_svpwm_modulate(&v_alphabeta, &svpwm_config, &svpwm_output);
    TEST_ASSERT_EQUAL(CAL_OK, result);
    
    // Verify duty cycles are valid
    TEST_ASSERT_TRUE(svpwm_output.duty.a >= 0.0f && svpwm_output.duty.a <= 1.0f);
    TEST_ASSERT_TRUE(svpwm_output.duty.b >= 0.0f && svpwm_output.duty.b <= 1.0f);
    TEST_ASSERT_TRUE(svpwm_output.duty.c >= 0.0f && svpwm_output.duty.c <= 1.0f);
}

/**
 * @brief Test FOC chain over multiple control cycles
 * 
 * Simulates multiple control cycles to verify stability
 */
void test_foc_chain_multiple_cycles(void) {
    cal_error_t result;
    
    // Initialize current loop
    cal_current_loop_t current_loop;
    cal_current_loop_config_t config = {
        .kp_d = 0.5f,
        .ki_d = 10.0f,
        .kp_q = 0.5f,
        .ki_q = 10.0f,
        .integral_max = 100.0f,
        .integral_min = -100.0f,
        .output_max = 100.0f,
        .output_min = -100.0f,
        .Ld = 0.001f,
        .Lq = 0.001f,
        .Rs = 0.1f,
        .flux_linkage = 0.1f,
        .sample_time = 0.0001f
    };
    
    result = cal_current_loop_init(&current_loop, &config);
    TEST_ASSERT_EQUAL(CAL_OK, result);
    
    cal_real_t id_ref = 0.0f;
    cal_real_t iq_ref = 10.0f;
    cal_real_t omega_e = 100.0f;
    cal_real_t vdc = 300.0f;
    
    // Simulate 10 control cycles
    for (int cycle = 0; cycle < 10; cycle++) {
        cal_real_t angle_elec = (cycle * 10.0f) * CAL_PI / 180.0f;
        
        // Simulated feedback currents
        cal_abc_t i_abc = {
            .a = 10.0f * cosf(angle_elec),
            .b = 10.0f * cosf(angle_elec - 2.0f * CAL_PI / 3.0f),
            .c = 10.0f * cosf(angle_elec + 2.0f * CAL_PI / 3.0f)
        };
        
        // Complete FOC chain
        cal_alphabeta_t i_alphabeta;
        result = clarke_transform(&i_abc, &i_alphabeta);
        TEST_ASSERT_EQUAL(CAL_OK, result);
        
        cal_dq_t i_dq;
        result = park_transform(&i_alphabeta, angle_elec, &i_dq);
        TEST_ASSERT_EQUAL(CAL_OK, result);
        
        cal_dq_t v_dq;
        result = cal_current_loop_execute(&current_loop, id_ref, iq_ref,
                                          i_dq.d, i_dq.q, omega_e, &v_dq);
        TEST_ASSERT_EQUAL(CAL_OK, result);
        
        cal_alphabeta_t v_alphabeta;
        result = inverse_park_transform(&v_dq, angle_elec, &v_alphabeta);
        TEST_ASSERT_EQUAL(CAL_OK, result);
        
        cal_svpwm_config_t svpwm_config = {
            .vdc = vdc,
            .ts = 0.0001f,
            .overmodulation = 1
        };
        cal_svpwm_output_t svpwm_output;
        result = cal_svpwm_modulate(&v_alphabeta, &svpwm_config, &svpwm_output);
        TEST_ASSERT_EQUAL(CAL_OK, result);
        
        // Verify all outputs are valid
        TEST_ASSERT_TRUE(svpwm_output.duty.a >= 0.0f && svpwm_output.duty.a <= 1.0f);
        TEST_ASSERT_TRUE(svpwm_output.duty.b >= 0.0f && svpwm_output.duty.b <= 1.0f);
        TEST_ASSERT_TRUE(svpwm_output.duty.c >= 0.0f && svpwm_output.duty.c <= 1.0f);
        TEST_ASSERT_TRUE(fabsf(v_dq.d) < 200.0f);
        TEST_ASSERT_TRUE(fabsf(v_dq.q) < 200.0f);
    }
}

int main(void) {
    UnityBegin("test_foc_integration.c");
    
    RUN_TEST(test_foc_chain_steady_state);
    RUN_TEST(test_foc_chain_startup);
    RUN_TEST(test_foc_chain_multiple_cycles);
    
    return UnityEnd();
}
