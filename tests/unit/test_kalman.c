/**
 * @file test_kalman.c
 * @brief Unit tests for Kalman filter
 */

#include "unity.h"
#include "cal_kalman.h"
#include <stdlib.h>
#include <math.h>

/* Test fixture */
static cal_kalman_t kalman;
static cal_kalman_config_t config;
static cal_matrix_t A, B, H, Q, R;
static cal_real_t A_data[4], B_data[2], H_data[2], Q_data[4], R_data[1];

/* Helper function to initialize matrices (since setUp is not being called by Unity) */
static void init_matrices(void) {
    cal_real_t dt = (cal_real_t)0.1;
    
    /* State transition matrix */
    A.rows = 2;
    A.cols = 2;
    A.data = A_data;
    A.data[0] = (cal_real_t)1.0;  A.data[1] = dt;
    A.data[2] = (cal_real_t)0.0;  A.data[3] = (cal_real_t)1.0;
    
    /* Control input matrix */
    B.rows = 2;
    B.cols = 1;
    B.data = B_data;
    B.data[0] = (cal_real_t)0.0;
    B.data[1] = (cal_real_t)1.0;
    
    /* Measurement matrix */
    H.rows = 1;
    H.cols = 2;
    H.data = H_data;
    H.data[0] = (cal_real_t)1.0;
    H.data[1] = (cal_real_t)0.0;
    
    /* Process noise covariance */
    Q.rows = 2;
    Q.cols = 2;
    Q.data = Q_data;
    Q.data[0] = (cal_real_t)0.01;  Q.data[1] = (cal_real_t)0.0;
    Q.data[2] = (cal_real_t)0.0;   Q.data[3] = (cal_real_t)0.01;
    
    /* Measurement noise covariance */
    R.rows = 1;
    R.cols = 1;
    R.data = R_data;
    R.data[0] = (cal_real_t)0.1;
    
    /* Configure Kalman filter */
    config.state_dim = 2;
    config.input_dim = 1;
    config.measurement_dim = 1;
    config.A = A;
    config.B = B;
    config.H = H;
    config.Q = Q;
    config.R = R;
}

void setUp(void)
{
    init_matrices();
}

void tearDown(void)
{
    cal_kalman_free(&kalman);
}

/**
 * @brief Test Kalman filter initialization
 */
void test_kalman_init(void)
{
    init_matrices();  /* Workaround: manually call matrix initialization */
    
    cal_error_t err = cal_kalman_init(&kalman, &config, NULL, NULL);
    TEST_ASSERT_EQUAL(CAL_OK, err);
    TEST_ASSERT_EQUAL(2, kalman.state_dim);
    TEST_ASSERT_EQUAL(1, kalman.input_dim);
    TEST_ASSERT_EQUAL(1, kalman.measurement_dim);
    TEST_ASSERT_NOT_NULL(kalman.x.data);
    TEST_ASSERT_NOT_NULL(kalman.P.data);
}

/**
 * @brief Test Kalman filter initialization with null pointer
 */
void test_kalman_init_null_pointer(void)
{
    cal_error_t err = cal_kalman_init(NULL, &config, NULL, NULL);
    TEST_ASSERT_EQUAL(CAL_ERROR_NULL_POINTER, err);
    
    err = cal_kalman_init(&kalman, NULL, NULL, NULL);
    TEST_ASSERT_EQUAL(CAL_ERROR_NULL_POINTER, err);
}

/**
 * @brief Test Kalman filter prediction step
 */
void test_kalman_predict(void)
{
    init_matrices();  /* Workaround: manually call matrix initialization */
    
    cal_error_t err = cal_kalman_init(&kalman, &config, NULL, NULL);
    TEST_ASSERT_EQUAL(CAL_OK, err);
    
    /* Set initial state: position=0, velocity=1 */
    kalman.x.data[0] = (cal_real_t)0.0;
    kalman.x.data[1] = (cal_real_t)1.0;
    
    /* Predict with no control input */
    err = cal_kalman_predict(&kalman, NULL);
    TEST_ASSERT_EQUAL(CAL_OK, err);
    
    /* After prediction with dt=0.1 and velocity=1:
     * position_pred = position + velocity*dt = 0 + 1*0.1 = 0.1
     * velocity_pred = velocity = 1.0
     */
    TEST_ASSERT_FLOAT_WITHIN(0.001, 0.1, kalman.x_pred.data[0]);
    TEST_ASSERT_FLOAT_WITHIN(0.001, 1.0, kalman.x_pred.data[1]);
}

/**
 * @brief Test Kalman filter update step
 */
void test_kalman_update(void)
{
    init_matrices();  /* Workaround: manually call matrix initialization */
    
    cal_error_t err = cal_kalman_init(&kalman, &config, NULL, NULL);
    TEST_ASSERT_EQUAL(CAL_OK, err);
    
    /* Set initial state */
    kalman.x.data[0] = (cal_real_t)0.0;
    kalman.x.data[1] = (cal_real_t)1.0;
    
    /* Predict */
    err = cal_kalman_predict(&kalman, NULL);
    TEST_ASSERT_EQUAL(CAL_OK, err);
    
    /* Update with measurement */
    cal_matrix_t z;
    cal_real_t z_data[1];
    z.rows = 1;
    z.cols = 1;
    z.data = z_data;
    z.data[0] = (cal_real_t)0.15;  /* Measured position */
    
    err = cal_kalman_update(&kalman, &z);
    TEST_ASSERT_EQUAL(CAL_OK, err);
    
    /* State should be updated (between prediction and measurement) */
    TEST_ASSERT_TRUE(kalman.x.data[0] > 0.09);
    TEST_ASSERT_TRUE(kalman.x.data[0] < 0.16);
}

/**
 * @brief Test complete Kalman filter cycle
 */
void test_kalman_complete_cycle(void)
{
    init_matrices();  /* Workaround: manually call matrix initialization */
    
    cal_error_t err = cal_kalman_init(&kalman, &config, NULL, NULL);
    TEST_ASSERT_EQUAL(CAL_OK, err);
    
    /* Simulate a simple constant velocity motion */
    cal_real_t true_velocity = (cal_real_t)2.0;
    cal_real_t true_position = (cal_real_t)0.0;
    cal_real_t dt = (cal_real_t)0.1;
    
    /* Run filter for several steps */
    for (int i = 0; i < 10; i++) {
        /* Predict */
        err = cal_kalman_predict(&kalman, NULL);
        TEST_ASSERT_EQUAL(CAL_OK, err);
        
        /* Update true position */
        true_position += true_velocity * dt;
        
        /* Create noisy measurement */
        cal_matrix_t z;
        cal_real_t z_data[1];
        z.rows = 1;
        z.cols = 1;
        z.data = z_data;
        z.data[0] = true_position;  /* Perfect measurement for simplicity */
        
        /* Update */
        err = cal_kalman_update(&kalman, &z);
        TEST_ASSERT_EQUAL(CAL_OK, err);
    }
    
    /* After 10 steps, the filter should have converged to the true velocity */
    /* Position should be close to true_position */
    TEST_ASSERT_FLOAT_WITHIN(0.5, true_position, kalman.x.data[0]);
    /* Velocity should be close to true_velocity */
    TEST_ASSERT_FLOAT_WITHIN(0.5, true_velocity, kalman.x.data[1]);
}

/**
 * @brief Test Kalman filter reset
 */
void test_kalman_reset(void)
{
    init_matrices();  /* Workaround: manually call matrix initialization */
    
    cal_error_t err = cal_kalman_init(&kalman, &config, NULL, NULL);
    TEST_ASSERT_EQUAL(CAL_OK, err);
    
    /* Modify state */
    kalman.x.data[0] = (cal_real_t)10.0;
    kalman.x.data[1] = (cal_real_t)5.0;
    
    /* Reset */
    err = cal_kalman_reset(&kalman, NULL, NULL);
    TEST_ASSERT_EQUAL(CAL_OK, err);
    
    /* State should be zero */
    TEST_ASSERT_FLOAT_WITHIN(0.001, 0.0, kalman.x.data[0]);
    TEST_ASSERT_FLOAT_WITHIN(0.001, 0.0, kalman.x.data[1]);
    
    /* Covariance should be identity */
    TEST_ASSERT_FLOAT_WITHIN(0.001, 1.0, kalman.P.data[0]);
    TEST_ASSERT_FLOAT_WITHIN(0.001, 0.0, kalman.P.data[1]);
    TEST_ASSERT_FLOAT_WITHIN(0.001, 0.0, kalman.P.data[2]);
    TEST_ASSERT_FLOAT_WITHIN(0.001, 1.0, kalman.P.data[3]);
}

/**
 * @brief Test get state
 */
void test_kalman_get_state(void)
{
    init_matrices();  /* Workaround: manually call matrix initialization */
    
    cal_error_t err = cal_kalman_init(&kalman, &config, NULL, NULL);
    TEST_ASSERT_EQUAL(CAL_OK, err);
    
    /* Set state */
    kalman.x.data[0] = (cal_real_t)3.5;
    kalman.x.data[1] = (cal_real_t)1.2;
    
    /* Get state */
    cal_matrix_t state;
    cal_real_t state_data[2];
    state.rows = 2;
    state.cols = 1;
    state.data = state_data;
    
    err = cal_kalman_get_state(&kalman, &state);
    TEST_ASSERT_EQUAL(CAL_OK, err);
    TEST_ASSERT_FLOAT_WITHIN(0.001, 3.5, state.data[0]);
    TEST_ASSERT_FLOAT_WITHIN(0.001, 1.2, state.data[1]);
}

int main(void)
{
    UnityBegin("test_kalman.c");
    
    RUN_TEST(test_kalman_init);
    RUN_TEST(test_kalman_init_null_pointer);
    RUN_TEST(test_kalman_predict);
    RUN_TEST(test_kalman_update);
    RUN_TEST(test_kalman_complete_cycle);
    RUN_TEST(test_kalman_reset);
    RUN_TEST(test_kalman_get_state);
    
    return UnityEnd();
}
