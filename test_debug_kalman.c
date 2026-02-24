#include <stdio.h>
#include "cal_kalman.h"

int main(void) {
    cal_kalman_t kalman;
    cal_kalman_config_t config;
    cal_matrix_t A, B, H, Q, R;
    cal_real_t A_data[4], B_data[2], H_data[2], Q_data[4], R_data[1];
    
    cal_real_t dt = 0.1f;
    
    /* State transition matrix */
    A.rows = 2;
    A.cols = 2;
    A.data = A_data;
    A.data[0] = 1.0f;  A.data[1] = dt;
    A.data[2] = 0.0f;  A.data[3] = 1.0f;
    
    /* Control input matrix */
    B.rows = 2;
    B.cols = 1;
    B.data = B_data;
    B.data[0] = 0.0f;
    B.data[1] = 1.0f;
    
    /* Measurement matrix */
    H.rows = 1;
    H.cols = 2;
    H.data = H_data;
    H.data[0] = 1.0f;
    H.data[1] = 0.0f;
    
    /* Process noise covariance */
    Q.rows = 2;
    Q.cols = 2;
    Q.data = Q_data;
    Q.data[0] = 0.01f;  Q.data[1] = 0.0f;
    Q.data[2] = 0.0f;   Q.data[3] = 0.01f;
    
    /* Measurement noise covariance */
    R.rows = 1;
    R.cols = 1;
    R.data = R_data;
    R.data[0] = 0.1f;
    
    /* Configure Kalman filter */
    config.state_dim = 2;
    config.input_dim = 1;
    config.measurement_dim = 1;
    config.A = A;
    config.B = B;
    config.H = H;
    config.Q = Q;
    config.R = R;
    
    printf("Initializing Kalman filter...\n");
    printf("state_dim: %u\n", config.state_dim);
    printf("input_dim: %u\n", config.input_dim);
    printf("measurement_dim: %u\n", config.measurement_dim);
    
    cal_error_t err = cal_kalman_init(&kalman, &config, NULL, NULL);
    printf("Init result: %d\n", err);
    
    if (err == CAL_OK) {
        printf("Kalman filter initialized successfully!\n");
        printf("kalman.x: rows=%u, cols=%u\n", kalman.x.rows, kalman.x.cols);
        printf("kalman.P: rows=%u, cols=%u\n", kalman.P.rows, kalman.P.cols);
        cal_kalman_free(&kalman);
    } else {
        printf("Failed to initialize Kalman filter: %s\n", cal_error_string(err));
    }
    
    return 0;
}
