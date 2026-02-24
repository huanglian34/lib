#include <stdio.h>
#include "include/cal_kalman.h"
#include "include/cal_error.h"

int main(void) {
    printf("Testing Kalman filter initialization...\n");
    
    cal_kalman_t kalman;
    cal_kalman_config_t config;
    cal_matrix_t A, B, H, Q, R;
    cal_real_t A_data[4], B_data[2], H_data[2], Q_data[4], R_data[1];
    
    /* Setup matrices */
    A.rows = 2; A.cols = 2; A.data = A_data;
    A_data[0] = 1.0f; A_data[1] = 0.1f;
    A_data[2] = 0.0f; A_data[3] = 1.0f;
    
    B.rows = 2; B.cols = 1; B.data = B_data;
    B_data[0] = 0.0f; B_data[1] = 1.0f;
    
    H.rows = 1; H.cols = 2; H.data = H_data;
    H_data[0] = 1.0f; H_data[1] = 0.0f;
    
    Q.rows = 2; Q.cols = 2; Q.data = Q_data;
    Q_data[0] = 0.01f; Q_data[1] = 0.0f;
    Q_data[2] = 0.0f; Q_data[3] = 0.01f;
    
    R.rows = 1; R.cols = 1; R.data = R_data;
    R_data[0] = 0.1f;
    
    config.state_dim = 2;
    config.input_dim = 1;
    config.measurement_dim = 1;
    config.A = A;
    config.B = B;
    config.H = H;
    config.Q = Q;
    config.R = R;
    
    printf("Config: state_dim=%u, input_dim=%u, measurement_dim=%u\n",
           config.state_dim, config.input_dim, config.measurement_dim);
    printf("A.data=%p, B.data=%p, H.data=%p, Q.data=%p, R.data=%p\n",
           (void*)A.data, (void*)B.data, (void*)H.data, (void*)Q.data, (void*)R.data);
    
    cal_error_t err = cal_kalman_init(&kalman, &config, NULL, NULL);
    printf("Init result: %d (%s)\n", err, cal_error_string(err));
    
    if (err == CAL_OK) {
        printf("SUCCESS!\n");
        cal_kalman_free(&kalman);
    }
    
    return (err == CAL_OK) ? 0 : 1;
}
