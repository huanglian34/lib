/**
 * @file example_ukf_mras_pll.c
 * @brief Example demonstrating UKF, MRAS, and PLL observers
 * @author Control Algorithms Library
 * @date 2024
 * 
 * This example demonstrates the usage of three advanced observer algorithms:
 * 1. Unscented Kalman Filter (UKF) - for nonlinear state estimation
 * 2. MRAS Observer - for motor sensorless control
 * 3. PLL Observer - for phase tracking
 */

#include <stdio.h>
#include <math.h>
#include "cal_unscented_kalman_filter.h"
#include "cal_mras_observer.h"
#include "cal_pll_observer.h"
#include "cal_types.h"
#include "cal_config.h"

/* Example 1: UKF for simple 2D tracking */

/* State transition function: x_k+1 = x_k + v*dt */
cal_error_t ukf_state_transition(const cal_matrix_t* x,
                                 const cal_matrix_t* u,
                                 cal_real_t dt,
                                 cal_matrix_t* x_pred,
                                 void* user_data) {
    (void)u;
    (void)user_data;
    
    /* Simple constant velocity model */
    /* x_pred[0] = x[0] + x[2]*dt  (position_x) */
    /* x_pred[1] = x[1] + x[3]*dt  (position_y) */
    /* x_pred[2] = x[2]            (velocity_x) */
    /* x_pred[3] = x[3]            (velocity_y) */
    
    x_pred->data[0] = x->data[0] + x->data[2] * dt;
    x_pred->data[1] = x->data[1] + x->data[3] * dt;
    x_pred->data[2] = x->data[2];
    x_pred->data[3] = x->data[3];
    
    return CAL_OK;
}

/* Measurement function: z = [x, y] (position only) */
cal_error_t ukf_measurement(const cal_matrix_t* x,
                            cal_matrix_t* z_pred,
                            void* user_data) {
    (void)user_data;
    
    z_pred->data[0] = x->data[0];
    z_pred->data[1] = x->data[1];
    
    return CAL_OK;
}

void example_ukf(void) {
    printf("\n=== Example 1: Unscented Kalman Filter ===\n");
    
    /* Configure UKF */
    cal_ukf_config_t config = {
        .state_dim = 4,           /* [x, y, vx, vy] */
        .input_dim = 0,
        .measurement_dim = 2,     /* [x, y] */
        .state_transition = ukf_state_transition,
        .measurement_fn = ukf_measurement,
        .alpha = (cal_real_t)1e-3,
        .beta = (cal_real_t)2.0,
        .kappa = (cal_real_t)0.0,
        .user_data = NULL
    };
    
    /* Allocate noise covariance matrices */
    cal_real_t Q_data[16] = {
        (cal_real_t)0.1, (cal_real_t)0.0, (cal_real_t)0.0, (cal_real_t)0.0,
        (cal_real_t)0.0, (cal_real_t)0.1, (cal_real_t)0.0, (cal_real_t)0.0,
        (cal_real_t)0.0, (cal_real_t)0.0, (cal_real_t)0.01, (cal_real_t)0.0,
        (cal_real_t)0.0, (cal_real_t)0.0, (cal_real_t)0.0, (cal_real_t)0.01
    };
    config.Q.rows = 4;
    config.Q.cols = 4;
    config.Q.data = Q_data;
    
    cal_real_t R_data[4] = {
        (cal_real_t)1.0, (cal_real_t)0.0,
        (cal_real_t)0.0, (cal_real_t)1.0
    };
    config.R.rows = 2;
    config.R.cols = 2;
    config.R.data = R_data;
    
    /* Initialize UKF */
    cal_ukf_t ukf;
    cal_error_t err = cal_ukf_init(&ukf, &config, NULL, NULL);
    if (err != CAL_OK) {
        printf("Failed to initialize UKF: %d\n", err);
        return;
    }
    
    printf("UKF initialized successfully\n");
    printf("State dimension: %u\n", ukf.state_dim);
    printf("Measurement dimension: %u\n", ukf.measurement_dim);
    printf("Number of sigma points: %u\n", ukf.num_sigma_points);
    
    /* Simulate a few steps */
    cal_real_t dt = (cal_real_t)0.1;
    cal_real_t z_data[2];
    cal_matrix_t z = {.rows = 2, .cols = 1, .data = z_data};
    
    for (int i = 0; i < 5; i++) {
        /* Predict */
        err = cal_ukf_predict(&ukf, NULL, dt);
        if (err != CAL_OK) {
            printf("Prediction failed at step %d: %d\n", i, err);
            break;
        }
        
        /* Simulated measurement */
        z_data[0] = (cal_real_t)(i * 0.5);
        z_data[1] = (cal_real_t)(i * 0.3);
        
        /* Update */
        err = cal_ukf_update(&ukf, &z);
        if (err != CAL_OK) {
            printf("Update failed at step %d: %d\n", i, err);
            break;
        }
        
        printf("Step %d: Estimated position = [%.3f, %.3f]\n", 
               i, ukf.x.data[0], ukf.x.data[1]);
    }
    
    /* Cleanup */
    cal_ukf_free(&ukf);
    printf("UKF example completed\n");
}

/* Example 2: MRAS Observer for motor control */
void example_mras(void) {
    printf("\n=== Example 2: MRAS Observer ===\n");
    
    /* Configure MRAS observer */
    cal_mras_config_t config = {
        .Rs = (cal_real_t)0.5,              /* Stator resistance (Ohm) */
        .Ls = (cal_real_t)0.001,            /* Stator inductance (H) */
        .flux_linkage = (cal_real_t)0.1,    /* PM flux linkage (Wb) */
        .Kp = (cal_real_t)100.0,            /* Proportional gain */
        .Ki = (cal_real_t)1000.0,           /* Integral gain */
        .speed_max = (cal_real_t)1000.0,    /* Max speed (rad/s) */
        .speed_min = (cal_real_t)-1000.0,   /* Min speed (rad/s) */
        .Ts = (cal_real_t)0.0001            /* Sample time (100us) */
    };
    
    /* Initialize MRAS observer */
    cal_mras_observer_t observer;
    cal_error_t err = cal_mras_observer_init(&observer, &config);
    if (err != CAL_OK) {
        printf("Failed to initialize MRAS observer: %d\n", err);
        return;
    }
    
    printf("MRAS observer initialized successfully\n");
    printf("Motor parameters: Rs=%.2f Ohm, Ls=%.4f H, flux=%.3f Wb\n",
           observer.Rs, observer.Ls, observer.flux_linkage);
    
    /* Simulate motor running at constant speed */
    cal_real_t omega_actual = (cal_real_t)100.0;  /* 100 rad/s */
    cal_real_t theta_actual = (cal_real_t)0.0;
    cal_real_t I_alpha, I_beta, V_alpha, V_beta;
    cal_real_t theta_est, omega_est;
    
    for (int i = 0; i < 10; i++) {
        /* Update actual position */
        theta_actual += omega_actual * config.Ts;
        
        /* Simulated currents and voltages */
        I_alpha = (cal_real_t)(5.0 * cos(theta_actual));
        I_beta = (cal_real_t)(5.0 * sin(theta_actual));
        V_alpha = (cal_real_t)(10.0 * cos(theta_actual));
        V_beta = (cal_real_t)(10.0 * sin(theta_actual));
        
        /* Execute MRAS observer */
        err = cal_mras_observer_execute(&observer, V_alpha, V_beta, I_alpha, I_beta);
        if (err != CAL_OK) {
            printf("MRAS execution failed at step %d: %d\n", i, err);
            break;
        }
        
        /* Get estimates */
        cal_mras_observer_get_position(&observer, &theta_est);
        cal_mras_observer_get_speed(&observer, &omega_est);
        
        if (i % 2 == 0) {
            printf("Step %d: Speed=%.1f rad/s, Position=%.3f rad\n",
                   i, omega_est, theta_est);
        }
    }
    
    printf("MRAS observer example completed\n");
}

/* Example 3: PLL Observer for phase tracking */
void example_pll(void) {
    printf("\n=== Example 3: PLL Observer ===\n");
    
    /* Configure PLL observer for motor control */
    cal_pll_config_t config = {
        .type = CAL_PLL_TYPE_MOTOR,
        .Kp = (cal_real_t)50.0,             /* Proportional gain */
        .Ki = (cal_real_t)500.0,            /* Integral gain */
        .omega_ff = (cal_real_t)100.0,      /* Feedforward speed (rad/s) */
        .omega_max = (cal_real_t)500.0,     /* Max speed (rad/s) */
        .omega_min = (cal_real_t)-500.0,    /* Min speed (rad/s) */
        .Ts = (cal_real_t)0.0001            /* Sample time (100us) */
    };
    
    /* Initialize PLL observer */
    cal_pll_observer_t observer;
    cal_error_t err = cal_pll_observer_init(&observer, &config);
    if (err != CAL_OK) {
        printf("Failed to initialize PLL observer: %d\n", err);
        return;
    }
    
    printf("PLL observer initialized successfully\n");
    printf("Feedforward speed: %.1f rad/s\n", observer.omega_ff);
    
    /* Simulate tracking a rotating vector */
    cal_real_t omega_actual = (cal_real_t)120.0;  /* 120 rad/s */
    cal_real_t theta_actual = (cal_real_t)0.0;
    cal_real_t alpha, beta;
    cal_real_t theta_est, omega_est;
    
    for (int i = 0; i < 10; i++) {
        /* Update actual position */
        theta_actual += omega_actual * config.Ts;
        
        /* Simulated back-EMF or flux vector */
        alpha = (cal_real_t)cos(theta_actual);
        beta = (cal_real_t)sin(theta_actual);
        
        /* Execute PLL observer */
        err = cal_pll_observer_execute_motor(&observer, alpha, beta);
        if (err != CAL_OK) {
            printf("PLL execution failed at step %d: %d\n", i, err);
            break;
        }
        
        /* Get estimates */
        cal_pll_observer_get_phase(&observer, &theta_est);
        cal_pll_observer_get_frequency(&observer, &omega_est);
        
        if (i % 2 == 0) {
            printf("Step %d: Frequency=%.1f rad/s, Phase=%.3f rad\n",
                   i, omega_est, theta_est);
        }
    }
    
    printf("PLL observer example completed\n");
}

int main(void) {
    printf("=== Observer Algorithms Examples ===\n");
    printf("Demonstrating UKF, MRAS, and PLL observers\n");
    
    /* Run examples */
    example_ukf();
    example_mras();
    example_pll();
    
    printf("\n=== All examples completed successfully ===\n");
    return 0;
}
