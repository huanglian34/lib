/**
 * @file fuzzy_pid.c
 * @brief Fuzzy PID controller implementation
 * 
 * This implementation uses a 7x7 fuzzy rule base for parameter adjustment.
 * The fuzzy logic system adjusts Kp, Ki, and Kd based on error (e) and error rate (ec).
 */

#include "cal_fuzzy_pid.h"
#include "cal_math.h"
#include <math.h>

/* Fuzzy rule base for delta_Kp (7x7 matrix) */
/* Rows: error (e), Columns: error_rate (ec) */
static const int8_t fuzzy_rule_kp[7][7] = {
    /* ec:  NB  NM  NS  ZO  PS  PM  PB */
    /* NB */ { 6,  6,  5,  5,  4,  3,  3 },
    /* NM */ { 6,  6,  5,  4,  3,  2,  2 },
    /* NS */ { 5,  5,  4,  3,  2,  1,  1 },
    /* ZO */ { 5,  4,  3,  2,  1,  0,  0 },
    /* PS */ { 4,  3,  2,  1,  0, -1, -1 },
    /* PM */ { 3,  2,  1,  0, -1, -2, -2 },
    /* PB */ { 3,  2,  1,  0, -2, -3, -3 }
};

/* Fuzzy rule base for delta_Ki (7x7 matrix) */
static const int8_t fuzzy_rule_ki[7][7] = {
    /* ec:  NB  NM  NS  ZO  PS  PM  PB */
    /* NB */ { 3,  3,  2,  2,  1,  0,  0 },
    /* NM */ { 3,  3,  2,  1,  0, -1, -1 },
    /* NS */ { 2,  2,  1,  0, -1, -2, -2 },
    /* ZO */ { 2,  1,  0, -1, -2, -3, -3 },
    /* PS */ { 1,  0, -1, -2, -3, -3, -4 },
    /* PM */ { 0, -1, -2, -3, -3, -4, -4 },
    /* PB */ { 0, -1, -2, -3, -4, -4, -5 }
};

/* Fuzzy rule base for delta_Kd (7x7 matrix) */
static const int8_t fuzzy_rule_kd[7][7] = {
    /* ec:  NB  NM  NS  ZO  PS  PM  PB */
    /* NB */ {-3, -3, -2, -2, -1,  0,  0 },
    /* NM */ {-3, -3, -2, -1,  0,  1,  1 },
    /* NS */ {-2, -2, -1,  0,  1,  2,  2 },
    /* ZO */ {-2, -1,  0,  1,  2,  3,  3 },
    /* PS */ {-1,  0,  1,  2,  3,  3,  4 },
    /* PM */ { 0,  1,  2,  3,  3,  4,  4 },
    /* PB */ { 0,  1,  2,  3,  4,  4,  5 }
};

/**
 * @brief Calculate triangular membership function value
 * 
 * @param x Input value (normalized to [-1, 1])
 * @param center Center of the triangle
 * @param width Half-width of the triangle base
 * @return Membership degree [0, 1]
 */
static cal_real_t triangular_mf(cal_real_t x, cal_real_t center, cal_real_t width) {
    cal_real_t diff = x - center;
    cal_real_t distance = (diff < (cal_real_t)0.0) ? -diff : diff;
    if (distance >= width) {
        return (cal_real_t)0.0;
    }
    return (cal_real_t)((cal_real_t)1.0 - distance / width);
}

/**
 * @brief Fuzzification: Convert crisp input to fuzzy membership degrees
 * 
 * @param x Input value (normalized to [-1, 1])
 * @param memberships Output array of 7 membership degrees
 */
static void fuzzify(cal_real_t x, cal_real_t memberships[7]) {
    /* Membership function centers for 7 fuzzy sets */
    const cal_real_t centers[7] = {
        (cal_real_t)-1.0, (cal_real_t)-0.667, (cal_real_t)-0.333, 
        (cal_real_t)0.0, (cal_real_t)0.333, (cal_real_t)0.667, (cal_real_t)1.0
    };
    const cal_real_t width = (cal_real_t)0.5;
    
    for (int i = 0; i < 7; i++) {
        memberships[i] = triangular_mf(x, centers[i], width);
    }
}

/**
 * @brief Fuzzy inference: Apply fuzzy rules and calculate output
 * 
 * @param e_memberships Error membership degrees
 * @param ec_memberships Error rate membership degrees
 * @param rule_base Fuzzy rule base (7x7 matrix)
 * @return Defuzzified output value
 */
static cal_real_t fuzzy_inference(const cal_real_t e_memberships[7],
                                  const cal_real_t ec_memberships[7],
                                  const int8_t rule_base[7][7]) {
    cal_real_t numerator = 0.0;
    cal_real_t denominator = 0.0;
    
    /* Apply fuzzy rules using center of gravity defuzzification */
    for (int i = 0; i < 7; i++) {
        for (int j = 0; j < 7; j++) {
            /* Calculate rule activation strength (min operator) */
            cal_real_t activation = e_memberships[i];
            if (ec_memberships[j] < activation) {
                activation = ec_memberships[j];
            }
            
            /* Get rule output value */
            cal_real_t rule_output = (cal_real_t)rule_base[i][j];
            
            /* Accumulate for center of gravity */
            numerator += activation * rule_output;
            denominator += activation;
        }
    }
    
    /* Defuzzification: Center of Gravity method */
    if (denominator < (cal_real_t)1e-6) {
        return (cal_real_t)0.0;
    }
    
    return numerator / denominator;
}

/**
 * @brief Normalize input value to [-1, 1] range
 * 
 * @param value Input value
 * @param max_value Maximum absolute value
 * @return Normalized value in [-1, 1]
 */
static cal_real_t normalize(cal_real_t value, cal_real_t max_value) {
    if (max_value < (cal_real_t)1e-6) {
        return (cal_real_t)0.0;
    }
    
    cal_real_t normalized = value / max_value;
    
    /* Clamp to [-1, 1] */
    if (normalized > (cal_real_t)1.0) {
        normalized = (cal_real_t)1.0;
    } else if (normalized < (cal_real_t)-1.0) {
        normalized = (cal_real_t)-1.0;
    }
    
    return normalized;
}

/**
 * @brief Initialize fuzzy PID controller
 */
cal_error_t cal_fuzzy_pid_init(cal_fuzzy_pid_t* fuzzy_pid, const cal_fuzzy_pid_config_t* config) {
    /* Parameter validation */
    if (fuzzy_pid == NULL || config == NULL) {
        return CAL_ERROR_NULL_POINTER;
    }
    
    if (config->error_max <= (cal_real_t)0.0 || config->error_rate_max <= (cal_real_t)0.0) {
        return CAL_ERROR_INVALID_PARAM;
    }
    
    if (config->output_min > config->output_max) {
        return CAL_ERROR_INVALID_PARAM;
    }
    
    /* Initialize parameters */
    fuzzy_pid->kp_base = config->kp_base;
    fuzzy_pid->ki_base = config->ki_base;
    fuzzy_pid->kd_base = config->kd_base;
    fuzzy_pid->kp = config->kp_base;
    fuzzy_pid->ki = config->ki_base;
    fuzzy_pid->kd = config->kd_base;
    fuzzy_pid->error_max = config->error_max;
    fuzzy_pid->error_rate_max = config->error_rate_max;
    fuzzy_pid->output_max = config->output_max;
    fuzzy_pid->output_min = config->output_min;
    
    /* Initialize state */
    fuzzy_pid->integral = (cal_real_t)0.0;
    fuzzy_pid->prev_error = (cal_real_t)0.0;
    
    return CAL_OK;
}

/**
 * @brief Execute fuzzy PID control calculation
 */
cal_error_t cal_fuzzy_pid_execute(cal_fuzzy_pid_t* fuzzy_pid, cal_real_t setpoint,
                                  cal_real_t feedback, cal_real_t* output) {
    /* Parameter validation */
    if (fuzzy_pid == NULL || output == NULL) {
        return CAL_ERROR_NULL_POINTER;
    }
    
    /* Calculate error and error rate */
    cal_real_t error = setpoint - feedback;
    cal_real_t error_rate = error - fuzzy_pid->prev_error;
    
    /* Normalize inputs to [-1, 1] range */
    cal_real_t e_norm = normalize(error, fuzzy_pid->error_max);
    cal_real_t ec_norm = normalize(error_rate, fuzzy_pid->error_rate_max);
    
    /* Fuzzification */
    cal_real_t e_memberships[7];
    cal_real_t ec_memberships[7];
    fuzzify(e_norm, e_memberships);
    fuzzify(ec_norm, ec_memberships);
    
    /* Fuzzy inference for parameter adjustments */
    cal_real_t delta_kp = fuzzy_inference(e_memberships, ec_memberships, fuzzy_rule_kp);
    cal_real_t delta_ki = fuzzy_inference(e_memberships, ec_memberships, fuzzy_rule_ki);
    cal_real_t delta_kd = fuzzy_inference(e_memberships, ec_memberships, fuzzy_rule_kd);
    
    /* Scale adjustments (rule outputs are in range [-6, 6]) */
    const cal_real_t scale_factor = (cal_real_t)0.1;
    delta_kp *= scale_factor;
    delta_ki *= scale_factor;
    delta_kd *= scale_factor;
    
    /* Update PID parameters */
    fuzzy_pid->kp = (cal_real_t)(fuzzy_pid->kp_base * (1.0 + delta_kp));
    fuzzy_pid->ki = (cal_real_t)(fuzzy_pid->ki_base * (1.0 + delta_ki));
    fuzzy_pid->kd = (cal_real_t)(fuzzy_pid->kd_base * (1.0 + delta_kd));
    
    /* Ensure parameters are non-negative */
    if (fuzzy_pid->kp < (cal_real_t)0.0) fuzzy_pid->kp = (cal_real_t)0.0;
    if (fuzzy_pid->ki < (cal_real_t)0.0) fuzzy_pid->ki = (cal_real_t)0.0;
    if (fuzzy_pid->kd < (cal_real_t)0.0) fuzzy_pid->kd = (cal_real_t)0.0;
    
    /* Calculate PID control output */
    cal_real_t p_term = fuzzy_pid->kp * error;
    
    fuzzy_pid->integral += error;
    cal_real_t i_term = fuzzy_pid->ki * fuzzy_pid->integral;
    
    cal_real_t d_term = fuzzy_pid->kd * error_rate;
    
    /* Calculate total output */
    cal_real_t result = p_term + i_term + d_term;
    
    /* Output clamping */
    if (result > fuzzy_pid->output_max) {
        result = fuzzy_pid->output_max;
        /* Anti-windup: prevent integral accumulation when saturated */
        fuzzy_pid->integral -= error;
    } else if (result < fuzzy_pid->output_min) {
        result = fuzzy_pid->output_min;
        /* Anti-windup: prevent integral accumulation when saturated */
        fuzzy_pid->integral -= error;
    }
    
    /* Save current error for next iteration */
    fuzzy_pid->prev_error = error;
    
    *output = result;
    
    return CAL_OK;
}

/**
 * @brief Reset fuzzy PID controller state
 */
cal_error_t cal_fuzzy_pid_reset(cal_fuzzy_pid_t* fuzzy_pid) {
    /* Parameter validation */
    if (fuzzy_pid == NULL) {
        return CAL_ERROR_NULL_POINTER;
    }
    
    /* Reset state */
    fuzzy_pid->integral = (cal_real_t)0.0;
    fuzzy_pid->prev_error = (cal_real_t)0.0;
    
    /* Reset parameters to base values */
    fuzzy_pid->kp = fuzzy_pid->kp_base;
    fuzzy_pid->ki = fuzzy_pid->ki_base;
    fuzzy_pid->kd = fuzzy_pid->kd_base;
    
    return CAL_OK;
}
