/**
 * @file neural_pid.c
 * @brief Neural Network PID controller implementation
 * 
 * This implementation uses a simple feedforward neural network with one hidden layer
 * to adaptively tune PID parameters online. The network learns through backpropagation
 * based on the control error.
 * 
 * Network architecture:
 * - Input: [error, error_rate] (2 neurons)
 * - Hidden: configurable neurons with sigmoid activation
 * - Output: [delta_Kp, delta_Ki, delta_Kd] (3 neurons, linear activation)
 * 
 * Learning objective: Minimize the squared control error
 */

#include "cal_neural_pid.h"
#include "cal_math.h"
#include <math.h>
#include <stdlib.h>
#include <time.h>

/**
 * @brief Sigmoid activation function
 * 
 * @param x Input value
 * @return Sigmoid output in range (0, 1)
 */
static cal_real_t sigmoid(cal_real_t x) {
    /* Prevent overflow for large negative values */
    if (x < (cal_real_t)-20.0) {
        return (cal_real_t)0.0;
    }
    if (x > (cal_real_t)20.0) {
        return (cal_real_t)1.0;
    }
    return (cal_real_t)(1.0 / (1.0 + exp(-x)));
}

/**
 * @brief Derivative of sigmoid function
 * 
 * @param sigmoid_output Output of sigmoid function
 * @return Derivative value
 */
static cal_real_t sigmoid_derivative(cal_real_t sigmoid_output) {
    return sigmoid_output * ((cal_real_t)1.0 - sigmoid_output);
}

/**
 * @brief Generate random weight in range [-0.5, 0.5]
 * 
 * @return Random weight value
 */
static cal_real_t random_weight(void) {
    return (cal_real_t)((rand() / (double)RAND_MAX) - 0.5);
}

/**
 * @brief Initialize neural network weights randomly
 * 
 * @param neural_pid Neural network PID controller instance
 */
static void initialize_weights(cal_neural_pid_t* neural_pid) {
    /* Initialize input to hidden weights */
    for (uint32_t i = 0; i < 2; i++) {
        for (uint32_t j = 0; j < neural_pid->hidden_neurons; j++) {
            neural_pid->w_ih[i][j] = random_weight();
        }
    }
    
    /* Initialize hidden to output weights */
    for (uint32_t i = 0; i < neural_pid->hidden_neurons; i++) {
        for (uint32_t j = 0; j < 3; j++) {
            neural_pid->w_ho[i][j] = random_weight();
        }
    }
    
    /* Initialize hidden layer biases */
    for (uint32_t i = 0; i < neural_pid->hidden_neurons; i++) {
        neural_pid->b_h[i] = random_weight();
    }
    
    /* Initialize output layer biases */
    for (uint32_t i = 0; i < 3; i++) {
        neural_pid->b_o[i] = random_weight();
    }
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
 * @brief Forward propagation through the neural network
 * 
 * @param neural_pid Neural network PID controller instance
 * @param inputs Input array [error, error_rate]
 * @param outputs Output array [delta_Kp, delta_Ki, delta_Kd]
 */
static void forward_propagation(cal_neural_pid_t* neural_pid, const cal_real_t inputs[2],
                               cal_real_t outputs[3]) {
    /* Hidden layer computation */
    for (uint32_t j = 0; j < neural_pid->hidden_neurons; j++) {
        cal_real_t sum = neural_pid->b_h[j];
        for (uint32_t i = 0; i < 2; i++) {
            sum += inputs[i] * neural_pid->w_ih[i][j];
        }
        neural_pid->hidden_output[j] = sigmoid(sum);
    }
    
    /* Output layer computation */
    for (uint32_t k = 0; k < 3; k++) {
        cal_real_t sum = neural_pid->b_o[k];
        for (uint32_t j = 0; j < neural_pid->hidden_neurons; j++) {
            sum += neural_pid->hidden_output[j] * neural_pid->w_ho[j][k];
        }
        /* Linear activation for output layer */
        outputs[k] = sum;
        neural_pid->network_output[k] = sum;
    }
}

/**
 * @brief Backpropagation learning algorithm
 * 
 * Updates network weights based on the control error to minimize performance index.
 * Performance index: J = 0.5 * error^2
 * 
 * @param neural_pid Neural network PID controller instance
 * @param inputs Input array [error, error_rate]
 * @param error Current control error
 * @param error_rate Current error rate
 */
static void backpropagation(cal_neural_pid_t* neural_pid, const cal_real_t inputs[2],
                           cal_real_t error, cal_real_t error_rate) {
    /* Calculate output layer gradients */
    /* For neural network PID, we use the control error as the learning signal */
    /* The gradient is based on minimizing J = 0.5 * error^2 */
    /* dJ/dOutput = error * dError/dOutput */
    
    cal_real_t output_gradients[3];
    
    /* Simplified gradient calculation based on PID structure */
    /* The sign is chosen to reduce error */
    /* For Kp: increasing Kp when error is positive should reduce error */
    cal_real_t sign = (error > (cal_real_t)0.0) ? (cal_real_t)1.0 : (cal_real_t)-1.0;
    
    /* Gradient magnitude is proportional to error magnitude */
    cal_real_t error_abs = (error < (cal_real_t)0.0) ? -error : error;
    
    /* For Kp adjustment: gradient based on proportional term effect */
    output_gradients[0] = sign * error_abs * (cal_real_t)0.1;
    
    /* For Ki adjustment: gradient based on integral term effect */
    cal_real_t integral_abs = (neural_pid->integral < (cal_real_t)0.0) ? 
                              -neural_pid->integral : neural_pid->integral;
    output_gradients[1] = sign * integral_abs * (cal_real_t)0.01;
    
    /* For Kd adjustment: gradient based on derivative term effect */
    cal_real_t error_rate_abs = (error_rate < (cal_real_t)0.0) ? -error_rate : error_rate;
    output_gradients[2] = sign * error_rate_abs * (cal_real_t)0.1;
    
    /* Calculate hidden layer gradients */
    cal_real_t hidden_gradients[CAL_NEURAL_PID_MAX_HIDDEN];
    for (uint32_t j = 0; j < neural_pid->hidden_neurons; j++) {
        cal_real_t sum = (cal_real_t)0.0;
        for (uint32_t k = 0; k < 3; k++) {
            sum += output_gradients[k] * neural_pid->w_ho[j][k];
        }
        hidden_gradients[j] = sum * sigmoid_derivative(neural_pid->hidden_output[j]);
    }
    
    /* Update hidden to output weights */
    for (uint32_t j = 0; j < neural_pid->hidden_neurons; j++) {
        for (uint32_t k = 0; k < 3; k++) {
            neural_pid->w_ho[j][k] -= neural_pid->learning_rate * 
                                      output_gradients[k] * neural_pid->hidden_output[j];
        }
    }
    
    /* Update output layer biases */
    for (uint32_t k = 0; k < 3; k++) {
        neural_pid->b_o[k] -= neural_pid->learning_rate * output_gradients[k];
    }
    
    /* Update input to hidden weights */
    for (uint32_t i = 0; i < 2; i++) {
        for (uint32_t j = 0; j < neural_pid->hidden_neurons; j++) {
            neural_pid->w_ih[i][j] -= neural_pid->learning_rate * 
                                      hidden_gradients[j] * inputs[i];
        }
    }
    
    /* Update hidden layer biases */
    for (uint32_t j = 0; j < neural_pid->hidden_neurons; j++) {
        neural_pid->b_h[j] -= neural_pid->learning_rate * hidden_gradients[j];
    }
}

/**
 * @brief Initialize neural network PID controller
 */
cal_error_t cal_neural_pid_init(cal_neural_pid_t* neural_pid, const cal_neural_pid_config_t* config) {
    /* Parameter validation */
    if (neural_pid == NULL || config == NULL) {
        return CAL_ERROR_NULL_POINTER;
    }
    
    if (config->hidden_neurons == 0 || config->hidden_neurons > CAL_NEURAL_PID_MAX_HIDDEN) {
        return CAL_ERROR_INVALID_PARAM;
    }
    
    if (config->learning_rate <= (cal_real_t)0.0) {
        return CAL_ERROR_INVALID_PARAM;
    }
    
    if (config->error_max <= (cal_real_t)0.0 || config->error_rate_max <= (cal_real_t)0.0) {
        return CAL_ERROR_INVALID_PARAM;
    }
    
    if (config->output_min > config->output_max) {
        return CAL_ERROR_INVALID_PARAM;
    }
    
    /* Initialize base parameters */
    neural_pid->kp_base = config->kp_base;
    neural_pid->ki_base = config->ki_base;
    neural_pid->kd_base = config->kd_base;
    neural_pid->kp = config->kp_base;
    neural_pid->ki = config->ki_base;
    neural_pid->kd = config->kd_base;
    
    /* Initialize neural network parameters */
    neural_pid->learning_rate = config->learning_rate;
    neural_pid->hidden_neurons = config->hidden_neurons;
    
    /* Initialize normalization parameters */
    neural_pid->error_max = config->error_max;
    neural_pid->error_rate_max = config->error_rate_max;
    
    /* Initialize output limits */
    neural_pid->output_max = config->output_max;
    neural_pid->output_min = config->output_min;
    
    /* Initialize PID state */
    neural_pid->integral = (cal_real_t)0.0;
    neural_pid->prev_error = (cal_real_t)0.0;
    neural_pid->prev_output = (cal_real_t)0.0;
    
    /* Initialize neural network weights */
    srand((unsigned int)time(NULL));
    initialize_weights(neural_pid);
    
    return CAL_OK;
}

/**
 * @brief Execute neural network PID control calculation with online learning
 */
cal_error_t cal_neural_pid_execute(cal_neural_pid_t* neural_pid, cal_real_t setpoint,
                                   cal_real_t feedback, cal_real_t* output) {
    /* Parameter validation */
    if (neural_pid == NULL || output == NULL) {
        return CAL_ERROR_NULL_POINTER;
    }
    
    /* Calculate error and error rate */
    cal_real_t error = setpoint - feedback;
    cal_real_t error_rate = error - neural_pid->prev_error;
    
    /* Normalize inputs */
    cal_real_t inputs[2];
    inputs[0] = normalize(error, neural_pid->error_max);
    inputs[1] = normalize(error_rate, neural_pid->error_rate_max);
    
    /* Forward propagation to get parameter adjustments */
    cal_real_t nn_outputs[3];
    forward_propagation(neural_pid, inputs, nn_outputs);
    
    /* Apply parameter adjustments */
    /* Scale the network outputs (typically in range [-1, 1]) */
    const cal_real_t scale_factor = (cal_real_t)0.5;
    cal_real_t delta_kp = nn_outputs[0] * scale_factor;
    cal_real_t delta_ki = nn_outputs[1] * scale_factor;
    cal_real_t delta_kd = nn_outputs[2] * scale_factor;
    
    /* Update PID parameters */
    neural_pid->kp = (cal_real_t)(neural_pid->kp_base * (1.0 + delta_kp));
    neural_pid->ki = (cal_real_t)(neural_pid->ki_base * (1.0 + delta_ki));
    neural_pid->kd = (cal_real_t)(neural_pid->kd_base * (1.0 + delta_kd));
    
    /* Ensure parameters are non-negative */
    if (neural_pid->kp < (cal_real_t)0.0) neural_pid->kp = (cal_real_t)0.0;
    if (neural_pid->ki < (cal_real_t)0.0) neural_pid->ki = (cal_real_t)0.0;
    if (neural_pid->kd < (cal_real_t)0.0) neural_pid->kd = (cal_real_t)0.0;
    
    /* Calculate PID control output */
    cal_real_t p_term = neural_pid->kp * error;
    
    neural_pid->integral += error;
    cal_real_t i_term = neural_pid->ki * neural_pid->integral;
    
    cal_real_t d_term = neural_pid->kd * error_rate;
    
    /* Calculate total output */
    cal_real_t result = p_term + i_term + d_term;
    
    /* Output clamping */
    if (result > neural_pid->output_max) {
        result = neural_pid->output_max;
        /* Anti-windup: prevent integral accumulation when saturated */
        neural_pid->integral -= error;
    } else if (result < neural_pid->output_min) {
        result = neural_pid->output_min;
        /* Anti-windup: prevent integral accumulation when saturated */
        neural_pid->integral -= error;
    }
    
    /* Online learning: Update neural network weights using backpropagation */
    backpropagation(neural_pid, inputs, error, error_rate);
    
    /* Save state for next iteration */
    neural_pid->prev_error = error;
    neural_pid->prev_output = result;
    
    *output = result;
    
    return CAL_OK;
}

/**
 * @brief Reset neural network PID controller state
 */
cal_error_t cal_neural_pid_reset(cal_neural_pid_t* neural_pid) {
    /* Parameter validation */
    if (neural_pid == NULL) {
        return CAL_ERROR_NULL_POINTER;
    }
    
    /* Reset PID state */
    neural_pid->integral = (cal_real_t)0.0;
    neural_pid->prev_error = (cal_real_t)0.0;
    neural_pid->prev_output = (cal_real_t)0.0;
    
    /* Reset parameters to base values */
    neural_pid->kp = neural_pid->kp_base;
    neural_pid->ki = neural_pid->ki_base;
    neural_pid->kd = neural_pid->kd_base;
    
    /* Note: Neural network weights are NOT reset - keep learned knowledge */
    
    return CAL_OK;
}

/**
 * @brief Reset neural network weights to random values
 */
cal_error_t cal_neural_pid_reset_weights(cal_neural_pid_t* neural_pid) {
    /* Parameter validation */
    if (neural_pid == NULL) {
        return CAL_ERROR_NULL_POINTER;
    }
    
    /* Reinitialize weights */
    initialize_weights(neural_pid);
    
    return CAL_OK;
}
