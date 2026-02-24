/**
 * @file cal_neural_pid.h
 * @brief Neural Network PID controller interface
 * 
 * This file defines the data structures and API interface for neural network PID controller.
 * Neural Network PID controller uses a simple neural network to adaptively tune PID parameters
 * online through backpropagation learning, providing better performance for complex systems.
 * 
 * The neural network PID controller consists of:
 * 1. A simple feedforward neural network (single hidden layer)
 * 2. Online learning using backpropagation algorithm
 * 3. Adaptive PID parameter tuning based on network output
 * 
 * Network structure:
 * - Input layer: 2 neurons (error, error_rate)
 * - Hidden layer: configurable neurons (default 5)
 * - Output layer: 3 neurons (Kp, Ki, Kd adjustments)
 * 
 * Activation function: Sigmoid for hidden layer, Linear for output layer
 */

#ifndef CAL_NEURAL_PID_H
#define CAL_NEURAL_PID_H

#include "cal_types.h"
#include "cal_error.h"

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief Maximum number of hidden layer neurons
 */
#define CAL_NEURAL_PID_MAX_HIDDEN 10

/**
 * @brief Neural Network PID controller configuration
 */
typedef struct {
    cal_real_t kp_base;         /**< Base proportional gain */
    cal_real_t ki_base;         /**< Base integral gain */
    cal_real_t kd_base;         /**< Base derivative gain */
    cal_real_t learning_rate;   /**< Learning rate for backpropagation (e.g., 0.01) */
    uint32_t hidden_neurons;    /**< Number of hidden layer neurons (1-10) */
    cal_real_t error_max;       /**< Maximum error for normalization */
    cal_real_t error_rate_max;  /**< Maximum error rate for normalization */
    cal_real_t output_max;      /**< Output upper limit */
    cal_real_t output_min;      /**< Output lower limit */
} cal_neural_pid_config_t;

/**
 * @brief Neural Network PID controller state
 */
typedef struct {
    /* Base PID parameters */
    cal_real_t kp_base;         /**< Base proportional gain */
    cal_real_t ki_base;         /**< Base integral gain */
    cal_real_t kd_base;         /**< Base derivative gain */
    
    /* Current PID parameters */
    cal_real_t kp;              /**< Current proportional gain */
    cal_real_t ki;              /**< Current integral gain */
    cal_real_t kd;              /**< Current derivative gain */
    
    /* Neural network parameters */
    cal_real_t learning_rate;   /**< Learning rate */
    uint32_t hidden_neurons;    /**< Number of hidden neurons */
    
    /* Neural network weights */
    cal_real_t w_ih[2][CAL_NEURAL_PID_MAX_HIDDEN];  /**< Input to hidden weights */
    cal_real_t w_ho[CAL_NEURAL_PID_MAX_HIDDEN][3];  /**< Hidden to output weights */
    cal_real_t b_h[CAL_NEURAL_PID_MAX_HIDDEN];      /**< Hidden layer biases */
    cal_real_t b_o[3];                               /**< Output layer biases */
    
    /* Network activations (for backpropagation) */
    cal_real_t hidden_output[CAL_NEURAL_PID_MAX_HIDDEN]; /**< Hidden layer outputs */
    cal_real_t network_output[3];                        /**< Network outputs */
    
    /* Normalization parameters */
    cal_real_t error_max;       /**< Maximum error for normalization */
    cal_real_t error_rate_max;  /**< Maximum error rate for normalization */
    
    /* Output limits */
    cal_real_t output_max;      /**< Output upper limit */
    cal_real_t output_min;      /**< Output lower limit */
    
    /* PID state */
    cal_real_t integral;        /**< Integral accumulator */
    cal_real_t prev_error;      /**< Previous error */
    cal_real_t prev_output;     /**< Previous control output */
} cal_neural_pid_t;

/**
 * @brief Initialize neural network PID controller
 * 
 * Initializes the neural network with random weights and sets up the PID parameters.
 * 
 * @param neural_pid Neural network PID controller instance pointer
 * @param config Neural network PID configuration parameters pointer
 * @return cal_error_t Error code
 *         - CAL_OK: Success
 *         - CAL_ERROR_NULL_POINTER: Null pointer error
 *         - CAL_ERROR_INVALID_PARAM: Invalid parameter (e.g., hidden_neurons > 10)
 */
cal_error_t cal_neural_pid_init(cal_neural_pid_t* neural_pid, const cal_neural_pid_config_t* config);

/**
 * @brief Execute neural network PID control calculation with online learning
 * 
 * This function:
 * 1. Computes the current error and error rate
 * 2. Uses the neural network to adjust PID parameters
 * 3. Calculates the PID control output
 * 4. Performs online learning (backpropagation) based on control performance
 * 
 * @param neural_pid Neural network PID controller instance pointer
 * @param setpoint Setpoint value (target value)
 * @param feedback Feedback value (current value)
 * @param output Output pointer to store calculation result
 * @return cal_error_t Error code
 *         - CAL_OK: Success
 *         - CAL_ERROR_NULL_POINTER: Null pointer error
 */
cal_error_t cal_neural_pid_execute(cal_neural_pid_t* neural_pid, cal_real_t setpoint,
                                   cal_real_t feedback, cal_real_t* output);

/**
 * @brief Reset neural network PID controller state
 * 
 * Resets the PID state (integral, previous error) but keeps the learned neural network weights.
 * 
 * @param neural_pid Neural network PID controller instance pointer
 * @return cal_error_t Error code
 *         - CAL_OK: Success
 *         - CAL_ERROR_NULL_POINTER: Null pointer error
 */
cal_error_t cal_neural_pid_reset(cal_neural_pid_t* neural_pid);

/**
 * @brief Reset neural network weights to random values
 * 
 * Reinitializes the neural network weights, discarding all learned knowledge.
 * 
 * @param neural_pid Neural network PID controller instance pointer
 * @return cal_error_t Error code
 *         - CAL_OK: Success
 *         - CAL_ERROR_NULL_POINTER: Null pointer error
 */
cal_error_t cal_neural_pid_reset_weights(cal_neural_pid_t* neural_pid);

#ifdef __cplusplus
}
#endif

#endif /* CAL_NEURAL_PID_H */
