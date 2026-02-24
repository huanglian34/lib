# Neural Network PID Controller Implementation

## Overview

This document describes the implementation of the Neural Network PID controller for the control algorithms library. The neural network PID combines traditional PID control with adaptive learning through a simple feedforward neural network.

## Architecture

### Network Structure

The neural network PID uses a simple three-layer feedforward architecture:

```
Input Layer (2 neurons)
    ↓
Hidden Layer (configurable, default 5 neurons)
    ↓
Output Layer (3 neurons)
```

**Input Layer:**
- Neuron 1: Normalized error (e)
- Neuron 2: Normalized error rate (Δe)

**Hidden Layer:**
- Configurable number of neurons (1-10)
- Activation function: Sigmoid
- Purpose: Extract nonlinear features from error signals

**Output Layer:**
- Neuron 1: Kp adjustment (ΔKp)
- Neuron 2: Ki adjustment (ΔKi)
- Neuron 3: Kd adjustment (ΔKd)
- Activation function: Linear

### PID Parameter Adaptation

The neural network outputs are used to adjust the base PID parameters:

```
Kp = Kp_base × (1 + scale × ΔKp)
Ki = Ki_base × (1 + scale × ΔKi)
Kd = Kd_base × (1 + scale × ΔKd)
```

Where:
- `Kp_base`, `Ki_base`, `Kd_base`: Base PID parameters
- `ΔKp`, `ΔKi`, `ΔKd`: Neural network outputs
- `scale`: Scaling factor (default 0.5)

## Online Learning Algorithm

### Backpropagation

The neural network learns online using a simplified backpropagation algorithm. The learning objective is to minimize the control error:

**Performance Index:**
```
J = 0.5 × error²
```

**Gradient Calculation:**

The output layer gradients are calculated based on the control error and the PID structure:

```
∂J/∂ΔKp ≈ sign(error) × |error| × 0.1
∂J/∂ΔKi ≈ sign(error) × |integral| × 0.01
∂J/∂ΔKd ≈ sign(error) × |error_rate| × 0.1
```

The hidden layer gradients are computed using the chain rule:

```
∂J/∂h_j = Σ(∂J/∂o_k × w_ho[j][k]) × σ'(h_j)
```

Where:
- `h_j`: Hidden neuron j output
- `o_k`: Output neuron k
- `w_ho[j][k]`: Weight from hidden neuron j to output neuron k
- `σ'(h_j)`: Sigmoid derivative

### Weight Update

Weights are updated using gradient descent:

```
w_new = w_old - learning_rate × gradient
```

## Key Features

### 1. Input Normalization

Error and error rate are normalized to [-1, 1] range before feeding to the network:

```c
normalized_error = error / error_max
normalized_error_rate = error_rate / error_rate_max
```

This ensures stable learning across different control scenarios.

### 2. Parameter Constraints

- All PID parameters are constrained to be non-negative
- Output is clamped to specified limits
- Anti-windup mechanism prevents integral accumulation during saturation

### 3. Random Weight Initialization

Weights are initialized randomly in the range [-0.5, 0.5] to break symmetry and enable learning.

### 4. Sigmoid Activation

The sigmoid function is used for hidden layer activation:

```
σ(x) = 1 / (1 + e^(-x))
```

With overflow protection for large positive/negative values.

## Configuration Parameters

### Required Parameters

- `kp_base`: Base proportional gain
- `ki_base`: Base integral gain
- `kd_base`: Base derivative gain
- `learning_rate`: Learning rate for backpropagation (typical: 0.001 - 0.1)
- `hidden_neurons`: Number of hidden layer neurons (1-10)
- `error_max`: Maximum expected error for normalization
- `error_rate_max`: Maximum expected error rate for normalization
- `output_max`: Maximum control output
- `output_min`: Minimum control output

### Tuning Guidelines

**Learning Rate:**
- Too high: Unstable learning, oscillations
- Too low: Slow adaptation
- Recommended: 0.01 - 0.05

**Hidden Neurons:**
- More neurons: Better approximation capability, slower computation
- Fewer neurons: Faster computation, limited complexity
- Recommended: 3-7 neurons

**Base PID Parameters:**
- Start with manually tuned PID parameters
- The neural network will fine-tune them online

## Usage Example

```c
/* Configure neural network PID */
cal_neural_pid_config_t config = {
    .kp_base = 1.0f,
    .ki_base = 0.1f,
    .kd_base = 0.05f,
    .learning_rate = 0.01f,
    .hidden_neurons = 5,
    .error_max = 10.0f,
    .error_rate_max = 5.0f,
    .output_max = 100.0f,
    .output_min = -100.0f
};

/* Initialize controller */
cal_neural_pid_t neural_pid;
cal_neural_pid_init(&neural_pid, &config);

/* Control loop */
for (int i = 0; i < steps; i++) {
    float control_output;
    cal_neural_pid_execute(&neural_pid, setpoint, feedback, &control_output);
    
    /* Apply control output to plant */
    feedback = plant_response(control_output);
}
```

## Advantages

1. **Adaptive**: Automatically tunes PID parameters online
2. **Nonlinear**: Can handle nonlinear systems better than fixed PID
3. **Self-learning**: Improves performance over time
4. **No manual tuning**: Reduces need for manual parameter adjustment

## Limitations

1. **Computational cost**: Higher than traditional PID
2. **Memory usage**: Requires storage for network weights
3. **Initial performance**: May be suboptimal until learning converges
4. **Stability**: Not guaranteed for all systems (depends on learning rate and network size)

## Implementation Details

### Files

- `include/cal_neural_pid.h`: Header file with API definitions
- `src/control/neural_pid.c`: Implementation file
- `examples/example_neural_pid.c`: Usage example

### Memory Requirements

For a network with H hidden neurons:
- Input-to-hidden weights: 2 × H floats
- Hidden-to-output weights: H × 3 floats
- Hidden biases: H floats
- Output biases: 3 floats
- Hidden outputs: H floats
- Network outputs: 3 floats
- Total: (5H + 9) floats

Example: H=5 → 34 floats (136 bytes for single precision)

### Computational Complexity

Per control cycle:
- Forward propagation: O(H) operations
- Backpropagation: O(H) operations
- Total: O(H) where H is the number of hidden neurons

## Testing

The implementation has been tested with:
- Simple first-order plant model
- Step response tracking
- Parameter adaptation verification
- Reset functionality

See `test_neural_pid_simple.c` for a complete test example.

## References

1. Neural Network PID control theory
2. Backpropagation algorithm
3. Adaptive control systems
4. Online learning methods

## Requirements Validation

This implementation satisfies:
- **Requirement 8.5.1**: Neural network PID controller implementation
- **Requirement 8.5.5**: Online learning functionality

The controller provides:
- Simple neural network structure (single hidden layer)
- Online learning through backpropagation
- Adaptive PID parameter tuning
- Real-time learning capability
