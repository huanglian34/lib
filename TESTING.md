# Testing Guide - Control Algorithms Library

This document provides comprehensive instructions for running tests and generating coverage reports for the Control Algorithms Library.

## Table of Contents

- [Quick Start](#quick-start)
- [Test Suite Overview](#test-suite-overview)
- [Running Tests](#running-tests)
- [Coverage Reports](#coverage-reports)
- [Test Organization](#test-organization)
- [Writing Tests](#writing-tests)
- [Continuous Integration](#continuous-integration)

## Quick Start

### Windows (PowerShell)

```powershell
# Run all tests with default settings (includes build)
.\run_all_tests.ps1

# Quick test run (no rebuild)
.\run_tests_only.ps1

# Run tests with coverage report
.\run_all_tests.ps1 -Coverage

# Run tests in Release mode with verbose output
.\run_all_tests.ps1 -BuildType Release -Verbose
```

### Linux/macOS (Bash)

```bash
# Make scripts executable (first time only)
chmod +x run_all_tests.sh run_tests_only.sh

# Run all tests with default settings (includes build)
./run_all_tests.sh

# Quick test run (no rebuild)
./run_tests_only.sh

# Run tests with coverage report
./run_all_tests.sh --coverage

# Run tests in Release mode with verbose output
./run_all_tests.sh --build-type Release --verbose
```

## Test Suite Overview

The Control Algorithms Library includes comprehensive testing:

### Unit Tests

Unit tests verify specific functionality with known inputs and outputs:

- **Math Functions**: `test_math`, `test_cordic`, `test_lookup_table`
- **Matrix Operations**: `test_matrix`
- **FOC Transforms**: `test_park` (Clarke tests to be added)
- **PID Controllers**: `test_pid`, `test_pid_incremental`, `test_pid_integral_separation`, `test_pid_anti_windup`
- **Filters**: `test_first_order_lpf`, `test_moving_average`, `test_kalman`
- **Error Handling**: `test_error`, `test_reset_functions`

### Property-Based Tests

Property-based tests verify universal properties across many random inputs:

- **Planned**: Clarke/Park roundtrip consistency
- **Planned**: SVPWM duty cycle constraints
- **Planned**: Filter convergence properties
- **Planned**: Matrix inverse consistency
- **Planned**: FFT/IFFT roundtrip consistency

*Note: Property-based tests are defined in the design document but not yet implemented.*

## Running Tests

### Using Test Runner Scripts

The test runner scripts provide the easiest way to run all tests:

#### Windows PowerShell

```powershell
# Basic usage
.\run_all_tests.ps1

# Available options:
#   -BuildType <Debug|Release>  : Build configuration (default: Debug)
#   -Coverage                   : Generate coverage reports
#   -Verbose                    : Show detailed test output

# Examples:
.\run_all_tests.ps1 -BuildType Debug
.\run_all_tests.ps1 -Coverage -Verbose
```

#### Linux/macOS Bash

```bash
# Basic usage
./run_all_tests.sh

# Available options:
#   --build-type <Debug|Release> : Build configuration (default: Debug)
#   --coverage                   : Generate coverage reports
#   --verbose                    : Show detailed test output
#   --help                       : Show help message

# Examples:
./run_all_tests.sh --build-type Debug
./run_all_tests.sh --coverage --verbose
```

### Manual Testing with CMake

If you prefer manual control:

```bash
# 1. Configure the project
mkdir -p build
cd build
cmake .. -DCAL_BUILD_TESTS=ON

# 2. Build the project
cmake --build . --config Debug

# 3. Run tests with CTest
ctest --output-on-failure

# Or run individual tests
./tests/test_math
./tests/test_pid
```

### Running Individual Tests

You can run individual test executables directly:

```bash
# Windows
.\build\tests\Debug\test_math.exe

# Linux/macOS
./build/tests/test_math
```

## Coverage Reports

### Prerequisites

To generate coverage reports, you need:

- **gcov**: Usually included with GCC
- **lcov**: For HTML report generation (optional but recommended)

#### Installing on Linux

```bash
# Ubuntu/Debian
sudo apt-get install gcov lcov

# Fedora/RHEL
sudo dnf install gcc lcov

# Arch Linux
sudo pacman -S gcc lcov
```

#### Installing on macOS

```bash
# Using Homebrew
brew install lcov
```

#### Installing on Windows

Coverage on Windows requires MinGW or Cygwin with GCC:

```powershell
# Using Chocolatey
choco install mingw

# Or download from: https://www.mingw-w64.org/
```

### Generating Coverage Reports

#### Using Test Runner Scripts

```bash
# Windows
.\run_all_tests.ps1 -Coverage

# Linux/macOS
./run_all_tests.sh --coverage
```

The coverage report will be generated in `test_results/coverage/index.html`.

#### Manual Coverage Generation

```bash
# 1. Build with coverage flags
mkdir -p build
cd build
cmake .. -DCAL_BUILD_TESTS=ON -DCMAKE_BUILD_TYPE=Debug \
         -DCMAKE_C_FLAGS="--coverage" \
         -DCMAKE_EXE_LINKER_FLAGS="--coverage"

# 2. Build and run tests
cmake --build .
ctest

# 3. Generate coverage data
lcov --capture --directory . --output-file coverage.info

# 4. Remove test and external code from coverage
lcov --remove coverage.info '*/tests/*' '*/unity/*' --output-file coverage.info

# 5. Generate HTML report
genhtml coverage.info --output-directory coverage_html

# 6. View report
# Open coverage_html/index.html in your browser
```

### Coverage Goals

The project aims for:

- **Line Coverage**: > 90%
- **Branch Coverage**: > 85%
- **Function Coverage**: 100%

## Test Organization

```
tests/
├── unit/                    # Unit tests
│   ├── test_math.c         # Math function tests
│   ├── test_matrix.c       # Matrix operation tests
│   ├── test_park.c         # Park transform tests
│   ├── test_pid.c          # PID controller tests
│   └── ...
├── property/                # Property-based tests (planned)
│   ├── property_transforms.c
│   ├── property_filters.c
│   └── ...
├── integration/             # Integration tests (planned)
│   ├── test_foc_chain.c
│   └── ...
├── unity/                   # Unity test framework
│   ├── unity.c
│   └── unity.h
├── test_utils.c            # Test utility functions
├── test_utils.h
└── CMakeLists.txt          # Test build configuration
```

## Writing Tests

### Unit Test Template

```c
#include "unity.h"
#include "cal_your_module.h"

void setUp(void) {
    // Called before each test
}

void tearDown(void) {
    // Called after each test
}

void test_your_function_basic(void) {
    // Arrange
    cal_your_type_t input = {1.0, 2.0};
    cal_your_type_t output;
    
    // Act
    cal_error_t result = your_function(&input, &output);
    
    // Assert
    TEST_ASSERT_EQUAL(CAL_OK, result);
    TEST_ASSERT_FLOAT_WITHIN(0.001, 3.0, output.value);
}

void test_your_function_null_pointer(void) {
    cal_your_type_t input = {1.0, 2.0};
    
    cal_error_t result = your_function(&input, NULL);
    
    TEST_ASSERT_EQUAL(CAL_ERROR_NULL_POINTER, result);
}

int main(void) {
    UNITY_BEGIN();
    
    RUN_TEST(test_your_function_basic);
    RUN_TEST(test_your_function_null_pointer);
    
    return UNITY_END();
}
```

### Adding a New Test

1. Create test file in `tests/unit/test_your_module.c`
2. Add to `tests/CMakeLists.txt`:

```cmake
add_cal_test(test_your_module unit/test_your_module.c)
```

3. Build and run:

```bash
cd build
cmake --build .
./tests/test_your_module
```

### Property-Based Test Template (Planned)

```c
#include "unity.h"
#include "test_utils.h"
#include "cal_your_module.h"

// Feature: control-algorithms-library, Property X: Your Property Name
void property_your_property(void) {
    const int iterations = 100;
    const cal_real_t epsilon = 1e-5;
    
    for (int i = 0; i < iterations; i++) {
        // Generate random input
        cal_your_type_t input = generate_random_input();
        
        // Execute algorithm
        cal_your_type_t output;
        your_function(&input, &output);
        
        // Verify property holds
        TEST_ASSERT_TRUE(verify_property(&input, &output, epsilon));
    }
}
```

## Test Results

### Test Report Format

After running tests, a detailed report is generated in `test_results/test_report_<timestamp>.txt`:

```
Control Algorithms Library - Test Report
=========================================
Generated: 2024-01-15 14:30:00
Build Type: Debug
Coverage Enabled: true

Build Phase
===========
Build Status: SUCCESS

Unit Tests
==========
[test_math] PASSED
[test_matrix] PASSED
[test_pid] PASSED
...

Test Summary
============
Total Tests:  14
Passed:       14
Failed:       0
Success Rate: 100.00%
```

### Interpreting Results

- **PASSED**: Test completed successfully
- **FAILED**: Test failed with assertion errors
- **Exit Code**: Non-zero exit codes indicate crashes or errors

## Continuous Integration

### GitHub Actions Example

```yaml
name: Tests

on: [push, pull_request]

jobs:
  test:
    runs-on: ubuntu-latest
    
    steps:
    - uses: actions/checkout@v2
    
    - name: Install dependencies
      run: sudo apt-get install -y lcov
    
    - name: Run tests with coverage
      run: ./run_all_tests.sh --coverage
    
    - name: Upload coverage
      uses: codecov/codecov-action@v2
      with:
        files: ./test_results/coverage/coverage.info
```

## Troubleshooting

### Tests Not Found

If no test executables are found:

1. Ensure tests are enabled: `cmake .. -DCAL_BUILD_TESTS=ON`
2. Check build succeeded: `cmake --build . --config Debug`
3. Look for test executables in `build/tests/` or `build/tests/Debug/`

### Coverage Not Generated

If coverage reports are not generated:

1. Verify gcov is installed: `gcov --version`
2. Ensure coverage flags are set during build
3. Check that tests were actually run (generates .gcda files)
4. For HTML reports, verify lcov is installed: `lcov --version`

### Test Failures

If tests fail:

1. Run with verbose output: `--verbose` or `-Verbose`
2. Check the test report in `test_results/`
3. Run individual test for detailed output
4. Check for platform-specific issues (floating-point precision, etc.)

## Additional Resources

- [Unity Test Framework Documentation](https://github.com/ThrowTheSwitch/Unity)
- [CMake Testing Documentation](https://cmake.org/cmake/help/latest/manual/ctest.1.html)
- [LCOV Documentation](http://ltp.sourceforge.net/coverage/lcov.php)
- [Project Design Document](.kiro/specs/control-algorithms-library/design.md)
- [Project Requirements](.kiro/specs/control-algorithms-library/requirements.md)

## Contact

For questions or issues with testing, please refer to the project documentation or open an issue in the project repository.
