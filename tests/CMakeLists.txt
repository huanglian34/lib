# Unity test framework
add_library(unity STATIC
    unity/unity.c
)

target_include_directories(unity PUBLIC
    ${CMAKE_CURRENT_SOURCE_DIR}/unity
)

# Test utilities
add_library(test_utils STATIC
    test_utils.c
)

target_link_libraries(test_utils
    cal
    unity
)

target_include_directories(test_utils PUBLIC
    ${CMAKE_CURRENT_SOURCE_DIR}
)

# Helper function to add tests
function(add_cal_test test_name)
    add_executable(${test_name} ${ARGN})
    target_link_libraries(${test_name}
        cal
        unity
        test_utils
    )
    add_test(NAME ${test_name} COMMAND ${test_name})
endfunction()

# Unit tests
add_cal_test(test_error unit/test_error.c)
add_cal_test(test_math unit/test_math.c)
add_cal_test(test_cordic unit/test_cordic.c)
add_cal_test(test_lookup_table unit/test_lookup_table.c)
add_cal_test(test_matrix unit/test_matrix.c)
add_cal_test(test_park unit/test_park.c)
add_cal_test(test_pid unit/test_pid.c)
add_cal_test(test_pid_incremental unit/test_pid_incremental.c)
add_cal_test(test_pid_integral_separation unit/test_pid_integral_separation.c)
add_cal_test(test_pid_anti_windup unit/test_pid_anti_windup.c)
add_cal_test(test_first_order_lpf unit/test_first_order_lpf.c)
add_cal_test(test_moving_average unit/test_moving_average.c)
add_cal_test(test_kalman unit/test_kalman.c)
add_cal_test(test_reset_functions unit/test_reset_functions.c)
add_cal_test(test_torque_ripple_suppression unit/test_torque_ripple_suppression.c)

# Integration tests
add_cal_test(test_foc_integration integration/test_foc_integration.c)
add_cal_test(test_power_control_integration integration/test_power_control_integration.c)

# Property-based tests
add_cal_test(test_property_transforms property/property_transforms.c)
add_cal_test(test_property_svpwm property/property_svpwm.c)
add_cal_test(test_property_pid property/property_pid.c)
add_cal_test(test_property_filters property/property_filters.c)
add_cal_test(test_property_matrix property/property_matrix.c)
add_cal_test(test_property_fft property/property_fft.c)
add_cal_test(test_property_interpolation property/property_interpolation.c)
add_cal_test(test_property_math property/property_math.c)
add_cal_test(test_property_asm_equivalence property/property_asm_equivalence.c)
add_cal_test(test_property_error_handling property/property_error_handling.c)
add_cal_test(test_property_motor_control property/property_motor_control.c)
