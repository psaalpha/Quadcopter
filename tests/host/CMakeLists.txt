if(CMAKE_SYSTEM_NAME STREQUAL "Linux" AND CMAKE_C_COMPILER_ID MATCHES "GNU|Clang")
    add_executable(crsf_io_test test_crsf_io.c fakes/serial/registers.c)
    target_include_directories(crsf_io_test PRIVATE fakes/serial ../../Master_MCU/BSP
        ../../Master_MCU/Drivers/Communication)
    target_compile_options(crsf_io_test PRIVATE -Wall -Wextra -Werror -pedantic
        -UNDEBUG -Wno-pointer-to-int-cast -fno-pie)
    target_link_options(crsf_io_test PRIVATE -no-pie)
    add_test(NAME crsf_io COMMAND crsf_io_test)
else()
    message(FATAL_ERROR "CRSF register tests require Linux/WSL and GNU or Clang")
endif()

add_executable(health_test test_health.c)
target_include_directories(health_test PRIVATE ../../Master_MCU/Core)
target_compile_options(health_test PRIVATE -Wall -Wextra -Werror -pedantic -UNDEBUG)
add_test(NAME health COMMAND health_test)

add_executable(battery_test test_battery.c)
target_include_directories(battery_test PRIVATE ../../Slave_MCU/Core
    ../../Platform/FreeRTOS/Config ../../Platform/FreeRTOS/Kernel/include
    ../../Platform/FreeRTOS/Kernel/portable/GCC/ARM_CM3)
target_compile_options(battery_test PRIVATE -Wall -Wextra -Werror -pedantic -UNDEBUG)
add_test(NAME battery COMMAND battery_test)

add_executable(barometer_test test_barometer.c ../../Slave_MCU/Drivers/Sensors/BMP390/bmp3.c)
target_include_directories(barometer_test PRIVATE ../../Slave_MCU/Core ../../Slave_MCU/Drivers/Sensors/BMP390
    ../../Platform/FreeRTOS/Config ../../Platform/FreeRTOS/Kernel/include
    ../../Platform/FreeRTOS/Kernel/portable/GCC/ARM_CM3)
target_compile_options(barometer_test PRIVATE -Wall -Wextra -Werror -pedantic -UNDEBUG)
target_link_libraries(barometer_test PRIVATE m)
add_test(NAME barometer COMMAND barometer_test)

add_executable(magnetometer_test test_magnetometer.c)
target_include_directories(magnetometer_test PRIVATE ../../Slave_MCU/Core
    ../../Slave_MCU/Drivers/Sensors/QMC5883P
    ../../Platform/FreeRTOS/Config ../../Platform/FreeRTOS/Kernel/include
    ../../Platform/FreeRTOS/Kernel/portable/GCC/ARM_CM3)
target_compile_options(magnetometer_test PRIVATE -Wall -Wextra -Werror -pedantic -UNDEBUG)
target_link_libraries(magnetometer_test PRIVATE m)
add_test(NAME magnetometer COMMAND magnetometer_test)

add_executable(qmc_bus_test test_qmc_bus.c)
target_include_directories(qmc_bus_test PRIVATE ../../Slave_MCU/Drivers/Sensors/QMC5883P
    ../../Platform/FreeRTOS/Config ../../Platform/STM32F1/System)
target_compile_options(qmc_bus_test PRIVATE -Wall -Wextra -Werror -pedantic -UNDEBUG)
add_test(NAME qmc_bus COMMAND qmc_bus_test)

add_executable(angle_control_test test_angle_control.c ../../Master_MCU/Control/angle_control.c)
add_executable(yaw_estimator_test test_yaw_estimator.c ../../Master_MCU/Control/attitude_estimator.c
    ../../Master_MCU/Control/kalman_filter.c)
add_executable(rate_control_test test_rate_control.c ../../Master_MCU/Control/rate_control.c)
add_executable(mixer_test test_mixer.c ../../Master_MCU/Control/mixer.c)
add_executable(motor_pwm_test test_motor_pwm.c ../../Master_MCU/BSP/motor_pwm.c)
add_executable(tuning_test test_tuning.c ../../Master_MCU/Drivers/Communication/tuning.c
    ../../Master_MCU/Control/angle_control.c ../../Master_MCU/Control/rate_control.c)
foreach(target tuning_test motor_pwm_test mixer_test rate_control_test angle_control_test yaw_estimator_test)
    target_include_directories(${target} PRIVATE fakes/serial ../../Master_MCU/BSP
        ../../Master_MCU/Control ../../Master_MCU/Drivers/Communication ../../Master_MCU/Drivers/Sensors)
    target_compile_options(${target} PRIVATE -Wall -Wextra -Werror -pedantic -UNDEBUG)
    target_link_libraries(${target} PRIVATE m)
    add_test(NAME ${target} COMMAND ${target})
endforeach()
