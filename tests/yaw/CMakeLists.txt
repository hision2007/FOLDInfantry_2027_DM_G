cmake_minimum_required(VERSION 3.22)
project(yaw_host_tests C)
set(CMAKE_C_STANDARD 11)
enable_testing()
get_filename_component(ROOT "../.." ABSOLUTE)
get_filename_component(CHASSIS "${ROOT}/../FOLDInfantry_2027_DM_C" ABSOLUTE)
add_executable(test_yaw test_yaw.c "${ROOT}/Skywalker/Algorithm/Src/alg_yaw_velocity.c")
target_include_directories(test_yaw PRIVATE "${ROOT}/Skywalker/Algorithm/Inc")
if(CMAKE_C_COMPILER_ID MATCHES "GNU|Clang")
  target_compile_options(test_yaw PRIVATE -Wall -Wextra -Werror -UNDEBUG)
  target_link_libraries(test_yaw PRIVATE m)
endif()
add_test(NAME yaw_velocity_dynamics COMMAND test_yaw)

# G-only translation heading/projection stays separate from actuator controllers.
add_executable(test_gimbal_translation test_gimbal_translation.c
  "${ROOT}/Skywalker/Algorithm/Src/alg_gimbal_translation.c")
target_include_directories(test_gimbal_translation PRIVATE "${ROOT}/Skywalker/Algorithm/Inc")
if(CMAKE_C_COMPILER_ID MATCHES "GNU|Clang")
  target_compile_options(test_gimbal_translation PRIVATE -Wall -Wextra -Werror -UNDEBUG)
  target_link_libraries(test_gimbal_translation PRIVATE m)
endif()
add_test(NAME gimbal_imu_translation COMMAND test_gimbal_translation)

foreach(BOARD IN ITEMS G C)
  if(BOARD STREQUAL "G")
    set(SOURCE_ROOT "${ROOT}")
    set(LINK_BUS 0)
  else()
    set(SOURCE_ROOT "${CHASSIS}")
    set(LINK_BUS 1)
  endif()
  add_executable(test_link_${BOARD} test_link.c "${SOURCE_ROOT}/Skywalker/Application/Src/app_chassis_link.c")
  target_include_directories(test_link_${BOARD} PRIVATE stubs "${SOURCE_ROOT}/Skywalker/Application/Inc")
  target_compile_definitions(test_link_${BOARD} PRIVATE LINK_BUS=${LINK_BUS})
  if(CMAKE_C_COMPILER_ID MATCHES "GNU|Clang")
    target_compile_options(test_link_${BOARD} PRIVATE -Wall -Wextra -Werror -UNDEBUG)
  endif()
  add_test(NAME link_${BOARD}_real_parser COMMAND test_link_${BOARD})
endforeach()
add_test(NAME shared_yaw_header COMMAND ${CMAKE_COMMAND} -E compare_files
 "${ROOT}/Skywalker/Algorithm/Inc/alg_yaw_velocity.h" "${CHASSIS}/Skywalker/Algorithm/Inc/alg_yaw_velocity.h")
add_test(NAME shared_yaw_source COMMAND ${CMAKE_COMMAND} -E compare_files
 "${ROOT}/Skywalker/Algorithm/Src/alg_yaw_velocity.c" "${CHASSIS}/Skywalker/Algorithm/Src/alg_yaw_velocity.c")

find_program(PERL_EXECUTABLE perl REQUIRED)
function(extract_functions OUTPUT SOURCE)
  set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS "${SOURCE}")
  execute_process(COMMAND "${PERL_EXECUTABLE}" "${CMAKE_CURRENT_SOURCE_DIR}/extract_functions.pl"
    "${SOURCE}" ${ARGN} OUTPUT_FILE "${CMAKE_CURRENT_BINARY_DIR}/${OUTPUT}"
    COMMAND_ERROR_IS_FATAL ANY)
endfunction()
# Read the installation sign from production, so a duplicated test constant
# cannot silently hide a firmware/test coordinate-convention mismatch.
file(STRINGS "${ROOT}/Skywalker/Application/Src/app_robot.c" GIMBAL_SIGN_LINES
  REGEX "^static const float kStandardGimbalYawWorldRotationSign = ")
list(LENGTH GIMBAL_SIGN_LINES GIMBAL_SIGN_COUNT)
if(NOT GIMBAL_SIGN_COUNT EQUAL 1)
  message(FATAL_ERROR "Expected one production G translation rotation sign")
endif()
list(GET GIMBAL_SIGN_LINES 0 GIMBAL_SIGN_DECLARATION)
file(WRITE "${CMAKE_CURRENT_BINARY_DIR}/gimbal_translation_config.h"
  "#pragma once\n${GIMBAL_SIGN_DECLARATION}\n")
# Keep the diagnostic sensor axis/sign tied to the real chassis application.
file(STRINGS "${CHASSIS}/Skywalker/Application/Src/app_robot.c" CHASSIS_IMU_CONFIG_LINES
  REGEX "^(enum [{] kChassisImuGyroZAxis|static const float kChassisImuYawRateSign|static const float kChassisImuYawRateScale)")
list(LENGTH CHASSIS_IMU_CONFIG_LINES CHASSIS_IMU_CONFIG_COUNT)
if(NOT CHASSIS_IMU_CONFIG_COUNT EQUAL 3)
  message(FATAL_ERROR "Expected the production C translation IMU axis/sign/scale")
endif()
list(GET CHASSIS_IMU_CONFIG_LINES 0 CHASSIS_IMU_AXIS_DECLARATION)
list(GET CHASSIS_IMU_CONFIG_LINES 1 CHASSIS_IMU_SIGN_DECLARATION)
list(GET CHASSIS_IMU_CONFIG_LINES 2 CHASSIS_IMU_SCALE_DECLARATION)
file(WRITE "${CMAKE_CURRENT_BINARY_DIR}/chassis_translation_config.h"
  "#pragma once\n${CHASSIS_IMU_AXIS_DECLARATION}\n${CHASSIS_IMU_SIGN_DECLARATION}\n${CHASSIS_IMU_SCALE_DECLARATION}\n")
extract_functions(chassis_functions.h "${CHASSIS}/Skywalker/Application/Src/app_robot.c"
  ChassisClamp ChassisYawKeepEnabled ChassisYawTransmit ChassisStop ChassisGetYawEncoderRelativeAngle ChassisCaptureYawEncoderZero ChassisControl ChassisTaskInit ChassisTaskLoop)
extract_functions(gimbal_functions.h "${ROOT}/Skywalker/Application/Src/app_robot.c"
  StandardClamp StandardPitchFeedbackAlive StandardPitchNearest2Pi
  StandardPitchTrapezoidStep StandardPitchStartTransition StandardPitchTransitionTargets
  StandardFoldAlignStart
  StandardGimbalPitchUpdate StandardPitchYawAllowed StandardManualYawRate)
extract_functions(calibration_function.h "${ROOT}/Skywalker/Device/Src/dev_bmi088.c"
  Bmi088CalibrateGyroOffset Bmi088HeaterPause Bmi088HeaterDisable)
foreach(TEST IN ITEMS chassis_task gimbal_task calibration)
  add_executable(test_${TEST} test_${TEST}.c "${ROOT}/Skywalker/Algorithm/Src/alg_yaw_velocity.c")
  target_include_directories(test_${TEST} PRIVATE "${CMAKE_CURRENT_BINARY_DIR}"
    "${ROOT}/Skywalker/Algorithm/Inc" "${ROOT}/Skywalker/Application/Inc")
  if(CMAKE_C_COMPILER_ID MATCHES "GNU|Clang")
    target_compile_options(test_${TEST} PRIVATE -Wall -Wextra -Werror -UNDEBUG)
    target_link_libraries(test_${TEST} PRIVATE m)
  endif()
  add_test(NAME ${TEST}_real_functions COMMAND test_${TEST})
endforeach()
# Verify actual DM4310 ID/payload packing, not a fake enable-frame mock.
target_sources(test_chassis_task PRIVATE
 "${CHASSIS}/Skywalker/Device/Src/dev_dm_motor.c"
 "${CHASSIS}/Skywalker/Algorithm/Src/alg_yaw_encoder.c"
 "${ROOT}/Skywalker/Algorithm/Src/alg_gimbal_translation.c")
target_include_directories(test_chassis_task PRIVATE
 "${CHASSIS}/Skywalker/Device/Inc"
 "${CHASSIS}/Skywalker/Algorithm/Inc")
add_test(NAME shared_gyro_calibration COMMAND ${CMAKE_COMMAND} -E compare_files
 "${ROOT}/Skywalker/Device/Src/dev_bmi088.c" "${CHASSIS}/Skywalker/Device/Src/dev_bmi088.c")

# Compile the real periodic IMU module, substituting only the HAL-heavy sensor
# object and bus calls. No copy of its calibration/recovery logic lives in tests.
extract_functions(gimbal_imu_update.h "${ROOT}/Skywalker/Application/Src/app_robot.c"
  StandardGimbalImuUpdate)
extract_functions(chassis_imu_update.h "${CHASSIS}/Skywalker/Application/Src/app_robot.c"
  ChassisImuUpdate)
foreach(TEST IN ITEMS imu_recovery imu_apps)
  add_executable(test_${TEST} test_${TEST}.c bmi088_runtime_stub.c
    "${ROOT}/Skywalker/Device/Src/dev_bmi088_yaw.c")
  target_include_directories(test_${TEST} PRIVATE stubs "${CMAKE_CURRENT_BINARY_DIR}"
    "${ROOT}/Skywalker/Device/Inc")
  target_compile_options(test_${TEST} PRIVATE -include
    "${CMAKE_CURRENT_SOURCE_DIR}/stubs/bmi088_runtime_stub.h")
  if(CMAKE_C_COMPILER_ID MATCHES "GNU|Clang")
    target_compile_options(test_${TEST} PRIVATE -Wall -Wextra -Werror -UNDEBUG)
    target_link_libraries(test_${TEST} PRIVATE m)
  endif()
  add_test(NAME ${TEST}_real_functions COMMAND test_${TEST})
endforeach()
target_sources(test_imu_apps PRIVATE "${ROOT}/Skywalker/Algorithm/Src/alg_gimbal_translation.c")
target_include_directories(test_imu_apps PRIVATE "${ROOT}/Skywalker/Algorithm/Inc")
add_test(NAME shared_imu_runtime_header COMMAND ${CMAKE_COMMAND} -E compare_files
 "${ROOT}/Skywalker/Device/Inc/dev_bmi088_yaw.h" "${CHASSIS}/Skywalker/Device/Inc/dev_bmi088_yaw.h")
add_test(NAME shared_imu_runtime_source COMMAND ${CMAKE_COMMAND} -E compare_files
 "${ROOT}/Skywalker/Device/Src/dev_bmi088_yaw.c" "${CHASSIS}/Skywalker/Device/Src/dev_bmi088_yaw.c")
add_test(NAME shared_bmi088_header COMMAND ${CMAKE_COMMAND} -E compare_files
 "${ROOT}/Skywalker/Device/Inc/dev_bmi088.h" "${CHASSIS}/Skywalker/Device/Inc/dev_bmi088.h")
extract_functions(gimbal_publication.h "${ROOT}/Skywalker/Application/Src/app_robot.c"
  StandardClamp StandardWrapPi StandardRcNormalize StandardPitchYawAllowed
  StandardFoldAlignChassisCommand StandardManualYawRate ChassisTaskLoop)
add_executable(test_gimbal_publication test_gimbal_publication.c
 "${ROOT}/Skywalker/Algorithm/Src/alg_gimbal_translation.c")
target_include_directories(test_gimbal_publication PRIVATE "${CMAKE_CURRENT_BINARY_DIR}"
  "${ROOT}/Skywalker/Application/Inc" "${ROOT}/Skywalker/Algorithm/Inc")
if(CMAKE_C_COMPILER_ID MATCHES "GNU|Clang")
  target_compile_options(test_gimbal_publication PRIVATE -Wall -Wextra -Werror -UNDEBUG)
  target_link_libraries(test_gimbal_publication PRIVATE m)
endif()
add_test(NAME gimbal_publication_real_functions COMMAND test_gimbal_publication)

# Exercise actual sensor samples and actual dial input, not injected headings/rates.
extract_functions(g_imu_direction_publication.h "${ROOT}/Skywalker/Application/Src/app_robot.c"
  StandardClamp StandardWrapPi StandardRcNormalize StandardApplyDeadband StandardChassisYawRateCommand
  StandardPitchYawAllowed StandardFoldAlignChassisCommand StandardManualYawRate ChassisTaskLoop)
extract_functions(chassis_translation_control.h "${CHASSIS}/Skywalker/Application/Src/app_robot.c"
  ChassisClamp ChassisGetYawEncoderRelativeAngle ChassisControl)
add_executable(test_g_imu_direction_pipeline test_g_imu_direction_pipeline.c
  bmi088_runtime_stub.c "${ROOT}/Skywalker/Device/Src/dev_bmi088_yaw.c"
  "${ROOT}/Skywalker/Algorithm/Src/alg_gimbal_translation.c"
  "${CHASSIS}/Skywalker/Algorithm/Src/alg_yaw_encoder.c")
target_include_directories(test_g_imu_direction_pipeline PRIVATE stubs "${CMAKE_CURRENT_BINARY_DIR}"
  "${ROOT}/Skywalker/Application/Inc" "${ROOT}/Skywalker/Algorithm/Inc"
  "${CHASSIS}/Skywalker/Algorithm/Inc" "${ROOT}/Skywalker/Device/Inc")
target_compile_options(test_g_imu_direction_pipeline PRIVATE -include
  "${CMAKE_CURRENT_SOURCE_DIR}/stubs/bmi088_runtime_stub.h")
if(CMAKE_C_COMPILER_ID MATCHES "GNU|Clang")
  target_compile_options(test_g_imu_direction_pipeline PRIVATE -Wall -Wextra -Werror -UNDEBUG)
  target_link_libraries(test_g_imu_direction_pipeline PRIVATE m)
endif()
add_test(NAME g_imu_direction_real_sample_pipeline COMMAND test_g_imu_direction_pipeline heading)
add_test(NAME chassis_dial_real_direction COMMAND test_g_imu_direction_pipeline dial)
add_test(NAME operator_axes_real_mapping COMMAND test_g_imu_direction_pipeline axes)
add_test(NAME rigid_corotation_diagnostics COMMAND test_g_imu_direction_pipeline rigid)
add_test(NAME yaw_encoder_direction_real_pipeline COMMAND test_g_imu_direction_pipeline encoder)

add_executable(test_yaw_encoder test_yaw_encoder.c
  "${CHASSIS}/Skywalker/Algorithm/Src/alg_yaw_encoder.c")
target_include_directories(test_yaw_encoder PRIVATE "${CHASSIS}/Skywalker/Algorithm/Inc")
if(CMAKE_C_COMPILER_ID MATCHES "GNU|Clang")
  target_compile_options(test_yaw_encoder PRIVATE -Wall -Wextra -Werror -UNDEBUG)
  target_link_libraries(test_yaw_encoder PRIVATE m)
endif()
add_test(NAME yaw_encoder_multiturn COMMAND test_yaw_encoder)
