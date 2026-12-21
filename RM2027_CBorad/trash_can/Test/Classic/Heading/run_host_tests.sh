#!/usr/bin/env bash
set -euo pipefail

heading_test_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
heading_project_dir="$(cd -- "$heading_test_dir/../../../.." && pwd)"
heading_output_dir="$heading_project_dir/.pio/host-heading"
mkdir -p -- "$heading_output_dir"

gcc -std=c11 -Wall -Wextra -Werror -pedantic -g \
    -fsanitize=address,undefined,float-cast-overflow -fno-omit-frame-pointer \
    -DRM2027_HOST_TEST=1 \
    -I"$heading_test_dir/stubs" -I"$heading_project_dir/Core/Inc" \
    -I"$heading_project_dir/IMU" -I"$heading_project_dir/Extern" -I"$heading_project_dir/PID" \
    "$heading_test_dir/Rate_Step_Test.c" \
    "$heading_test_dir/test_heading.c" \
    "$heading_project_dir/IMU/IMU.c" \
    "$heading_project_dir/IMU/BMI088.c" \
    "$heading_project_dir/IMU/Imu_Heading.c" \
    "$heading_project_dir/Extern/Classic/Chassis_Brake.c" \
    "$heading_project_dir/Extern/Classic/Chassis_Heading.c" \
    "$heading_project_dir/PID/PID.c" \
    -lm -o "$heading_output_dir/test_heading"
ASAN_OPTIONS=detect_leaks=0 "$heading_output_dir/test_heading"

gcc -std=c11 -Wall -Wextra -Werror -pedantic -g \
    -fsanitize=address,undefined,float-cast-overflow -fno-omit-frame-pointer \
    -I"$heading_project_dir/Extern" -I"$heading_project_dir/Wheel_kinematics" \
    "$heading_test_dir/test_chassis_math.c" \
    "$heading_project_dir/Extern/Classic/Chassis_Math.c" \
    "$heading_project_dir/Wheel_kinematics/OmniWheel.c" \
    -lm -o "$heading_output_dir/test_chassis_math"
ASAN_OPTIONS=detect_leaks=0 "$heading_output_dir/test_chassis_math"

gcc -std=c11 -Wall -Wextra -Werror -pedantic -g \
    -fsanitize=address,undefined,float-cast-overflow -fno-omit-frame-pointer \
    -I"$heading_project_dir/trash_can/Test/Gimbal/Fold_Angle/stubs" -I"$heading_project_dir/Core/Inc" \
    -I"$heading_project_dir/Extern" -I"$heading_project_dir/Applacation" \
    -I"$heading_project_dir/RC_Control_Computation" -I"$heading_project_dir/Motor_Drivers" \
    -I"$heading_project_dir/Wheel_kinematics" -I"$heading_project_dir/PID" \
    "$heading_test_dir/test_chassis_translation.c" \
    "$heading_project_dir/Extern/Classic/Chassis_Wheels.c" \
    "$heading_project_dir/Extern/Classic/Chassis_Math.c" \
    "$heading_project_dir/Extern/Classic/Chassis_SpeedControl.c" \
    "$heading_project_dir/Extern/Classic/Chassis_Brake.c" \
    "$heading_project_dir/Extern/Common/CAN_Tx.c" \
    "$heading_project_dir/Extern/Common/Uart1_Buffer.c" \
    "$heading_project_dir/Motor_Drivers/3508_Driver.c" \
    "$heading_project_dir/Wheel_kinematics/OmniWheel.c" "$heading_project_dir/PID/PID.c" \
    -lm -o "$heading_output_dir/test_chassis_translation"
ASAN_OPTIONS=detect_leaks=0 "$heading_output_dir/test_chassis_translation"
