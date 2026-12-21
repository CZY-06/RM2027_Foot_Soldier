#!/usr/bin/env bash
set -euo pipefail

yaw_test_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
yaw_project_dir="$(cd -- "$yaw_test_dir/../../.." && pwd)"
yaw_output_dir="$yaw_project_dir/.pio/host-yaw-axis"
mkdir -p -- "$yaw_output_dir"

gcc -std=c11 -Wall -Wextra -Werror -pedantic -g \
    -fsanitize=address,undefined,float-cast-overflow -fno-omit-frame-pointer \
    -DRM2027_YAW_AXIS_TEST=1 \
    -I"$yaw_test_dir/Fold_Angle/stubs" -I"$yaw_project_dir/Core/Inc" \
    -I"$yaw_project_dir/Extern" -I"$yaw_project_dir/Applacation" \
    -I"$yaw_project_dir/RC_Control_Computation" -I"$yaw_project_dir/Motor_Drivers" \
    "$yaw_test_dir/test_yaw_axis.c" \
    "$yaw_project_dir/Extern/Gimbal/Yaw_Axis.c" \
    "$yaw_project_dir/Extern/Common/CAN_Tx.c" \
    "$yaw_project_dir/Extern/Common/Uart1_Buffer.c" \
    "$yaw_project_dir/Applacation/Remote_Control/OperatingMode.c" \
    "$yaw_project_dir/Motor_Drivers/DM_J4310_2EC_Driver.c" \
    "$yaw_project_dir/Motor_Drivers/DM_ControlMode.c" \
    -lm -o "$yaw_output_dir/test_yaw_axis"

for yaw_case in 0 1 2 3 4 5 6 7 8 12; do
    ASAN_OPTIONS=detect_leaks=0 "$yaw_output_dir/test_yaw_axis" "$yaw_case"
done

gcc -std=c11 -Wall -Wextra -Werror -pedantic -g \
    -fsanitize=address,undefined,float-cast-overflow -fno-omit-frame-pointer \
    -DRM2027_GIMBAL_WORLD=1 -DRM2027_DISABLE_YAW=1 \
    -I"$yaw_test_dir/Fold_Angle/stubs" -I"$yaw_project_dir/Core/Inc" \
    -I"$yaw_project_dir/Extern" -I"$yaw_project_dir/Applacation" \
    -I"$yaw_project_dir/RC_Control_Computation" -I"$yaw_project_dir/Motor_Drivers" \
    "$yaw_test_dir/test_yaw_axis.c" "$yaw_project_dir/Extern/Gimbal/Yaw_Axis.c" \
    "$yaw_project_dir/Extern/Common/CAN_Tx.c" \
    "$yaw_project_dir/Extern/Common/Uart1_Buffer.c" \
    "$yaw_project_dir/Applacation/Remote_Control/OperatingMode.c" \
    "$yaw_project_dir/Motor_Drivers/DM_J4310_2EC_Driver.c" \
    "$yaw_project_dir/Motor_Drivers/DM_ControlMode.c" \
    -lm -o "$yaw_output_dir/test_yaw_world"
for yaw_case in 9 10 11; do
    ASAN_OPTIONS=detect_leaks=0 "$yaw_output_dir/test_yaw_world" "$yaw_case"
done

gcc -std=c11 -Wall -Wextra -Werror -pedantic -g \
    -fsanitize=address,undefined -fno-omit-frame-pointer \
    -DRM2027_GIMBAL_WORLD=1 \
    -I"$yaw_test_dir/Fold_Angle/stubs" -I"$yaw_project_dir/Extern" \
    -I"$yaw_project_dir/IMU" -I"$yaw_project_dir/TWO_Borad_Connect" \
    "$yaw_test_dir/test_gimbal_attitude.c" "$yaw_project_dir/Extern/Gimbal/Gimbal_Attitude.c" \
    -o "$yaw_output_dir/test_gimbal_attitude"
ASAN_OPTIONS=detect_leaks=0 "$yaw_output_dir/test_gimbal_attitude"
