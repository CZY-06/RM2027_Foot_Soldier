#!/usr/bin/env bash
set -euo pipefail
root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/../../../.." && pwd)"
out="$root/.pio/host-fold-angle"
mkdir -p -- "$out"
gcc -std=c11 -Wall -Wextra -Werror -pedantic -g \
    -fsanitize=address,undefined -fno-omit-frame-pointer \
    -DRM2027_BOARD_ROLE=2 -DFOLD_ANGLE_HOST_TEST=1 \
    -I"$root/trash_can/Test/Gimbal/Fold_Angle/stubs" -I"$root/Core/Inc" -I"$root/trash_can/Test/Gimbal" \
    -I"$root/trash_can/Test/Gimbal/Upper_Board" -I"$root/Motor_Drivers" -I"$root/PID" \
    -I"$root/Extern" -I"$root/Applacation" \
    "$root/trash_can/Test/Gimbal/Fold_Angle/test_fold_angle.c" \
    "$root/Extern/Gimbal/Neck_Pitch_Control.c" \
    "$root/Motor_Drivers/DM_ControlMode.c" \
    "$root/Motor_Drivers/DM_J4310_2EC_Driver.c" \
    "$root/PID/PID.c" \
    "$root/Extern/Common/CAN_Tx.c" \
    -lm -o "$out/test_fold_angle"
ASAN_OPTIONS=detect_leaks=0 "$out/test_fold_angle"
ASAN_OPTIONS=detect_leaks=0 "$out/test_fold_angle" -1

gcc -std=c11 -Wall -Wextra -Werror -pedantic -g \
    -fsanitize=address,undefined -fno-omit-frame-pointer \
    -DRM2027_BOARD_ROLE=2 -DFOLD_ANGLE_HOST_TEST=1 -DNECK_TEST_ADAPTER=1 -DRM2027_FOLD_UPPER_APP=1 \
    -I"$root/trash_can/Test/Gimbal/Fold_Angle/stubs" -I"$root/Core/Inc" -I"$root/trash_can/Test/Gimbal" \
    -I"$root/Motor_Drivers" -I"$root/PID" -I"$root/Extern" -I"$root/Applacation" -I"$root/TWO_Borad_Connect" \
    "$root/trash_can/Test/Gimbal/Fold_Angle/test_fold_angle.c" \
    "$root/Applacation/Gimbal/Upper_Gimbal.c" \
    "$root/Extern/Gimbal/Neck_Pitch_Control.c" \
    "$root/Motor_Drivers/DM_ControlMode.c" \
    "$root/Motor_Drivers/DM_J4310_2EC_Driver.c" \
    "$root/PID/PID.c" "$root/Extern/Common/CAN_Tx.c" \
    -lm -o "$out/test_fold_adapter"
ASAN_OPTIONS=detect_leaks=0 "$out/test_fold_adapter"
ASAN_OPTIONS=detect_leaks=0 "$out/test_fold_adapter" -1

gcc -std=c11 -Wall -Wextra -Werror -pedantic -g \
    -fsanitize=address,undefined -fno-omit-frame-pointer \
    -DRM2027_BOARD_ROLE=2 -DFOLD_ANGLE_HOST_TEST=1 -DNECK_TEST_ADAPTER=1 -DRM2027_FOLD_UPPER_APP=1 -DRM2027_UPPER_TRANSPORT=1 \
    -DRM2027_GIMBAL_PREFOLD=1 \
    -I"$root/trash_can/Test/Gimbal/Fold_Angle/stubs" -I"$root/Core/Inc" -I"$root/trash_can/Test/Gimbal" \
    -I"$root/Motor_Drivers" -I"$root/PID" -I"$root/Extern" -I"$root/Applacation" -I"$root/TWO_Borad_Connect" \
    "$root/trash_can/Test/Gimbal/Fold_Angle/test_fold_angle.c" \
    "$root/Applacation/Gimbal/Upper_Gimbal.c" "$root/Applacation/Shoot/Upper_Transport.c" \
    "$root/Extern/Gimbal/Neck_Pitch_Control.c" \
    "$root/Motor_Drivers/DM_ControlMode.c" "$root/Motor_Drivers/DM_J4310_2EC_Driver.c" \
    "$root/Motor_Drivers/3508_Driver.c" "$root/Extern/Shoot/Friction_Wheels.c" \
    "$root/TWO_Borad_Connect/Two_Board.c" \
    "$root/PID/PID.c" "$root/Extern/Common/CAN_Tx.c" \
    -lm -o "$out/test_pitch_transport"
ASAN_OPTIONS=detect_leaks=0 "$out/test_pitch_transport"
ASAN_OPTIONS=detect_leaks=0 "$out/test_pitch_transport" -1
ASAN_OPTIONS=detect_leaks=0 "$out/test_pitch_transport" 1 prefold
ASAN_OPTIONS=detect_leaks=0 "$out/test_pitch_transport" -1 prefold

gcc -std=c11 -Wall -Wextra -Werror -pedantic -I"$root/trash_can/Test/Gimbal/Fold_Angle/stubs" \
    -I"$root/TWO_Borad_Connect" "$root/trash_can/Test/Gimbal/Fold_Angle/test_fold_telemetry.c" \
    "$root/TWO_Borad_Connect/Two_Board.c" -lm -o "$out/test_fold_telemetry"
"$out/test_fold_telemetry"

ASAN_OPTIONS=detect_leaks=0 "$out/test_fold_angle" 1 cadence
ASAN_OPTIONS=detect_leaks=0 "$out/test_fold_adapter" 1 cadence
ASAN_OPTIONS=detect_leaks=0 "$out/test_pitch_transport" 1 cadence
ASAN_OPTIONS=detect_leaks=0 "$out/test_pitch_transport" 1 friction


gcc -std=c11 -Wall -Wextra -Werror -pedantic -g \
    -fsanitize=address,undefined -fno-omit-frame-pointer \
    -DRM2027_BOARD_ROLE=2 -DFOLD_ANGLE_HOST_TEST=1 -DNECK_TEST_ADAPTER=1 -DRM2027_FOLD_UPPER_APP=1 -DRM2027_NECK_TUNE=1 \
    -I"$root/trash_can/Test/Gimbal/Fold_Angle/stubs" -I"$root/Core/Inc" -I"$root/trash_can/Test/Gimbal" \
    -I"$root/Motor_Drivers" -I"$root/PID" -I"$root/Extern" -I"$root/Applacation" -I"$root/TWO_Borad_Connect" \
    "$root/trash_can/Test/Gimbal/Fold_Angle/test_fold_angle.c" "$root/Applacation/Gimbal/Upper_Gimbal.c" \
    "$root/Extern/Gimbal/Neck_Pitch_Control.c" "$root/Motor_Drivers/DM_ControlMode.c" \
    "$root/Motor_Drivers/DM_J4310_2EC_Driver.c" "$root/PID/PID.c" \
    "$root/Extern/Common/CAN_Tx.c" -lm -o "$out/test_neck_tune_upper"
ASAN_OPTIONS=detect_leaks=0 "$out/test_neck_tune_upper" 1 tune

gcc -std=c11 -Wall -Wextra -Werror -pedantic -g \
    -fsanitize=address,undefined -fno-omit-frame-pointer \
    -I"$root/trash_can/Test/Gimbal/Fold_Angle/stubs" -I"$root/Extern" -I"$root/Applacation" -I"$root/TWO_Borad_Connect" \
    -I"$root/trash_can/Test/Gimbal" "$root/trash_can/Test/Gimbal/Fold_Angle/test_neck_tune_lower.c" \
    "$root/trash_can/Test/Gimbal/Neck_Tune.c" -lm -o "$out/test_neck_tune_lower"
ASAN_OPTIONS=detect_leaks=0 "$out/test_neck_tune_lower"
