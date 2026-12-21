#!/usr/bin/env bash
set -euo pipefail
shoot_test_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
shoot_project_dir="$(cd -- "$shoot_test_dir/../../.." && pwd)"
shoot_output_dir="$shoot_project_dir/.pio/host-shoot"
mkdir -p -- "$shoot_output_dir"
gcc -std=c11 -Wall -Wextra -Werror -pedantic -g \
    -fsanitize=address,undefined,float-cast-overflow -fno-omit-frame-pointer \
    -I"$shoot_project_dir/trash_can/Test/Gimbal/Fold_Angle/stubs" -I"$shoot_project_dir/Core/Inc" \
    -I"$shoot_project_dir/Extern" -I"$shoot_project_dir/Motor_Drivers" \
    "$shoot_test_dir/test_friction.c" \
    "$shoot_project_dir/Extern/Shoot/Friction_Wheels.c" \
    "$shoot_project_dir/Motor_Drivers/3508_Driver.c" \
    "$shoot_project_dir/Extern/Common/CAN_Tx.c" \
    -lm -o "$shoot_output_dir/test_friction"
ASAN_OPTIONS=detect_leaks=0 "$shoot_output_dir/test_friction"
gcc -std=c11 -Wall -Wextra -Werror -pedantic -g \
    -fsanitize=address,undefined,float-cast-overflow -fno-omit-frame-pointer \
    -DRM2027_BOARD_ROLE=1 \
    -I"$shoot_project_dir/trash_can/Test/Gimbal/Fold_Angle/stubs" -I"$shoot_project_dir/Core/Inc" \
    -I"$shoot_project_dir/Extern" -I"$shoot_project_dir/Motor_Drivers" \
    -I"$shoot_project_dir/Applacation" -I"$shoot_project_dir/RC_Control_Computation" \
    "$shoot_test_dir/test_transport_disc.c" \
    "$shoot_project_dir/Applacation/Shoot/Shoot_App.c" \
    "$shoot_project_dir/Extern/Shoot/Transport_Disc.c" \
    "$shoot_project_dir/Motor_Drivers/2006_Driver.c" \
    -lm -o "$shoot_output_dir/test_transport_disc"
ASAN_OPTIONS=detect_leaks=0 "$shoot_output_dir/test_transport_disc"
