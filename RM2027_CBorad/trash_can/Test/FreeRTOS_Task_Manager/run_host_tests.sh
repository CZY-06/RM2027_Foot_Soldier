#!/usr/bin/env bash
set -euo pipefail
test_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
project_dir="$(cd -- "$test_dir/../../.." && pwd)"
output_dir="$project_dir/.pio/host-task-manager"
mkdir -p -- "$output_dir"
gcc -std=c11 -Wall -Wextra -Werror -pedantic -g \
    -fsanitize=address,undefined -fno-omit-frame-pointer \
    -DRM2027_IMU_DIAG=1 \
    -I"$test_dir" -I"$project_dir/Core/Inc" -I"$project_dir/Applacation" \
    -I"$project_dir/Extern" -I"$project_dir/TWO_Borad_Connect" \
    -I"$project_dir/trash_can/Test/Classic/Imu_Diag" \
    "$test_dir/test_task_manager.c" "$project_dir/Extern/Common/Uart1_Buffer.c" -o "$output_dir/test_task_manager"
ASAN_OPTIONS=detect_leaks=0 "$output_dir/test_task_manager"
