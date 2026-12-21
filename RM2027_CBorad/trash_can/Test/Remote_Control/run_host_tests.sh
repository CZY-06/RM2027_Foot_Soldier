#!/usr/bin/env bash
set -euo pipefail

remote_test_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
project_dir="$(cd -- "$remote_test_dir/../../.." && pwd)"
output_dir="$project_dir/.pio/host-remote-control"
mkdir -p -- "$output_dir"

for yaw_flags in "" "-DRM2027_DISABLE_YAW=1"; do
    gcc $yaw_flags -std=c11 -Wall -Wextra -Werror -pedantic -g \
        -I"$project_dir/trash_can/Test/Gimbal/Fold_Angle/stubs" \
        -I"$project_dir/Applacation" -I"$project_dir/Extern" \
        -I"$project_dir/RC_Control_Computation" \
        -I"$remote_test_dir" \
        "$remote_test_dir/test_remote_bridge.c" \
        "$project_dir/Applacation/Remote_Control/OperatingMode.c" \
        "$project_dir/Extern/Common/Uart1_Buffer.c" \
        "$project_dir/Applacation/Gimbal/Gimbal_RC_Bridge.c" \
        -o "$output_dir/test_remote_bridge"
    "$output_dir/test_remote_bridge"
done

gcc -std=c11 -Wall -Wextra -Werror -pedantic -g \
    -fsanitize=address,undefined -fno-omit-frame-pointer \
    -DRM2027_GIMBAL_PREFOLD=1 \
    -I"$project_dir/trash_can/Test/Gimbal/Fold_Angle/stubs" -I"$project_dir/Applacation" \
    -I"$project_dir/RC_Control_Computation" -I"$project_dir/Extern" \
    -I"$project_dir/TWO_Borad_Connect" -I"$remote_test_dir" \
    "$remote_test_dir/test_fold_sequence.c" "$project_dir/Applacation/Gimbal/Gimbal_RC_Bridge.c" \
    "$project_dir/Extern/Gimbal/Fold_Sequence.c" -lm -o "$output_dir/test_fold_sequence"
ASAN_OPTIONS=detect_leaks=0 "$output_dir/test_fold_sequence"

gcc -std=c11 -Wall -Wextra -Werror -pedantic -g \
    -fsanitize=address,undefined -fno-omit-frame-pointer \
    -I"$remote_test_dir/Rx_DMA" -I"$project_dir/RC_Control_Computation" \
    "$remote_test_dir/Rx_DMA/test_rc_dma.c" "$project_dir/RC_Control_Computation/RC_Control.c" \
    "$project_dir/RC_Control_Computation/Remote_Control_test.c" \
    "$project_dir/RC_Control_Computation/DT7.c" "$project_dir/RC_Control_Computation/ET08.c" \
    -o "$output_dir/test_rc_dma"
for rx_case in et08 dt7 recover overwrite normal; do
    ASAN_OPTIONS=detect_leaks=0 "$output_dir/test_rc_dma" "$rx_case"
done
