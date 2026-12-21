#!/usr/bin/env bash
set -euo pipefail
test_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
project_dir="$(cd -- "$test_dir/../../.." && pwd)"
output_dir="$project_dir/.pio/host-uart1-buffer"
mkdir -p -- "$output_dir"
gcc -std=c11 -Wall -Wextra -Werror -pedantic -g \
    -fsanitize=address,undefined -fno-omit-frame-pointer \
    -I"$project_dir/trash_can/Test/Gimbal/Fold_Angle/stubs" -I"$project_dir/Extern" \
    "$test_dir/test_uart1_buffer.c" "$project_dir/Extern/Common/Uart1_Buffer.c" \
    -o "$output_dir/test_uart1_buffer"
ASAN_OPTIONS=detect_leaks=0 "$output_dir/test_uart1_buffer"
