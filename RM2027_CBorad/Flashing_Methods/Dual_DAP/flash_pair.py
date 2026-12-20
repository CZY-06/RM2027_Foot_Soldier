"""使用两只 CMSIS-DAP 分别经 SWD 更新底盘下板和云台上板。"""
import argparse
from pathlib import Path
import re
import subprocess
import sys
from types import SimpleNamespace

METHODS = Path(__file__).resolve().parents[1]
ROOT = METHODS.parent
sys.path.insert(0, str(METHODS))
from dap import openocd_command, validate_serial
sys.path.insert(0, str(METHODS / "Single_DAP"))
import auto

# 已按物理接线核对的 USB 序列号。换探针时可在命令行覆盖。
LOWER_SERIAL = "507874000034"
UPPER_SERIAL = "305410062834"
ENVIRONMENTS = {"lower": "cboard_heading_debug", "upper": "cboard_fold_angle_upper"}
BOOT_TAGS = {"lower": {b"BLO2"}, "upper": {b"BUP3", b"BUP4"}}


def build_pair():
    subprocess.run(["pio", "run", "-c", "platformio.ini", "-e", ENVIRONMENTS["lower"],
                    "-e", ENVIRONMENTS["upper"]], cwd=ROOT, check=True)
    return {role: ROOT / ".pio/build" / env / "firmware.elf" for role, env in ENVIRONMENTS.items()}


def swd(serial, commands, cwd, capture=False):
    args = [*openocd_command(), "-f", "interface/cmsis-dap.cfg", "-c", "transport select swd",
            "-f", "target/stm32f4x.cfg", "-c", "adapter serial " + validate_serial(serial),
            "-c", "adapter speed 1000", "-c", "gdb_port disabled; tcl_port disabled; telnet_port disabled"]
    for command in commands:
        args.extend(["-c", command])
    args.extend(["-c", "shutdown"])
    result = subprocess.run(args, cwd=cwd, check=False, timeout=180, text=True,
                            stdout=subprocess.PIPE if capture else None, stderr=subprocess.STDOUT)
    if result.returncode and capture:
        print(result.stdout, file=sys.stderr)
    result.check_returncode()
    return result.stdout


def installed_layout(serial, role):
    """写入前辨识现有引导标记，已安装单 DAP 引导的板保留分区。"""
    output = swd(serial, ["init", 'echo [format "CBOARD_LAYOUT %08x %d" '
                          '[lindex [read_memory 0x080001fc 32 1] 0] '
                          '[lindex [read_memory 0x1fff7a22 16 1] 0]]'], ROOT, capture=True)
    match = re.search(r"^CBOARD_LAYOUT ([0-9a-fA-F]{8}) 1024\s*$", output, re.MULTILINE)
    if not match:
        raise ValueError(f"{role}: 无法确认目标板 Flash 容量和标记")
    tag = int(match[1], 16).to_bytes(4, "little")
    if tag in BOOT_TAGS[role]:
        return tag
    if tag.startswith((b"BLO", b"BUP")):
        raise ValueError(f"{role}: 引导角色或版本不匹配 {tag!r}，请核对 SWD 接线")
    return None


def program_pair(lower_serial, upper_serial):
    probes = {"lower": validate_serial(lower_serial), "upper": validate_serial(upper_serial)}
    if lower_serial == upper_serial:
        raise ValueError("上下板必须指定两只不同的 DAP")
    for role, serial in probes.items():
        if installed_layout(serial, role):
            raise ValueError(f"{role}: 已安装单 DAP 引导，已停止 SWD 裸机写入。请使用 ./flash 更新两板应用")
    images = build_pair()
    if any(not image.is_file() for image in images.values()):
        raise OSError("未找到本次构建的两块板的 ELF，请检查 PlatformIO 的 build_dir")
    for role, serial in probes.items():
        image = images[role]
        print(f"{role} · DAP {serial} · {image}", flush=True)
        swd(serial, ["init", f"program {image.name} verify reset"], image.parent)
        print(f"{role} 校验并复位完成", flush=True)


def program_partitioned(lower_serial, upper_serial, profile):
    probes = {"lower": validate_serial(lower_serial), "upper": validate_serial(upper_serial)}
    if lower_serial == upper_serial:
        raise ValueError("上下板必须指定两只不同的 DAP")
    with auto.upgrade_lock():
        for role, serial in probes.items():
            expected = b"BLO2" if role == "lower" else b"BUP4"
            if installed_layout(serial, role) != expected:
                raise ValueError(f"{role}: 需要配套分区引导 {expected.decode()}，请先安装或恢复")
        auto.build_pair(profile)
        for role in ("upper", "lower"):
            print(f"{role} · DAP {probes[role]}", flush=True)
            auto.finish_application(SimpleNamespace(serial_number=probes[role]), role)


def main():
    parser = argparse.ArgumentParser(description=__doc__, epilog="单 DAP 使用 ./flash --help。")
    parser.add_argument("action", nargs="?", choices=("update", "check"), default="update")
    parser.add_argument("--lower-serial", default=LOWER_SERIAL, help="下板 DAP 序列号")
    parser.add_argument("--upper-serial", default=UPPER_SERIAL, help="上板 DAP 序列号")
    parser.add_argument("--profile", choices=("default", *auto.PROFILES),
                        help="保留分区引导，使用与单 DAP 相同的测试或联调方案")
    args = parser.parse_args()
    if args.action == "check":
        if args.profile is None:
            build_pair()
        else:
            with auto.upgrade_lock():
                auto.build_pair(args.profile)
    elif args.profile is not None:
        program_partitioned(args.lower_serial, args.upper_serial, args.profile)
    else:
        program_pair(args.lower_serial, args.upper_serial)


if __name__ == "__main__":
    try:
        main()
    except (OSError, ValueError, subprocess.SubprocessError) as exc:
        sys.exit(f"双 DAP 烧录未完成。{exc}")
