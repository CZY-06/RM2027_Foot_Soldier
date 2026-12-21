"""从现有测试配置生成保留引导的上下板应用配置。"""
import configparser
from pathlib import Path
import subprocess

ROOT = Path(__file__).resolve().parents[2]
CONFIG = "Flashing_Methods/Single_DAP/platformio.ini"

# 配置文件、下板环境、上板环境。测试源码和参数沿用原配置。
PROFILES = {
    "classic": ("platformio.ini", "cboard_lower", "cboard_upper"),
    "imu": ("platformio.ini", "cboard_imu_diag", "cboard_upper"),
    "imu-rc": ("platformio.ini", "cboard_imu_rc_diag", "cboard_upper"),
    "heading": ("platformio.ini", "cboard_heading_debug", "cboard_upper"),
    "tune": ("platformio.ini", "cboard_heading_tune", "cboard_upper"),
    "rate-step": ("platformio.ini", "cboard_rate_step_test", "cboard_upper"),
    "gimbal": ("trash_can/Test/Gimbal/platformio.ini", "cboard_lower", "cboard_upper"),
    "neck-tune": ("trash_can/Test/Gimbal/angle_platformio.ini", "cboard_neck_tune_lower", "cboard_neck_tune_upper"),
    "gimbal-angle": ("trash_can/Test/Gimbal/angle_platformio.ini", "cboard_lower", "cboard_upper"),
    "yaw-readonly": ("trash_can/Test/Gimbal/yaw_platformio.ini", "cboard_yaw_readonly", "cboard_upper"),
    "yaw-axis": ("trash_can/Test/Gimbal/yaw_platformio.ini", "cboard_yaw_axis_test", "cboard_upper"),
    "gimbal-prefold": ("trash_can/Test/Gimbal/yaw_platformio.ini", "cboard_prefold_lower", "cboard_prefold_upper"),
    "gimbal-world": ("platformio.ini", "cboard_world_lower", "cboard_world_upper"),
    "shoot": ("trash_can/Test/Shoot/platformio.ini", "cboard_lower", "cboard_upper"),
    "remote": ("platformio.ini", "cboard_gimbal_rc_lower", "cboard_fold_angle_upper"),
    "integrated": ("platformio.ini", "cboard_heading_debug", "cboard_fold_angle_upper"),
}


def create_config(profile):
    """生成到 .pio，原始 INI 和 CubeMX 配置继续由各自入口维护。"""
    source_config, lower, upper = PROFILES[profile]
    source = configparser.ConfigParser(interpolation=None)
    source.read(ROOT / source_config, encoding="utf-8")
    includes = ["platformio.ini"]
    if source_config != "platformio.ini":
        includes.extend(line.strip() for line in source.get("platformio", "extra_configs").splitlines()
                        if line.strip() and line.strip() != "platformio.ini")

    directory = ROOT / ".pio" / "single-dap" / profile
    directory.mkdir(parents=True, exist_ok=True)
    config = configparser.ConfigParser(interpolation=None)
    config["platformio"] = {
        "src_dir": ".",
        "include_dir": "Core/Inc",
        "build_dir": str(directory / "build"),
        "extra_configs": "\n" + "\n".join(includes),
    }
    boot = configparser.ConfigParser(interpolation=None)
    boot.read(ROOT / CONFIG, encoding="utf-8")
    for section in ("update_boot", "env:boot_lower", "env:boot_upper"):
        config[section] = dict(boot[section])
    for role, name in (("lower", lower), ("upper", upper)):
        flags = (f"${{env:{name}.build_flags}}\n"
                 "-DUSER_VECT_TAB_ADDRESS\n-DVECT_TAB_OFFSET=0x10200U")
        sources = f"${{env:{name}.build_src_filter}}"
        if role == "upper":
            flags += "\n-DCAN_AUTOBOOT\n-DCAN_AUTOBOOT_START_CAN\n-IFlashing_Methods/Single_DAP"
            sources += "\n+<Flashing_Methods/Single_DAP/auto_boot.c>"
        config[f"env:profile_app_{role}"] = {
            "extends": f"env:{name}",
            "build_flags": flags,
            "build_src_filter": sources,
            "custom_app_role": role,
        }
    path = directory / "platformio.ini"
    with path.open("w", encoding="utf-8") as stream:
        config.write(stream)
    return path, directory / "build", directory / "images"


def build_profile(profile):
    path, build, out = create_config(profile)
    args = ["pio", "run", "-s", "-j", "2", "-c", str(path)]
    for name in ("boot_lower", "boot_upper", "profile_app_lower", "profile_app_upper"):
        args.extend(["-e", name])
    subprocess.run(args, cwd=ROOT, check=True, timeout=240)
    return build, out
