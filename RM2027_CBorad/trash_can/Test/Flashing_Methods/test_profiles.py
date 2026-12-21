"""验证测试固件分区、源配置复用及普通上传拦截。"""
import configparser
from pathlib import Path
import runpy
import shutil
import struct
import sys
import tempfile
from types import ModuleType, SimpleNamespace
import unittest
import zlib
from unittest.mock import patch

ROOT = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(ROOT / "Flashing_Methods/Single_DAP"))
import profiles
import auto


class BuildEnvironment(dict):
    def __init__(self, root, name, role=""):
        super().__init__(LINKCOM="$SOURCES")
        self.paths = {"$PROJECT_DIR": str(root), "$BUILD_DIR": str(root / "build"), "$PIOENV": name}
        self.role = role

    def subst(self, name):
        return self.paths[name]

    def GetProjectOption(self, name, default=""):
        return self.role if name == "custom_app_role" else default

    def AppendUnique(self, **values):
        self.update(values)

    def Replace(self, **values):
        self.update(values)

    def BoardConfig(self):
        return SimpleNamespace(update=lambda key, value: self.__setitem__(key, value))

    def Depends(self, *args):
        pass


class Profiles(unittest.TestCase):
    def setUp(self):
        self.temporary = tempfile.TemporaryDirectory()
        self.addCleanup(self.temporary.cleanup)
        self.root = Path(self.temporary.name)
        for name in (profiles.CONFIG, "platformio.ini", "trash_can/Test/Gimbal/platformio.ini",
                     "trash_can/Test/Gimbal/yaw_platformio.ini", "trash_can/Test/Gimbal/yaw_lower.ini",
                     "trash_can/Test/Gimbal/angle_platformio.ini", "trash_can/Test/Gimbal/fold_angle.ini"):
            target = self.root / name
            target.parent.mkdir(parents=True, exist_ok=True)
            shutil.copyfile(ROOT / name, target)
        shutil.copyfile(ROOT / "STM32F407IGHX_FLASH.ld", self.root / "STM32F407IGHX_FLASH.ld")

    def test_gimbal_pair_reuses_existing_test_config(self):
        with patch.object(profiles, "ROOT", self.root):
            path, build, out = profiles.create_config("gimbal")
        config = configparser.ConfigParser(interpolation=None)
        config.read(path)
        self.assertIn("trash_can/Test/Gimbal/fold_upper.ini", config["platformio"]["extra_configs"])
        self.assertEqual(config["env:profile_app_lower"]["extends"], "env:cboard_lower")
        self.assertEqual(config["env:profile_app_upper"]["extends"], "env:cboard_upper")
        self.assertIn("CAN_AUTOBOOT_START_CAN", config["env:profile_app_upper"]["build_flags"])
        self.assertEqual(build.parent, out.parent)

    def test_heading_keeps_sensor_and_control_definitions(self):
        with patch.object(profiles, "ROOT", self.root):
            path, _, _ = profiles.create_config("heading")
        config = configparser.ConfigParser(interpolation=None)
        config.read(path)
        self.assertEqual(config["env:profile_app_lower"]["extends"], "env:cboard_heading_debug")
        self.assertIn("${env:cboard_heading_debug.build_flags}", config["env:profile_app_lower"]["build_flags"])

    def test_yaw_axis_uses_dedicated_entry_and_existing_partition_workflow(self):
        with patch.object(profiles, "ROOT", self.root):
            path, _, _ = profiles.create_config("yaw-axis")
        config = configparser.ConfigParser(interpolation=None)
        config.read(path)
        self.assertIn("trash_can/Test/Gimbal/yaw_lower.ini", config["platformio"]["extra_configs"])
        self.assertEqual(config["env:profile_app_lower"]["extends"], "env:cboard_yaw_axis_test")
        self.assertEqual(config["env:profile_app_upper"]["extends"], "env:cboard_upper")
        self.assertIn("-DVECT_TAB_OFFSET=0x10200U", config["env:profile_app_lower"]["build_flags"])

    def test_prefold_pairs_upper_permit_and_lower_yaw_coordinator(self):
        with patch.object(profiles, "ROOT", self.root):
            path, _, _ = profiles.create_config("gimbal-prefold")
        config = configparser.ConfigParser(interpolation=None)
        config.read(path)
        self.assertEqual(config["env:profile_app_lower"]["extends"], "env:cboard_prefold_lower")
        self.assertEqual(config["env:profile_app_upper"]["extends"], "env:cboard_prefold_upper")
        self.assertIn("trash_can/Test/Gimbal/yaw_lower.ini", config["platformio"]["extra_configs"])
        self.assertIn("-DCAN_AUTOBOOT", config["env:profile_app_upper"]["build_flags"])

    def test_world_pairs_upper_attitude_and_lower_heading_environments(self):
        with patch.object(profiles, "ROOT", self.root):
            path, _, _ = profiles.create_config("gimbal-world")
        config = configparser.ConfigParser(interpolation=None)
        config.read(path)
        self.assertEqual(config["env:profile_app_lower"]["extends"], "env:cboard_world_lower")
        self.assertEqual(config["env:profile_app_upper"]["extends"], "env:cboard_world_upper")
        self.assertEqual(config["platformio"]["extra_configs"].strip(), "platformio.ini")
        self.assertIn("-DVECT_TAB_OFFSET=0x10200U", config["env:profile_app_lower"]["build_flags"])

    def test_neck_tune_uses_isolated_fold_pair(self):
        with patch.object(profiles, "ROOT", self.root):
            path, _, _ = profiles.create_config("neck-tune")
        config = configparser.ConfigParser(interpolation=None)
        config.read(path)
        self.assertIn("trash_can/Test/Gimbal/fold_angle.ini", config["platformio"]["extra_configs"])
        for role in ("lower", "upper"):
            entry = config["env:profile_app_" + role]
            self.assertEqual(entry["extends"], "env:cboard_neck_tune_" + role)
            self.assertIn("-DVECT_TAB_OFFSET=0x10200U", entry["build_flags"])
        self.assertIn("-DCAN_AUTOBOOT", config["env:profile_app_upper"]["build_flags"])

    def run_link_script(self, name, role="", targets=()):
        module = ModuleType("SCons.Script")
        module.COMMAND_LINE_TARGETS = list(targets)
        env = BuildEnvironment(self.root, name, role)
        with patch.dict(sys.modules, {"SCons": ModuleType("SCons"), "SCons.Script": module}):
            runpy.run_path(str(ROOT / "scripts/platformio_link.py"),
                           init_globals={"env": env, "Import": lambda _: None})
        return Path(env["LDSCRIPT_PATH"]).read_text()

    def test_raw_upload_stops_before_writing(self):
        for name in ("cboard_gimbal_pose_read", "cboard_heading_debug", "cboard_lower"):
            with self.subTest(name=name), self.assertRaisesRegex(ValueError, "./flash --profile"):
                self.run_link_script(name, targets=("upload",))
        self.assertFalse((self.root / "build").exists())

    def test_partitioned_profiles_keep_role_and_autoboot_markers(self):
        for role, length, tag in (("upper", "0x1FE00", "31505543"), ("lower", "0x6FE00", "314f4c43")):
            with self.subTest(role=role):
                script = self.run_link_script("profile_app_" + role, role)
                self.assertIn("ORIGIN = 0x08010200", script)
                self.assertIn(length, script)
                self.assertIn(tag.lower(), script.lower())
                self.assertEqual("34545541" in script, role == "upper")

    def test_profile_role_mismatch_is_rejected(self):
        with self.assertRaisesRegex(ValueError, "Unknown partitioned"):
            self.run_link_script("profile_app_lower", "upper")

    def application(self, role):
        image = bytearray(0x220)
        struct.pack_into("<II", image, 0, 0x20020000, 0x08010405)
        image[0x1fc:0x200] = struct.pack("<I", auto.iap.TAGS[role])
        header = struct.pack("<III", auto.iap.TAGS[role], len(image), zlib.crc32(image))
        path = self.root / (role + "-app.bin")
        path.write_bytes(header.ljust(512, b"\xff") + image)
        return path

    def test_upper_swd_writes_only_application_and_checks_pending_install(self):
        self.application("upper")
        with patch.object(auto, "OUT", self.root), patch.object(auto, "swd") as swd:
            auto.finish_application(SimpleNamespace(serial_number="upper"), "upper")
        commands = swd.call_args.args[1]
        self.assertIn("Pending install", commands)
        self.assertIn("flash write_image erase upper-app.bin 0x08010000 bin", commands)
        self.assertNotIn("flash write_image erase upper-app.bin 0x08000000", commands)
        self.assertIn("0x34505542", commands)

    def test_lower_retry_verifies_bytes_before_skipping(self):
        self.application("lower")
        with patch.object(auto, "OUT", self.root), patch.object(auto, "swd") as swd:
            auto.finish_lower(SimpleNamespace(serial_number="lower"))
        self.assertIn("catch {verify_image lower-app.bin", swd.call_args.args[1])
        self.assertIn("LOWER_ALREADY_CURRENT", swd.call_args.args[1])

    def test_corrupt_application_prevents_usb_access(self):
        path = self.application("upper")
        raw = bytearray(path.read_bytes())
        raw[-1] ^= 1
        path.write_bytes(raw)
        with patch.object(auto, "OUT", self.root), patch.object(auto, "swd") as swd:
            with self.assertRaisesRegex(ValueError, "应用包损坏"):
                auto.finish_application(SimpleNamespace(serial_number="upper"), "upper")
        swd.assert_not_called()


if __name__ == "__main__":
    unittest.main()
