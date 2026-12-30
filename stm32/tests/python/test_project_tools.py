"""Behavior tests for release freshness and archive boundaries (no board needed)."""
import importlib.util
import shutil
import struct
import subprocess
import sys
import tempfile
import unittest
import zipfile
import xml.etree.ElementTree as ET
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
if ROOT.name == "tests":
    ROOT = ROOT.parent
sys.path.insert(0, str(ROOT / "tools"))


class KeilProjectTests(unittest.TestCase):
    def test_missing_async_i2c_interrupt_integration_is_detected(self):
        import project_check
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            for folder in ("App", "Core", "Drivers"):
                shutil.copytree(ROOT / folder, root / folder)
            (root / "MDK-ARM").mkdir()
            for name in project_check.INPUT_FILES:
                shutil.copy2(ROOT / name, root / name)
            self.assertEqual(project_check.check_project(root), [])
            cases = (
                ("mydesign.ioc", r"NVIC.I2C2_EV_IRQn=true\:2\:0\:false\:false\:true\:true\:true\:true", "I2C2_EV"),
                ("Core/Src/stm32f1xx_it.c", "HAL_I2C_ER_IRQHandler(&hi2c2);", "I2C2_ER"),
                ("Core/Src/i2c.c", "HAL_NVIC_EnableIRQ(I2C2_EV_IRQn);", "I2C2_EV"),
            )
            for name, removed, expected in cases:
                with self.subTest(file=name):
                    path = root / name
                    original = path.read_text()
                    self.assertIn(removed, original)
                    try:
                        path.write_text(original.replace(removed, ""))
                        self.assertTrue(any(expected in e for e in project_check.check_project(root)),
                                        "checker accepted missing I2C interrupt integration")
                    finally:
                        path.write_text(original)

    def test_three_complete_keil_targets(self):
        project = ROOT / "MDK-ARM/mydesign.uvprojx"
        self.assertTrue(project.is_file(), "Missing directly openable Keil5 project")
        targets = ET.parse(project).findall("./Targets/Target")
        self.assertEqual({t.findtext("TargetName") for t in targets}, {"Debug", "Release", "SelfTest"})
        for target in targets:
            self.assertEqual(target.findtext("uAC6"), "1")
            files = {p.text.replace("\\", "/") for p in target.findall(".//FilePath")}
            for source in (ROOT / "App/Src").glob("*.c"):
                self.assertIn("../App/Src/" + source.name, files)
            self.assertIn("startup_stm32f103xb.s", files)
            self.assertNotIn("../Core/Src/syscalls.c", files)
            self.assertNotIn("../Core/Src/sysmem.c", files)
            self.assertEqual(target.findtext(".//TargetCommonOption/Device"), "STM32F103C8")


class ReleaseToolsTests(unittest.TestCase):
    def setUp(self):
        self.temp = tempfile.TemporaryDirectory(prefix="stm32-release-test-")
        self.root = Path(self.temp.name).resolve()
        self.addCleanup(self.temp.cleanup)
        for name in (".settings", "App/Inc", "App/Src", "Core/Inc", "Core/Src", "Drivers", "docs", "tools", "tests", "artifacts/firmware", "build/logs"):
            (self.root / name).mkdir(parents=True, exist_ok=True)
        for name in (".gitignore", "mydesign.ioc", "README.md", "BUILD_REPORT.md"):
            shutil.copy2(ROOT / name, self.root / name)
        shutil.copytree(ROOT / "MDK-ARM", self.root / "MDK-ARM",
                        ignore=shutil.ignore_patterns("Objects*", "Listings*", "RTE", "DebugConfig", "*.uvoptx", "*.uvguix.*"))
        for name in ("package.py", "project_check.py"):
            if (ROOT / "tools" / name).exists():
                shutil.copy2(ROOT / "tools" / name, self.root / "tools" / name)
        (self.root / "App/Inc/robot_config.h").write_text("#define KP 1\n")
        for variant in ("debug", "release", "debug-selftest"):
            (self.root / f"build/logs/build-{variant}.log").write_text(
                "Program Size: Code=128 RO-data=128 RW-data=0 ZI-data=4096\n"
                "0 Error(s), 0 Warning(s).\nPASS: AXF disassembly has no semihosting traps.\n")
            for ext in ("axf", "hex", "bin"):
                data = struct.pack("<II", 0x20005000, 0x08000101) + b"\0" * 256
                (self.root / f"artifacts/firmware/mydesign-{variant}.{ext}").write_bytes(data)

    def run_package(self):
        return subprocess.run([sys.executable, str(self.root / "tools/package.py")], capture_output=True, text=True)

    def stamp(self):
        import project_check
        for config, selftest in (("Debug", False), ("Release", False), ("Debug", True)):
            project_check.stamp_build(self.root, config, selftest)

    def test_unstamped_firmware_is_not_publishable(self):
        result = self.run_package()
        self.assertNotEqual(result.returncode, 0, "packager accepted 9 binaries with no build/source evidence")

    def test_header_change_invalidates_all_existing_builds(self):
        self.assertTrue((ROOT / "tools/project_check.py").exists(), "build fingerprinting is missing")
        self.stamp()
        (self.root / "App/Inc/robot_config.h").write_text("#define KP 2\n")
        result = self.run_package()
        self.assertNotEqual(result.returncode, 0)
        self.assertIn("stale", result.stderr.lower())

    def test_tampered_binary_is_rejected(self):
        self.assertTrue((ROOT / "tools/project_check.py").exists(), "artifact integrity validation is missing")
        self.stamp()
        with (self.root / "artifacts/firmware/mydesign-release.bin").open("ab") as stream:
            stream.write(b"tampered")
        result = self.run_package()
        self.assertNotEqual(result.returncode, 0)
        self.assertIn("hash", result.stderr.lower())

    def test_verified_package_excludes_local_state(self):
        self.assertTrue((ROOT / "tools/project_check.py").exists(), "build evidence is missing")
        self.stamp()
        for name in (".git/secret", "archive/old.zip", "build/private.txt", "tools/local.settings.json", ".reference/local.txt", "tests/python/__pycache__/test.pyc", "artifacts/firmware/old.hex"):
            path = self.root / name
            path.parent.mkdir(parents=True, exist_ok=True)
            path.write_text("private")
        result = self.run_package()
        self.assertEqual(result.returncode, 0, result.stderr)
        archives = list((self.root / "artifacts/packages").glob("*.zip"))
        self.assertEqual(len(archives), 1)
        with zipfile.ZipFile(archives[0]) as archive:
            names = archive.namelist()
            self.assertIn("mydesign/App/Inc/robot_config.h", names)
            self.assertIn("mydesign/PACKAGE_SHA256SUMS.txt", names)
            self.assertFalse(any("private" in n or "local.settings" in n or "/.git/" in n or "__pycache__" in n for n in names))
            sums = archive.read("mydesign/artifacts/firmware/SHA256SUMS.txt").decode()
            for line in sums.splitlines():
                _, name = line.split("  ", 1)
                self.assertIn("mydesign/artifacts/firmware/" + name, names,
                              "firmware checksum refers to an unpackaged stale image")

    def test_scatter_change_invalidates_builds(self):
        self.stamp()
        path = self.root / "MDK-ARM/STM32F103C8.sct"
        path.write_text(path.read_text().replace("0x00010000", "0x00020000"))
        result = self.run_package()
        self.assertNotEqual(result.returncode, 0)
        self.assertIn("stale", result.stderr.lower())

    def test_missing_app_build_path_is_detected(self):
        import project_check
        path = self.root / "MDK-ARM/mydesign.uvprojx"
        path.write_text(path.read_text().replace("../App/Inc", "../Missing/Inc"))
        errors = project_check.check_keil_configuration(self.root)
        self.assertTrue(any("App" in error for error in errors), errors)


if __name__ == "__main__":
    unittest.main()
