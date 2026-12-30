"""Check Keil5 integration and bind firmware artifacts to their source inputs."""
import argparse
import hashlib
import json
import re
import struct
import sys
import xml.etree.ElementTree as ET
from datetime import datetime, timezone
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
VARIANTS = (("Debug", False), ("Release", False), ("Debug", True))
INPUT_FILES = ("MDK-ARM/mydesign.uvprojx", "MDK-ARM/STM32F103C8.sct",
               "MDK-ARM/startup_stm32f103xb.s", "mydesign.ioc")


def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def source_fingerprint(root):
    """Hash names as well as contents, so moved/deleted inputs invalidate builds."""
    inputs = [root / name for name in INPUT_FILES]
    for directory in ("App", "Core", "Drivers"):
        inputs.extend(p for p in (root / directory).rglob("*")
                      if p.is_file() and p.suffix.lower() in (".c", ".h", ".s", ".inc", ".ld"))
    hashed = hashlib.sha256()
    for path in sorted(set(inputs)):
        hashed.update(path.relative_to(root).as_posix().encode("utf-8") + b"\0")
        hashed.update(bytes.fromhex(digest(path)))
    return hashed.hexdigest()


def variant_name(configuration, self_test=False):
    if configuration not in ("Debug", "Release") or (self_test and configuration != "Debug"):
        raise ValueError("Use Debug, Release, or Debug --self-test")
    return configuration.lower() + ("-selftest" if self_test else "")


def check_keil_configuration(root):
    errors = []
    mdk = root / "MDK-ARM"
    tree = ET.parse(mdk / "mydesign.uvprojx")
    configs = tree.findall("./Targets/Target")
    expected_sources = {"startup_stm32f103xb.s"}
    for directory in ("App/Src", "Core/Src", "Drivers/STM32F1xx_HAL_Driver/Src"):
        expected_sources.update("../" + p.relative_to(root).as_posix()
                                for p in (root / directory).glob("*.c")
                                if p.name not in ("syscalls.c", "sysmem.c"))
    outputs = set()
    for config in configs:
        name = config.findtext("TargetName", "unknown")
        if config.findtext("uAC6") != "1":
            errors.append(f"{name}: ARM Compiler 6 is required")
        common = config.find("TargetOption/TargetCommonOption")
        if common.findtext("Device") != "STM32F103C8":
            errors.append(f"{name}: wrong C8 device")
        output = common.findtext("OutputDirectory")
        if output in outputs:
            errors.append(f"{name}: duplicate output directory")
        outputs.add(output)
        files = [e.text.replace("\\", "/") for e in config.findall(".//FilePath")]
        if set(files) != expected_sources or len(files) != len(set(files)):
            errors.append(f"{name}: source list differs; missing={sorted(expected_sources-set(files))}, extra={sorted(set(files)-expected_sources)}")
        for source in files:
            if not (mdk / source).is_file():
                errors.append(f"{name}: missing source {source}")
        cads = config.find(".//Cads/VariousControls")
        includes = set((cads.findtext("IncludePath") or "").replace("\\", "/").split(";"))
        if "../App/Inc" not in includes:
            errors.append(f"{name}: missing App/Inc include path")
        defines = set((cads.findtext("Define") or "").split(","))
        if not {"USE_HAL_DRIVER", "STM32F103xB"} <= defines or "STM32F103xE" in defines:
            errors.append(f"{name}: wrong STM32 device define")
        test_defines = {"ROBOT_STAGE1_MODE=1", "BOARD_SELF_TEST=1"}
        if (name == "SelfTest" and not test_defines <= defines) or (name != "SelfTest" and test_defines & defines):
            errors.append(f"{name}: wrong self-test mode macros")
        scatter = config.findtext(".//LDads/ScatterFile", "").replace("\\", "/")
        if scatter not in ("STM32F103C8.sct", "./STM32F103C8.sct"):
            errors.append(f"{name}: wrong scatter file")
    if {c.findtext("TargetName") for c in configs} != {"Debug", "Release", "SelfTest"} or len(configs) != 3:
        errors.append("Expected Debug, Release and SelfTest configurations")
    scatter = (mdk / "STM32F103C8.sct").read_text()
    if not re.search(r"LR_IROM1\s+0x08000000\s+0x00010000", scatter) or not re.search(r"RW_IRAM1\s+0x20000000\s+0x00005000", scatter):
        errors.append("Scatter must constrain Flash64KB and RAM20KB")
    return errors


def check_project(root):
    errors = check_keil_configuration(root)
    expected = {
        "Mcu.CPN": "STM32F103C8T6", "ProjectManager.TargetToolchain": "MDK-ARM V5",
        "ProjectManager.StackSize": "0x1000",
        "ProjectManager.CoupleFile": "true", "TIM1.Prescaler": "7199", "TIM1.Period": "99",
        "TIM3.Prescaler": "0", "TIM3.Period": "3599",
        "PA6.Signal": "S_TIM3_CH1", "PB0.Signal": "S_TIM3_CH3",
        "PA0-WKUP.Signal": "S_TIM2_CH1_ETR", "PA1.Signal": "S_TIM2_CH2",
        "PB6.Signal": "S_TIM4_CH1", "PB7.Signal": "S_TIM4_CH2",
        "PA9.Signal": "USART1_TX", "PA10.Signal": "USART1_RX",
        "NVIC.I2C2_EV_IRQn": r"true\:2\:0\:false\:false\:true\:true\:true\:true",
        "NVIC.I2C2_ER_IRQn": r"true\:2\:0\:false\:false\:true\:true\:true\:true",
    }
    ioc = dict(line.split("=", 1) for line in (root / "mydesign.ioc").read_text().splitlines()
               if "=" in line and not line.startswith("#"))
    errors += [f"IOC {key}: expected {value}, got {ioc.get(key)}"
               for key, value in expected.items() if ioc.get(key) != value]
    modules = ("board_test", "byte_ring", "robot_app", "robot_config", "robot_core", "robot_pid", "robot_protocol", "robot_imu", "robot_mpu")
    for module in modules:
        for extension, folder in (("h", "Inc"), ("c", "Src")):
            if module == "robot_config" and extension == "c":
                continue
            path = Path(folder) / f"{module}.{extension}"
            if not (root / "App" / path).is_file():
                errors.append(f"Missing App/{path.as_posix()}")
            if (root / "Core" / path).exists():
                errors.append(f"Duplicate user module Core/{path.as_posix()}")
    main = (root / "Core/Src/main.c").read_text(encoding="utf-8-sig")
    if "RobotApp_Init()" not in main or "RobotApp_Poll()" not in main:
        errors.append("main.c lost RobotApp startup/poll integration")
    handlers = (root / "Core/Src/stm32f1xx_it.c").read_text()
    i2c = re.sub(r"\s+", "", (root / "Core/Src/i2c.c").read_text())
    for kind in ("EV", "ER"):
        name = f"I2C2_{kind}"
        call = f"HAL_I2C_{kind}_IRQHandler(&hi2c2)"
        pattern = rf"void\s+{name}_IRQHandler\s*\([^)]*\)\s*\{{[^}}]*{re.escape(call)}"
        if not re.search(pattern, handlers, re.S):
            errors.append(f"{name}_IRQHandler lost HAL forwarding")
        if (f"HAL_NVIC_EnableIRQ({name}_IRQn);" not in i2c or
                f"HAL_NVIC_SetPriority({name}_IRQn,2,0);" not in i2c):
            errors.append(f"{name}_IRQn must be enabled at priority 2")
    return errors


def check_binary(path):
    data = path.read_bytes()
    if not 8 <= len(data) <= 65536:
        raise ValueError(f"Invalid Flash image size: {path.name}")
    stack, reset = struct.unpack_from("<II", data)
    if not 0x20000000 < stack <= 0x20005000 or stack % 8 or not reset & 1 or not 0x08000000 <= reset < 0x08000000 + len(data):
        raise ValueError(f"Invalid C8 vector table: {path.name}")


def stamp_build(root, configuration, self_test=False, expected_source=None):
    variant = variant_name(configuration, self_test)
    fingerprint = source_fingerprint(root)
    if expected_source and fingerprint != expected_source:
        raise ValueError("Source changed during build; rebuild before stamping")
    log_path = root / f"build/logs/build-{variant}.log"
    log = log_path.read_text(encoding="utf-8-sig", errors="replace")
    summaries = re.findall(r"(\d+) Error\(s\),\s*(\d+) Warning\(s\)", log)
    if not summaries or summaries[-1] != ("0", "0") or re.search(r"Build Failed|fatal error:|error:", log, re.I):
        raise ValueError(f"Build log does not confirm a clean build: {log_path.name}")
    if "PASS: AXF disassembly has no semihosting traps." not in log:
        raise ValueError("Build log lacks standalone runtime verification")
    firmware = root / "artifacts/firmware"
    files = {}
    for extension in ("axf", "hex", "bin"):
        path = firmware / f"mydesign-{variant}.{extension}"
        files[path.name] = {"sha256": digest(path), "bytes": path.stat().st_size}
    check_binary(firmware / f"mydesign-{variant}.bin")
    sizes = re.search(r"Program Size: Code=(\d+) RO-data=(\d+) RW-data=(\d+) ZI-data=(\d+)", log)
    if not sizes:
        raise ValueError("Keil build log lacks memory size summary")
    code, ro, rw, zi = map(int, sizes.groups())
    if code + ro + rw > 65536 or rw + zi > 20480:
        raise ValueError("Keil image exceeds C8 memory capacity")
    record = {"schema": 2, "toolchain": "keil-armclang", "configuration": configuration, "self_test": self_test,
              "sizes": {"code": code, "ro": ro, "rw": rw, "zi": zi, "flash": code+ro+rw, "ram": rw+zi},
              "source_fingerprint": fingerprint, "files": files,
              "created_utc": datetime.now(timezone.utc).isoformat(),
              "log_sha256": digest(log_path)}
    path = firmware / f"mydesign-{variant}.build.json"
    path.write_text(json.dumps(record, indent=2) + "\n", encoding="utf-8")
    return path


def validate_builds(root):
    fingerprint = source_fingerprint(root)
    records = []
    for configuration, self_test in VARIANTS:
        variant = variant_name(configuration, self_test)
        firmware = root / "artifacts/firmware"
        path = firmware / f"mydesign-{variant}.build.json"
        if not path.is_file():
            raise ValueError(f"Missing build evidence: {path.name}; run workflow.ps1 -Action Release")
        record = json.loads(path.read_text(encoding="utf-8"))
        if record.get("schema") != 2 or record.get("toolchain") != "keil-armclang" or record.get("configuration") != configuration or record.get("self_test") != self_test:
            raise ValueError(f"Invalid build metadata: {path.name}")
        if record.get("source_fingerprint") != fingerprint:
            raise ValueError(f"Stale {variant} firmware: source changed; rebuild all variants")
        expected_names = {f"mydesign-{variant}.{extension}" for extension in ("axf", "hex", "bin")}
        if set(record.get("files", {})) != expected_names:
            raise ValueError(f"Invalid artifact list: {path.name}")
        for name, info in record["files"].items():
            if digest(firmware / name) != info["sha256"]:
                raise ValueError(f"Artifact hash mismatch: {name}")
        log = root / f"build/logs/build-{variant}.log"
        if digest(log) != record["log_sha256"]:
            raise ValueError(f"Build log hash mismatch: {log.name}")
        check_binary(firmware / f"mydesign-{variant}.bin")
        records.append(record)
    return records


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("action", choices=("check", "fingerprint", "stamp", "artifacts"))
    parser.add_argument("--configuration", choices=("Debug", "Release"), default="Debug")
    parser.add_argument("--self-test", action="store_true")
    parser.add_argument("--expected-source")
    args = parser.parse_args()
    if args.action == "fingerprint":
        print(source_fingerprint(ROOT))
    elif args.action == "stamp":
        print(stamp_build(ROOT, args.configuration, args.self_test, args.expected_source))
    elif args.action == "artifacts":
        validate_builds(ROOT)
        print("PASS: all three builds match current sources and artifact hashes")
    else:
        errors = check_project(ROOT)
        if errors:
            raise ValueError("\n".join(errors))
        print("PASS: Keil targets/sources, C8 memory, IOC pins/timers and application integration")


if __name__ == "__main__":
    try:
        main()
    except (ValueError, OSError, KeyError, ET.ParseError) as error:
        print(f"ERROR: {error}", file=sys.stderr)
        sys.exit(1)
