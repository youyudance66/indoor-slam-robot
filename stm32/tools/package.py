"""Package verified STM32 sources/firmware with a content manifest; reject stale builds."""
import argparse
import hashlib
import sys
import zipfile
from pathlib import Path
from project_check import digest, validate_builds

ROOT = Path(__file__).resolve().parents[1]


def create_package(root, output=None):
    validate_builds(root)
    output = Path(output) if output else root / "artifacts/packages/mydesign-stm32-base.zip"
    output.parent.mkdir(parents=True, exist_ok=True)
    root_names = (".gitignore", ".gitattributes", "mydesign.ioc", "README.md", "BUILD_REPORT.md", "AGENTS.md")
    selected = [root / name for name in root_names if (root / name).is_file()]
    for directory in ("App", "Core", "Drivers", "docs", "tools", "tests", "skills"):
        selected.extend(p for p in (root / directory).rglob("*") if p.is_file()
                        and "__pycache__" not in p.parts
                        and p.name != "local.settings.json"
                        and p.suffix.lower() not in (".exe", ".dll", ".pyc", ".o", ".zip"))
    # Keep the package independent of machine-local uVision state, HTML logs,
    # license details and any copied GCC artifacts.
    selected.extend(p for p in (root / "MDK-ARM").iterdir()
                    if p.is_file() and p.suffix in (".uvprojx", ".sct", ".s"))
    for variant in ("debug", "release", "debug-selftest"):
        selected.append(root / f"build/logs/build-{variant}.log")
        selected.extend(root / f"artifacts/firmware/mydesign-{variant}.{ext}"
                        for ext in ("axf", "hex", "bin", "build.json"))
    selected = sorted(set(selected))
    firmware = root / "artifacts/firmware"
    sums = "".join(f"{digest(p)}  {p.name}\n" for p in selected
                   if p.parent == firmware and p.suffix in (".axf", ".hex", ".bin"))
    (firmware / "SHA256SUMS.txt").write_text(sums, encoding="ascii")
    if firmware / "SHA256SUMS.txt" not in selected:
        selected.append(firmware / "SHA256SUMS.txt")
    prefix = "mydesign/"
    manifest = "".join(f"{digest(p)}  {prefix}{p.relative_to(root).as_posix()}\n" for p in selected)
    with zipfile.ZipFile(output, "w", zipfile.ZIP_DEFLATED, compresslevel=9) as archive:
        for path in selected:
            archive.write(path, prefix + path.relative_to(root).as_posix())
        archive.writestr(prefix + "PACKAGE_SHA256SUMS.txt", manifest)
    with zipfile.ZipFile(output) as archive:
        if archive.testzip():
            raise ValueError("ZIP CRC check failed")
        for line in manifest.splitlines():
            expected, name = line.split("  ", 1)
            if hashlib.sha256(archive.read(name)).hexdigest() != expected:
                raise ValueError(f"ZIP content hash mismatch: {name}")
    output.with_suffix(output.suffix + ".sha256").write_text(
        f"{digest(output)}  {output.name}\n", encoding="ascii")
    print(f"Verified {len(selected)} files + SHA256 manifest; {output.stat().st_size} bytes")
    print(output)
    return output


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path, help="optional ZIP destination")
    args = parser.parse_args()
    create_package(ROOT, args.output)


if __name__ == "__main__":
    try:
        main()
    except (ValueError, OSError, KeyError) as error:
        print(f"ERROR: {error}", file=sys.stderr)
        sys.exit(1)
