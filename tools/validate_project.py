#!/usr/bin/env python3
"""Validate repository layout and Keil project references."""

from __future__ import annotations

import re
import sys
import xml.etree.ElementTree as ET
from pathlib import Path


REPOSITORY_ROOT = Path(__file__).resolve().parents[1]
PROJECTS = tuple(REPOSITORY_ROOT / board / "Project.uvprojx" for board in ("Master_MCU", "Slave_MCU"))
REQUIRED_FILES = (
    "README.md", "CHAT_HANDOFF.md", "CODEX_AUDIT_REPORT.md",
    "Master_MCU/Core/main.c", "Master_MCU/Drivers/Communication/crsf.c",
    "Slave_MCU/Core/main.c",
    "tests/host/test_crsf_io.c",
)


def resolve_project_path(project: Path, raw_path: str) -> Path:
    normalized = raw_path.replace("\\", "/")
    return (project.parent / normalized).resolve()


def validate_keil_project(project: Path) -> list[str]:
    errors: list[str] = []
    try:
        root = ET.parse(project).getroot()
    except (OSError, ET.ParseError) as error:
        return [f"{project.relative_to(REPOSITORY_ROOT)}: {error}"]

    build_files = root.findall(".//Files/File")
    seen_sources: set[Path] = set()
    for entry in build_files:
        raw_path = entry.findtext("FilePath") or ""
        target = resolve_project_path(project, raw_path)
        if target in seen_sources:
            errors.append(f"{project.name}: duplicate source entry: {raw_path}")
        seen_sources.add(target)
        if entry.findtext("FileName") != target.name:
            errors.append(f"{project.name}: filename/path mismatch: {raw_path}")

    options = project.with_suffix(".uvoptx")
    try:
        options_root = ET.parse(options).getroot()
        option_paths = sorted(
            (node.text or "").replace("\\", "/")
            for node in options_root.iter("PathWithFileName")
        )
        build_paths = sorted(
            (node.text or "").replace("\\", "/")
            for node in root.iter("FilePath")
        )
        if option_paths != build_paths:
            errors.append(f"{options.relative_to(REPOSITORY_ROOT)}: file list differs from build project")
    except (OSError, ET.ParseError) as error:
        errors.append(f"{options.relative_to(REPOSITORY_ROOT)}: {error}")

    for element in root.iter("FilePath"):
        raw_path = (element.text or "").strip()
        if not raw_path:
            continue
        target = resolve_project_path(project, raw_path)
        if not target.is_file():
            errors.append(
                f"{project.relative_to(REPOSITORY_ROOT)} references "
                f"missing file: {raw_path}"
            )

    include_paths: set[str] = set()
    for element in root.iter("IncludePath"):
        for raw_path in (element.text or "").split(";"):
            raw_path = raw_path.strip()
            if raw_path:
                include_paths.add(raw_path)

    for raw_path in sorted(include_paths):
        target = resolve_project_path(project, raw_path)
        if not target.is_dir():
            errors.append(
                f"{project.relative_to(REPOSITORY_ROOT)} references "
                f"missing include directory: {raw_path}"
            )

    for node in root.iter():
        if (node.tag in ("IROM", "OCR_RVCT4") and int(node.findtext("StartAddress") or "0", 0) == 0x08000000 and
                int(node.findtext("Size") or "0", 0) > 0xF800):
            errors.append(f"{project.parent.name}: IROM must reserve configuration flash at 0x0800F800")
    return errors


def validate_markdown_links(document: Path) -> list[str]:
    errors: list[str] = []
    text = document.read_text(encoding="utf-8")

    for match in re.finditer(r"\[[^\]]+\]\(([^)]+)\)", text):
        raw_target = match.group(1).strip()
        if (
            not raw_target
            or raw_target.startswith("#")
            or "://" in raw_target
            or raw_target.startswith("mailto:")
        ):
            continue

        path_text = raw_target.split("#", 1)[0].strip()
        if path_text.startswith("<") and path_text.endswith(">"):
            path_text = path_text[1:-1]
        target = (document.parent / path_text).resolve()
        if not target.exists():
            errors.append(
                f"{document.relative_to(REPOSITORY_ROOT)} references "
                f"missing document: {raw_target}"
            )

    return errors


def validate_cmake_paths() -> list[str]:
    """Check literal repository references; CMake/CTest remains the build gate."""
    errors: list[str] = []
    for cmake in (REPOSITORY_ROOT / "CMakeLists.txt",
                  REPOSITORY_ROOT / "tests/host/CMakeLists.txt"):
        text = re.sub(r"#[^\n]*", "", cmake.read_text(encoding="utf-8"))
        for raw in re.findall(r"(?<![\w])(?:\.\./)+[A-Za-z0-9_./-]+", text):
            if not (cmake.parent / raw).exists():
                errors.append(f"{cmake.relative_to(REPOSITORY_ROOT)}: missing path: {raw}")
        for block in re.findall(r"add_executable\(\s*\w+\s+([^)]*)\)", text):
            for raw in block.split():
                if raw.endswith((".c", ".h")) and not (cmake.parent / raw).is_file():
                    errors.append(f"{cmake.relative_to(REPOSITORY_ROOT)}: missing source: {raw}")
    return errors


def main() -> int:
    errors: list[str] = []

    for relative_path in REQUIRED_FILES:
        if not (REPOSITORY_ROOT / relative_path).is_file():
            errors.append(f"required file is missing: {relative_path}")

    errors.extend(validate_cmake_paths())

    for project in PROJECTS:
        errors.extend(validate_keil_project(project))

    markdown_documents = sorted(REPOSITORY_ROOT.glob("*.md"))
    markdown_documents.extend(sorted((REPOSITORY_ROOT / "docs").rglob("*.md")))
    for document in markdown_documents:
        errors.extend(validate_markdown_links(document))

    if errors:
        print("Project validation failed:")
        for error in errors:
            print(f"  - {error}")
        return 1

    print("Project validation passed:")
    print("  - required project files are present")
    print("  - Keil project and option file lists agree")
    print("  - all Keil source and include references exist")
    print("  - internal Markdown document links resolve")
    print("  - literal CMake source and include paths exist")
    return 0


if __name__ == "__main__":
    sys.exit(main())

