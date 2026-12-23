#!/usr/bin/env python3
"""
Checks repository rules that linters and compilers do not cover.

Run from the repository root (pre-commit does this via `pixi run lint`).
Exits non-zero and prints one line per violation.
"""

import re
import sys
import xml.etree.ElementTree as ET
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent

ALGORITHM_PACKAGES = r"roboplan_(?:simple_ik|oink|rrt|toppra|cartesian_planning)"
LIBRARY_PACKAGES = [
    "roboplan_core",
    "roboplan_simple_ik",
    "roboplan_oink",
    "roboplan_rrt",
    "roboplan_toppra",
    "roboplan_cartesian_planning",
]

# Known ways to break the module split: (packages, scope, pattern, reason).
# Scopes: "deps" matches package.xml and CMake dependency names in full; "headers" searches lines of
# the public headers; "sources" searches lines of the headers and src/.
MODULE_SPLIT_VIOLATIONS = [
    (
        ["roboplan_core"],
        "deps",
        ALGORITHM_PACKAGES,
        "the core package must not depend on algorithm packages",
    ),
    (
        ["roboplan_simple_ik", "roboplan_oink", "roboplan_rrt", "roboplan_toppra"],
        "deps",
        ALGORITHM_PACKAGES,
        "algorithm packages are independent; only roboplan_cartesian_planning composes others",
    ),
    (
        ["roboplan_cartesian_planning"],
        "deps",
        r"roboplan_(?:simple_ik|rrt)",
        "Cartesian planning composes only OInK and TOPP-RA",
    ),
    (
        LIBRARY_PACKAGES,
        "deps",
        r"rclcpp|rclpy|\w+_msgs",
        "middleware wrappers belong in the roboplan-ros repository",
    ),
    (
        ["roboplan_rrt"],
        "headers",
        r"#\s*include\s*[<\"]nanoflann",
        "nanoflann is a private dependency and must not appear in public headers",
    ),
    (
        ["roboplan_oink"],
        "headers",
        r"#\s*include\s*[<\"]proxsuite",
        "proxsuite is a private dependency and must not appear in public headers",
    ),
    (
        ["roboplan_oink"],
        "sources",
        r"(?:\bscene_?|getScene\(\))\s*(?:\.|->)\s*getData\(",
        "Oink must use its own pinocchio::Data, not the Scene's",
    ),
]

# Fixture package; its import is covered by roboplan_examples/test.
BINDINGS_WITHOUT_TESTS = {"roboplan_example_models"}

# Python name -> C++ name for bindings that predate the 1:1 naming rule. Renaming breaks the API.
BINDING_NAME_EXCEPTIONS = {"getCollisionGeometryIDs": "getCollisionGeometryIds"}

CMAKE_DEPENDENCY = re.compile(
    r"^\s*(?:find_package|FetchContent_Declare)\(\s*([\w.-]+)",
    re.MULTILINE | re.IGNORECASE,
)
BINDING_DEF = re.compile(
    r'\.def(?:_static)?\(\s*"(\w+)"\s*,\s*'
    r"(?:unwrap_expected\(\s*)?(?:nanobind::overload_cast<[^>]*>\(\s*)?(?:&([\w:]+))?"
)
CAMEL_CASE_OR_DUNDER = re.compile(r"^[a-z][a-zA-Z0-9]*$|^__\w+__$")
OINK_COMPONENT = re.compile(
    r"^struct (\w+)\s*(?:final\s*)?:\s*public (?:Task|Constraints|Barrier)\b",
    re.MULTILINE,
)


def packages() -> list[Path]:
    return sorted(p.parent for p in ROOT.glob("*/package.xml"))


def rel(path: Path) -> str:
    return str(path.relative_to(ROOT))


def dependencies(pkg: Path) -> set[str]:
    deps = {
        el.text.strip()
        for el in ET.parse(pkg / "package.xml").getroot()
        if el.tag.endswith("depend") and el.text
    }
    for cmake_file in [
        *pkg.rglob("CMakeLists.txt"),
        *pkg.rglob("*.cmake"),
        *pkg.rglob("*.cmake.in"),
    ]:
        deps |= set(CMAKE_DEPENDENCY.findall(cmake_file.read_text()))
    deps.discard(pkg.name)
    return deps


def check_module_split(errors: list[str]) -> None:
    for packages, scope, pattern, reason in MODULE_SPLIT_VIOLATIONS:
        regex = re.compile(pattern)
        for pkg_name in packages:
            pkg = ROOT / pkg_name
            if scope == "deps":
                for dep in sorted(dependencies(pkg)):
                    if regex.fullmatch(dep):
                        errors.append(f"{pkg_name}: depends on '{dep}'; {reason}")
                continue
            files = sorted((pkg / "include").rglob("*.hpp"))
            if scope == "sources":
                files += sorted((pkg / "src").rglob("*.[ch]pp"))
            for path in files:
                for line_no, line in enumerate(path.read_text().splitlines(), 1):
                    if regex.search(line):
                        errors.append(f"{rel(path)}:{line_no}: {reason}")


def check_bindings_tests(errors: list[str]) -> None:
    for bindings in sorted(ROOT.glob("*/bindings")):
        if bindings.parent.name in BINDINGS_WITHOUT_TESTS:
            continue
        test_dir = bindings / "test"
        tests = sorted(test_dir.glob("test_*.py"))
        if not tests:
            errors.append(
                f"{rel(bindings)}: no Python tests in bindings/test/test_*.py"
            )
            continue
        if "add_subdirectory(test)" not in (bindings / "CMakeLists.txt").read_text():
            errors.append(f"{rel(bindings)}/CMakeLists.txt: bindings/test is not added")
        test_cmake = test_dir / "CMakeLists.txt"
        registered = test_cmake.read_text() if test_cmake.exists() else ""
        if "ament_add_pytest_test" not in registered:
            errors.append(
                f"{rel(test_dir)}: tests are not registered with ament_add_pytest_test"
            )
        elif "${test_name}" not in registered:
            for test in tests:
                if test.name not in registered:
                    errors.append(f"{rel(test)}: not registered in {rel(test_cmake)}")


def check_oink_components(errors: list[str]) -> None:
    oink = ROOT / "roboplan_oink"
    test_cmake = (oink / "test" / "CMakeLists.txt").read_text()
    bindings = "".join(p.read_text() for p in (oink / "bindings" / "src").glob("*.cpp"))
    py_test = oink / "bindings" / "test" / "test_oink.py"
    py_tests = py_test.read_text() if py_test.exists() else ""
    for kind in ("tasks", "constraints", "barriers"):
        for header in sorted((oink / "include" / "roboplan_oink" / kind).glob("*.hpp")):
            cpp_tests = sorted((oink / "test" / kind).glob(f"test_{header.stem}*.cpp"))
            if not cpp_tests:
                errors.append(
                    f"{rel(header)}: no C++ test test/{kind}/test_{header.stem}*.cpp"
                )
            for cpp_test in cpp_tests:
                target = cpp_test.stem
                for registration in (
                    f"ament_add_gtest_test({target})",
                    f"gtest_add_tests(TARGET {target})",
                ):
                    if registration not in test_cmake:
                        errors.append(
                            f"{rel(cpp_test)}: missing {registration} in test/CMakeLists.txt"
                        )
            for name in OINK_COMPONENT.findall(header.read_text()):
                if (
                    f"class_<{name}," not in bindings
                    and f"class_<{name}>" not in bindings
                ):
                    errors.append(f"{rel(header)}: {name} has no Python binding")
                if not re.search(rf"\b{name}\b", py_tests):
                    errors.append(
                        f"{rel(header)}: {name} is not covered by {rel(py_test)}"
                    )


def check_binding_names(errors: list[str]) -> None:
    for src in sorted(ROOT.glob("*/bindings/src/*.cpp")):
        text = src.read_text()
        for match in BINDING_DEF.finditer(text):
            py_name, cpp_ref = match.groups()
            line_no = text.count("\n", 0, match.start()) + 1
            if cpp_ref:
                cpp_name = cpp_ref.rsplit("::", 1)[-1]
                if (
                    py_name != cpp_name
                    and BINDING_NAME_EXCEPTIONS.get(py_name) != cpp_name
                ):
                    errors.append(
                        f"{rel(src)}:{line_no}: '{py_name}' must mirror the C++ name '{cpp_name}'"
                    )
            elif not CAMEL_CASE_OR_DUNDER.match(py_name):
                errors.append(f"{rel(src)}:{line_no}: '{py_name}' must be camelCase")


def check_stubs(errors: list[str]) -> None:
    for stub in sorted(ROOT.glob("*/bindings/python/**/*.pyi")):
        for line_no, line in enumerate(stub.read_text().splitlines(), 1):
            if re.search(r"tl::expected|\bexpected\s*[\[<]", line):
                errors.append(
                    f"{rel(stub)}:{line_no}: tl::expected leaks into Python; use unwrap_expected()"
                )


def main() -> int:
    errors: list[str] = []
    for check in (
        check_module_split,
        check_bindings_tests,
        check_oink_components,
        check_binding_names,
        check_stubs,
    ):
        check(errors)
    for error in errors:
        print(error)
    return 1 if errors else 0


if __name__ == "__main__":
    sys.exit(main())
