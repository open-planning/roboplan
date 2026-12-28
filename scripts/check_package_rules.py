#!/usr/bin/env python3
"""
Checks repository rules that linters and compilers do not cover.

Run from the repository root (pre-commit does this via `pixi run lint`).
Exits non-zero and prints one line per violation.
"""

import re
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent

# Private dependencies whose headers must not leak into a package's public headers. Link-level
# module-split rules are checked at configure time in superbuild/module_split.cmake.
PRIVATE_HEADER_INCLUDES = [
    ("roboplan_rrt", "nanoflann"),
    ("roboplan_oink", "proxsuite"),
]

# Fixture package; its import is covered by roboplan_examples/test.
BINDINGS_WITHOUT_TESTS = {"roboplan_example_models"}

# Python name -> C++ name for bindings that predate the 1:1 naming rule. Renaming breaks the API.
BINDING_NAME_EXCEPTIONS = {"getCollisionGeometryIDs": "getCollisionGeometryIds"}

BINDING_DEF = re.compile(
    r'\.def(?:_static)?\(\s*"(\w+)"\s*,\s*'
    r"(?:unwrap_expected\(\s*)?(?:nanobind::overload_cast<[^>]*>\(\s*)?(?:&([\w:]+))?"
)
CAMEL_CASE_OR_DUNDER = re.compile(r"^[a-z][a-zA-Z0-9]*$|^__\w+__$")
OINK_COMPONENT = re.compile(
    r"^struct (\w+)\s*(?:final\s*)?:\s*public (?:Task|Constraints|Barrier)\b",
    re.MULTILINE,
)


def rel(path: Path) -> str:
    return str(path.relative_to(ROOT))


def check_private_includes(errors: list[str]) -> None:
    for pkg_name, dependency in PRIVATE_HEADER_INCLUDES:
        include = re.compile(rf"#\s*include\s*[<\"]{dependency}")
        for path in sorted((ROOT / pkg_name / "include").rglob("*.hpp")):
            for line_no, line in enumerate(path.read_text().splitlines(), 1):
                if include.search(line):
                    errors.append(
                        f"{rel(path)}:{line_no}: {dependency} is a private dependency "
                        "and must not appear in public headers"
                    )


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
        check_private_includes,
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
