"""Build and package Atlas firmware directly from a complete project checkout."""
import os
from pathlib import Path
import re
import shutil
import subprocess
import sys

import firmware

ROLES = {"flight": "recorder", "ground": "ground"}
_CREATE_NO_WINDOW = getattr(subprocess, "CREATE_NO_WINDOW", 0)


_DIAGNOSTIC = re.compile(r"\b(?:cmake error\b|error(?:\s+[a-z]+\d+)?:|undefined reference\b)", re.I)


def _failure_excerpt(result):
    """Keep the first diagnostic and its context visible in the desktop window."""
    def compact(lines):
        return "\n".join(line if len(line) <= 240 else line[:239] + "…" for line in lines).strip()

    fallback = []
    for text in (result.stderr, result.stdout):
        if not text or not text.strip():
            continue
        lines = text.strip().splitlines()
        if not fallback:
            fallback = lines[-5:]
        for index, line in enumerate(lines):
            match = _DIAGNOSTIC.search(line)
            if match:
                # A long path or command can precede the diagnostic on Windows.
                start = max(0, match.start() - 100)
                first = ("…" if start else "") + line[start:]
                return compact([first, *lines[index + 1:index + 5]])
    return compact(fallback) or f"Process exited with code {result.returncode}."


def _newest(paths):
    items = [Path(p) for p in paths if Path(p).is_file()]
    if not items:
        return None
    items.sort(key=lambda p: p.stat().st_mtime, reverse=True)
    return str(items[0])


def _find_tool(name, extra_globs=(), env_path=None):
    found = shutil.which(name, path=env_path)
    if found:
        return found
    if os.name == "nt":
        for base, pattern in extra_globs:
            if base and Path(base).is_dir():
                match = _newest(Path(base).glob(pattern))
                if match:
                    return match
    return None


def find_toolchain(env=None):
    """Discover CMake, Arm GNU Toolchain, build tool, and Python interpreter."""
    base_env = dict(os.environ if env is None else env)
    search_path = base_env.get("PATH", "")
    local_app = base_env.get("LOCALAPPDATA", "")
    prog_files = base_env.get("ProgramFiles", r"C:\Program Files")
    prog_files_x86 = base_env.get("ProgramFiles(x86)", r"C:\Program Files (x86)")
    st_root = Path(r"C:\ST")

    cmake_globs = [
        (local_app, r"stm32cube\bundles\cmake\*\bin\cmake.exe"),
        (st_root, r"STM32CubeCLT*\CMake\bin\cmake.exe"),
        (prog_files, r"CMake\bin\cmake.exe"),
    ]
    cmake_exe = _find_tool("cmake", cmake_globs, search_path)
    if not cmake_exe:
        raise RuntimeError("CMake 3.22+ is required. Install CMake or STM32CubeCLT and add it to PATH.")

    gcc_globs = [
        (local_app, r"stm32cube\bundles\gnu-tools-for-stm32\*\bin\arm-none-eabi-gcc.exe"),
        (st_root, r"STM32CubeCLT*\GNU-tools-for-STM32\bin\arm-none-eabi-gcc.exe"),
        (prog_files_x86, r"Arm GNU Toolchain*\*\bin\arm-none-eabi-gcc.exe"),
        (prog_files, r"Arm GNU Toolchain*\*\bin\arm-none-eabi-gcc.exe"),
    ]
    arm_gcc = _find_tool("arm-none-eabi-gcc", gcc_globs, search_path)
    if not arm_gcc:
        raise RuntimeError("Arm GNU Toolchain (arm-none-eabi-gcc) is required. Install it or STM32CubeCLT.")

    arm_bin = str(Path(arm_gcc).parent)
    objcopy_name = "arm-none-eabi-objcopy.exe" if os.name == "nt" else "arm-none-eabi-objcopy"
    if not (Path(arm_bin) / objcopy_name).is_file() and not shutil.which("arm-none-eabi-objcopy", path=search_path):
        raise RuntimeError("arm-none-eabi-objcopy was not found alongside arm-none-eabi-gcc.")

    extra_dirs = [str(Path(cmake_exe).parent), arm_bin]
    if os.name == "nt":
        mingw_make = _find_tool("mingw32-make", [
            (local_app, r"stm32cube\bundles\*\*\bin\mingw32-make.exe"),
            (st_root, r"STM32CubeCLT*\*\bin\mingw32-make.exe"),
        ], search_path)
        ninja = _find_tool("ninja", [
            (local_app, r"stm32cube\bundles\ninja\*\ninja.exe"),
            (st_root, r"STM32CubeCLT*\Ninja\bin\ninja.exe"),
        ], search_path)
        make_exe = _find_tool("make", [], search_path)
        if mingw_make:
            generator, make_program = "MinGW Makefiles", mingw_make
        elif ninja:
            generator, make_program = "Ninja", ninja
        elif make_exe:
            generator, make_program = "Unix Makefiles", make_exe
        else:
            raise RuntimeError("A build tool (mingw32-make, ninja, or make) is required.")
    else:
        ninja = _find_tool("ninja", [], search_path)
        make_exe = _find_tool("make", [], search_path)
        if ninja:
            generator, make_program = "Ninja", ninja
        elif make_exe:
            generator, make_program = "Unix Makefiles", make_exe
        else:
            raise RuntimeError("A build tool (ninja or make) is required.")

    extra_dirs.append(str(Path(make_program).parent))
    path_parts = [d for d in dict.fromkeys(extra_dirs) if d]
    if search_path:
        path_parts.append(search_path)
    base_env["PATH"] = os.pathsep.join(path_parts)

    if not getattr(sys, "frozen", False):
        python_exe = sys.executable
    else:
        python_exe = _find_tool("python", [
            (local_app, r"Programs\Python\Python3*\python.exe"),
        ], base_env["PATH"]) or _find_tool("python3", [], base_env["PATH"])

    return {
        "cmake": cmake_exe,
        "generator": generator,
        "make_program": make_program,
        "arm_gcc": arm_gcc,
        "python": python_exe,
        "env": base_env,
    }


def validate_project(root):
    root = Path(root).resolve()
    if not ((root / "CMakeLists.txt").is_file()
            and (root / "Core/application.cmake").is_file()
            and (root / "Core/arm.cmake").is_file()):
        raise ValueError("Choose an Atlas project folder containing CMakeLists.txt, Core/application.cmake, and Core/arm.cmake.")
    return root


def _cache_matches(cache_path, root, generator, atlas_role):
    try:
        lines = cache_path.read_text(encoding="utf-8", errors="ignore").splitlines()
    except OSError:
        return False
    values = {}
    for line in lines:
        if "=" in line and not line.startswith(("//", "#")):
            key, val = line.split("=", 1)
            values[key.split(":", 1)[0]] = val
    home = values.get("CMAKE_HOME_DIRECTORY")
    if not home:
        return False
    if Path(home).resolve() != root.resolve():
        return False
    return values.get("CMAKE_GENERATOR") == generator and values.get("ATLAS_ROLE") == atlas_role


def build_project(root, role):
    """Configure, compile, and package firmware for `role` from `root`."""
    if role not in ROLES:
        raise ValueError("Choose a board.")
    root = validate_project(root)
    atlas_role = ROLES[role]
    expected_source = firmware.source_fingerprint(root)
    tools = find_toolchain()
    build_dir = root / "build" / "package-manager" / atlas_role
    deploy_dir = root / "build" / "deploy" / role

    cache_file = build_dir / "CMakeCache.txt"
    if cache_file.is_file() and not _cache_matches(cache_file, root, tools["generator"], atlas_role):
        cache_file.unlink(missing_ok=True)
        shutil.rmtree(build_dir / "CMakeFiles", ignore_errors=True)

    configure_cmd = [
        tools["cmake"],
        "-S", str(root),
        "-B", str(build_dir),
        "-G", tools["generator"],
        f"-DCMAKE_TOOLCHAIN_FILE={root / 'Core' / 'arm.cmake'}",
        "-DCMAKE_BUILD_TYPE=Release",
        f"-DATLAS_ROLE={atlas_role}",
        f"-DCMAKE_MAKE_PROGRAM={tools['make_program']}",
    ]
    if tools["python"]:
        configure_cmd.append(f"-DPython3_EXECUTABLE={tools['python']}")

    run_kwargs = dict(cwd=root, env=tools["env"], capture_output=True, text=True, errors="replace", check=False)
    if _CREATE_NO_WINDOW:
        run_kwargs["creationflags"] = _CREATE_NO_WINDOW

    configured = subprocess.run(configure_cmd, **run_kwargs)
    if configured.returncode != 0:
        raise RuntimeError(f"CMake configuration failed for {role}:\n{_failure_excerpt(configured)}")

    jobs = str(min(6, max(1, os.cpu_count() or 2)))
    build_cmd = [tools["cmake"], "--build", str(build_dir), "--parallel", jobs, "--clean-first"]
    built = subprocess.run(build_cmd, **run_kwargs)
    if built.returncode != 0:
        raise RuntimeError(f"Firmware build failed for {role}:\n{_failure_excerpt(built)}")

    return firmware.package(role, build_dir, deploy_dir, expected_source=expected_source, source_root=root)
