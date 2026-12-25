#!/usr/bin/env python3
"""Build and run the TiGLCreator Xvfb smoke regressions.

This intentionally reuses the existing tiglcreator Ninja objects. It is a
reproducible smoke test, not a second application build or a GUI test framework.
"""

import argparse
import os
from pathlib import Path
import shlex
import shutil
import subprocess
import sys
import tempfile


def run(command, cwd, env):
    print("+", " ".join(shlex.quote(str(part)) for part in command), flush=True)
    subprocess.run([str(part) for part in command], cwd=cwd, env=env, check=True)


def main():
    tests_dir = Path(__file__).resolve().parent
    source_dir = tests_dir.parents[1]
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--build-dir", type=Path, default=source_dir / "build-feature")
    parser.add_argument(
        "--pixi-prefix", type=Path,
        default=Path(os.environ["CONDA_PREFIX"]) if os.environ.get("CONDA_PREFIX") else None
    )
    parser.add_argument("--output-dir", type=Path)
    parser.add_argument("--dpr", type=float, default=1.0)
    args = parser.parse_args()

    if args.pixi_prefix is None:
        parser.error("--pixi-prefix or CONDA_PREFIX is required")
    pixi_prefix = args.pixi_prefix.resolve()
    build_dir = args.build_dir.resolve()
    output_dir = (args.output_dir or Path(tempfile.mkdtemp(prefix="tigl-reference-smoke-"))).resolve()
    output_dir.mkdir(parents=True, exist_ok=True)
    config_dir = Path(tempfile.mkdtemp(prefix="config-", dir=output_dir))

    env = os.environ.copy()
    env["PATH"] = str(pixi_prefix / "bin") + os.pathsep + env.get("PATH", "")
    env["CONDA_PREFIX"] = str(pixi_prefix)
    env["CMAKE_PREFIX_PATH"] = str(pixi_prefix)
    env["LD_LIBRARY_PATH"] = str(pixi_prefix / "lib") + os.pathsep + env.get("LD_LIBRARY_PATH", "")
    env["LIBRARY_PATH"] = str(pixi_prefix / "lib") + os.pathsep + env.get("LIBRARY_PATH", "")
    env["LIBGL_ALWAYS_SOFTWARE"] = "1"
    env["SMOKE_OUTPUT_DIR"] = str(output_dir)
    env["XDG_CONFIG_HOME"] = str(config_dir)
    if args.dpr != 1.0:
        env["QT_SCALE_FACTOR"] = str(args.dpr)

    run(["cmake", "--build", build_dir, "--target", "tiglcreator", "-j", "4"], source_dir, env)
    commands = subprocess.check_output(
        ["ninja", "-C", str(build_dir), "-t", "commands", "tiglcreator"], env=env, text=True
    ).splitlines()
    compile_line = next(line for line in commands if "ReferenceImageManager.cpp.o" in line and " -c " in line)
    compile_args = shlex.split(compile_line)
    compile_args = compile_args[: compile_args.index("-MD")]
    link_line = commands[-1].replace(": && ", "", 1).rsplit(" && :", 1)[0]
    link_args = shlex.split(link_line)

    xvfb = shutil.which("xvfb-run")
    for name in ("ReferenceImageManagerSmoke", "ReferenceImageRenderingSmoke", "ZoomSmoke"):
        source = tests_dir / (name + ".cpp")
        object_file = output_dir / (name + ".o")
        executable = output_dir / name
        compile_command = compile_args + [
            "-I" + str(tests_dir), "-c", str(source), "-o", str(object_file)
        ]
        run(compile_command, build_dir, env)
        test_link_args = [str(object_file) if arg.endswith("/src/main.cpp.o") else arg for arg in link_args]
        test_link_args[test_link_args.index("-o") + 1] = str(executable)
        run(test_link_args, build_dir, env)
        command = [xvfb, "-a", str(executable)] if xvfb else [str(executable)]
        if not xvfb:
            print("warning: xvfb-run was not found; a display server is required", file=sys.stderr)
        run(command, source_dir, env)

    print("Smoke outputs:", output_dir)


if __name__ == "__main__":
    main()
