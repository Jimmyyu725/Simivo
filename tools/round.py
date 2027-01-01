#!/usr/bin/env python3
"""Batch intermediate checks and prepare the release binaries for a frozen round."""

import argparse
import os
from pathlib import Path
import shlex
import subprocess
import sys

ROOT = Path(__file__).resolve().parents[1]


def run(*args, capture=False, env=None):
    print("+", shlex.join(args), flush=True)
    result = subprocess.run(args, cwd=ROOT, env=env, text=True,
                            stdout=subprocess.PIPE if capture else None)
    if result.returncode:
        raise SystemExit(result.returncode)
    return result.stdout


def final():
    for script in ("check_docs", "check_bevy", "test_check_city", "test_check_battle", "test_round"):
        run(sys.executable, "-B", f"tools/{script}.py")
    run("cargo", "fmt", "--all", "--check")
    workspace = ("--frozen", "--workspace", "--all-features")
    run("cargo", "clippy", *workspace, "--all-targets", "--no-deps", "--", "-D", "warnings")
    run("cargo", "test", *workspace, "--all-targets", "--", "--include-ignored", "--test-threads=3")
    run("cargo", "test", *workspace, "--doc")
    flags = os.environ.get("RUSTDOCFLAGS", "")
    run("cargo", "doc", *workspace, "--no-deps",
        env={**os.environ, "RUSTDOCFLAGS": f"{flags} -D warnings".strip()})
    run("cargo", "test", "--frozen", "-p", "simivo", "--no-default-features", "--all-targets")

    # Keep headless targets separate from the benchmark crates' default features.
    headless = []
    if (ROOT / "crates/scenes/Cargo.toml").is_file():
        tree = run("cargo", "tree", "--frozen", "--prefix", "none", "-e", "normal",
                   "-p", "simivo-scenes", capture=True)
        forbidden = {"minifb", "stats_alloc", "wgpu", "simivo-gpu", "bevy_render"}
        leaks = forbidden & {line.split()[0] for line in tree.splitlines() if line.strip()}
        if leaks:
            raise SystemExit(f"Unexpected scene dependencies: {sorted(leaks)}")
        run("cargo", "clippy", "--frozen", "-p", "simivo-scenes", "--all-targets",
            "--no-deps", "--", "-D", "warnings")
        headless.extend(("-p", "simivo-scenes"))
    if (ROOT / "crates/playground/Cargo.toml").is_file():
        headless.extend(("-p", "simivo-playground"))
    if headless:
        run("cargo", "test", "--frozen", "--release", "--no-default-features",
            *headless, "-p", "simivo-city", "-p", "simivo-battle")
        run("cargo", "build", "--frozen", "--release", *headless, "--bins", "--examples")
    run("cargo", "build", "--frozen", "--release",
        "-p", "simivo-city", "-p", "simivo-battle", "-p", "simivo-sandbox")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    stages = parser.add_subparsers(dest="stage", required=True)
    check = stages.add_parser("check", help="Check a batch without building release binaries")
    check.add_argument("packages", nargs="*")
    check.add_argument("--workspace", action="store_true")
    check.add_argument("--no-default-features", action="store_true")
    stages.add_parser("final", help="Run regression tests and build on a prepared GPU worker")
    args = parser.parse_args()
    if args.stage == "final":
        final()
        return

    if bool(args.packages) == args.workspace:
        check.error("specify package names or --workspace, not both")
    targets = ["--workspace"] if args.workspace else []
    for package in dict.fromkeys(args.packages):
        targets.extend(("-p", package))
    if args.no_default_features:
        targets.append("--no-default-features")
    run("cargo", "check", "--locked", "--all-targets", *targets)


if __name__ == "__main__":
    main()
