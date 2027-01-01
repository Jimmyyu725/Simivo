#!/usr/bin/env python3
"""Check engine boundaries and the embedded Bevy sources, offline (Python 3.11+)."""

import json
from pathlib import Path
import subprocess
import tomllib

ROOT = Path(__file__).resolve().parents[1]
VENDOR = ROOT / "vendor/bevy"


def require(ok, message):
    if not ok:
        raise SystemExit(message)


def manifest(path):
    return tomllib.loads(path.read_text(encoding="utf-8"))


def dependency_tables(data):
    for table in (data, *data.get("target", {}).values(), data.get("workspace", {})):
        for key in ("dependencies", "build-dependencies", "dev-dependencies"):
            yield from table.get(key, {}).items()


def engine(name):
    return name == "bevy" or name.startswith(("bevy_", "bevy-"))


def check_paths():
    # Include optional crates, macros and targets other than the build host.
    paths = [
        VENDOR / "Cargo.toml",
        *VENDOR.glob("crates/**/Cargo.toml"),
        *VENDOR.glob("third_party/**/Cargo.toml"),
    ]
    packages = {p: manifest(p) for p in paths}
    by_name = {data["package"]["name"]: p for p, data in packages.items()}
    require(len(by_name) == len(packages), "Duplicate package name in embedded source")
    for required in ("bevy", "bevy_internal", "bevy_ecs", "bevy_winit", "bevy_render", "bevy_mikktspace"):
        require(required in by_name, f"Missing {required}")
    for p in [ROOT / "Cargo.toml", *ROOT.glob("crates/*/Cargo.toml")]:
        packages[p] = manifest(p)
    for path, data in packages.items():
        for alias, spec in dependency_tables(data):
            base = path.parent
            if isinstance(spec, dict) and spec.get("workspace"):
                base = VENDOR if path.is_relative_to(VENDOR) else ROOT
                spec = packages[base / "Cargo.toml"]["workspace"]["dependencies"][alias]
            if isinstance(spec, str):
                spec = {"version": spec}
            name = spec.get("package", alias)
            require("git" not in spec, f"{path}: Git dependency {name}")
            if engine(name):
                require("path" in spec and name in by_name, f"{path}: external {name}")
                actual = (base / spec["path"] / "Cargo.toml").resolve()
                require(actual == by_name[name], f"{path}: {name} points to {actual}")
    return by_name


def cargo(*args):
    return subprocess.check_output(["cargo", *args], cwd=ROOT, text=True)


def dependency_names(package, *features):
    args = ["tree", "--frozen", "--prefix", "none", "-e", "normal,build", "-p", package, "--no-default-features"]
    if features:
        args.extend(["--features", ",".join(features)])
    return {line.split()[0] for line in cargo(*args).splitlines() if line.strip()}


def check_layers():
    # Check each public entry point separately: workspace feature unification
    # would otherwise hide accidental links from the native core to the backend.
    native = {"simivo-core", "simivo-traffic", "simivo-spatial"}
    for package in sorted(native):
        dependencies = dependency_names(package)
        require(dependencies == {package}, f"{package} must be std-only: {sorted(dependencies)}")
    for flags, uses_bevy, uses_gpu in (
        ((), False, False),
        (("gpu",), False, True),
        (("bevy",), True, False),
        (("render",), True, True),
    ):
        names = dependency_names("simivo", *flags)
        mode = "+".join(flags) or "native"
        require(native <= names, f"{mode}: missing native modules: {sorted(native - names)}")
        require(any(map(engine, names)) == uses_bevy, f"{mode}: wrong Bevy boundary")
        require(("simivo-bevy" in names) == uses_bevy, f"{mode}: wrong adapter selection")
        require(("wgpu" in names) == uses_gpu, f"{mode}: wrong GPU boundary")
        require(("simivo-gpu" in names) == uses_gpu, f"{mode}: wrong GPU module selection")
    print("Verified std-only core, spatial and traffic crates; native, gpu, bevy, render dependency boundaries")


def main():
    paths = check_paths()
    locked = manifest(ROOT / "Cargo.lock")["package"]
    for pkg in locked:
        name = pkg["name"]
        require(not pkg.get("source", "").startswith("git+"), f"Git in lockfile: {name}")
        if engine(name):
            require(name in paths and "source" not in pkg, f"External Bevy in lockfile: {name}")

    host = next(line.split(": ", 1)[1] for line in cargo("-vV").splitlines() if line.startswith("host: "))
    meta = json.loads(cargo("metadata", "--format-version", "1", "--frozen", "--all-features",
                            "--filter-platform", host))
    seen = set()
    for pkg in meta["packages"]:
        name = pkg["name"]
        if not engine(name):
            continue
        require(name not in seen, f"Multiple versions of {name}")
        seen.add(name)
        require(pkg["source"] is None and Path(pkg["manifest_path"]).resolve() == paths[name],
                f"Wrong source: {pkg['id']}")
        require(pkg["id"] not in meta["workspace_members"], f"Workspace leak: {name}")
    require({"bevy_app", "bevy_ecs", "bevy_render"} <= seen, "Missing integration")
    check_layers()
    print(f"{len(paths)} bundled packages; {len(seen)} Bevy packages resolved for {host}, all local")
    print("No Git dependency; minimal mode excludes Bevy and wgpu")


if __name__ == "__main__":
    main()
