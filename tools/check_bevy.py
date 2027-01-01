#!/usr/bin/env python3
"""Check the embedded Bevy invariants without fetching any dependencies (Python 3.11+)."""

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
    minimal = cargo("tree", "--frozen", "--prefix", "none", "-e", "normal", "-p", "simivo", "--no-default-features")
    for line in minimal.splitlines():
        name = line.split()[0]
        require(not engine(name) and name != "wgpu", f"Not minimal: {name}")
    print(f"{len(paths)} bundled packages; {len(seen)} Bevy packages resolved for {host}, all local")
    print("No Git dependency; minimal mode excludes Bevy and wgpu")


if __name__ == "__main__":
    main()
