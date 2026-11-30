#!/usr/bin/env python3
"""Install the pinned Humble arm64 overlay inside the isolated Walker workspace."""
import argparse
import concurrent.futures
import fcntl
import hashlib
import json
import os
from pathlib import Path
import platform
import re
import shutil
import subprocess
import tempfile
import urllib.error
import urllib.request

WORKSPACE = Path("/mnt/walker-slam/.runtime/native-nav2-dev")
MANIFEST = Path(__file__).resolve().parents[1] / "config/native-nav2-dependencies.json"
OLD_CACHE = Path("/mnt/walker-slam/deps/navigation/debs")


def sha256(path):
    digest = hashlib.sha256()
    with path.open("rb") as stream:
        for block in iter(lambda: stream.read(1024 * 1024), b""):
            digest.update(block)
    return digest.hexdigest()


def fetch(record, sources, cache):
    path = record["path"]
    filename = Path(path).name
    dest = cache / filename
    for candidate in (dest, WORKSPACE / "deps/debs" / filename, OLD_CACHE / filename):
        if candidate.is_file() and sha256(candidate) == record["sha256"]:
            return candidate
    mirror_group = "ros" if record["package"].startswith("ros-humble-") else "ubuntu"
    errors = []
    with tempfile.NamedTemporaryFile(dir=cache, delete=False) as stream:
        tmp = Path(stream.name)
    try:
        for mirror in sources[mirror_group]:
            try:
                with urllib.request.urlopen(f"{mirror}/{path}", timeout=25) as body, tmp.open("wb") as stream:
                    shutil.copyfileobj(body, stream)
                if sha256(tmp) != record["sha256"]:
                    raise ValueError("SHA-256 mismatch")
                os.replace(tmp, dest)
                return dest
            except (OSError, ValueError, urllib.error.URLError) as error:
                errors.append(f"{mirror}: {error}")
    finally:
        tmp.unlink(missing_ok=True)
    raise RuntimeError(f"{filename}: " + ", ".join(errors))


def relocate(staging, release):
    # Some ament exports embed exact /opt paths; only replace entries provided by this overlay.
    pattern = re.compile(r"/(?:opt/ros/humble|usr)/(?:[A-Za-z0-9_+./-]+)")
    for path in staging.rglob("*.cmake"):
        if path.is_symlink():
            continue
        source = path.read_text()
        def relocated(match):
            relative = match[0].lstrip("/")
            return str(release / relative) if (staging / relative).exists() else match[0]
        updated = pattern.sub(relocated, source)
        if updated != source:
            path.write_text(updated)


def install(deps=None):
    if platform.machine() != "aarch64" or not Path("/opt/ros/humble/setup.bash").is_file():
        raise SystemExit("Run on the Walker Humble arm64 board.")
    deps = deps or WORKSPACE / "deps"
    deps.mkdir(parents=True, exist_ok=True)
    cache = deps / "debs"
    cache.mkdir(exist_ok=True)
    manifest = json.loads(MANIFEST.read_bytes())
    release = deps / ("humble-" + sha256(MANIFEST)[:16])
    with (deps / ".setup.lock").open("a") as lock:
        fcntl.flock(lock, fcntl.LOCK_EX)
        if not release.is_dir():
            with concurrent.futures.ThreadPoolExecutor(max_workers=5) as pool:
                futures = [pool.submit(fetch, row, manifest["sources"], cache) for row in manifest["packages"]]
                packages = [future.result() for future in futures]
            with tempfile.TemporaryDirectory(dir=deps) as work:
                staging = Path(work) / "root"
                staging.mkdir()
                for package in packages:
                    subprocess.run(["dpkg-deb", "-x", str(package), str(staging)], check=True)
                relocate(staging, release)
                staging.rename(release)
        alias = deps / ".new-root"
        alias.unlink(missing_ok=True)
        alias.symlink_to(release.name)
        alias.replace(deps / "root")
    print(f"Installed {len(manifest['packages'])} pinned packages in {release}")


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument('--production', action='store_true', help='install to the project-local production dependency prefix')
    args = parser.parse_args()
    install(Path('/mnt/walker-slam/deps/native-nav2') if args.production else None)
