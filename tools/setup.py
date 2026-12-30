"""One-time installation. Never imported by simulation code."""

import argparse
import subprocess
import sys
import tempfile
import urllib.request
import zipfile
from pathlib import Path

from pai_lab import ROOT
from pai_lab.integrity import LOCK, matches, verify


def stage(dest, entry, source):
    for rel, digest in entry["files"].items():
        content = source(rel)
        if not matches(content, digest):
            if rel.endswith((".xml", ".py")) or rel == "LICENSE":
                content = content.replace(b"\r\n", b"\n")
            if not matches(content, digest):
                raise ValueError("Hash mismatch: " + rel)
        path = dest / rel
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_bytes(content)
    verify(dest, entry)


def vendor(name, entry, legacy, offline):
    target = ROOT / "vendor" / name
    if target.exists():
        verify(target, entry)
        print("Verified", name)
        return
    target.parent.mkdir(exist_ok=True)
    rev = entry["revision"]
    with tempfile.TemporaryDirectory(dir=target.parent) as tmp:
        dest = Path(tmp) / name
        for folder in [legacy / name, legacy / ("t2_vendor_" + rev[:8])]:
            if not folder.is_dir():
                continue
            try:
                stage(dest, entry, lambda rel, folder=folder: (folder / rel).read_bytes())
            except (OSError, ValueError) as exc:
                print("Local copy incompatible:", exc)
                continue
            dest.rename(target)
            print("Reused", folder)
            return
        if offline:
            raise SystemExit("No matching local copy of " + name)
        print("Fetching", name, rev, flush=True)
        archive = Path(tmp) / "source.zip"
        url = f"https://codeload.github.com/BoosterRobotics/{name}/zip/{rev}"
        with urllib.request.urlopen(url, timeout=180) as src, archive.open("wb") as out:
            while block := src.read(1024 * 1024):
                out.write(block)
        with zipfile.ZipFile(archive) as z:
            stage(dest, entry, lambda rel: z.read(f"{name}-{rev}/{rel}"))
        dest.rename(target)


def run(*args):
    subprocess.run([sys.executable, "-m", *args], cwd=ROOT, check=True)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--legacy", type=Path, default=ROOT.parent / "booster-t2-simulation")
    parser.add_argument(
        "--offline",
        action="store_true",
        help="Reuse installed Python packages and local vendor files",
    )
    args = parser.parse_args()
    if sys.version_info[:2] != (3, 12) or sys.prefix == sys.base_prefix:
        sys.exit("Use a Python 3.12 virtual environment.")
    if not args.offline:
        run("pip", "install", "-r", "requirements.txt")
        run(
            "pip",
            "install",
            "torch==2.8.0+cpu",
            "--index-url",
            "https://download.pytorch.org/whl/cpu",
            "--timeout",
            "120",
        )
        run("pip", "install", "--no-build-isolation", "--no-deps", "-e", ".")
    run("pip", "check")
    for name, entry in LOCK.items():
        vendor(name, entry, args.legacy, args.offline)
    run("pai_lab", "doctor")


if __name__ == "__main__":
    main()
