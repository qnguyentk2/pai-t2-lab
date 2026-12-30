"""Install the optional JZ scene once. Never called by experiments."""

import argparse
import shutil
import tempfile
import urllib.request
import zipfile
from pathlib import Path

from pai_lab import ROOT
from pai_lab.integrity import verify
from pai_lab.manipulation import BASE, ENTRY
from tools.setup import stage


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument(
        "--source", type=Path, default=ROOT.parent / "booster-t2-simulation" / "booster_assets"
    )
    args = parser.parse_args()
    if BASE.exists():
        verify(BASE, ENTRY)
        print("Verified", BASE)
        return
    BASE.parent.mkdir(exist_ok=True, parents=True)
    with tempfile.TemporaryDirectory(dir=BASE.parent) as temp:
        dest = Path(temp) / "jz"
        try:
            stage(dest, ENTRY, lambda rel: (args.source / rel).read_bytes())
        except (OSError, ValueError):
            revision = ENTRY["revision"]
            url = f"https://codeload.github.com/BoosterRobotics/booster_assets/zip/{revision}"
            print("Downloading pinned Booster Assets archive...", flush=True)
            archive = Path(temp) / "assets.zip"
            with urllib.request.urlopen(url, timeout=180) as source, archive.open("wb") as out:
                shutil.copyfileobj(source, out)
            with zipfile.ZipFile(archive) as z:
                stage(dest, ENTRY, lambda rel: z.read(f"booster_assets-{revision}/{rel}"))
        dest.rename(BASE)
    print("Installed", BASE)


if __name__ == "__main__":
    main()
