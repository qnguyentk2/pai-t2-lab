"""Read-only verification. No network dependency."""

import hashlib
import json

from . import ROOT

LOCK = json.loads((ROOT / "vendor.lock.json").read_text(encoding="utf8"))


def matches(content, digest):
    return hashlib.sha256(content).hexdigest() == digest


def verify(folder, entry):
    for rel, digest in entry["files"].items():
        path = folder / rel
        if not path.is_file() or not matches(path.read_bytes(), digest):
            raise ValueError(
                f"Missing or modified: {path}. Move the vendor folder aside and rerun setup."
            )


def verify_all():
    for name, entry in LOCK.items():
        verify(ROOT / "vendor" / name, entry)
