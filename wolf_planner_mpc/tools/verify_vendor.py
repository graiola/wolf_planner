#!/usr/bin/env python3
"""Verify the vendored mathematical source snapshot; no network or build needed."""
from __future__ import annotations

import hashlib
import json
from pathlib import Path


def main() -> int:
    root = Path(__file__).resolve().parents[1] / "third_party" / "ocs2"
    manifest = json.loads((root / "upstream_manifest.json").read_text())
    failures = []
    for entry in manifest["files"]:
        path = root / entry["path"]
        if not path.is_file():
            failures.append(f"Missing: {entry['path']}")
        elif hashlib.sha256(path.read_bytes()).hexdigest() != entry.get("patched_sha256", entry["sha256"]):
            failures.append(f"Modified: {entry['path']}")
    package = root.parents[1]
    for entry in manifest.get("patches", []):
        patch = package / entry["path"]
        if not patch.is_file() or hashlib.sha256(patch.read_bytes()).hexdigest() != entry["sha256"]:
            failures.append(f"Missing/modified patch: {entry['path']}")
    tracked = {entry["path"] for entry in manifest["files"]}
    metadata = {"README.md", "upstream_manifest.json"}
    unexpected = sorted(str(path.relative_to(root)) for path in root.rglob("*")
                        if path.is_file() and str(path.relative_to(root)) not in tracked | metadata)
    failures.extend(f"Unrecorded: {path}" for path in unexpected)
    if failures:
        print("\n".join(failures))
        return 1
    print(f"Verified {len(tracked)} files from {manifest['revision']}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
