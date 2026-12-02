#!/usr/bin/env python3
"""Verify the vendored mathematical source snapshot; no network or build needed."""
from __future__ import annotations

import hashlib
import json
from pathlib import Path
import shutil
import subprocess
import tempfile


def verify_patch_chain(root: Path, manifest: dict) -> list[str]:
    """Replay the recorded edits in a temporary tree, including their overlap."""
    modified = [entry for entry in manifest["files"] if "patched_sha256" in entry]
    patches = [root.parents[1] / entry["path"] for entry in manifest.get("patches", [])]
    if not modified:
        return []
    if not shutil.which("git"):
        return ["Git is required to reverse/replay the recorded vendor patches"]
    with tempfile.TemporaryDirectory(prefix="wolf-vendor-verify-") as temporary:
        working = Path(temporary)
        for entry in modified:
            target = working / entry["path"]
            target.parent.mkdir(parents=True, exist_ok=True)
            shutil.copyfile(root / entry["path"], target)
        for reverse, chain, expected_hash in (
            (True, reversed(patches), "sha256"), (False, patches, "patched_sha256")
        ):
            for patch in chain:
                command = ["git", "apply", "--reverse"] if reverse else ["git", "apply"]
                result = subprocess.run(command + [str(patch)], cwd=working, text=True, capture_output=True)
                if result.returncode:
                    return [f"Patch {'reverse' if reverse else 'replay'} failed: {patch.name}: {result.stderr.strip()}"]
            for entry in modified:
                digest = hashlib.sha256((working / entry["path"]).read_bytes()).hexdigest()
                if digest != entry[expected_hash]:
                    return [f"Patch chain does not reproduce {expected_hash}: {entry['path']}"]
    return []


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
    if not failures:
        failures.extend(verify_patch_chain(root, manifest))
    if failures:
        print("\n".join(failures))
        return 1
    print(f"Verified {len(tracked)} files from {manifest['revision']} and reverse/replay of {len(manifest.get('patches', []))} patches")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
