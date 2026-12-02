"""Resolve planner assets without copying description-owned robot models.

This module intentionally has no ROS imports: launch files and provisioning
tools use the same validation before starting a solver process.
"""
from pathlib import Path
import re


FILE_NAMES = {
    "urdf_file": "{model}.urdf",
    "task_file": "task.info",
    "reference_file": "reference.info",
    "gait_file": "gait.info",
}


def boolean(value: str, name: str) -> bool:
    """Reject misspelled flags instead of silently turning a feature off."""
    normalized = value.strip().lower()
    if normalized in ("true", "1", "yes"):
        return True
    if normalized in ("false", "0", "no"):
        return False
    raise ValueError(f"{name} must be true or false, got {value!r}")


def resolve_robot_files(
    share: Path, model: str, directory: str = "", overrides: dict | None = None
) -> dict[str, str]:
    """Find complete assets in a bundled or externally owned package.

    `directory` is relative to that package's share directory. Individual
    overrides may be absolute paths, including a generated model with no
    simulator plugins. All files must exist before a ROS node is launched.
    """
    if not re.fullmatch(r"[A-Za-z0-9][A-Za-z0-9_-]*", model):
        raise ValueError("robot_model must be a model name, not a filesystem path")
    share = Path(share).resolve()
    relative = Path(directory) if directory else Path("config") / "robots" / model
    if relative.is_absolute() or ".." in relative.parts:
        raise ValueError("config_directory must remain relative to config_package")
    defaults = share / relative
    overrides = overrides or {}
    resolved = {}
    for parameter, filename in FILE_NAMES.items():
        explicit = overrides.get(parameter, "")
        path = Path(explicit).expanduser() if explicit else defaults / filename.format(model=model)
        if not path.is_file():
            raise ValueError(
                f"{parameter} does not identify a readable file: {path}. "
                "Install the robot configuration package or provide an explicit override."
            )
        resolved[parameter] = str(path.resolve())
    return resolved
