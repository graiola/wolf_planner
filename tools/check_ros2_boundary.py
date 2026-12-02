#!/usr/bin/env python3
"""Reject unsupported build/runtime dependencies in the maintained planner.

Embedded numerical source and original license notices intentionally preserve
their OCS2 provenance. They are ordinary C++ dependencies, not ROS packages.
"""
from pathlib import Path
import re
import sys
import xml.etree.ElementTree as ET


FORBIDDEN_PACKAGES = re.compile(
    r"^(catkin|roscpp|rospy|roslaunch|rqt.*|rt_gui|message_logger|kindr.*|"
    r"ocs2.*|anybotics.*|grid_map.*|elevation_mapping.*|convex_plane_decomposition.*|"
    r"wolf_navigation|wolf_3d_navigation|wolf_astar_planner)$"
)
ROS1_SOURCE = re.compile(r"#\s*include\s*[<\"](?:ros/|roscpp/)|\bros::(?:NodeHandle|Publisher|Subscriber|init)\b")
SUPPORTED_PACKAGES = {
    "wolf_planner", "wolf_planner_interface", "wolf_planner_default",
    "wolf_planner_adaptive", "wolf_planner_mpc",
}


def inspect(root: Path) -> list[str]:
    failures = []
    packages = {path.name: path for path in root.glob("wolf_planner*") if path.is_dir()}
    if set(packages) != SUPPORTED_PACKAGES:
        failures.append(f"Planner package set differs from supported packages: {sorted(packages)}")
    for package in sorted(packages.values()):
        manifest_path = package / "package.xml"
        if not manifest_path.is_file():
            failures.append(f"{package.name}: missing package.xml")
            continue
        manifest = ET.parse(manifest_path).getroot()
        name = manifest.findtext("name")
        if manifest.findtext("export/build_type") != "ament_cmake":
            failures.append(f"{name}: expected an ament_cmake package")
        for element in manifest:
            dependency = (element.text or "").strip()
            if element.tag.endswith("depend") and FORBIDDEN_PACKAGES.fullmatch(dependency):
                failures.append(f"{name}: unsupported dependency {dependency}")
        for path in package.rglob("*"):
            relative = path.relative_to(package)
            if "third_party" in relative.parts or not path.is_file():
                continue
            if path.suffix not in (".h", ".hpp", ".cpp", ".cc", ".cmake") and path.name != "CMakeLists.txt":
                continue
            text = path.read_text()
            if ROS1_SOURCE.search(text) or re.search(r"find_package\(\s*(?:catkin|ocs2\w*)\b", text):
                failures.append(f"{path.relative_to(root)}: unsupported ROS 1 or external OCS2 build source")
    return failures


def main() -> int:
    root = Path(__file__).resolve().parents[1]
    failures = inspect(root)
    if failures:
        print("\n".join(failures), file=sys.stderr)
        return 1
    print("PASS: five ROS 2 planner packages; no external OCS2/ANYbotics or legacy ROS runtime dependencies")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
