"""Exercise the shared asset resolver without requiring a running ROS graph."""
from pathlib import Path
import sys
import tempfile
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "wolf_planner"))
from wolf_planner_launch.configuration import boolean, resolve_robot_files


class ConfigurationTests(unittest.TestCase):
    def setUp(self):
        self.temporary = tempfile.TemporaryDirectory()
        self.addCleanup(self.temporary.cleanup)
        self.share = Path(self.temporary.name)
        self.assets = self.share / "config" / "planner"
        self.assets.mkdir(parents=True)
        for name in ("task.info", "reference.info", "gait.info"):
            (self.assets / name).write_text("fixture\n")
        self.urdf = self.share / "generated.urdf"
        self.urdf.write_text('<robot name="example"/>\n')

    def test_external_assets_and_generated_model(self):
        result = resolve_robot_files(
            self.share, "custom", "config/planner", {"urdf_file": str(self.urdf)}
        )
        self.assertEqual(result["urdf_file"], str(self.urdf))
        self.assertEqual(result["task_file"], str(self.assets / "task.info"))

    def test_missing_model_has_actionable_diagnostic(self):
        with self.assertRaisesRegex(ValueError, "urdf_file.*Install the robot configuration"):
            resolve_robot_files(self.share, "custom", "config/planner")

    def test_partial_configuration_is_rejected(self):
        (self.assets / "gait.info").unlink()
        with self.assertRaisesRegex(ValueError, "gait_file"):
            resolve_robot_files(self.share, "custom", "config/planner", {"urdf_file": str(self.urdf)})

    def test_model_and_package_relative_directory_cannot_escape(self):
        for model, directory in (("../robot", ""), ("spot", "../planner"), ("spot", "/tmp/planner")):
            with self.subTest(model=model, directory=directory), self.assertRaises(ValueError):
                resolve_robot_files(self.share, model, directory)

    def test_all_bundled_models_have_complete_assets(self):
        share = Path(__file__).resolve().parents[1] / "wolf_planner"
        for model in ("spot", "a1", "aliengo", "go1"):
            with self.subTest(model=model):
                self.assertEqual(len(resolve_robot_files(share, model)), 4)

    def test_vision60_tuning_uses_the_description_generated_model(self):
        share = Path(__file__).resolve().parents[1] / "wolf_planner"
        with self.assertRaisesRegex(ValueError, "urdf_file"):
            resolve_robot_files(share, "vision60")
        result = resolve_robot_files(share, "vision60", overrides={"urdf_file": str(self.urdf)})
        self.assertEqual(result["urdf_file"], str(self.urdf))
        for parameter, name in (("task_file", "task.info"), ("reference_file", "reference.info"),
                                ("gait_file", "gait.info")):
            with self.subTest(parameter=parameter):
                self.assertEqual(result[parameter], str(share / "config" / "robots" / "vision60" / name))

    def test_flags_reject_typographical_errors(self):
        self.assertTrue(boolean("TRUE", "autostart"))
        self.assertFalse(boolean("no", "autostart"))
        with self.assertRaisesRegex(ValueError, "autostart"):
            boolean("flase", "autostart")


if __name__ == "__main__":
    unittest.main()
