import importlib.util
import json
from pathlib import Path
import tempfile
import unittest

ROOT = Path(__file__).resolve().parents[1]
spec = importlib.util.spec_from_file_location("dual_setup", ROOT / "scripts/setup-dual-debug.py")
dual = importlib.util.module_from_spec(spec)
spec.loader.exec_module(dual)


class DualDebugTests(unittest.TestCase):
    def setUp(self):
        self.temp = tempfile.TemporaryDirectory(prefix="exo dual setup ")
        self.addCleanup(self.temp.cleanup)
        self.arm = Path(self.temp.name) / "arm"
        self.camera = self.arm / "camera"
        self.camera.mkdir(parents=True)
        for root in (self.arm, self.camera):
            (root / "Makefile").touch()
        self.workspace = json.loads((ROOT / "scripts/workspace-template.json").read_text())

    def configure(self, arm_serial="591215224", camera_serial="591214369"):
        return dual.configure(self.workspace, self.arm, self.camera, arm_serial, camera_serial)

    def test_nested_project_requires_build_exclusion(self):
        with self.assertRaisesRegex(ValueError, "Exclude camera/"):
            self.configure()
        (self.arm / ".cyignore").write_text("camera/\n")
        self.configure()

    def test_probe_identity_validation(self):
        (self.arm / ".cyignore").write_text("camera/\n")
        for a, c in [("123", "0123"), ("123", "COM5"), ("0", "123")]:
            with self.subTest(a=a, c=c), self.assertRaises(ValueError):
                self.configure(a, c)

    def test_isolated_launches_preserve_original_and_can_be_regenerated(self):
        (self.arm / ".cyignore").write_text("camera/\n")
        before = json.dumps(self.workspace)
        result, camera_vscode = self.configure()
        self.assertEqual(json.dumps(self.workspace), before)
        configs = {c["name"]: c for c in result["launch"]["configurations"]}
        self.assertNotIn("Exo: Camera board (JLink)", configs)
        arm = configs["Exo: Arm board (JLink)"]
        [camera] = camera_vscode["launch.json"]["configurations"]
        self.assertEqual(camera["name"], "Exo: Camera board (JLink)")
        self.assertEqual(arm["serialNumber"], "591215224")
        self.assertEqual(camera["serialNumber"], "591214369")
        self.assertNotEqual(arm["executable"], camera["executable"])
        self.assertTrue(camera["executable"].endswith("/exo-camera.elf"))
        self.assertNotIn("runToEntryPoint", arm)
        self.assertNotIn("runToEntryPoint", camera)
        self.assertEqual(configs["Exo: Launch (JLink)"]["runToEntryPoint"], "main")
        tasks = {t["label"]: t for t in result["tasks"]["tasks"]}
        [camera_build] = camera_vscode["tasks.json"]["tasks"]
        self.assertEqual(camera_build["label"], camera["preLaunchTask"])
        self.assertNotIn(camera_build["label"], tasks)
        self.assertEqual(camera_build["options"]["cwd"], "${workspaceFolder:camera}")
        self.assertIn("DEMO=track", " ".join(tasks[arm["preLaunchTask"]]["args"]))
        paired = configs["Exo: Arm + Camera"]
        self.assertEqual(paired["serialNumber"], arm["serialNumber"])
        chain = paired["chainedConfigurations"]
        self.assertEqual(chain["waitOnEvent"], "postInit")
        self.assertTrue(chain["detached"])
        self.assertTrue(chain["lifecycleManagedByParent"])
        self.assertEqual(chain["launches"], [{"name": camera["name"], "folder": "camera"}])
        self.assertFalse(any(c["name"] == paired["name"] for c in result["launch"]["compounds"]))
        self.assertNotIn("chainedConfigurations", arm)
        self.assertNotIn("chainedConfigurations", camera)
        self.assertEqual((result, camera_vscode),
                         dual.configure(result, self.arm, self.camera, "591215224", "591214369"))


if __name__ == "__main__":
    unittest.main()
