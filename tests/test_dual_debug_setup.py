import importlib.util
import json
from pathlib import Path
import tempfile
import unittest

ROOT = Path(__file__).resolve().parents[1]
spec = importlib.util.spec_from_file_location("dual_setup", ROOT / "scripts/setup-dual-debug.py")
dual = importlib.util.module_from_spec(spec)
spec.loader.exec_module(dual)

# (pair, partner folder in the repo, main launch, partner launch, paired launch,
#  partner ELF, demo forced on the main board, demo forced on the partner, serials)
PAIRS = [
    ("camera", "camera", "Exo: Arm board (JLink)", "Exo: Camera board (JLink)", "Exo: Arm + Camera",
     "/exo-camera.elf", "DEMO=track", None, ("591215224", "591214369")),
    ("glove", "flexsensor", "Exo: Hand board (JLink)", "Exo: Glove board (JLink)", "Exo: Hand + Glove",
     "/mtb-example-xmc-empty-app.elf", "DEMO=fingers", "DEMO=glove", ("591215224", "591215250")),
    ("arm-glove", "flexsensor", "Exo: Arm board (JLink)", "Exo: Glove board (JLink)", "Exo: Arm + Glove",
     "/mtb-example-xmc-empty-app.elf", "DEMO=track", "DEMO=glove", ("591215250", "591215290")),
]


class DualDebugTests(unittest.TestCase):
    def setUp(self):
        self.temp = tempfile.TemporaryDirectory(prefix="exo dual setup ")
        self.addCleanup(self.temp.cleanup)
        self.root = Path(self.temp.name) / "exo"
        for _, project, *_ in PAIRS:
            (self.root / project).mkdir(parents=True, exist_ok=True)
            (self.root / project / "Makefile").touch()
        (self.root / "Makefile").touch()
        self.workspace = json.loads((ROOT / "scripts/workspace-template.json").read_text())

    def configure(self, pair, project, serials):
        return dual.configure(self.workspace, self.root, self.root / project, *serials, pair)

    def test_nested_project_requires_build_exclusion(self):
        for pair, project, *_, serials in PAIRS:
            with self.subTest(pair=pair):
                (self.root / ".cyignore").write_text("")
                with self.assertRaisesRegex(ValueError, f"Exclude {project}/"):
                    self.configure(pair, project, serials)
                (self.root / ".cyignore").write_text(f"{project}/\n")
                self.configure(pair, project, serials)

    def test_probe_identity_validation(self):
        (self.root / ".cyignore").write_text("flexsensor/\n")
        for a, c in [("123", "0123"), ("123", "COM5"), ("0", "123")]:
            with self.subTest(a=a, c=c), self.assertRaises(ValueError):
                self.configure("glove", "flexsensor", (a, c))

    def test_isolated_launches_preserve_original_and_can_be_regenerated(self):
        (self.root / ".cyignore").write_text("camera/\nflexsensor/\n")
        for pair, project, main_name, partner_name, paired_name, elf, main_demo, partner_demo, serials in PAIRS:
            with self.subTest(pair=pair):
                folder = project
                before = json.dumps(self.workspace)
                result, partner_vscode = self.configure(pair, project, serials)
                self.assertEqual(json.dumps(self.workspace), before)
                self.assertIn({"name": folder, "path": (self.root / project).resolve().as_posix()},
                              result["folders"])
                configs = {c["name"]: c for c in result["launch"]["configurations"]}
                self.assertNotIn(partner_name, configs)
                main = configs[main_name]
                [partner] = partner_vscode["launch.json"]["configurations"]
                self.assertEqual(partner["name"], partner_name)
                self.assertEqual((main["serialNumber"], partner["serialNumber"]), serials)
                self.assertTrue(main["executable"].startswith("${workspaceFolder:exo}/"))
                self.assertTrue(partner["executable"].startswith("${workspaceFolder:" + folder + "}/"))
                self.assertTrue(partner["executable"].endswith(elf))
                self.assertNotIn("runToEntryPoint", main)
                self.assertNotIn("runToEntryPoint", partner)
                self.assertEqual(configs["Exo: Launch (JLink)"]["runToEntryPoint"], "main")
                tasks = {t["label"]: t for t in result["tasks"]["tasks"]}
                [partner_build] = partner_vscode["tasks.json"]["tasks"]
                self.assertEqual(partner_build["label"], partner["preLaunchTask"])
                self.assertNotIn(partner_build["label"], tasks)
                self.assertEqual(partner_build["options"]["cwd"], "${workspaceFolder:" + folder + "}")
                self.assertIn(main_demo, " ".join(tasks[main["preLaunchTask"]]["args"]))
                partner_args = " ".join(partner_build["args"])
                if partner_demo is None:
                    self.assertNotIn("DEMO=", partner_args)
                else:
                    self.assertIn(partner_demo, partner_args)
                paired = configs[paired_name]
                self.assertEqual(result["launch"]["configurations"][0]["name"], paired_name)
                self.assertEqual(paired["serialNumber"], main["serialNumber"])
                chain = paired["chainedConfigurations"]
                self.assertEqual(chain["waitOnEvent"], "postInit")
                self.assertTrue(chain["detached"])
                self.assertTrue(chain["lifecycleManagedByParent"])
                self.assertEqual(chain["launches"],
                                 [{"name": partner_name, "folder": (self.root / project).resolve().as_posix()}])
                self.assertFalse(any(c["name"] == paired_name for c in result["launch"]["compounds"]))
                self.assertNotIn("chainedConfigurations", main)
                self.assertNotIn("chainedConfigurations", partner)
                self.assertEqual((result, partner_vscode), self.configure_from(result, pair, project, serials))

    def test_regenerating_replaces_an_old_folder_name(self):
        (self.root / ".cyignore").write_text("flexsensor/\n")
        self.workspace["folders"].append({"name": "glove", "path": (self.root / "flexsensor").as_posix()})
        result, _ = self.configure("glove", "flexsensor", ("591215224", "591215250"))
        self.assertEqual([f["name"] for f in result["folders"]].count("flexsensor"), 1)
        self.assertNotIn("glove", [f["name"] for f in result["folders"]])

    def configure_from(self, workspace, pair, project, serials):
        return dual.configure(workspace, self.root, self.root / project, *serials, pair)


if __name__ == "__main__":
    unittest.main()
