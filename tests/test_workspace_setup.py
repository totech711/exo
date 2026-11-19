import importlib.util
import json
from pathlib import Path
import tempfile
import unittest

ROOT = Path(__file__).resolve().parents[1]
spec = importlib.util.spec_from_file_location("setup_mac", ROOT / "scripts/setup-mac.py")
setup = importlib.util.module_from_spec(spec)
spec.loader.exec_module(setup)


class WorkspaceSetupTests(unittest.TestCase):
    def test_numeric_version_order(self):
        self.assertGreater(setup.version_key('/tools_3.10/make/start.mk'),
                           setup.version_key('/tools_3.9/make/start.mk'))
        self.assertGreater(setup.version_key('/JLink_V994a/JLinkGDBServerCLExe'),
                           setup.version_key('/JLink_V994/JLinkGDBServerCLExe'))

    def test_missing_tool_and_explicit_override(self):
        with tempfile.TemporaryDirectory() as directory:
            old = Path(directory) / 'tools_3.9/tool'
            new = Path(directory) / 'tools_3.10/tool'
            for path in (old, new):
                path.parent.mkdir()
                path.touch()
                path.chmod(0o755)
            self.assertEqual(setup.choose('test', [old, new]), new)
            self.assertEqual(setup.choose('test', [old, new], str(old)), old)
            with self.assertRaises(ValueError):
                setup.choose('missing', [], str(Path(directory) / 'absent'))

    def test_fresh_workspace_and_backup(self):
        with tempfile.TemporaryDirectory(prefix='exo setup with spaces ') as directory:
            root = Path(directory)
            (root / 'scripts').mkdir()
            (root / 'scripts/workspace-template.json').write_bytes(
                (ROOT / 'scripts/workspace-template.json').read_bytes())
            paths = {
                '@TOOLS@': 'C:/Infineon Tools/ModusToolbox/tools_3.9',
                '@COMPILER@': 'C:/ARM Toolchain/gcc/bin',
                '@GCCROOT@': 'C:/ARM Toolchain/gcc',
                '@GDB@': 'C:/ARM Toolchain/gcc/bin/arm-none-eabi-gdb.exe',
                '@JLINK@': 'C:/Program Files/SEGGER/JLink/JLinkGDBServerCL.exe',
                '@MAKE@': 'C:/Infineon Tools/ModusToolbox/tools_3.9/modus-shell/bin/make.exe',
                '@BASH@': 'C:/Infineon Tools/ModusToolbox/tools_3.9/modus-shell/bin/bash.exe',
            }
            destination, workspace = setup.generate(root, paths)
            self.assertFalse((root / '.vscode').exists())
            tasks = {task['label']: task for task in workspace['tasks']['tasks']}
            launches = workspace['launch']['configurations']
            self.assertEqual(len(launches), 2)
            for project in ('robot', 'glove'):
                with self.subTest(project=project):
                    launch = next(l for l in launches if l['name'] == f'Exo: Launch {project} (JLink)')
                    self.assertEqual(launch['gdbPath'], paths['@GDB@'])
                    self.assertEqual(launch['serverpath'], paths['@JLINK@'])
                    self.assertEqual(launch['armToolchainPath'], paths['@COMPILER@'])
                    self.assertTrue(launch['executable'].endswith(f'/{project}/build/last_config/{project}.elf'))
                    self.assertIn(f'build/last_config/{project}.hex', launch['preLaunchCommands'][0])
                    build = tasks[launch['preLaunchTask']]
                    self.assertEqual(build['label'], f'Exo: Build {project}')
                    self.assertEqual(build['options']['cwd'], '${workspaceFolder:exo}/' + project)
                    self.assertEqual(build['options']['env']['EXO_TOOLS'], paths['@TOOLS@'])
                    self.assertEqual(build['options']['env']['EXO_GCCROOT'], paths['@GCCROOT@'])
                    self.assertIn('"CY_TOOLS_PATHS=$EXO_TOOLS"', build['args'][2])
                    # The APPNAME in each Makefile must match the launch's .elf name.
                    makefile = (ROOT / project / 'Makefile').read_text()
                    self.assertIn(f'\nAPPNAME={project}\n', makefile)
            self.assertEqual([t['options']['cwd'] for t in setup.library_tasks(workspace)],
                             ['${workspaceFolder:exo}/robot', '${workspaceFolder:exo}/glove'])
            original = destination.read_bytes()
            setup.generate(root, paths)
            self.assertEqual(destination.read_bytes(), original)
            backups = list(root.glob('*.bak'))
            self.assertEqual(len(backups), 1)
            self.assertEqual(backups[0].read_bytes(), original)
            self.assertEqual(json.loads(original), workspace)


if __name__ == '__main__':
    unittest.main()
