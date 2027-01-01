"""Regression tests for build scheduling, without compiling the engine."""

import contextlib
import io
import sys
import unittest
from unittest.mock import patch

import round as workflow


class RoundTests(unittest.TestCase):
    def invoke(self, *args):
        with patch.object(sys, "argv", ["round.py", *args]), contextlib.redirect_stderr(io.StringIO()):
            workflow.main()

    def test_batch_checks_once_without_release(self):
        with patch.object(workflow, "run") as run:
            self.invoke("check", "simivo-core", "simivo-spatial", "simivo-core")
            run.assert_called_once_with("cargo", "check", "--locked", "--all-targets",
                                        "-p", "simivo-core", "-p", "simivo-spatial")

    def test_explicit_workspace(self):
        with patch.object(workflow, "run") as run:
            self.invoke("check", "--workspace", "--no-default-features")
            run.assert_called_once_with("cargo", "check", "--locked", "--all-targets",
                                        "--workspace", "--no-default-features")

    def test_invalid_batch_never_builds(self):
        with patch.object(workflow, "run") as run:
            for args in ((), ("--workspace", "simivo"), ("--release",)):
                with self.assertRaises(SystemExit):
                    self.invoke("check", *args)
            run.assert_not_called()

    def test_failure_stops_before_release(self):
        with patch.object(workflow.subprocess, "run") as process, contextlib.redirect_stdout(io.StringIO()):
            process.return_value.returncode = 17
            with self.assertRaises(SystemExit) as error:
                self.invoke("final")
            self.assertEqual(error.exception.code, 17)
            self.assertEqual(process.call_count, 1)

    def test_final_keeps_features_separate(self):
        for scenes in (False, True):
            with patch.object(workflow.Path, "is_file", return_value=scenes), \
                    patch.object(workflow, "run", return_value="simivo-core v0.1") as run:
                self.invoke("final")
                commands = [call.args for call in run.call_args_list]
                builds = [cmd for cmd in commands if cmd[:2] == ("cargo", "build")]
                self.assertEqual(len(builds), 2 if scenes else 1)
                self.assertTrue(all("--release" in cmd for cmd in builds))
                self.assertIn("simivo-city", builds[-1])
                self.assertNotIn("simivo-scenes", builds[-1])
                if scenes:
                    self.assertIn("simivo-scenes", builds[0])
                    self.assertIn("simivo-playground", builds[0])
                    self.assertNotIn("simivo-city", builds[0])
                before = commands[:commands.index(builds[0])]
                self.assertTrue(any("--include-ignored" in cmd for cmd in before))
                self.assertTrue(any("--doc" in cmd for cmd in before))

    def test_gpu_leak_stops_release(self):
        with patch.object(workflow.Path, "is_file", return_value=True), \
                patch.object(workflow, "run", return_value="wgpu v31.0") as run:
            with self.assertRaisesRegex(SystemExit, "wgpu"):
                self.invoke("final")
            self.assertFalse(any("--release" in c.args for c in run.call_args_list))


if __name__ == "__main__":
    unittest.main()
