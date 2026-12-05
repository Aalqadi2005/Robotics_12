import json
from pathlib import Path
import tempfile
import unittest

from run_batch import run_case


class BatchRunnerTests(unittest.TestCase):
    def attempt(self, script, timeout=3):
        with tempfile.TemporaryDirectory() as tmp:
            project = Path(tmp)
            (project / "run_autonomous.sh").write_text(script)
            folder = project / "01-S1"
            outcome = run_case(project, folder, "S1", timeout)
            self.assertEqual(outcome, json.loads((folder / "outcome.json").read_text()))
            self.assertIn("gui:=false rviz:=false scenario:=S1", (folder / "command.txt").read_text())
            self.assertTrue((folder / "launch.log").exists())
            return outcome

    def test_completed_mission_stops_running_launcher(self):
        script = """dir="${4#output_root:=}/sample"
mkdir -p "$dir"
echo '{"status":"parked","reason":"standstill"}' > "$dir/result.json"
exec sleep 60
"""
        outcome = self.attempt(script)
        self.assertEqual(outcome["status"], "parked")
        self.assertLess(outcome["outcome_wall_s"], outcome["elapsed_wall_s"])

    def test_launch_error(self):
        self.assertEqual(self.attempt("exit 2")["status"], "launch_error")

    def test_wall_timeout(self):
        self.assertEqual(self.attempt("exec sleep 60", timeout=1)["status"], "timeout")
