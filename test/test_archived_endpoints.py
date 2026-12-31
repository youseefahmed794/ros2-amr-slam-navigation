"""Offline regression tests for the frozen endpoint evidence audit."""

import copy
import importlib.util
import json
from pathlib import Path
import shutil
import subprocess
import sys
import tempfile
import unittest


ROOT = Path(__file__).resolve().parents[1]
SCRIPT = ROOT / "scripts/audit_archived_endpoints.py"
SPEC = importlib.util.spec_from_file_location("endpoint_audit", SCRIPT)
AUDIT = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(AUDIT)


def load():
    return (json.loads((AUDIT.ARCHIVE / "SUMMARY.json").read_text()),
            {case: json.loads((AUDIT.ARCHIVE / (case + ".json")).read_text())
             for case in AUDIT.CASES})


class ArchivedEndpoints(unittest.TestCase):
    def test_exact_archive(self):
        raw = AUDIT.audit_archive(AUDIT.ARCHIVE)
        self.assertEqual(raw["archived_case_count"], 3)
        self.assertEqual([round(r["recomputed_position_error_m"], 5)
                          for r in raw["cases"]], [0.19388, 0.18854, 0.19172])
        self.assertEqual([round(r["recomputed_yaw_error_rad"], 5)
                          for r in raw["cases"]], [0.00071, 0.08117, 0.14610])

    def test_cli_repeat_and_no_writes(self):
        before = {p.name: p.read_bytes() for p in AUDIT.ARCHIVE.iterdir() if p.is_file()}
        one = subprocess.check_output([sys.executable, "-B", str(SCRIPT)])
        two = subprocess.check_output([sys.executable, "-B", str(SCRIPT)])
        self.assertEqual(one, two)
        self.assertEqual(json.loads(one)["archived_case_count"], 3)
        after = {p.name: p.read_bytes() for p in AUDIT.ARCHIVE.iterdir() if p.is_file()}
        self.assertEqual(before, after)

    def test_cli_refuses_changed_archive(self):
        with tempfile.TemporaryDirectory() as tmp:
            destination = Path(tmp) / "archive"
            shutil.copytree(AUDIT.ARCHIVE, destination)
            target = destination / "straight.json"
            target.write_bytes(target.read_bytes() + b" ")
            err = subprocess.run([sys.executable, "-B", str(SCRIPT), "--archive-dir",
                                  str(destination)], capture_output=True, text=True)
            self.assertNotEqual(err.returncode, 0)
            self.assertIn("archive SHA-256 mismatch: straight.json", err.stderr)
            self.assertEqual(err.stdout, "")

    def test_duplicate_case_rejected(self):
        summary, obs = load()
        summary["trials"][2]["case"] = "straight"
        with self.assertRaisesRegex(ValueError, "missing or duplicate case"):
            AUDIT.audit_records(summary, obs)

    def test_mismatched_summary_rejected(self):
        summary, obs = load()
        summary["trials"][0]["result"]["final_position_error_m"] = 0.0
        with self.assertRaisesRegex(ValueError, "summary/observation mismatch"):
            AUDIT.audit_records(summary, obs)

    def test_synchronized_wrong_error_rejected(self):
        summary, obs = load()
        summary["trials"][0]["result"]["final_position_error_m"] = 0.0
        obs["straight"]["navigation_result"] = copy.deepcopy(summary["trials"][0]["result"])
        with self.assertRaisesRegex(ValueError, "position arithmetic"):
            AUDIT.audit_records(summary, obs)

    def test_nonfinite_endpoint_rejected(self):
        summary, obs = load()
        summary["trials"][0]["result"]["final_ground_truth"][0] = float("inf")
        obs["straight"]["navigation_result"] = copy.deepcopy(summary["trials"][0]["result"])
        with self.assertRaisesRegex(ValueError, "final truth"):
            AUDIT.audit_records(summary, obs)

    def test_missing_readiness_rejected(self):
        summary, obs = load()
        del obs["straight"]["readiness_checks_before_goal"]["clock_advancing"]
        with self.assertRaisesRegex(ValueError, "recorded readiness checks"):
            AUDIT.audit_records(summary, obs)

    def test_nonzero_final_value_rejected(self):
        summary, obs = load()
        summary["trials"][0]["result"]["final_truth_speed"][0] = 0.1
        obs["straight"]["navigation_result"] = copy.deepcopy(summary["trials"][0]["result"])
        with self.assertRaisesRegex(ValueError, "recorded final zero values"):
            AUDIT.audit_records(summary, obs)

    def test_duplicate_json_keys_rejected(self):
        with self.assertRaisesRegex(ValueError, "duplicate JSON key"):
            AUDIT.parse_json(b'{"a": 1, "a": 2}')


if __name__ == "__main__":
    unittest.main()
