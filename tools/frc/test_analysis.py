"""Exercise the CLI with small real WPILOG records and no robot dependencies."""

import io
import json
import lzma
import struct
import tempfile
import unittest
from contextlib import redirect_stderr, redirect_stdout
from pathlib import Path

import frc


class AnalysisTest(unittest.TestCase):
    def setUp(self):
        directory = tempfile.TemporaryDirectory()
        self.addCleanup(directory.cleanup)
        self.path = Path(directory.name) / "run.wpilog"

    def log(self, entries, samples):
        def string(text):
            return struct.pack("<I", len(text)) + text.encode("ascii")

        def record(entry, time, payload):
            # One-byte entry and length, four-byte timestamp in microseconds.
            return struct.pack("<BBBI", 0x30, entry, len(payload), round(time * 1e6)) + payload

        data = bytearray(b"WPILOG" + struct.pack("<HI", 0x0100, 0))
        for index, (name, kind) in enumerate(entries, 1):
            start = struct.pack("<BI", 0, index) + string(name) + string(kind) + string("")
            data.extend(record(0, 0, start))
        for time, entry, value in samples:
            fmt = {"boolean": "<?", "double": "<d"}[entries[entry - 1][1]]
            data.extend(record(entry, time, struct.pack(fmt, value)))
        self.path.write_bytes(data)

    def cli(self, command, *args, status=0):
        out, err = io.StringIO(), io.StringIO()
        with redirect_stdout(out), redirect_stderr(err):
            code = frc.main([command, str(self.path), *args])
        self.assertEqual(code, status, err.getvalue() + out.getvalue())
        return json.loads((err if code == 2 else out).getvalue())

    def test_event_uses_prior_state_and_sorts_samples(self):
        self.log([("button[0]", "boolean")], [(1, 1, False), (4, 1, False), (3, 1, True)])
        result = self.cli("events", "--signal", "button[0]", "--start", "2")
        self.assertEqual([e["time"] for e in result["events"]], [3, 4])
        self.cli("events", "--signal", "missing", status=2)

    def test_reads_compressed_logs_and_the_intact_part_of_a_cut_one(self):
        # Varied values, so the cut stream still decompresses to whole records before the cut.
        samples = [(i / 50, 1, ((i * 7919) % 10007) / 10007) for i in range(20000)]
        self.log([("speed", "double")], samples)
        plain, self.path = self.path, self.path.with_suffix(".wpilogxz")
        data = lzma.compress(plain.read_bytes())
        self.path.write_bytes(data)
        whole = self.cli("log", "--signal", "speed", "--stats")
        self.assertTrue(whole["complete"])
        self.assertEqual(whole["statistics"][0]["window_samples"], len(samples))

        self.path.write_bytes(data[:len(data) // 2])
        self.cli("log", "--signal", "speed", "--stats", status=2)
        cut = self.cli("log", "--signal", "speed", "--stats", "--allow-truncated")
        self.assertFalse(cut["complete"])
        self.assertGreater(cut["statistics"][0]["window_samples"], 0)

    def test_cycles_preserve_unpaired_restarted_and_incomplete_attempts(self):
        self.log([("start", "boolean"), ("done", "boolean")],
                 [(0, 1, False), (0, 2, False), (1, 2, True), (2, 2, False),
                  (3, 1, True), (4, 1, False), (5, 1, True), (7, 2, True),
                  (8, 1, False), (9, 1, True)])
        result = self.cli("cycles", "--attempt", "start", "--success", "done")
        self.assertEqual(result["attempts"], 3)
        self.assertEqual(result["median_s"], 2)
        self.assertEqual([r["status"] for r in result["outcomes"]],
                         ["unpaired_success", "restarted", "completed", "incomplete"])

    def test_simultaneous_markers_are_ambiguous(self):
        self.log([("a", "boolean"), ("b", "boolean")],
                 [(0, 1, False), (0, 2, False), (1, 2, True), (1, 1, True)])
        self.cli("cycles", "--attempt", "a", "--success", "b", status=2)

    def test_negative_step_with_overshoot_and_dwell(self):
        self.log([("x", "double")], [(0, 1, 5), (1, 1, 2), (1.1, 1, -1),
                                     (1.2, 1, 0.05), (1.3, 1, 0)])
        args = ("--signal", "x", "--start", "1", "--end", "2", "--target", "0", "--tolerance", ".1")
        result = self.cli("response", *args, "--dwell", ".1")
        self.assertEqual(result["overshoot"], 1)
        self.assertEqual(result["settling_s"], .2)
        self.assertIsNone(self.cli("response", *args, "--dwell", ".2")["settling_s"])

    def test_replay_uses_both_updates_and_carried_mismatch(self):
        self.log([("/RealOutputs/x", "double"), ("/ReplayOutputs/x", "double")],
                 [(1, 1, 2), (1, 2, 2), (2, 2, 2.05), (4, 1, 3), (4, 2, 3)])
        result = self.cli("replay", "--signal", "x", status=1)
        item = result["comparisons"]["/RealOutputs/x"]
        self.assertEqual(item["differences"], 1)
        self.assertEqual(item["first_difference"]["time"], 2)
        self.cli("replay", "--signal", "x", "--start", "3", status=1)
        self.cli("replay", "--signal", "x", "--tolerance", ".1")

    def test_bad_evidence_rejected(self):
        names = [("/RealOutputs/x", "double"), ("/ReplayOutputs/x", "double")]
        for entries, samples in (
            (names, [(1, 1, 0)]),
            (names + names[:1], [(1, 1, 0), (1, 2, 0)]),
            (names, [(1, 1, float("nan")), (1, 2, 0)]),
        ):
            self.log(entries, samples)
            self.cli("replay", "--signal", "x", status=2)

    def test_can_addresses_distinguish_bus_and_device_namespace(self):
        motor = dict(name="left", namespace="ctre-talonfx", bus="canivore", id=1)
        devices = [motor, dict(motor, name="right", bus="CAN_S0"),
                   dict(motor, name="encoder", namespace="ctre-cancoder")]
        self.path.write_text(json.dumps({"can_devices": devices}))
        self.cli("hardware")
        devices.extend([dict(motor, name="other"), dict(motor, name="rev", namespace="rev-spark", id=0)])
        self.path.write_text(json.dumps({"can_devices": devices}))
        self.assertEqual(len(self.cli("hardware", status=1)["issues"]), 2)


if __name__ == "__main__":
    unittest.main()
