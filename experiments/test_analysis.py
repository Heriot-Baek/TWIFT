"""Offline checks using temporary fixtures only. No files enter experiments/raw."""

import csv
import json
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest

if __package__:
    from . import analyze
else:
    import analyze


class AnalysisTests(unittest.TestCase):
    def setUp(self):
        directory = tempfile.TemporaryDirectory()
        self.addCleanup(directory.cleanup)
        self.root = Path(directory.name)
        (self.root / "raw").mkdir()

    def run_fixture(self, name="example", task="pads", state="running", changes=None, **options):
        directory = self.root / "raw" / name
        directory.mkdir()
        meta = dict(trial_id=name, status="completed", mode="tsf" if task == "pads" else "mujoco",
                    task=task, contact_calibrated=True, demo=False, dropped_rows=0,
                    controller_sha256="a"*64, divisor=3, adc_n_per_count=.1, rows=13)
        meta.update(options)
        (directory / "metadata.json").write_text(json.dumps(meta), encoding="utf-8")
        rows = []
        loads = [0, 0, -.1, 0, .5, 1.2, 1, 1, 1, .7, .1, 0, 0]
        for t, load in enumerate(loads):
            target = int(2 <= t <= 7)
            rows.append(dict(
                elapsed_ms=t*20, uno_ms=(2**32-80+t*20) % 2**32,
                thumb_target_n=target, thumb_measured_n=load, thumb_adc=round(10+10*load),
                thumb_pwm=255 if target else 205, thumb_saturated=int(t == 5),
                thumb_source_n=None if t == 6 else (5 if t == 5 else 3*target),
                forefinger_source_n=0, forefinger_target_n=0, forefinger_measured_n=0,
                forefinger_adc=10, forefinger_saturated=0, forefinger_pwm=205,
                sim_time_s=t*.02 if task != "pads" else None,
                cup_height_m=t*.01 if task == "cups" else None,
                outcome=("" if task == "pads" else "running" if t < 8 else state),
            ))
        if changes:
            changes(rows)
        with (directory / "samples.csv").open("w", newline="", encoding="utf-8") as stream:
            writer = csv.DictWriter(stream, fieldnames=rows[0].keys())
            writer.writeheader()
            writer.writerows(rows)

    def read(self, name):
        with (self.root / "results" / (name + ".csv")).open(encoding="utf-8") as stream:
            return list(csv.DictReader(stream))

    def test_signed_error_no_idle_dilution_and_uno_rollover(self):
        self.run_fixture()
        self.assertEqual(analyze.analyze(self.root, figures=False), (1, 1, 1))
        first, second = self.read("per_trial")
        self.assertEqual(first["active_samples"], "6")
        self.assertAlmostEqual(float(first["mae_n"]), 2.8/6)
        self.assertAlmostEqual(float(first["rmse_n"]), (2.5/6)**.5)
        self.assertEqual(float(first["peak_tracking_excess_n"]), .2)
        self.assertEqual(float(first["saturation_pct"]), 20)
        self.assertEqual(float(first["onset_delay_ms"]), 40)
        self.assertEqual(float(first["release_delay_ms"]), 40)
        self.assertEqual(second["tracking_exclusion"], "no_active_target")
        self.assertEqual(second["mae_n"], "")

    def test_real_logger_schema_deadband_and_reference_consistency(self):
        from firmware.trial_log import TrialLog

        channels = {finger: dict(pin=1 - i, enabled=True, source=i, units_per_newton=1, limit_adc=100)
                    for i, finger in enumerate(analyze.FINGERS)}
        unit = 3 * 9.80665 / 800
        trial = TrialLog(mode="mujoco", task="cups", divisor=3, baselines=[11, 12],
                         contacts=[270, 250], channels=channels, adc_scale=unit,
                         calibrated=True, tsf_zero=None, tsf_noise=None, root=self.root / "raw")
        try:
            for i in range(10):
                stamp = trial.start + i * .02
                targets = (14, 16) if i >= 2 else (0, 0)
                trial.submit(stamp, 100 + 20 * i, (11, 16), targets, (205, 280),
                             ((stamp, 1), (stamp, 0)), (270, 250), (.02 * i, 0, "running"))
        finally:
            trial.finish()
            trial.thread.join(timeout=3)
        self.assertFalse(trial.thread.is_alive())
        self.assertEqual(analyze.analyze(self.root, figures=False), (1, 1, 1))
        thumb, forefinger = self.read("per_trial")
        self.assertEqual(thumb["active_samples"], "8")
        self.assertEqual(float(thumb["mae_n"]), 0)
        self.assertEqual(forefinger["tracking_exclusion"], "no_active_target")
        metadata = trial.directory / "metadata.json"
        meta = json.loads(metadata.read_text())
        meta["baseline_adc"][1] += 1
        metadata.write_text(json.dumps(meta))
        self.assertEqual(analyze.analyze(self.root, figures=False), (1, 0, 0))
        self.assertIn("inconsistent_thumb", self.read("attempts")[0]["exclusion"])

    def test_missed_onset_and_unknown_saturation(self):
        def no_response(rows):
            for row in rows:
                row.update(thumb_adc=10, thumb_measured_n=0, thumb_source_n=None)
        self.run_fixture(changes=no_response)
        analyze.analyze(self.root, figures=False)
        first = self.read("per_trial")[0]
        self.assertEqual(first["onset_eligible"], "1")
        self.assertEqual(first["onset_detected"], "0")
        self.assertEqual(first["onset_delay_ms"], "")
        self.assertEqual(first["release_eligible"], "0")
        self.assertEqual(first["saturation_pct"], "")
        self.assertEqual(float(first["mae_n"]), 1.)

    def test_inactive_finger_settling_and_trial_weighting(self):
        def phases(lengths, amplitude, other="thumb"):
            def change(rows):
                template = rows[0]
                rows.clear()
                for length in lengths:
                    for i in range(length):
                        t = len(rows) * 20
                        # One idle sample between phases resets the 300 ms timer.
                        load = .9 if i < 15 else (-1)**i * amplitude
                        inactive = "forefinger" if other == "thumb" else "thumb"
                        row = dict(template, elapsed_ms=t, uno_ms=100+t)
                        row[f"{other}_target_n"] = .4
                        row[f"{other}_source_n"] = 1.2
                        row[f"{inactive}_measured_n"] = load
                        row[f"{inactive}_adc"] = round(10+10*load)
                        rows.append(row)
                    t = len(rows) * 20
                    rows.append(dict(template, elapsed_ms=t, uno_ms=100+t))
            return change

        self.run_fixture("a", changes=phases([17, 18], .2), rows=37)
        self.run_fixture("b", changes=phases([25], .6), rows=26)
        self.run_fixture("c", changes=phases([19], .1), rows=20)
        self.run_fixture("d", changes=phases([20], 0, other="forefinger"), rows=21)
        self.run_fixture("e", "cups", changes=phases([25], .4), rows=26)
        self.assertEqual(analyze.analyze(self.root, figures=False), (5, 5, 5))
        thumb, first, _, second, _, short, silent, _, _, sim = self.read("per_trial")
        self.assertEqual(first["tracking_exclusion"], "no_active_target")
        self.assertEqual(first["mae_n"], "")
        self.assertEqual(first["inactive_samples"], "5")
        self.assertEqual(float(first["inactive_abs_n"]), .2)
        self.assertEqual(second["inactive_samples"], "10")
        self.assertEqual(float(second["inactive_abs_n"]), .6)
        self.assertEqual(short["inactive_samples"], "4")
        self.assertEqual(short["inactive_abs_n"], "")
        self.assertEqual(short["inactive_exclusion"], "too_few_inactive_samples")
        self.assertEqual(thumb["inactive_exclusion"], "no_opposite_only_phase")
        self.assertEqual(float(silent["inactive_abs_n"]), 0)
        self.assertEqual(sim["inactive_abs_n"], "")
        self.assertEqual(sim["inactive_exclusion"], "not_applicable")
        group = next(r for r in self.read("summary") if r["mode"] == "tsf" and r["finger"] == "forefinger")
        self.assertEqual(group["n_inactive_abs_n"], "2")
        self.assertEqual(group["tracking_trials"], "1")
        self.assertEqual(float(group["mean_inactive_abs_n"]), .4)
        self.assertAlmostEqual(float(group["sd_inactive_abs_n"]), .08**.5)

    def test_inclusive_id_range_and_failure_preserves_tables(self):
        for name in ("a", "b", "c", "d"):
            self.run_fixture(name)
        self.assertEqual(analyze.analyze(self.root, False, first="c"), (2, 2, 2))
        self.assertEqual(analyze.analyze(self.root, False, last="a"), (1, 1, 1))
        self.assertEqual(analyze.analyze(self.root, False, first="c", last="c"), (1, 1, 1))
        cli = [sys.executable, "-B", str(Path(__file__).with_name("analyze.py")),
               "--root", str(self.root), "--no-figures"]
        subprocess.check_output([*cli, "--first", "b", "--last", "c"])
        self.assertEqual([r["trial_id"] for r in self.read("attempts")], ["b", "c"])
        tables = {p: p.read_bytes() for p in (self.root / "results").glob("*.csv")}
        for options in (["--first", "bad"], ["--last", "missing"], ["--first", "c", "--last", "b"]):
            fail = subprocess.run([*cli, *options], capture_output=True, text=True)
            self.assertEqual(fail.returncode, 2)
            self.assertIn("error:", fail.stderr)
            for path, data in tables.items():
                self.assertEqual(path.read_bytes(), data)

    def test_attempt_denominator_and_grouping(self):
        def idle(rows):
            for row in rows:
                row.update(thumb_target_n=0, thumb_source_n=0, thumb_saturated=0)
        self.run_fixture("a", "cups", "lifted")
        self.run_fixture("b", "cups", "crushed")
        self.run_fixture("c", "cups", "dropped", idle)
        self.run_fixture("d", "cups", "running", idle)
        self.run_fixture("e", "cups", "lifted", divisor=4)
        self.run_fixture("f", "cups", "lifted", controller_sha256="b"*64)
        self.run_fixture("g", "jenga", "extracted")
        self.run_fixture("h")
        analyze.analyze(self.root, figures=False)
        self.assertEqual(len(self.read("attempts")), 8)
        groups = [r for r in self.read("summary") if r["finger"] == "thumb"]
        self.assertEqual(len(groups), 5)
        main = next(r for r in groups if r["attempts"] == "4")
        self.assertEqual(float(main["success_pct"]), 25)
        self.assertEqual(main["tracking_trials"], "2")
        self.assertEqual(main["n_rmse_n"], "2")
        self.assertEqual(float(main["sd_rmse_n"]), 0)
        self.assertEqual(main["incomplete"], "1")
        self.assertEqual(main["crushed"], "1")
        self.assertEqual(main["dropped"], "1")
        pads = next(r for r in groups if r["mode"] == "tsf")
        self.assertEqual(pads["success_pct"], "")

    def test_exclusions_and_no_figures(self):
        self.run_fixture("demo", demo=True)
        self.run_fixture("interrupted", status="interrupted")
        self.run_fixture("not_calibrated", contact_calibrated=False)
        self.run_fixture("dropped_rows", dropped_rows=1)
        self.run_fixture("invalid_thumb_adc", changes=lambda rows: rows[3].update(thumb_adc=0))
        self.run_fixture("invalid_thumb_pwm", changes=lambda rows: rows[3].update(thumb_pwm=412))
        self.run_fixture("invalid_thumb_measured_n", changes=lambda rows: rows[2].update(thumb_measured_n="nan"))
        self.run_fixture("row_count_mismatch", rows=99)
        self.run_fixture("uno_gap", changes=lambda rows: rows[-1].update(uno_ms=180, elapsed_ms=260))
        self.run_fixture("simulation_reset", "cups", changes=lambda rows: rows[-1].update(sim_time_s=0))
        self.run_fixture("multiple_attempts", "cups", "lifted", lambda rows: rows[-1].update(outcome="running"))
        self.run_fixture("missing_or_preexisting_task", "cups", "lifted",
                         lambda rows: rows[0].update(outcome="lifted"))
        self.assertEqual(analyze.analyze(self.root), (12, 0, 0))
        for r in self.read("attempts"):
            self.assertIn(r["trial_id"], r["exclusion"])
        self.assertFalse(self.read("summary"))
        self.assertFalse(self.read("per_trial"))
        self.assertFalse((self.root / "figures").exists())

    def test_cli_no_data_and_figure_generation(self):
        cli = [sys.executable, "-B", str(Path(__file__).with_name("analyze.py")), "--root", str(self.root)]
        output = subprocess.check_output(cli, text=True)
        self.assertIn("0 accepted runs", output)
        self.assertFalse(self.read("attempts"))
        self.assertFalse((self.root / "figures").exists())
        self.run_fixture("fixture", "cups", "dropped")
        output = subprocess.check_output(cli, text=True)
        self.assertIn("1 accepted runs", output)
        for suffix, magic in (("pdf", b"%PDF"), ("png", b"\x89PNG")):
            data = (self.root / "figures" / f"tracking_fixture.{suffix}").read_bytes()
            self.assertTrue(data.startswith(magic))


if __name__ == "__main__":
    unittest.main()
