#!/usr/bin/env python3

from __future__ import annotations

import csv
import math
import sys
import tempfile
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))

import swing_tuner as tuner


def telemetry_line(
    time_ms: int,
    mode: str,
    *,
    arm: float = 0.0,
    pendulum: float = -math.pi,
    arm_rate: float = 0.0,
    pendulum_rate: float = 0.0,
    torque: float = 0.0,
    fault: str = "-",
    settings: tuner.SwingSettings | None = None,
) -> str:
    selected = settings or tuner.SwingSettings(1.0, 0.03, 0.18, 0.16, 0.45)
    fields = [
        "@T", str(time_ms), mode, str(arm), str(pendulum), str(arm_rate),
        str(pendulum_rate), str(torque), "1", "1", "OK", "1", "8192", "118",
        "0", "0", "-0.07", "1.6", "-0.0692", "0.09", "0", "2100", "2900",
        "1", "0", "1", "1", *(str(value) for value in selected.values()),
        "0.01", "0.03", fault,
    ]
    assert len(fields) == len(tuner.CSV_FIELDS)
    return ",".join(fields)


class TelemetryTests(unittest.TestCase):
    def test_parse_matches_dashboard_schema(self) -> None:
        sample = tuner.Telemetry.from_line(
            telemetry_line(40, "SWING_UP", arm=0.2, arm_rate=3.5)
        )
        self.assertEqual(sample.time_ms, 40)
        self.assertEqual(sample.mode, "SWING_UP")
        self.assertAlmostEqual(sample.arm_rad, 0.2)
        self.assertAlmostEqual(sample.arm_rate_rad_s, 3.5)
        self.assertEqual(sample.settings, tuner.SwingSettings(1.0, 0.03, 0.18, 0.16, 0.45))

    def test_read_browser_compatible_csv(self) -> None:
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "trial.csv"
            path.write_text(
                tuner.CSV_HEADER + "\n" + telemetry_line(100, "DISARMED") + "\n",
                encoding="utf-8",
            )
            samples = tuner.read_csv(path)
        self.assertEqual(len(samples), 1)
        self.assertEqual(samples[0].mode, "DISARMED")

    def test_restore_reference_parser_requires_an_error(self) -> None:
        parser = tuner.build_parser()
        args = parser.parse_args(["restore-reference", "--arm-error", "-1.2"])
        self.assertEqual(args.handler, "restore-reference")
        self.assertAlmostEqual(args.arm_error, -1.2)


class AnalysisTests(unittest.TestCase):
    def samples(self, lines: list[str]) -> list[tuner.Telemetry]:
        return [tuner.Telemetry.from_line(line) for line in lines]

    def test_arm_overspeed_is_highest_priority_and_adds_damping(self) -> None:
        samples = self.samples([
            telemetry_line(0, "SWING_UP", arm_rate=4.0, pendulum=-1.0),
            telemetry_line(10, "SWING_UP", arm_rate=9.0, pendulum=-0.2),
            telemetry_line(20, "FAULT", arm_rate=9.0, pendulum=-0.2, fault="arm overspeed"),
        ])
        summary = tuner.summarize(samples)
        self.assertEqual(summary.outcome, "arm_overspeed")
        self.assertIsNotNone(summary.recommendation.settings)
        self.assertAlmostEqual(summary.recommendation.settings.arm_damping, 0.045)
        self.assertAlmostEqual(summary.recommendation.settings.energy_gain, 1.0)

    def test_fast_upright_crossing_reduces_energy(self) -> None:
        samples = self.samples([
            telemetry_line(0, "SWING_UP", pendulum=-0.5, pendulum_rate=4.0),
            telemetry_line(10, "SWING_UP", pendulum=-0.05, pendulum_rate=3.0),
            telemetry_line(20, "FAULT", pendulum=0.3, pendulum_rate=2.0, fault="swing-up tuning time limit reached"),
        ])
        summary = tuner.summarize(samples)
        self.assertEqual(summary.outcome, "missed_catch_fast")
        self.assertAlmostEqual(summary.recommendation.settings.energy_gain, 0.9)

    def test_stable_balance_keeps_settings(self) -> None:
        samples = self.samples([
            telemetry_line(0, "SWING_UP", pendulum=-0.2, pendulum_rate=1.0),
            telemetry_line(10, "BALANCE", pendulum=-0.05, pendulum_rate=0.5),
            telemetry_line(1000, "BALANCE", pendulum=0.01, pendulum_rate=0.1),
            telemetry_line(2000, "FAULT", pendulum=0.01, fault="swing-up tuning time limit reached"),
        ])
        summary = tuner.summarize(samples)
        self.assertEqual(summary.outcome, "stable_balance")
        self.assertIsNone(summary.recommendation.settings)

    def test_insufficient_energy_with_arm_speed_pressure_does_not_add_energy(self) -> None:
        samples = self.samples([
            telemetry_line(0, "SWING_UP", arm_rate=6.4, pendulum=-1.5, torque=0.1),
            telemetry_line(10, "FAULT", arm_rate=6.4, pendulum=-1.2, fault="swing-up tuning time limit reached"),
        ])
        summary = tuner.summarize(samples)
        self.assertEqual(summary.outcome, "insufficient_energy")
        self.assertGreater(summary.recommendation.settings.arm_damping, 0.03)
        self.assertAlmostEqual(summary.recommendation.settings.energy_gain, 1.0)

    def test_braking_arm_speed_peak_allows_small_energy_step(self) -> None:
        samples = self.samples([
            telemetry_line(0, "SWING_UP", arm_rate=-7.2, torque=0.10,
                           pendulum=-1.8),
            telemetry_line(10, "FAULT", arm_rate=-6.0, torque=0.10,
                           pendulum=-1.7, fault="swing-up tuning time limit reached"),
        ])
        summary = tuner.summarize(samples)
        self.assertEqual(summary.outcome, "insufficient_energy")
        self.assertAlmostEqual(summary.peak_accelerating_arm_speed_rad_s, 0.0)
        self.assertAlmostEqual(summary.recommendation.settings.arm_damping, 0.03)
        self.assertAlmostEqual(summary.recommendation.settings.energy_gain, 1.05)

    def test_stalled_start_increases_only_kick(self) -> None:
        samples = self.samples([
            telemetry_line(0, "SWING_UP", pendulum=-math.pi, pendulum_rate=0.0),
            telemetry_line(200, "SWING_UP", pendulum=-3.10, pendulum_rate=0.2),
            telemetry_line(1000, "FAULT", pendulum=-3.05, pendulum_rate=0.1,
                           fault="swing-up tuning time limit reached"),
        ])
        summary = tuner.summarize(samples)
        self.assertEqual(summary.outcome, "stalled_start")
        self.assertAlmostEqual(summary.recommendation.settings.startup_kick_nm, 0.17)
        self.assertAlmostEqual(summary.recommendation.settings.energy_gain, 1.0)


class SafetyGateTests(unittest.TestCase):
    def test_quiet_hanging_requires_low_rates_and_downward_pendulum(self) -> None:
        quiet = tuner.Telemetry.from_line(
            telemetry_line(0, "DISARMED", pendulum=-math.pi,
                           arm_rate=0.05, pendulum_rate=0.20)
        )
        moving = tuner.Telemetry.from_line(
            telemetry_line(10, "DISARMED", pendulum=-math.pi,
                           arm_rate=0.05, pendulum_rate=0.26)
        )
        off_down = tuner.Telemetry.from_line(
            telemetry_line(20, "DISARMED", pendulum=-2.9,
                           arm_rate=0.05, pendulum_rate=0.20)
        )
        self.assertTrue(tuner.is_quiet_hanging(quiet))
        self.assertFalse(tuner.is_quiet_hanging(moving))
        self.assertFalse(tuner.is_quiet_hanging(off_down))

    def test_trial_requires_valid_zero(self) -> None:
        values = next(csv.reader([telemetry_line(0, "DISARMED")]))
        values[11] = "0"
        sample = tuner.Telemetry.from_values(values)
        with self.assertRaisesRegex(tuner.TunerError, "saved zero is invalid"):
            tuner.validate_trial_ready(sample)

    def test_settings_match_firmware_bounds(self) -> None:
        tuner.SwingSettings(20.0, 1.0, 1.0, 0.30, 0.45).validate()
        with self.assertRaises(tuner.TunerError):
            tuner.SwingSettings(1.0, -0.01, 0.18, 0.16, 0.45).validate()

    def test_arm_speed_abort_preserves_braking_headroom(self) -> None:
        self.assertTrue(tuner.should_abort_for_arm_speed(6.6, 0.10, 6.5, 7.5))
        self.assertFalse(tuner.should_abort_for_arm_speed(6.6, -0.10, 6.5, 7.5))
        self.assertTrue(tuner.should_abort_for_arm_speed(7.5, -0.10, 6.5, 7.5))


if __name__ == "__main__":
    unittest.main()
