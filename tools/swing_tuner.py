#!/usr/bin/env python3
"""Direct, guarded swing-up trial capture and analysis.

This tool speaks the same USB serial protocol as the browser dashboard.  It is
dependency-free on POSIX systems, writes telemetry to CSV as it arrives, and
can apply one bounded set of runtime swing settings before one guarded trial.
It can save or reconstruct a verified reference, but never silently changes a
reference, clears ODrive faults, flashes firmware, or runs an open-ended
parameter search.
"""

from __future__ import annotations

import argparse
import csv
import glob
import json
import math
import os
import select
import signal
import sys
import time
from dataclasses import asdict, dataclass
from datetime import datetime, timezone
from pathlib import Path
from typing import Iterator, TextIO

try:
    import termios
    import tty
except ImportError:  # Serial capture is POSIX-only; CSV analysis is portable.
    termios = None  # type: ignore[assignment]
    tty = None  # type: ignore[assignment]


BAUD_RATE = 115200
DEADMAN_PERIOD_S = 0.150
FIRMWARE_ARM_SPEED_LIMIT_RAD_S = 1.5 * 2.0 * math.pi
DEFAULT_SOFT_ARM_SPEED_LIMIT_RAD_S = 6.5
DEFAULT_BRAKING_ARM_SPEED_LIMIT_RAD_S = 7.5
DEFAULT_TOTAL_TIMEOUT_S = 60.0
MAX_REFERENCE_RESTORE_ERROR_RAD = 2.4
ZERO_EXPECTED_COUNT_TOLERANCE = 24
PRETRIAL_SETTLE_TIMEOUT_S = 15.0
PRETRIAL_SETTLE_DWELL_S = 0.75
ACTIVE_MODES = {"CENTERING", "SETTLING", "SWING_UP", "PIVOT_SWEEP", "BALANCE"}
CSV_HEADER = (
    "record,time_ms,mode,arm_rad,pendulum_rad,arm_rate_rad_s,"
    "pendulum_rate_rad_s,torque_nm,browser_deadman_held,odrive_online,"
    "encoder_status,zero_valid,encoder_count,agc,parity_errors,"
    "protocol_errors,k_arm,k_pendulum,k_arm_rate,k_pendulum_rate,"
    "odrive_errors,loop_us,max_loop_us,mechanism_setup_complete,"
    "automatic_swing_up_enabled,swing_tuning_enabled,guarded_swing_trial,"
    "swing_energy_gain,swing_arm_damping,swing_arm_centering,"
    "swing_startup_kick_nm,swing_torque_limit_nm,"
    "settling_arm_rate_rad_s,settling_pendulum_rate_rad_s,fault"
)
CSV_FIELDS = CSV_HEADER.split(",")


class TunerError(RuntimeError):
    """A safe, user-actionable tool failure."""


@dataclass(frozen=True)
class SwingSettings:
    energy_gain: float
    arm_damping: float
    arm_centering: float
    startup_kick_nm: float
    torque_limit_nm: float

    LIMITS = (20.0, 1.0, 1.0, 0.30, 0.45)

    def values(self) -> tuple[float, float, float, float, float]:
        return (
            self.energy_gain,
            self.arm_damping,
            self.arm_centering,
            self.startup_kick_nm,
            self.torque_limit_nm,
        )

    def validate(self) -> None:
        names = ("energy", "damping", "centering", "kick", "torque limit")
        for name, value, maximum in zip(names, self.values(), self.LIMITS):
            if not math.isfinite(value) or not 0.0 <= value <= maximum:
                raise TunerError(f"{name} must be finite and in [0, {maximum}]")

    def command(self) -> str:
        return "swing_settings " + " ".join(f"{value:.6g}" for value in self.values())


@dataclass(frozen=True)
class Telemetry:
    time_ms: int
    mode: str
    arm_rad: float
    pendulum_rad: float
    arm_rate_rad_s: float
    pendulum_rate_rad_s: float
    torque_nm: float
    deadman: bool
    odrive_online: bool
    encoder_status: str
    zero_valid: bool
    encoder_count: int
    odrive_errors: int
    loop_us: int
    max_loop_us: int
    mechanism_setup_complete: bool
    swing_tuning_enabled: bool
    guarded_swing_trial: bool
    settings: SwingSettings
    fault: str
    raw: str = ""

    @classmethod
    def from_values(cls, values: list[str], raw: str = "") -> "Telemetry":
        if len(values) < len(CSV_FIELDS):
            raise ValueError(
                f"telemetry has {len(values)} fields; expected {len(CSV_FIELDS)}"
            )
        if values[0] != "@T":
            raise ValueError("not a telemetry record")
        return cls(
            time_ms=int(float(values[1])),
            mode=values[2],
            arm_rad=float(values[3]),
            pendulum_rad=float(values[4]),
            arm_rate_rad_s=float(values[5]),
            pendulum_rate_rad_s=float(values[6]),
            torque_nm=float(values[7]),
            deadman=values[8] == "1",
            odrive_online=values[9] == "1",
            encoder_status=values[10],
            zero_valid=values[11] == "1",
            encoder_count=int(float(values[12])),
            odrive_errors=int(float(values[20])),
            loop_us=int(float(values[21])),
            max_loop_us=int(float(values[22])),
            mechanism_setup_complete=values[23] == "1",
            swing_tuning_enabled=values[25] == "1",
            guarded_swing_trial=values[26] == "1",
            settings=SwingSettings(*(float(value) for value in values[27:32])),
            fault=",".join(values[34:]),
            raw=raw,
        )

    @classmethod
    def from_line(cls, line: str) -> "Telemetry":
        return cls.from_values(next(csv.reader([line])), raw=line)


@dataclass(frozen=True)
class Recommendation:
    action: str
    reason: str
    settings: SwingSettings | None = None


@dataclass(frozen=True)
class TrialSummary:
    outcome: str
    fault: str
    sample_count: int
    swing_duration_s: float
    balance_duration_s: float
    peak_arm_speed_rad_s: float
    peak_accelerating_arm_speed_rad_s: float
    arm_speed_margin_rad_s: float
    peak_arm_excursion_rad: float
    closest_upright_rad: float
    closest_upright_deg: float
    approach_speed_at_closest_rad_s: float
    peak_pendulum_speed_rad_s: float
    torque_saturation_fraction: float
    settings: SwingSettings
    recommendation: Recommendation

    def to_dict(self) -> dict[str, object]:
        result = asdict(self)
        return result


def parse_event(line: str) -> tuple[str, str, str] | None:
    if not line.startswith("@E,"):
        return None
    parts = line.split(",", 3)
    if len(parts) != 4:
        return None
    return parts[1], parts[2], parts[3]


def discover_ports() -> list[str]:
    candidates: list[str] = []
    for pattern in (
        "/dev/serial/by-id/*", "/dev/ttyACM*", "/dev/ttyUSB*",
        "/dev/cu.usbmodem*", "/dev/cu.usbserial*",
    ):
        for candidate in sorted(glob.glob(pattern)):
            resolved = os.path.realpath(candidate)
            if resolved not in [os.path.realpath(item) for item in candidates]:
                candidates.append(candidate)
    return candidates


class PosixSerial:
    """Small line-oriented serial transport using only the Python standard library."""

    def __init__(self, path: str) -> None:
        self.path = path
        self.fd: int | None = None
        self._buffer = bytearray()
        self._old_attributes: list[object] | None = None

    def __enter__(self) -> "PosixSerial":
        if termios is None or tty is None:
            raise TunerError(
                "direct serial capture requires Linux or macOS; "
                "CSV analysis is available on this platform"
            )
        try:
            self.fd = os.open(self.path, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
        except OSError as exc:
            raise TunerError(f"cannot open {self.path}: {exc}") from exc
        try:
            self._old_attributes = termios.tcgetattr(self.fd)
            tty.setraw(self.fd, termios.TCSANOW)
            attributes = termios.tcgetattr(self.fd)
            attributes[4] = termios.B115200
            attributes[5] = termios.B115200
            termios.tcsetattr(self.fd, termios.TCSANOW, attributes)
            termios.tcflush(self.fd, termios.TCIFLUSH)
        except Exception:
            os.close(self.fd)
            self.fd = None
            raise
        return self

    def __exit__(self, *_: object) -> None:
        if self.fd is None:
            return
        if self._old_attributes is not None:
            try:
                termios.tcsetattr(self.fd, termios.TCSANOW, self._old_attributes)
            except Exception:
                pass
        os.close(self.fd)
        self.fd = None

    def send(self, command: str) -> None:
        if self.fd is None:
            raise TunerError("serial port is not open")
        payload = (command.rstrip("\r\n") + "\n").encode("ascii")
        try:
            while payload:
                _, writable, _ = select.select([], [self.fd], [], 0.5)
                if not writable:
                    raise TunerError("serial write timed out")
                written = os.write(self.fd, payload)
                payload = payload[written:]
        except OSError as exc:
            raise TunerError(f"serial write failed: {exc}") from exc

    def lines(self, timeout_s: float) -> Iterator[str]:
        if self.fd is None:
            raise TunerError("serial port is not open")
        deadline = time.monotonic() + timeout_s
        while True:
            # A scheduler pre-emption between the loop check and select() can
            # make the remaining interval slightly negative.  Clamp it so a
            # trial cannot crash while the deadman is being refreshed.
            remaining = deadline - time.monotonic()
            if remaining <= 0.0:
                break
            readable, _, _ = select.select([self.fd], [], [], min(0.1, remaining))
            if not readable:
                continue
            try:
                chunk = os.read(self.fd, 4096)
            except BlockingIOError:
                continue
            except OSError as exc:
                raise TunerError(f"serial read failed: {exc}") from exc
            if not chunk:
                continue
            self._buffer.extend(chunk)
            while b"\n" in self._buffer:
                raw, _, remainder = self._buffer.partition(b"\n")
                self._buffer = bytearray(remainder)
                yield raw.rstrip(b"\r").decode("utf-8", errors="replace")


def resolve_port(requested: str) -> str:
    if requested != "auto":
        return requested
    ports = discover_ports()
    if not ports:
        raise TunerError("no USB serial device found; pass --port /dev/ttyACM0")
    if len(ports) > 1:
        raise TunerError("multiple serial devices found; pass --port explicitly: " + ", ".join(ports))
    return ports[0]


def wait_for_telemetry(serial: PosixSerial, timeout_s: float = 5.0) -> Telemetry:
    serial.send("status")
    for line in serial.lines(timeout_s):
        if line.startswith("@T,"):
            try:
                return Telemetry.from_line(line)
            except (ValueError, TypeError) as exc:
                raise TunerError(f"invalid telemetry from firmware: {exc}") from exc
    raise TunerError("no telemetry received; verify the Teensy port and firmware")


def apply_and_verify_settings(
    serial: PosixSerial, settings: SwingSettings, timeout_s: float = 2.0
) -> Telemetry:
    """Apply settings while disarmed and require telemetry readback before motion."""
    serial.send(settings.command())
    for line in serial.lines(timeout_s):
        event = parse_event(line)
        if event and event[1] in {"BAD_SWING", "REFUSED"}:
            raise TunerError(f"firmware rejected swing settings: {event[2]}")
        if not line.startswith("@T,"):
            continue
        sample = Telemetry.from_line(line)
        if sample.mode != "DISARMED":
            raise TunerError(f"controller changed to unexpected mode {sample.mode}")
        if all(
            math.isclose(actual, requested, rel_tol=0.0, abs_tol=5.1e-4)
            for actual, requested in zip(sample.settings.values(), settings.values())
        ):
            return sample
    raise TunerError("firmware did not confirm the requested swing settings")


def validate_trial_ready(sample: Telemetry) -> None:
    problems: list[str] = []
    if sample.mode != "DISARMED":
        problems.append(f"mode is {sample.mode}, not DISARMED")
    if not sample.zero_valid:
        problems.append("saved zero is invalid (zero manually in the dashboard)")
    if sample.encoder_status != "OK":
        problems.append(f"encoder status is {sample.encoder_status}")
    if not sample.odrive_online:
        problems.append("ODrive is offline")
    if sample.odrive_errors:
        problems.append(f"ODrive has active errors 0x{sample.odrive_errors:X}")
    if not sample.mechanism_setup_complete:
        problems.append("mechanism setup/sign verification is incomplete in firmware")
    if not sample.swing_tuning_enabled:
        problems.append("guarded swing tuning is disabled in firmware")
    down_error = abs(abs(wrap_angle(sample.pendulum_rad)) - math.pi)
    if down_error > 0.80:
        problems.append(f"pendulum is not near hanging (down error {down_error:.3f} rad)")
    if abs(sample.pendulum_rate_rad_s) > 2.0:
        problems.append(f"pendulum is moving at {sample.pendulum_rate_rad_s:.3f} rad/s")
    if abs(sample.arm_rad) > 1.75:
        problems.append(f"arm is outside the start envelope at {sample.arm_rad:.3f} rad")
    if abs(sample.arm_rate_rad_s) > 0.50:
        problems.append(f"arm is moving at {sample.arm_rate_rad_s:.3f} rad/s")
    if problems:
        raise TunerError("trial is not ready:\n  - " + "\n  - ".join(problems))


def wrap_angle(angle: float) -> float:
    return (angle + math.pi) % (2.0 * math.pi) - math.pi


def is_quiet_hanging(sample: Telemetry) -> bool:
    """Require a passively settled pendulum before it can enter centring."""
    down_error = abs(abs(wrap_angle(sample.pendulum_rad)) - math.pi)
    return (
        sample.mode == "DISARMED" and
        down_error < 0.12 and
        abs(sample.arm_rate_rad_s) < 0.10 and
        abs(sample.pendulum_rate_rad_s) < 0.25
    )


def wait_for_quiet_hanging(
    serial: PosixSerial, timeout_s: float = PRETRIAL_SETTLE_TIMEOUT_S
) -> Telemetry:
    """Wait for passive settling so pre-flight motion cannot trip a speed fault."""
    serial.send("status")
    deadline = time.monotonic() + timeout_s
    quiet_since: float | None = None
    latest: Telemetry | None = None
    while True:
        remaining = deadline - time.monotonic()
        if remaining <= 0.0:
            break
        for line in serial.lines(min(0.10, remaining)):
            if not line.startswith("@T,"):
                continue
            sample = Telemetry.from_line(line)
            latest = sample
            validate_trial_ready(sample)
            now = time.monotonic()
            if is_quiet_hanging(sample):
                quiet_since = quiet_since or now
                if now - quiet_since >= PRETRIAL_SETTLE_DWELL_S:
                    return sample
            else:
                quiet_since = None
    if latest is None:
        raise TunerError("no telemetry while waiting for the mechanism to settle")
    raise TunerError(
        "automatic pre-trial settling timed out; arm/pendulum remained in motion "
        f"(arm rate {latest.arm_rate_rad_s:.2f}, pendulum rate "
        f"{latest.pendulum_rate_rad_s:.2f} rad/s)"
    )


def should_abort_for_arm_speed(
    arm_rate_rad_s: float,
    torque_nm: float,
    accelerating_limit_rad_s: float,
    braking_limit_rad_s: float,
) -> bool:
    """Keep a lower limit for accelerating torque and a hard braking allowance.

    At high speed a torque opposing arm motion is valuable braking, rather than
    evidence that the arm is still being driven outward.  It is allowed only in
    the narrow interval between the two limits; the upper limit always aborts.
    """
    speed = abs(arm_rate_rad_s)
    return speed >= braking_limit_rad_s or (
        speed >= accelerating_limit_rad_s and arm_rate_rad_s * torque_nm > 0.0
    )


def _mode_duration(samples: list[Telemetry], wanted: str) -> float:
    total_ms = 0
    for left, right in zip(samples, samples[1:]):
        if left.mode == wanted:
            total_ms += max(0, min(right.time_ms - left.time_ms, 100))
    return total_ms / 1000.0


def _updated(settings: SwingSettings, **changes: float) -> SwingSettings:
    values = asdict(settings)
    values.update(changes)
    updated = SwingSettings(**values)
    updated.validate()
    return updated


def recommend(
    outcome: str,
    fault: str,
    settings: SwingSettings,
    peak_arm_speed: float,
    peak_accelerating_arm_speed: float,
    peak_arm_excursion: float,
    closest_upright: float,
    approach_speed: float,
    saturation_fraction: float,
) -> Recommendation:
    fault_lower = fault.lower()
    if ("arm overspeed" in fault_lower or "soft arm-speed" in fault_lower or
            peak_accelerating_arm_speed >= DEFAULT_SOFT_ARM_SPEED_LIMIT_RAD_S):
        candidate = _updated(settings, arm_damping=min(1.0, settings.arm_damping + 0.015))
        return Recommendation(
            "increase arm damping by 0.015 and repeat one trial",
            "arm speed consumed the safety margin; damping directly opposes arm rate",
            candidate,
        )
    if "arm travel" in fault_lower or peak_arm_excursion >= 2.0:
        candidate = _updated(settings, arm_centering=min(1.0, settings.arm_centering + 0.020))
        return Recommendation(
            "increase arm centering by 0.020 and repeat one trial",
            "arm displacement, rather than pendulum energy, was the limiting constraint",
            candidate,
        )
    infrastructure_faults = (
        "odrive", "uart", "encoder", "as5048a", "deadline", "dead-man",
        "non-finite", "centering time", "settling time", "pendulum overspeed",
    )
    if any(token in fault_lower for token in infrastructure_faults):
        return Recommendation(
            "make no gain change; correct the reported setup/transport/sensor fault",
            "this trace is not valid evidence for a swing-gain adjustment",
        )
    if outcome == "stable_balance":
        return Recommendation(
            "keep these swing settings and repeat for reproducibility",
            "the pendulum caught and remained in balance through the guarded window",
        )
    if outcome == "caught_then_dropped":
        return Recommendation(
            "make no swing-setting change; analyze the BALANCE segment first",
            "swing-up reached the catch gate, so the subsequent loss belongs to balance tuning",
        )
    if outcome == "missed_catch_fast":
        candidate = _updated(settings, energy_gain=max(0.0, settings.energy_gain * 0.90))
        return Recommendation(
            "reduce swing energy gain by 10% and repeat one trial",
            f"the pendulum approached upright at {approach_speed:.2f} rad/s, above the 1.5 rad/s catch gate",
            candidate,
        )
    if outcome == "stalled_start":
        candidate = _updated(
            settings, startup_kick_nm=min(0.30, settings.startup_kick_nm + 0.010)
        )
        return Recommendation(
            "increase startup kick by 0.010 N m and repeat one trial",
            "the pendulum never departed the hanging neighborhood at meaningful speed",
            candidate,
        )
    if outcome == "insufficient_energy":
        if saturation_fraction >= 0.25:
            return Recommendation(
                "do not raise the torque ceiling; inspect phase timing/travel before changing a gain",
                "torque was already saturated for a substantial part of swing-up",
            )
        if peak_accelerating_arm_speed >= 0.65 * FIRMWARE_ARM_SPEED_LIMIT_RAD_S:
            candidate = _updated(settings, arm_damping=min(1.0, settings.arm_damping + 0.010))
            return Recommendation(
                "increase arm damping by 0.010 before adding more energy",
                "arm-speed headroom is already limited, so stronger pumping is unsafe",
                candidate,
            )
        candidate = _updated(settings, energy_gain=min(20.0, settings.energy_gain * 1.05))
        return Recommendation(
            "increase swing energy gain by 5% and repeat one trial",
            "the pendulum stayed short of upright; any high arm-rate samples were actively braking, not accelerating",
            candidate,
        )
    return Recommendation(
        "make no gain change until this outcome is understood",
        "the run does not match a safe automatic tuning rule",
    )


def summarize(samples: list[Telemetry], forced_fault: str = "") -> TrialSummary:
    if not samples:
        raise TunerError("CSV contains no telemetry rows")
    active = [sample for sample in samples if sample.mode in {"SWING_UP", "PIVOT_SWEEP", "BALANCE"}]
    analysis_samples = active or samples
    peak_arm_speed = max(abs(sample.arm_rate_rad_s) for sample in analysis_samples)
    peak_accelerating_arm_speed = max(
        (abs(sample.arm_rate_rad_s) for sample in analysis_samples
         if sample.arm_rate_rad_s * sample.torque_nm > 0.0),
        default=0.0,
    )
    peak_arm_excursion = max(abs(sample.arm_rad) for sample in analysis_samples)
    peak_pendulum_speed = max(abs(sample.pendulum_rate_rad_s) for sample in analysis_samples)
    closest_sample = min(analysis_samples, key=lambda sample: abs(wrap_angle(sample.pendulum_rad)))
    closest_upright = abs(wrap_angle(closest_sample.pendulum_rad))
    approach_speed = abs(closest_sample.pendulum_rate_rad_s)
    settings = analysis_samples[-1].settings
    swing_samples = [sample for sample in samples if sample.mode in {"SWING_UP", "PIVOT_SWEEP"}]
    saturation_fraction = 0.0
    if swing_samples and settings.torque_limit_nm > 0.0:
        saturated = sum(
            abs(sample.torque_nm) >= 0.98 * settings.torque_limit_nm
            for sample in swing_samples
        )
        saturation_fraction = saturated / len(swing_samples)
    balance_seen = any(sample.mode == "BALANCE" for sample in samples)
    returned_to_swing = False
    after_balance = False
    for sample in samples:
        if sample.mode == "BALANCE":
            after_balance = True
        elif after_balance and sample.mode == "SWING_UP":
            returned_to_swing = True
    fault = forced_fault or next(
        (sample.fault for sample in reversed(samples) if sample.fault not in ("", "-")),
        "-",
    )
    fault_lower = fault.lower()
    if balance_seen and not returned_to_swing and "time limit reached" in fault_lower:
        outcome = "stable_balance"
    elif returned_to_swing:
        outcome = "caught_then_dropped"
    elif "arm overspeed" in fault_lower or "soft arm-speed" in fault_lower:
        outcome = "arm_overspeed"
    elif "arm travel" in fault_lower:
        outcome = "arm_travel"
    elif balance_seen:
        outcome = "balance_interrupted"
    elif closest_upright < 0.14 and approach_speed >= 1.5:
        outcome = "missed_catch_fast"
    elif closest_upright > 2.8 and peak_pendulum_speed < 0.5:
        outcome = "stalled_start"
    elif active:
        outcome = "insufficient_energy"
    else:
        outcome = "preparation_failed"
    recommendation = recommend(
        outcome, fault, settings, peak_arm_speed, peak_accelerating_arm_speed,
        peak_arm_excursion,
        closest_upright, approach_speed, saturation_fraction,
    )
    return TrialSummary(
        outcome=outcome,
        fault=fault,
        sample_count=len(samples),
        swing_duration_s=(
            _mode_duration(samples, "SWING_UP") +
            _mode_duration(samples, "PIVOT_SWEEP")
        ),
        balance_duration_s=_mode_duration(samples, "BALANCE"),
        peak_arm_speed_rad_s=peak_arm_speed,
        peak_accelerating_arm_speed_rad_s=peak_accelerating_arm_speed,
        arm_speed_margin_rad_s=FIRMWARE_ARM_SPEED_LIMIT_RAD_S - peak_arm_speed,
        peak_arm_excursion_rad=peak_arm_excursion,
        closest_upright_rad=closest_upright,
        closest_upright_deg=math.degrees(closest_upright),
        approach_speed_at_closest_rad_s=approach_speed,
        peak_pendulum_speed_rad_s=peak_pendulum_speed,
        torque_saturation_fraction=saturation_fraction,
        settings=settings,
        recommendation=recommendation,
    )


def read_csv(path: Path) -> list[Telemetry]:
    samples: list[Telemetry] = []
    with path.open(newline="", encoding="utf-8") as handle:
        reader = csv.reader(handle)
        try:
            header = next(reader)
        except StopIteration as exc:
            raise TunerError(f"{path} is empty") from exc
        if header[: len(CSV_FIELDS)] != CSV_FIELDS:
            raise TunerError(f"{path} is not a Furuta telemetry CSV")
        for line_number, row in enumerate(reader, 2):
            if not row:
                continue
            try:
                samples.append(Telemetry.from_values(row))
            except (ValueError, TypeError) as exc:
                raise TunerError(f"invalid telemetry at {path}:{line_number}: {exc}") from exc
    return samples


def print_summary(summary: TrialSummary, stream: TextIO = sys.stdout) -> None:
    print(f"Outcome: {summary.outcome}", file=stream)
    print(f"Fault: {summary.fault}", file=stream)
    print(
        f"Closest upright: {summary.closest_upright_deg:.2f} deg at "
        f"{summary.approach_speed_at_closest_rad_s:.2f} rad/s",
        file=stream,
    )
    print(
        f"Peak arm: {summary.peak_arm_speed_rad_s:.2f} rad/s "
        f"({summary.arm_speed_margin_rad_s:.2f} rad/s firmware margin), "
        f"{summary.peak_arm_excursion_rad:.2f} rad travel; accelerating peak "
        f"{summary.peak_accelerating_arm_speed_rad_s:.2f} rad/s",
        file=stream,
    )
    print(
        f"Swing/balance: {summary.swing_duration_s:.2f}/{summary.balance_duration_s:.2f} s; "
        f"torque saturation: {100.0 * summary.torque_saturation_fraction:.1f}%",
        file=stream,
    )
    print(f"Next action: {summary.recommendation.action}", file=stream)
    print(f"Why: {summary.recommendation.reason}", file=stream)
    if summary.recommendation.settings:
        values = summary.recommendation.settings.values()
        print("Suggested settings: " + " ".join(f"{value:.4f}" for value in values), file=stream)


def merged_settings(sample: Telemetry, args: argparse.Namespace) -> SwingSettings:
    current = sample.settings
    result = SwingSettings(
        current.energy_gain if args.energy is None else args.energy,
        current.arm_damping if args.damping is None else args.damping,
        current.arm_centering if args.centering is None else args.centering,
        current.startup_kick_nm if args.kick is None else args.kick,
        current.torque_limit_nm if args.torque_limit is None else args.torque_limit,
    )
    result.validate()
    return result


def make_run_directory(base: Path) -> Path:
    stamp = datetime.now(timezone.utc).strftime("%Y%m%dT%H%M%SZ")
    candidate = base / stamp
    suffix = 1
    while candidate.exists():
        candidate = base / f"{stamp}-{suffix}"
        suffix += 1
    candidate.mkdir(parents=True)
    return candidate


def capture(port: str, output: Path, duration_s: float) -> int:
    output.parent.mkdir(parents=True, exist_ok=True)
    with PosixSerial(port) as serial, output.open("w", encoding="utf-8", newline="") as handle:
        handle.write(CSV_HEADER + "\n")
        serial.send("status")
        count = 0
        for line in serial.lines(duration_s):
            if line.startswith("@T,"):
                Telemetry.from_line(line)
                handle.write(line + "\n")
                handle.flush()
                count += 1
            else:
                event = parse_event(line)
                if event:
                    print(" ".join(event), file=sys.stderr)
    print(f"Captured {count} telemetry rows to {output}")
    return 0


def disarm_controller(port: str) -> int:
    """Stop/acknowledge the controller and verify that it reports DISARMED."""
    with PosixSerial(port) as serial:
        before = wait_for_telemetry(serial)
        serial.send("deadman_release")
        serial.send("disarm")
        serial.send("status")
        for line in serial.lines(3.0):
            if not line.startswith("@T,"):
                continue
            after = Telemetry.from_line(line)
            if after.mode == "DISARMED":
                if before.zero_valid and not after.zero_valid:
                    raise TunerError("disarm invalidated the saved zero unexpectedly")
                print(
                    f"Controller DISARMED; zero_valid={int(after.zero_valid)}; "
                    f"previous_mode={before.mode}; previous_fault={before.fault}"
                )
                return 0
    raise TunerError("controller did not confirm DISARMED within 3 seconds")


def zero_controller(port: str) -> int:
    """Save the current hanging pendulum/centered arm reference on request."""
    with PosixSerial(port) as serial:
        before = wait_for_telemetry(serial)
        if before.mode not in {"DISARMED", "TEST"}:
            raise TunerError(f"zero refused locally: controller mode is {before.mode}")
        if before.encoder_status != "OK" or not before.odrive_online:
            raise TunerError("zero refused locally: encoder or ODrive is not healthy")
        serial.send("zero")
        refused = ""
        for line in serial.lines(3.0):
            event = parse_event(line)
            if event and event[1] == "REFUSED":
                refused = event[2]
            if not line.startswith("@T,"):
                continue
            after = Telemetry.from_line(line)
            if after.zero_valid:
                print(
                    f"Reference saved; arm={after.arm_rad:.4f} rad; "
                    f"pendulum={after.pendulum_rad:.4f} rad"
                )
                return 0
            if refused:
                raise TunerError(f"firmware refused zero: {refused}")
    raise TunerError("firmware did not confirm a saved reference within 3 seconds")


def restore_reference_controller(port: str, arm_error_rad: float) -> int:
    """Reconstruct a known center after a supervised transient fault/reboot."""
    if not math.isfinite(arm_error_rad) or abs(arm_error_rad) > MAX_REFERENCE_RESTORE_ERROR_RAD:
        raise TunerError(
            f"--arm-error must be finite and within ±{MAX_REFERENCE_RESTORE_ERROR_RAD:.1f} rad"
        )
    with PosixSerial(port) as serial:
        before = wait_for_telemetry(serial)
        if before.mode not in {"DISARMED", "TEST"}:
            raise TunerError(f"restore refused locally: controller mode is {before.mode}")
        if before.zero_valid:
            raise TunerError("restore refused locally: saved reference is already valid")
        if before.encoder_status != "OK" or not before.odrive_online:
            raise TunerError("restore refused locally: encoder or ODrive is not healthy")
        serial.send(f"restore_reference {arm_error_rad:.6f} CONFIRM")
        refused = ""
        for line in serial.lines(3.0):
            event = parse_event(line)
            if event and event[1] == "REFUSED":
                refused = event[2]
            if not line.startswith("@T,"):
                continue
            after = Telemetry.from_line(line)
            if after.zero_valid:
                print(
                    f"Reference reconstructed; arm={after.arm_rad:.4f} rad; "
                    f"pendulum={after.pendulum_rad:.4f} rad"
                )
                return 0
            if refused:
                raise TunerError(f"firmware refused reference restore: {refused}")
    raise TunerError("firmware did not confirm a reconstructed reference within 3 seconds")


def center_controller(port: str, timeout_s: float = 15.0) -> int:
    """Return to saved zero and wait for a fully settled, motor-idle result."""
    with PosixSerial(port) as serial:
        initial = wait_for_telemetry(serial)
        if initial.mode != "DISARMED" or not initial.zero_valid:
            raise TunerError("automatic centering needs a DISARMED controller with a valid reference")
        if initial.encoder_status != "OK" or not initial.odrive_online:
            raise TunerError("automatic centering needs healthy encoder and ODrive telemetry")
        serial.send("deadman_hold")
        serial.send("center_start CONFIRM")
        deadline = time.monotonic() + timeout_s
        next_deadman = time.monotonic() + DEADMAN_PERIOD_S
        refused = ""
        while time.monotonic() < deadline:
            now = time.monotonic()
            if now >= next_deadman:
                serial.send("deadman_hold")
                next_deadman = now + DEADMAN_PERIOD_S
            for line in serial.lines(min(0.075, max(0.001, deadline - now))):
                event = parse_event(line)
                if event and event[1] in {"REFUSED", "FAULT"}:
                    refused = event[2]
                    break
                if not line.startswith("@T,"):
                    continue
                sample = Telemetry.from_line(line)
                if sample.mode == "DISARMED" and abs(sample.arm_rad) < 0.020:
                    print(
                        f"Arm and pendulum settled; verified hanging encoder count={sample.encoder_count}; "
                        f"arm={sample.arm_rad:.4f} rad"
                    )
                    return 0
                if sample.mode == "FAULT":
                    refused = sample.fault
                    break
            if refused:
                break
    raise TunerError(f"automatic centering failed: {refused or 'timeout'}")


def run_trial(port: str, args: argparse.Namespace) -> int:
    if args.soft_arm_speed <= 0.0 or args.soft_arm_speed >= FIRMWARE_ARM_SPEED_LIMIT_RAD_S:
        raise TunerError(
            f"--soft-arm-speed must be between 0 and the firmware limit "
            f"({FIRMWARE_ARM_SPEED_LIMIT_RAD_S:.3f} rad/s)"
        )
    if (args.braking_arm_speed <= args.soft_arm_speed or
            args.braking_arm_speed >= FIRMWARE_ARM_SPEED_LIMIT_RAD_S):
        raise TunerError(
            "--braking-arm-speed must be above --soft-arm-speed and below the "
            f"firmware limit ({FIRMWARE_ARM_SPEED_LIMIT_RAD_S:.3f} rad/s)"
        )
    run_dir = make_run_directory(args.output_root)
    csv_path = run_dir / "telemetry.csv"
    events_path = run_dir / "events.log"
    summary_path = run_dir / "summary.json"
    samples: list[Telemetry] = []
    events: list[str] = []
    forced_fault = ""
    stop_requested = False
    previous_handlers: dict[int, object] = {}

    def request_stop(_signum: int, _frame: object) -> None:
        nonlocal forced_fault, stop_requested
        forced_fault = "operator interrupted trial"
        stop_requested = True

    for signum in (signal.SIGINT, signal.SIGTERM):
        previous_handlers[signum] = signal.getsignal(signum)
        signal.signal(signum, request_stop)

    try:
        with PosixSerial(port) as serial, csv_path.open("w", encoding="utf-8", newline="") as csv_handle:
            csv_handle.write(CSV_HEADER + "\n")
            initial = wait_for_telemetry(serial)
            validate_trial_ready(initial)
            print("Waiting for passive arm/pendulum settling before trial...")
            initial = wait_for_quiet_hanging(serial)
            settings = merged_settings(initial, args)
            print(f"Port: {port}")
            print("Applying: " + " ".join(f"{value:.4f}" for value in settings.values()))
            print(f"Run directory: {run_dir}")
            verified = apply_and_verify_settings(serial, settings)
            samples.append(verified)
            csv_handle.write(verified.raw + "\n")
            csv_handle.flush()
            serial.send("deadman_hold")
            time.sleep(0.05)
            serial.send(
                "pivot_start CONFIRM" if args.strategy == "pivot" else "swing_start CONFIRM"
            )
            deadline = time.monotonic() + args.timeout
            next_deadman = time.monotonic() + DEADMAN_PERIOD_S
            active_seen = False
            terminal_seen_at: float | None = None
            overspeed_samples = 0
            while time.monotonic() < deadline and not stop_requested:
                now = time.monotonic()
                if now >= next_deadman:
                    serial.send("deadman_hold")
                    next_deadman = now + DEADMAN_PERIOD_S
                for line in serial.lines(min(0.075, max(0.001, deadline - now))):
                    if line.startswith("@T,"):
                        sample = Telemetry.from_line(line)
                        samples.append(sample)
                        csv_handle.write(line + "\n")
                        csv_handle.flush()
                        active_seen = active_seen or sample.mode in ACTIVE_MODES
                        if (sample.mode in {"SWING_UP", "PIVOT_SWEEP", "BALANCE"} and
                                should_abort_for_arm_speed(
                                    sample.arm_rate_rad_s, sample.torque_nm,
                                    args.soft_arm_speed, args.braking_arm_speed)):
                            overspeed_samples += 1
                        else:
                            overspeed_samples = 0
                        if overspeed_samples >= 1:
                            forced_fault = (
                                f"tool soft arm-speed abort at {abs(sample.arm_rate_rad_s):.3f} rad/s"
                            )
                            stop_requested = True
                            break
                        if active_seen and sample.mode in {"FAULT", "DISARMED"}:
                            terminal_seen_at = terminal_seen_at or time.monotonic()
                        if terminal_seen_at and time.monotonic() - terminal_seen_at >= 0.25:
                            stop_requested = True
                            break
                    else:
                        event = parse_event(line)
                        if event:
                            rendered = f"{datetime.now(timezone.utc).isoformat()} {event[0]} {event[1]} {event[2]}"
                            events.append(rendered)
                            print(f"{event[0]} {event[1]}: {event[2]}")
                            if event[1] == "REFUSED":
                                forced_fault = f"firmware refused trial: {event[2]}"
                                stop_requested = True
                                break
                if stop_requested:
                    break
            if not active_seen and not forced_fault:
                forced_fault = "trial did not enter an active mode before timeout"
            elif time.monotonic() >= deadline and not forced_fault:
                forced_fault = "tool total trial timeout"
            try:
                serial.send("deadman_release")
                time.sleep(0.05)
                serial.send("disarm")
            except TunerError:
                pass
        events_path.write_text("\n".join(events) + ("\n" if events else ""), encoding="utf-8")
        summary = summarize(samples, forced_fault)
        summary_path.write_text(json.dumps(summary.to_dict(), indent=2) + "\n", encoding="utf-8")
        print_summary(summary)
        print(f"Telemetry saved without browser download: {csv_path}")
        return 0 if summary.outcome == "stable_balance" else 2
    finally:
        for signum, handler in previous_handlers.items():
            signal.signal(signum, handler)


def add_setting_arguments(parser: argparse.ArgumentParser) -> None:
    parser.add_argument("--energy", type=float, help="swing energy gain (default: current firmware value)")
    parser.add_argument("--damping", type=float, help="arm-rate damping (default: current firmware value)")
    parser.add_argument("--centering", type=float, help="arm-position centering (default: current firmware value)")
    parser.add_argument("--kick", type=float, help="startup nudge in N m (default: current firmware value)")
    parser.add_argument("--torque-limit", type=float, help="swing torque ceiling in N m (default: current firmware value)")


def build_parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(
        description="Capture, analyze, and run one guarded Furuta swing-up trial"
    )
    subparsers = parser.add_subparsers(dest="command", required=True)

    ports_parser = subparsers.add_parser("ports", help="list candidate USB serial ports")
    ports_parser.set_defaults(handler="ports")

    status_parser = subparsers.add_parser("status", help="read one live telemetry sample without motion")
    status_parser.add_argument("--port", default="auto")
    status_parser.set_defaults(handler="status")

    disarm_parser = subparsers.add_parser(
        "disarm", help="stop/acknowledge the controller and verify DISARMED"
    )
    disarm_parser.add_argument("--port", default="auto")
    disarm_parser.set_defaults(handler="disarm")

    zero_parser = subparsers.add_parser(
        "zero", help="save the current centered-arm/hanging-pendulum reference"
    )
    zero_parser.add_argument("--port", default="auto")
    zero_parser.set_defaults(handler="zero")

    restore_parser = subparsers.add_parser(
        "restore-reference",
        help="reconstruct a known center from its pre-reboot arm error",
    )
    restore_parser.add_argument("--port", default="auto")
    restore_parser.add_argument(
        "--arm-error", type=float, required=True,
        help="last verified current-arm-minus-center angle in radians",
    )
    restore_parser.set_defaults(handler="restore-reference")

    center_parser = subparsers.add_parser(
        "center", help="guardedly return the arm to the currently saved zero"
    )
    center_parser.add_argument("--port", default="auto")
    center_parser.add_argument("--timeout", type=float, default=30.0)
    center_parser.add_argument("--i-am-supervising", action="store_true")
    center_parser.set_defaults(handler="center")

    capture_parser = subparsers.add_parser("capture", help="save live telemetry directly to CSV")
    capture_parser.add_argument("--port", default="auto")
    capture_parser.add_argument("--duration", type=float, default=10.0)
    capture_parser.add_argument("--output", type=Path, required=True)
    capture_parser.set_defaults(handler="capture")

    analyze_parser = subparsers.add_parser("analyze", help="analyze a tool- or browser-produced CSV")
    analyze_parser.add_argument("csv", type=Path)
    analyze_parser.add_argument("--json", action="store_true", help="emit machine-readable JSON")
    analyze_parser.set_defaults(handler="analyze")

    trial_parser = subparsers.add_parser(
        "trial", help="apply settings, run one supervised guarded trial, and save/analyze it"
    )
    trial_parser.add_argument("--port", default="auto")
    trial_parser.add_argument(
        "--i-am-supervising",
        action="store_true",
        help="confirm guards, hard E-stop, and a human observer are present",
    )
    trial_parser.add_argument(
        "--soft-arm-speed", type=float, default=DEFAULT_SOFT_ARM_SPEED_LIMIT_RAD_S,
        help="abort threshold while torque accelerates the arm (default: 6.5)",
    )
    trial_parser.add_argument(
        "--braking-arm-speed", type=float,
        default=DEFAULT_BRAKING_ARM_SPEED_LIMIT_RAD_S,
        help="unconditional abort threshold even while braking (default: 7.5)",
    )
    trial_parser.add_argument("--timeout", type=float, default=DEFAULT_TOTAL_TIMEOUT_S)
    trial_parser.add_argument(
        "--strategy", choices=("energy", "pivot"), default="energy",
        help="energy torque law (default) or bounded phase-locked position sweep",
    )
    trial_parser.add_argument(
        "--output-root", type=Path,
        default=Path(__file__).resolve().parents[1] / "tuning_runs",
    )
    add_setting_arguments(trial_parser)
    trial_parser.set_defaults(handler="trial")
    return parser


def main(argv: list[str] | None = None) -> int:
    args = build_parser().parse_args(argv)
    try:
        if args.handler == "ports":
            ports = discover_ports()
            print("\n".join(ports) if ports else "No candidate serial ports found.")
            return 0 if ports else 1
        if args.handler == "status":
            port = resolve_port(args.port)
            with PosixSerial(port) as serial:
                print(json.dumps(asdict(wait_for_telemetry(serial)), indent=2))
            return 0
        if args.handler == "disarm":
            return disarm_controller(resolve_port(args.port))
        if args.handler == "zero":
            return zero_controller(resolve_port(args.port))
        if args.handler == "restore-reference":
            return restore_reference_controller(resolve_port(args.port), args.arm_error)
        if args.handler == "center":
            if not args.i_am_supervising:
                raise TunerError(
                    "motion refused: pass --i-am-supervising only while a human is at the guarded mechanism with the hard E-stop"
                )
            if args.timeout <= 0:
                raise TunerError("--timeout must be positive")
            return center_controller(resolve_port(args.port), args.timeout)
        if args.handler == "capture":
            if args.duration <= 0:
                raise TunerError("--duration must be positive")
            return capture(resolve_port(args.port), args.output, args.duration)
        if args.handler == "analyze":
            summary = summarize(read_csv(args.csv))
            if args.json:
                print(json.dumps(summary.to_dict(), indent=2))
            else:
                print_summary(summary)
            return 0
        if args.handler == "trial":
            if not args.i_am_supervising:
                raise TunerError(
                    "motion refused: pass --i-am-supervising only while a human is at the guarded mechanism with the hard E-stop"
                )
            if args.timeout <= 0:
                raise TunerError("--timeout must be positive")
            return run_trial(resolve_port(args.port), args)
    except (TunerError, OSError) as exc:
        print(f"swing_tuner: {exc}", file=sys.stderr)
        return 1
    return 1


if __name__ == "__main__":
    raise SystemExit(main())
