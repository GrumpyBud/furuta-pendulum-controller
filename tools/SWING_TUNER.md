# Swing-up trial tool

`swing_tuner.py` captures the same telemetry as the browser dashboard, applies
one bounded set of runtime swing settings, and summarizes a supervised trial.
It does not bypass firmware limits, clear faults, flash firmware, or search gains
automatically.

Direct serial capture uses the Python standard library on Linux and macOS. CSV
analysis and the unit tests also run on Windows.

## Safety

`trial` and `center` can move the mechanism. They require
`--i-am-supervising`, and a person must remain at the guarded mechanism with
access to the hard-wired power disconnect. Do not run the browser dashboard at
the same time because only one program can own the USB serial port.

Ctrl+C sends `deadman_release` and `disarm`. If the process, USB link, or serial
connection fails, the firmware dead man and ODrive watchdog remain the fallback.

## Commands

Run these from the repository root:

```sh
python tools/swing_tuner.py ports
python tools/swing_tuner.py status --port auto
python tools/swing_tuner.py capture --port auto --duration 10 --output tuning_runs/manual.csv
python tools/swing_tuner.py analyze tuning_runs/manual.csv
python tools/swing_tuner.py center --port auto --i-am-supervising
python tools/swing_tuner.py trial --port auto --i-am-supervising
```

Supply one temporary setting with `--energy`, `--damping`, `--centering`,
`--kick`, or `--torque-limit`. Omitted values come from live telemetry. The tool
checks the firmware bounds and verifies the readback before starting motion.

Each trial writes a timestamped directory under `tuning_runs/`:

- `telemetry.csv` contains the continuously flushed samples;
- `events.log` contains firmware events;
- `summary.json` contains the outcome, margins, and one suggested next change.

Review the CSV before accepting a recommendation, and change only one value per
physical trial so the result remains attributable. Arm-speed and travel margin
take priority over pendulum height. Stop tuning after infrastructure faults,
contradictory data, or repeated ineffective adjustments.

The tool soft-aborts while torque is accelerating the arm at `6.5 rad/s` and
unconditionally releases at `7.5 rad/s`, below the firmware's `9.42 rad/s`
limit. These thresholds can be made more conservative with `--soft-arm-speed`
and `--braking-arm-speed`.
