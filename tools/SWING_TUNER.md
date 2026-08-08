# Direct swing-up tuning tool

`swing_tuner.py` lets an operator or coding agent read the Teensy's telemetry,
save the same CSV produced by the dashboard, apply bounded runtime swing
settings, run one guarded swing-up trial, stop early on arm-speed pressure, and
produce a machine-readable summary. The browser does not need to be open and
there is no CSV download step.

The tool uses only the Python standard library on Linux/macOS. It talks to the
same firmware command interface as the dashboard; it does not bypass the
firmware current, torque, travel, start-envelope, settling, 20-second, or ODrive
watchdog checks.

## Safety contract

Every `trial` is a real hardware-motion command. A human must stay at the
guarded mechanism with access to the hard-wired E-stop for the entire run. The
tool refuses motion unless `--i-am-supervising` is supplied. That flag confirms
the human is present; it is not a software substitute for supervision.

The tool sends the existing dead-man keepalive while its process is healthy.
Ctrl+C sends `deadman_release` and `disarm`; a crash, killed process, unplugged
USB cable, or lost serial link lets the firmware's 450 ms dead-man and the
ODrive's shorter watchdog stop motion. Do not run the browser at the same time,
because only one program may own the serial port.

It intentionally will not:

- clear an ODrive or sensor fault;
- flash firmware or lift any firmware limit;
- run an open-ended parameter search.

`center` automatically positions the arm at saved zero and waits for the
pendulum to hang quietly. `zero` is an explicit command that saves the current
quiet, hanging position; it is never sent implicitly by `trial`. Every trial
also requires 0.75 seconds of quiet hanging-pendulum telemetry before it sends
the motion command, so a just-finished trial cannot be relaunched into a
pre-flight pendulum-overspeed fault. Trial settings remain temporary and reset
to firmware defaults on reboot.

## Commands

Run these from `teensy_uart_web`:

```sh
python3 tools/swing_tuner.py ports
python3 tools/swing_tuner.py status --port auto
python3 tools/swing_tuner.py disarm --port auto
python3 tools/swing_tuner.py zero --port auto
python3 tools/swing_tuner.py center --port auto --i-am-supervising
python3 tools/swing_tuner.py capture --port auto --duration 10 --output tuning_runs/manual.csv
python3 tools/swing_tuner.py analyze tuning_runs/manual.csv
```

Start one guarded trial with the firmware's current swing settings:

```sh
python3 tools/swing_tuner.py trial --port auto --i-am-supervising
```

Change one setting for that trial, for example arm damping:

```sh
python3 tools/swing_tuner.py trial --port auto --i-am-supervising --damping 0.045
```

All five settings can be supplied with `--energy`, `--damping`, `--centering`,
`--kick`, and `--torque-limit`. Omitted values are read from live telemetry.
The tool validates the browser/firmware bounds and then requires telemetry
readback of the requested values before it starts motion.

Each trial creates `tuning_runs/<UTC timestamp>/` containing:

- `telemetry.csv`: direct, continuously flushed telemetry in dashboard format;
- `events.log`: firmware events observed during the run;
- `summary.json`: outcome, safety margins, performance metrics, and exactly one
  conservative next recommendation.

The CSV is complete even when a fault or Ctrl+C ends the trial. `analyze` also
accepts CSV files previously downloaded from the browser.

## Arm-overspeed policy

Firmware faults at `1.5 turn/s`, or about `9.42 rad/s`. Because arm overspeed is
currently common, the tool's first priority is preserving headroom. It releases
the dead-man on the first swing/balance telemetry sample at or above
`6.5 rad/s` when torque is still accelerating the arm. When torque is braking,
it allows that braking to work but unconditionally releases at `7.5 rad/s`.
Both limits are extra stops, not replacements for the firmware stop. They can
be made more conservative with `--soft-arm-speed` and `--braking-arm-speed`;
neither can reach the firmware limit.

The firmware separately fades only arm-accelerating energy torque from `4.5`
to `5.5 rad/s`; damping, centring, and energy torque that brakes the arm stay
available. This leaves controlled swing authority below the tool's `7.5 rad/s`
absolute stop while preventing the earlier unrestricted arm-speed buildup.
Above `4.5 rad/s`, it also adds velocity-proportional braking in the direction
opposite arm motion, reaching the swing torque clamp at `5.5 rad/s`.

For a soft abort, hard `arm overspeed`, or an arm speed at/above 6.5 rad/s
while torque is still accelerating the arm, follow this sequence and repeat one
trial after each step:

1. Increase `arm_damping` by `0.015`. Do not increase energy, kick, or torque in
   the same trial.
2. If overspeed repeats, increase damping by another `0.015` while checking
   that pendulum height is not regressing severely.
3. If added damping fails to restore margin, reduce `torque_limit_nm` by
   `0.025 N m` for the next trial.
4. If speed remains directional or erratic despite those changes, stop gain
   tuning and inspect zero, arm-velocity feedback, ODrive velocity-limiter
   readback, friction/backlash, and coupling signs.

Never respond to arm overspeed by raising energy gain, startup kick, or torque
ceiling. A target for routine runs is a peak below the tool threshold with at
least `2 rad/s` margin to the firmware limit.

## One-change decision process

Use the generated summary, but verify the plot/CSV before accepting its advice.
Change one value per physical trial so the result remains attributable.

| Observed result | First change | If it repeats | Do not do |
| --- | --- | --- | --- |
| Arm soft abort or `arm overspeed` | `arm_damping +0.015` | another `+0.015`, then `torque_limit -0.025` | add energy, kick, or torque |
| Arm rate above 6.5 rad/s but torque opposes arm motion | no immediate damping change; retain braking evidence | use the normal energy/travel decision only if the 7.5 rad/s stop is not approached | call controlled braking an overspeed |
| `arm travel stopping margin` or peak travel above 2.0 rad | `arm_centering +0.020` | reduce `energy_gain` 10% | raise torque ceiling |
| Passes within 0.14 rad upright above the 1.5 rad/s catch speed | `energy_gain -10%` | review approach-energy reserve in firmware | widen the catch gate without evidence |
| Never nears upright, torque saturation below 25%, and accelerating arm speed below 6.5 rad/s | `energy_gain +5%` | repeat once before another increase | change damping simultaneously |
| Never nears upright and torque saturation at/above 25% | no runtime gain change | inspect phase, travel guard, actual ODrive torque, and velocity limiter | raise the ceiling blindly |
| Barely moves from hanging after the 180 ms nudge | `startup_kick +0.010 N m` | one more `+0.010 N m` if arm speed remains low | combine with more energy |
| Catches (`BALANCE`) and then falls | no swing change | analyze balance states/gains | blame swing strength |
| Centering/settling timeout | no swing change | inspect zero, friction, encoder noise, and settling gates | tune energy/damping |
| UART, ODrive, encoder, deadline, or non-finite fault | no gain change | repair the underlying fault and discard the run | learn from invalid telemetry |

A setting is a candidate only after repeated clean trials show both better
upright approach and adequate arm-speed/travel margin. Keep unrestricted
automatic swing-up locked until the guarded results are reviewed.

## Suggested agent loop

When asked to tune, the coding agent should:

1. Run `status` and stop if any readiness field is bad. `trial` independently
   waits for passive settling before it moves.
2. Run exactly one supervised `trial`, starting with current settings.
3. Read `summary.json` and independently inspect `telemetry.csv`.
4. Prioritize arm-speed/travel margin over pendulum height.
5. Apply at most the one recommended runtime change in the next trial.
6. Stop after any infrastructure fault, contradictory data, worsening safety
   margin, or two ineffective adjustments; diagnose before continuing.
7. Report the settings and evidence for every accepted or rejected change.
