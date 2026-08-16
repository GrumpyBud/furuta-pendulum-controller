# Mechanism data

These are the measurements used by the current controller. Values marked as
estimates come from oscillation tests or the corrected CAD assembly rather than
a direct inertia measurement.

## Pendulum and arm

| Item | Value | Method |
| --- | ---: | --- |
| Transmission | `1:1` | direct drive |
| Pendulum-side mass | `0.159 kg` | scale measurement |
| Pendulum rod | `8 mm x 200 mm` stainless steel | direct measurement |
| Small-angle period | `0.7327 s` | mean of three five-cycle trials |
| Pivot-to-COM distance | `0.05379 m` | component-mass estimate |
| Pendulum pivot inertia | `0.001141 kg m^2` | period and COM estimate |
| Motor axis to pendulum pivot | `0.1815 m` | measured assembly/CAD correction |
| Complete upright yaw inertia | `0.00561 kg m^2` | assembled CAD estimate |
| Yaw inertia working range | `0.00510-0.00620 kg m^2` | material uncertainty sweep |

The period calculation uses

```text
J_p = m * g * l * (T / (2*pi))^2
```

with `m = 0.159 kg`, `l = 0.05379 m`, and `T = 0.7327 s`.

## Actuator and power system

| Item | Current value |
| --- | ---: |
| Motor | ODrive D5065, `270 KV`, 7 pole pairs |
| Torque constant | `0.0306296 N m/A` |
| ODrive motor soft/hard maximum | `15 A` / `18 A` |
| ODrive velocity limit | `1.5 turn/s` |
| DC current trips | `+25 A` / `-5 A` |
| Bus-voltage trips | `19.8 V` / `25.5 V` |
| Battery | 6S, 5 Ah LiPo |
| DC breaker | `30 A` |
| Brake resistor | `2 ohm`, `50 W` |

The firmware converts current limits with the measured torque constant. Its
current commissioning clamps are `4 A` for upright tuning, `10 A` for balance,
and `15 A` for guarded swing-up. The ODrive hard limit remains an independent
cutoff.

## Signs and limits

- `kMotorDirection = +1`
- `kPendulumDirection = -1`
- software arm travel limit: `2.4 rad`
- control direction has been checked on the physical mechanism
- unrestricted automatic swing-up remains disabled

The source of truth for values used by the firmware is
[`include/config.hpp`](include/config.hpp). If a measurement here and the code
disagree, stop and reconcile them before a powered test.

## Measurements still worth improving

- motor rotor inertia from a manufacturer measurement;
- physical left/right hard-stop distances;
- repeatable loop-time and UART error data under full-speed motion;
- friction and damping estimates from recorded decay tests;
- brake-resistor pulse-energy and temperature margin.
