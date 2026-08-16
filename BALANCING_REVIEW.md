# Controller design notes

This document records the model behind the implemented balance controller. It
is a reproducibility note, not a claim that a linear model proves stability on
the physical mechanism.

## Coordinates

The saved reference is arm centered and pendulum hanging. The firmware wraps the
pendulum angle so upright is `alpha = 0` and hanging is `alpha = -pi`. The state
order is

```text
x = [theta, alpha, theta_dot, alpha_dot]
```

Logical torque is converted back to the ODrive motor coordinate with the same
motor-direction sign used for position and velocity.

## Upright model

The working parameters are:

```text
m   = 0.159 kg
r   = 0.1815 m
l   = 0.05379 m
Jp  = 0.001141 kg m^2
M11 = 0.00561 kg m^2
```

For positive pendulum coupling, the continuous linear model used for the LQR is

```text
A = [[0,  0,          1, 0],
     [0,  0,          0, 1],
     [0, 32.61908,     0, 0],
     [0,117.88520,     0, 0]]

B = [[  0       ],
     [  0       ],
     [285.86613 ],
     [388.91291 ]]
```

The model is zero-order-hold discretized at `0.005 s`. The design uses

```text
Q = diag(1, 44.4444, 0.111111, 0.04)
R = 100
```

which gives the nominal gain

```text
K = [-0.09140, 1.44432, -0.06921, 0.13886]
tau = -K*x
```

The hardware-tuned default is
`[-0.07000, 1.60000, -0.06920, 0.09000]`. The derivation can be reproduced with
`python tools/design_balance_lqr.py`.

The native tests check state order, direction handling, gain bounds, saturation,
slew limiting, and several safety transitions. A sampled linear sweep across the
working inertia range is useful evidence, but it does not represent backlash,
flex, actuator dynamics, or sensor mounting errors.

## Swing-up and switching

The swing-up controller shapes pendulum energy around

```text
E = 0.5 * Jp * alpha_dot^2 + m*g*l*(cos(alpha) - 1)
```

Before a guarded trial, ODrive position control returns the arm to its saved
center and the firmware waits for the arm and pendulum to settle. The handoff to
torque mode is read back before swing-up begins. A bounded startup nudge breaks
the zero-energy deadlock at the hanging position.

Swing-up changes to balance only when upright angle and speed are both inside
the catch region. A wider exit threshold adds hysteresis. Every output path then
passes through a torque clamp and slew limiter.

## Timing and fault handling

The Teensy requests ODrive feedback every 5 ms during torque control. Feedback
is checksummed and rejected if late, non-finite, or malformed. Motion also stops
for stale browser dead-man messages, encoder errors, ODrive faults, predicted
travel violations, speed limits, or repeated control deadline misses.

The 50 ms ODrive watchdog is the motor-command fallback if UART fails while the
controller is armed. A physical power disconnect remains necessary because no
software path covers every computer, processor, or drive-stage failure.

## Hardware validation

Repository tests cannot validate mechanical signs, UART noise margin, real
torque production, regeneration behavior, or closed-loop stability. Powered
tests should remain guarded and current-limited, with logs reviewed for loop
time, transport errors, arm travel, speed, and bus voltage. Unrestricted
automatic swing-up stays locked until those trials are repeatable.
