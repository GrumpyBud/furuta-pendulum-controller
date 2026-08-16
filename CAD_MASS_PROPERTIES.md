# CAD mass-property notes

The controller's rotary inertia estimate comes from the assembled STEP model,
corrected to match the built mechanism. The original CAD used a `280 mm` arm
extrusion and a `120 mm` pendulum rod; the hardware uses `140 mm` and `200 mm`
parts. Applying those corrections places the pendulum pivot `181.5 mm` from the
motor axis.

## Material assumptions

| Component | Assumption |
| --- | --- |
| 2020 extrusion and hub | aluminum, `2.70 g/cm^3` |
| shafts | 304 stainless steel, `8.00 g/cm^3` |
| bearings and fasteners | steel, `7.85 g/cm^3` |
| printed parts | PETG, 55% of solid-CAD mass |

Printed parts were also evaluated at 40% and 70% of solid-CAD mass to avoid
treating an unknown slicer profile as exact.

## Corrected assembly estimate

| Part or group | Estimated contribution |
| --- | ---: |
| 140 mm 2020 extrusion | `0.000343 kg m^2` |
| printed bearing/encoder supports | `0.000489 kg m^2` |
| two bearings | `0.000170 kg m^2` |
| horizontal pivot shaft | `0.000544 kg m^2` |
| printed pendulum bracket | `0.000335 kg m^2` |
| 200 mm pendulum rod at 181.5 mm radius | `0.002650 kg m^2` |
| hubs and fasteners | `0.000625 kg m^2` |

The modeled contributions total about `0.00516 kg m^2`. Allowances for the
measured mass remainder, encoder and wiring, unmodeled fasteners, and motor rotor
produce a nominal complete upright yaw inertia of `0.00561 kg m^2`. The
controller was checked over `0.00510-0.00620 kg m^2`.

This is the complete upright generalized yaw inertia. Adding another
`pendulum_mass * arm_radius^2` term would count the pendulum-side mass twice.

## Geometry check

In the assembled model, the pendulum pivot shaft is parallel to the radial arm,
so the pendulum swings in the expected tangential/vertical plane. The fixed base
frame is excluded from the rotating inertia calculation.
