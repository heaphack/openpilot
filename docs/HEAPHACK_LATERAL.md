# Heaphack lateral

`gold-volt-12-29-26` with its steering controller replaced: `LatControlEps` in place of hewers' `LatControlSteer`.
Everything else is Gold Volt's, see below. Driven five times: version 32 once and version 33 three times on 2026-12-31,
version 34 once on 2027-01-01. **Version 35 is not driven yet.**

Base: commaai nightly-chestnut `b7d6c40de` (v1.0.1, 2026-12-28). Each change is its own commit on top.

## The steering controller

`LatControlEps` is upstream's torque controller with its last step replaced. A model of the car gives the torque the
steering takes at the pinion for the plan, what the EPS gives on its own comes off it, and the Volt's EPS firmware map,
inverted, gives the LKA command that adds the rest at this speed and driver torque.

- **The firmware map** (`volt_eps.py`) is generated from the reduced firmware model, not fitted. It's the settled map:
  the EPS's filters, damping and rate limit aren't in it.
- **The load model** (`EPS_MODELS` in `latcontrol_eps.py`) is the torque the steering takes, in parts named for what
  causes them. Six constants are fitted on six drives of one 4 Nm Volt. All of it reads the plan.

  | Part | What it is | Size |
  |---|---|---|
  | `side_force_centering_torque` | The tires' side force behind the steering axis. Road roll counts in full | 3.08 Nm per m/s² |
  | `angle_centering_torque` | The car's weight on its tilted steering axes, and tire twist in tight turns | 24.3 Nm × sin(road wheel angle) |
  | `unknown_centering_torque` | A centering torque within a few degrees of straight. Cause not found | 0.88 Nm |
  | `mechanical_friction` | Against the wheel's motion, keeping the way it last moved | 0.77 Nm |
  | `tire_scrub_torque` | The tires resist being twisted as they roll | 0.38 Nm per degree of wheel per meter |
  | `unknown_steering_pull_torque` | What the steering takes to run straight on a road that reads level. Cause not found | −1.21 Nm (the car pulls left) |

  The first three add up to `mechanical_centering_torque`.
- **What the EPS gives on its own** comes off the load: its return-to-center, from its firmware tables, and its pull
  compensation, 0.60 Nm to the left on this car as read from the EPS, which it brings in from 10 to 40 km/h.
- **Feedback** is upstream's, with its delay alignment and integral gain. The proportional gain is upstream's from
  72 km/h up and 0.4 of it up to 43 km/h. Through the map the same error moves the command another 0.5 to 0.9 times as
  much as with the Volt's `LatControlTorque` tune. The load model's lower gain doesn't change it. Upstream's friction
  term isn't in it from version 35: the part that follows the plan is the load model's, and the part that answered the
  tracking error is dropped.
- **The torsion bar's torque** goes into the map as it reads, both ways: against the command the same command adds
  less at the pinion, so more is sent. That holds for a hand on the wheel too, up to the 4 Nm cap.
- **The driver:** while they steer, and for 1 s after, feedback against them is held to its highway gain and the
  integrator holds, as in hewers' controller. Hand-over isn't tuned yet.

Not in it, from hewers' controller: the learner, the stuck-wheel push, the yaw-rate correction, the driver model and the
live tune.

`volt_eps.py` has the EPS's assist and return-to-center tables, read from its firmware. The branch is published on
`heaphack/openpilot` (public, 2026-12-31).

## First drive (2026-12-31)

Version 32. What it showed, and what version 33 changes:

- **The wheel swung at 2 Hz** for 10 s while slowing from 41 km/h. Upstream's proportional gain makes the feedback a
  spring of 0.4 to 0.6 Nm at the pinion per degree of wheel at low speed, and the car controller's rate limit added
  54° of lag. Now 0.4 of that gain up to 43 km/h. On the recorded swing the request goes from 0.96 to 0.47 Nm rms,
  which is open loop: whether the swing is gone takes a drive.
- **Hard turns leaned on the feedback.** Hands off, the torsion bar reads 0.2 to 0.4 Nm against the command in a turn.
  Only torque with the command was counted, so the command added 1.4 to 3.2 Nm less at the pinion than the controller
  took it to. Now counted both ways. In that drive's six hardest turns the feedforward alone was 0.13 to 0.36 Nm of
  command short, and is now within 0.11.
- **"Take control" in one hard turn** was openpilot's cap on planned lateral acceleration (the plan asked 4.4 m/s²), not
  the torque limit. Nothing changed for it.
- **Pull compensation** used to be in the offset at every speed. It's unproven at this size: on the six drives'
  straights at 14 to 29 km/h the feedforward goes from 0.06 to 0.10 Nm of command too far right to 0.07 to 0.11 too
  far left.

On the six drives, open loop, the feedforward is 0.20 Nm rms from the command gold-volt sent (version 32 0.21,
upstream's controller 0.29, hewers' 0.21). No closed-loop test on a validated model of the car.

## Version 33 drives (2026-12-31)

Three drives. What they showed, and what version 34 changes:

- **The feedforward leaned on the feedback in turns and at low speed.** Replayed open loop on five drives (these three,
  the first drive and one of hewers' controller), what it left to the feedback over 2 s and longer was 0.83 Nm rms at
  the pinion (hewers' 0.70), and 1.60 Nm at 14 to 29 km/h.
- **Why:** the one gain carried a load that goes with the steering angle and not with lateral acceleration, so it was
  too high (3.92 Nm per m/s², now 3.08). The friction followed the planned jerk and was too small while the wheel
  moved, most at low speed. Road roll counted 0.85 of its physical weight.
- **Version 34** has the load model in the parts above, fitted on the six older drives only. On the five later drives,
  which had no part in the fit, the same measure is 0.57 Nm, and 0.6 at 14 to 29 km/h. That's open loop on recorded
  plans: whether the car tracks better takes a drive.
- **The wheel still swung twice** (22 s and 3 s). Nothing in the feedback changed for it.

## Version 34 drive (2027-01-01)

One drive, 5.3 min hands off. What it showed, and what version 35 changes:

- **The load model held up.** What the feedforward left to the feedback over 2 s and longer was 0.68 Nm rms at the
  pinion. Version 33's and hewers' feedforward, replayed on the same recording, leave 1.21 and 1.05. Over the ten
  hardest turns the feedback averaged 0% of the feedforward, turn by turn −11% to +12%.
- **The wheel swung at 1.2 to 1.6 Hz below 43 km/h**: three times, 11% of the hands-off time there (version 33: none).
  On a straight the planned steering angle moves by up to a degree with no maneuver behind it. `mechanical_friction`,
  `tire_scrub_torque` and `unknown_centering_torque` turn that into torque, and the wheel follows. **Version 35
  doesn't change this**, so that it changes one thing only.
- **A 3 Hz ripple at 43 to 75 km/h.** It's the feedback's, and it's in the version 33 and hewers' drives too.
- **Friction was covered twice.** Upstream's friction term answers the planned jerk and the tracking error under one
  cap. Version 34 moved the plan's half into the load model and kept the error's half with a cap of its own, so the two
  gave up to 1.45 Nm for 0.77 Nm of friction. On the road the error's half pointed along the wheel's motion half the
  time, which is chance. It was a second proportional gain of 3.4 Nm per m/s², 0.4 to 1.1 times the PID's own from
  29 km/h up.
- **Version 35 drops the friction term on the tracking error.** Nothing else changes: the load model is version 34's.
- **"Take control" in one hard turn** was again openpilot's cap on planned lateral acceleration, not the torque limit.

## Before the next drive

- The same car and device mount as the six drives. `unknown_steering_pull_torque` is this car's on that mount, the
  pull compensation is this car's as read on 2026-12-29, and nothing learns either. Road roll counts in full now, so a
  mount that reads roll 1° off shifts the torque on a straight by 0.53 Nm. With another mount, tires or alignment
  the car pulls to one side until the integrator has taken it up, which takes tens of seconds and doesn't happen below
  5 m/s.
- New in version 35: a small tracking error is answered by the proportional gain alone, 4.5 Nm per m/s² at 43 km/h
  where it was 7.9. Nobody has driven without the term. Watch straights for a car that sits beside the plan or comes
  back to it slowly, and for `torqueState.i` doing more of the work.
- The 3 Hz ripple at 43 to 75 km/h should be smaller than on version 34's drive. That's from the loop gain on recorded
  data, not from a drive.
- Below 43 km/h expect the wheel to swing on straights as on version 34's drive, and keep a hand ready. The feedback
  there is a little weaker now (7% at 11 km/h, 42% at 29 km/h), which can go either way for the swing. Nothing below
  4 m/s went into the load model.
- Above 58 km/h the feedforward asks 0.4 to 0.7 Nm too much along the wheel's motion. Watch for overshoot in lane
  changes and curve entries there.
- A hand against the command now raises it. On the six drives' own interventions the command opposes the driver by
  more than 2 Nm in 8.8% of frames (version 32 3.6%, upstream's controller 60%), and is at full scale in 0.2%.
- Watch `torqueState.i` on straights (steady beyond 0.2 m/s² means the pull torque is off), lateral acceleration falling
  short in curves with `i` growing (the gain is low). `torqueState` is in the PID's m/s²: × 3.917 gives Nm at the
  pinion. From version 35 `torqueState.f` is the plan's feedforward alone, and `p` and `i` are all of the feedback.

## Requirements

- **Stock ASCM firmware**, software 84876565 / 84876596. With any other ASCM software, openpilot doesn't turn off its LKA
  and ACC, so both send the same messages, Panda reports a relay malfunction and openpilot doesn't engage.
- For the patched ASCM firmware (C11, own-v1), use `gold-volt-12-14-26`. This branch has no support for it.
- With the ASCM unplugged it works like a normal openpilot install, without stock AEB.
- **A 4 Nm EPS** with return-to-center and pull compensation on, as on the car the load model was fitted on.

## Changes

| Change | Notes |
|---|---|
| Longitudinal control like the stock ASCM's | One owner per request: axle torque to the powertrain or a signed acceleration to the EBCM |
| Auto-resume | Pulls away from a stop without the driver resuming |
| Stock `0x2CB` checksum | For all GM cars |
| Firmware fingerprinting | GM's query takes 2 s |
| Fingerprinting ignores diagnostics | The Volt's own checks after a start no longer leave it unrecognized |
| `LatControlEps` | The steering controller above, in place of hewers' |
| Steering | 4 Nm at 50 Hz, no minimum speed, the torque rate follows the EPS's own limit |
| Road roll stays live | Above 45° of steering, at a stop and in reverse. It used to freeze with paramsd's learned values |
| Engages from 3 mph | Instead of 18 mph |
| Stock ASCM stays connected | openpilot disables only its LKA and ACC, in RAM. Any ASCM restart makes it stock again |

## Parameters

| Parameter | Default | |
|---|---|---|
| `LateralTorqueBaseline` | off | Upstream's torque controller instead of `LatControlEps` |

The parameter is persistent and has the name it has on Gold Volt: a device that had it on there still has it on.
Upstream's controller pushes back harder on a steering driver at low speed: on the six drives' own interventions below
6 m/s it asked for full torque against the driver in 63% of frames, `LatControlEps` in under 1%.

No roll calibration is needed.

## Binaries

Panda only accepts the messages this branch sends with the Panda firmware from this branch. It's Gold Volt's debug build:
the Panda and safety sources are the same. The ARM64 `libparams_c.so` has upstream's keys and the one above.

## Known limits

- openpilot doesn't react to stock AEB. It stays engaged, and the brake module uses the stronger brake request.
- Stock AEB is off for about 0.6 s while the ASCM restarts at the start of a drive.
- A restart of the ASCM loses driver settings changed in the last 10 minutes or so.
- The ECM can refuse an engagement at low speed. It shows as a cruise fault and passes when engaging again.
