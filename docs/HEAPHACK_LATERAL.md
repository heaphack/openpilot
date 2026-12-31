# Heaphack lateral

`gold-volt-12-29-26` with its steering controller replaced: `LatControlEps` in place of hewers' `LatControlSteer`.
Everything else is Gold Volt's, see below. **Driven once (2026-12-31). The changes made after that drive are not driven
yet.**

Base: commaai nightly-chestnut `b7d6c40de` (v1.0.1, 2026-12-28). Each change is its own commit on top.

## The steering controller

`LatControlEps` is upstream's torque controller with its last step replaced. The lateral acceleration it asks for becomes
a torque at the pinion, and the Volt's EPS firmware map, inverted, gives the LKA command that adds that torque at this
speed and driver torque.

- **The firmware map** (`volt_eps.py`) is generated from the reduced firmware model, not fitted. It's the settled map:
  the EPS's filters, damping and rate limit aren't in it.
- **The load model** (`EPS_MODELS` in `latcontrol_eps.py`) is four numbers fitted on six drives of one 4 Nm Volt: torque
  per lateral acceleration, friction, an offset and a centring term. It stands in for the vehicle dynamics, which aren't
  modelled. A fifth number is the EPS's pull compensation as read from this car, 0.60 Nm: the EPS brings it in from 10
  to 40 km/h, so that share of the offset does the same.
- **Feedback** is upstream's, with its delay alignment and integral gain. The proportional gain is upstream's from
  72 km/h up and 0.4 of it up to 43 km/h. Through the map the same error moves the command another 0.5 to 0.9 times as
  much as with the Volt's `LatControlTorque` tune.
- **The torsion bar's torque** goes into the map as it reads, both ways: against the command the same command adds
  less at the pinion, so more is sent. That holds for a hand on the wheel too, up to the 4 Nm cap.
- **The driver:** while they steer, and for 1 s after, feedback against them is held to its highway gain and the
  integrator holds, as in hewers' controller. Hand-over isn't tuned yet.

Not in it, from hewers' controller: the learner, the stuck-wheel push, the yaw-rate correction, the driver model and the
live tune.

`volt_eps.py` has the EPS's assist and return-to-centre tables, read from its firmware. The branch is published on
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

## Before the next drive

- The same car and device mount as the six drives. The offset has that mount's roll bias and the road's crown in it,
  the pull term is this car's as read on 2026-12-29, and nothing learns either. With another mount, tires or alignment
  the car pulls to one side until the integrator has taken it up, which takes tens of seconds and doesn't happen below
  5 m/s.
- Watch below 45 km/h for the 2 Hz swing and for the opposite, a slow return to the lane: the feedback there is 0.4 of
  what it was. Nothing below 4 m/s went into the load model.
- A hand against the command now raises it. On the six drives' own interventions the command opposes the driver by
  more than 2 Nm in 8.8% of frames (version 32 3.6%, upstream's controller 60%), and is at full scale in 0.2%.
- Watch `torqueState.i` on straights (steady beyond 0.2 m/s² means the offset is off), lateral acceleration falling short
  in curves with `i` growing (the gain is low), and a 3 to 6 Hz ripple in the command or the wheel at 70 to 90 km/h.

## Requirements

- **Stock ASCM firmware**, software 84876565 / 84876596. With any other ASCM software, openpilot doesn't turn off its LKA
  and ACC, so both send the same messages, Panda reports a relay malfunction and openpilot doesn't engage.
- For the patched ASCM firmware (C11, own-v1), use `gold-volt-12-14-26`. This branch has no support for it.
- With the ASCM unplugged it works like a normal openpilot install, without stock AEB.
- **A 4 Nm EPS** with return-to-centre and pull compensation on, as on the car the load model was fitted on.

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
