# Heaphack lateral

`gold-volt-12-29-26` with its steering controller replaced: `LatControlEps` in place of hewers' `LatControlSteer`.
Everything else is Gold Volt's, see below. **Not driven yet.**

Base: commaai nightly-chestnut `b7d6c40de` (v1.0.1, 2026-12-28). Each change is its own commit on top.

## The steering controller

`LatControlEps` is upstream's torque controller with its last step replaced. The lateral acceleration it asks for becomes
a torque at the pinion, and the Volt's EPS firmware map, inverted, gives the LKA command that adds that torque at this
speed and driver torque.

- **The firmware map** (`volt_eps.py`) is generated from the reduced firmware model, not fitted. It's the settled map:
  the EPS's filters, damping and rate limit aren't in it.
- **The load model** (`EPS_MODELS` in `latcontrol_eps.py`) is four numbers fitted on six drives of one 4 Nm Volt: torque
  per lateral acceleration, friction, an offset and a centring term. It stands in for the vehicle dynamics, which aren't
  modelled.
- **Feedback** is upstream's, with its gains and delay alignment. Through the map the same error moves the command 0.5 to
  0.9 times as much as with the Volt's `LatControlTorque` tune.
- **The driver:** while they steer, and for 1 s after, feedback against them is held to its highway gain and the
  integrator holds, as in hewers' controller. A hand on the wheel can lower the command, never raise it.

Not in it, from hewers' controller: the learner, the stuck-wheel push, the yaw-rate correction, the driver model and the
live tune.

`volt_eps.py` has the EPS's assist and return-to-centre tables, read from its firmware. The branch is published on
`heaphack/openpilot` (public, 2026-12-31).

## Before the first drive

- The same car and device mount as the six drives. The offset has that mount's roll bias, the road's crown and the EPS's
  pull compensation in it, and nothing learns it. With another mount, tires or alignment the car pulls to one side until
  the integrator has taken it up, which takes tens of seconds and doesn't happen below 5 m/s.
- Start on a straight, wide road at 10 to 20 m/s, then gentle curves. Leave speeds below 6 m/s for later: nothing below
  4 m/s went into the load model.
- Watch `torqueState.i` on straights (steady beyond 0.2 m/s² means the offset is off), lateral acceleration falling short
  in curves with `i` growing (the gain is low), left-right wander at 20 to 50 km/h, and a 3 to 6 Hz ripple in the command
  or the wheel at 70 to 90 km/h.
- Open loop on the six drives the feedforward is 0.21 Nm rms from the command gold-volt sent (upstream's controller 0.29,
  hewers' 0.21). No closed-loop test on the car or on a validated model of it.

## Requirements

- **Stock ASCM firmware**, software 84876565 / 84876596. With any other ASCM software, openpilot doesn't turn off its LKA
  and ACC, so both send the same messages, Panda reports a relay malfunction and openpilot doesn't engage.
- For the patched ASCM firmware (C11, own-v1), use `gold-volt-12-14-26`. This branch has no support for it.
- With the ASCM unplugged it works like a normal openpilot install, without stock AEB.
- **A 4 Nm EPS** with return-to-centre on, as on the car the load model was fitted on.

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
