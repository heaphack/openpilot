# Gold Volt

openpilot for a 2017 Chevrolet Volt that keeps its stock ASCM and stock automatic emergency braking (AEB).

Base: commaai nightly-chestnut `b7d6c40de` (v1.0.1, 2026-12-28). Each change is its own commit on top.

## Requirements

- **Stock ASCM firmware**, software 84876565 / 84876596. With any other ASCM software, openpilot doesn't turn off its LKA
  and ACC, so both send the same messages, Panda reports a relay malfunction and openpilot doesn't engage.
- For the patched ASCM firmware (C11, own-v1), use `gold-volt-12-14-26`. This branch has no support for it.
- With the ASCM unplugged it works like a normal openpilot install, without stock AEB.

## Changes

| Change | Notes |
|---|---|
| Longitudinal control like the stock ASCM's | One owner per request: axle torque to the powertrain or a signed acceleration to the EBCM |
| Auto-resume | Pulls away from a stop without the driver resuming |
| Stock `0x2CB` checksum | For all GM cars |
| Firmware fingerprinting | GM's query takes 2 s |
| Fingerprinting ignores diagnostics | The Volt's own checks after a start no longer leave it unrecognized |
| hewers' steering controller | His `lateral-all` (`60964cefb`): models the EPS's assist, learns what's left on each drive, pushes a stuck wheel |
| Steering | 4 Nm at 50 Hz, no minimum speed, the torque rate follows the EPS's own limit |
| Road roll stays live | Above 45° of steering, at a stop and in reverse. It used to freeze with paramsd's learned values |
| Engages from 3 mph | Instead of 18 mph |
| Stock ASCM stays connected | openpilot disables only its LKA and ACC, in RAM. Any ASCM restart makes it stock again |

## Parameters

| Parameter | Default | |
|---|---|---|
| `LateralTorqueBaseline` | off | Upstream's torque controller instead of hewers' |
| `LateralDriverModel` | off | The driver's torque as part of the steering model |
| `LateralTune` | none | Tune for one drive, `openpilot/tools/lateral_tune.py`. `ff_refit=0` goes back to hewers' earlier model |

No roll calibration is needed.

## Binaries

Panda only accepts the messages this branch sends with the Panda firmware from this branch. It's a debug build. The
ARM64 `libparams_c.so` has upstream's keys and the three above.

## Known limits

- openpilot doesn't react to stock AEB. It stays engaged, and the brake module uses the stronger brake request.
- Stock AEB is off for about 0.6 s while the ASCM restarts at the start of a drive.
- A restart of the ASCM loses driver settings changed in the last 10 minutes or so.
- The ECM can refuse an engagement at low speed. It shows as a cruise fault and passes when engaging again.
