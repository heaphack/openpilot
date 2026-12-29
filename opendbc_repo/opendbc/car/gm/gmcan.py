import math
from opendbc.car.can_definitions import CanData


def create_buttons(packer, bus, idx, button):
  values = {
    "ACCButtons": button,
    "RollingCounter": idx,
    "ACCAlwaysOne": 1,
    "DistanceButton": 0,
  }

  checksum = 240 + int(values["ACCAlwaysOne"] * 0xf)
  checksum += values["RollingCounter"] * (0x4ef if values["ACCAlwaysOne"] != 0 else 0x3f0)
  checksum -= int(values["ACCButtons"] - 1) << 4  # not correct if value is 0
  checksum -= 2 * values["DistanceButton"]

  values["SteeringButtonChecksum"] = checksum
  return packer.make_can_msg("ASCMSteeringButton", bus, values)


def create_pscm_status(packer, bus, pscm_status):
  values = {s: pscm_status[s] for s in [
    "HandsOffSWDetectionMode",
    "HandsOffSWlDetectionStatus",
    "LKATorqueDeliveredStatus",
    "LKADriverAppldTrq",
    "LKATorqueDelivered",
    "LKATotalTorqueDelivered",
    "RollingCounter",
    "PSCMStatusChecksum",
  ]}
  checksum_mod = int(1 - values["HandsOffSWlDetectionStatus"]) << 5
  values["HandsOffSWlDetectionStatus"] = 1
  values["PSCMStatusChecksum"] += checksum_mod
  return packer.make_can_msg("PSCMStatus", bus, values)


def create_steering_command(packer, bus, steer_torque_cmd, idx, lkas_active):
  values = {
    "LKASteeringCmdActive": lkas_active,
    "LKASteeringCmd": steer_torque_cmd,
    "RollingCounter": idx,
    "LKASteeringCmdChecksum": 0x1000 - (lkas_active << 11) - (steer_torque_cmd & 0x7ff) - idx
  }

  return packer.make_can_msg("ASCMLKASteeringCmd", bus, values)


def create_adas_keepalive(bus):
  dat = b"\x00\x00\x00\x00\x00\x00\x00"
  return [CanData(0x409, dat, bus), CanData(0x40a, dat, bus)]


def create_ascm_status(packer, bus, settings):
  # The driver's settings stored in the ASCM, and no vehicle ahead
  return [packer.make_can_msg("ASCM_365", bus, settings),
          packer.make_can_msg("ASCM_510", bus, {"VehicleAheadState": 0})]


def create_aeb_torque_reduction_request(packer, bus, torque, idx, active):
  values = {
    "RollingCounter": idx,
    "AEBTorqueReductionActive": active,
    "AEBTorqueReductionTarget": torque,
  }

  dat = packer.make_can_msg("ASCM_2CD", bus, values)[1]
  values["AEBTorqueReductionChecksum"] = -(idx + int.from_bytes(dat[1:3], "big")) & 0xffff

  return packer.make_can_msg("ASCM_2CD", bus, values)


def create_inactive_aeb_commands(packer, bus, idx):
  return [packer.make_can_msg("AEBCmd", bus, {"RollingCounter": idx, "AEBChecksum": -idx & 0xffff}),
          packer.make_can_msg("AEBCmdRedundant", bus, {"RollingCounter": idx, "AEBNoRequest": 1, "AEBChecksum": -(idx + 0x1000) & 0xffff}),
          packer.make_can_msg("ASCM_325", bus, {"RollingCounter": idx, "Checksum": -idx & 0x1ffff})]


def create_acc_powertrain_command(packer, bus, axle_torque_cmd, idx, powertrain_acc_active, at_full_stop):
  values = {
    "ACCActive": powertrain_acc_active,
    "RollingCounter": idx,
    "AxleTorqueCmd": axle_torque_cmd,
    "ACCFullStopActive": at_full_stop,
    "ACCType": 1,
  }

  dat = packer.make_can_msg("ACCPowertrainCmd", bus, values)[1]
  counter = (dat[0] >> 6) & 3
  protected = ((dat[0] & 1) << 24) | int.from_bytes(dat[1:4], "big")
  values["ACCPowertrainChecksum"] = (-(protected + counter)) & 0x1FFFFFF

  return packer.make_can_msg("ACCPowertrainCmd", bus, values)


def select_friction_brake_mode(brake_control_active, stopping_mode_requested, at_full_stop, brake_idle_mode):
  """Select ordinary acceleration control (0xA), stopping (0xB), hold (0xD), or the caller's idle mode."""
  if not brake_control_active:
    return brake_idle_mode
  if at_full_stop:
    return 0xD
  if stopping_mode_requested:
    return 0xB
  return 0xA


def create_friction_brake_command(packer, bus, brake_accel_cmd, idx, mode):
  """EBCMFrictionBrakeCmd: a signed acceleration request in m/s^2 (negative braking, positive a release of
  retained braking; the EBCM blends regen and friction itself) and the mode nibble. The field is 0.01 m/s^2
  per count; it is quantized here the way the packer quantizes it, so the checksum covers the bytes sent."""
  counts = int(math.floor(brake_accel_cmd * 100. + 0.5))
  raw = counts & 0xfff
  checksum = (0x10000 - (mode << 12) - raw - idx) & 0xffff

  values = {
    "RollingCounter": idx,
    "FrictionBrakeMode": mode,
    "FrictionBrakeChecksum": checksum,
    "FrictionBrakeCmd": counts * 0.01
  }

  return packer.make_can_msg("EBCMFrictionBrakeCmd", bus, values)


def create_acc_dashboard_command(packer, bus, enabled, target_speed_kph, hud_control, fcw):
  target_speed = min(target_speed_kph, 255)

  values = {
    "ACCAlwaysOne": 1,
    "ACCResumeButton": 0,
    "ACCSpeedSetpoint": target_speed,
    "ACCGapLevel": hud_control.leadDistanceBars * enabled,  # 3 "far", 0 "inactive"
    "ACCCmdActive": enabled,
    "ACCAlwaysOne2": 1,
    "ACCLeadCar": hud_control.leadVisible,
    "FCWAlert": 0x3 if fcw else 0
  }

  return packer.make_can_msg("ASCMActiveCruiseControlStatus", bus, values)


def create_adas_time_status(bus, tt, idx):
  dat = [(tt >> 20) & 0xff, (tt >> 12) & 0xff, (tt >> 4) & 0xff,
         ((tt & 0xf) << 4) + (idx << 2)]
  chksum = 0x1000 - dat[0] - dat[1] - dat[2] - dat[3]
  chksum = chksum & 0xfff
  dat += [0x40 + (chksum >> 8), chksum & 0xff, 0x12]
  return CanData(0xa1, bytes(dat), bus)


def create_adas_steering_status(bus, idx):
  dat = [idx << 6, 0xf0, 0x20, 0, 0, 0]
  chksum = 0x60 + sum(dat)
  dat += [chksum >> 8, chksum & 0xff]
  return CanData(0x306, bytes(dat), bus)


def create_adas_accelerometer_speed_status(bus, speed_ms, idx):
  spd = int(speed_ms * 16) & 0xfff
  accel = 0 & 0xfff
  # 0 if in park/neutral, 0x10 if in reverse, 0x08 for D/L
  #stick = 0x08
  near_range_cutoff = 0x27
  near_range_mode = 1 if spd <= near_range_cutoff else 0
  far_range_mode = 1 - near_range_mode
  dat = [0x08, spd >> 4, ((spd & 0xf) << 4) | (accel >> 8), accel & 0xff, 0]
  chksum = 0x62 + far_range_mode + (idx << 2) + dat[0] + dat[1] + dat[2] + dat[3] + dat[4]
  dat += [(idx << 5) + (far_range_mode << 4) + (near_range_mode << 3) + (chksum >> 8), chksum & 0xff]
  return CanData(0x308, bytes(dat), bus)


def create_adas_headlights_status(packer, bus):
  values = {
    "Always42": 0x42,
    "Always4": 0x4,
  }
  return packer.make_can_msg("ASCMHeadlight", bus, values)


def create_lka_icon_command(bus, active, critical, steer):
  if active and steer == 1:
    if critical:
      dat = b"\x50\xc0\x14"
    else:
      dat = b"\x50\x40\x18"
  elif active:
    if critical:
      dat = b"\x40\xc0\x14"
    else:
      dat = b"\x40\x40\x18"
  else:
    dat = b"\x00\x00\x00"
  return CanData(0x104c006c, dat, bus)
