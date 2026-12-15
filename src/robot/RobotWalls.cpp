#include "Pins_ID.h"
#include "robot/Robot.h"

WallReading Robot::readWall(uint8_t direction) {
  if (direction >= 4)
    return WallReading::kUnknown;
  WallReading readings[4];
  scanWalls(1u << direction, readings);
  return readings[direction];
}

void Robot::scanWalls(uint8_t directions, WallReading (&readings)[4]) {
  uint8_t relativeDir = 0;
  int deltaTargetAngle = static_cast<int>(targetAngle);
  switch (deltaTargetAngle) {
  case 0:
  case 360:
    relativeDir = 0;
    break;
  case 90:
    relativeDir = 1;
    break;
  case 180:
    relativeDir = 2;
    break;
  case 270:
    relativeDir = 3;
    break;
  default:
    // Unexpected orientation, keep default (front)
    relativeDir = 0;
    break;
  }
  constexpr uint8_t slotsBySide[][2] = {
      {vlxID::frontLeft, vlxID::frontRight},
      {vlxID::rightFront, vlxID::rightBack},
      {vlxID::backLeft, vlxID::backRight},
      {vlxID::leftFront, vlxID::leftBack},
  };
  uint8_t slotMask = 0;
  for (uint8_t direction = 0; direction < 4; ++direction) {
    readings[direction] = WallReading::kUnknown;
    if (!(directions & (1u << direction)))
      continue;
    for (uint8_t slot : slotsBySide[kRelativeSide[relativeDir][direction]])
      slotMask |= 1u << slot;
  }
  RangeScan samples[VLX::kSlotCount];
  sampleRanges(slotMask, samples);

  for (uint8_t direction = 0; direction < 4; ++direction) {
    if (!(directions & (1u << direction)))
      continue;
    const uint8_t side = kRelativeSide[relativeDir][direction];
    const auto &slots = slotsBySide[side];
    const RangeScan &first = samples[slots[0]];
    const RangeScan &second = samples[slots[1]];
    const uint16_t nearestMm = min(first.nearestMm, second.nearestMm);
    const uint16_t wallDistanceMm = side == 0   ? MazeConfig::kFrontWallDistanceMm
                                    : side == 2 ? MazeConfig::kBackWallDistanceMm
                                                : MazeConfig::kSideWallDistanceMm;
    if (nearestMm != UINT16_MAX) {
      readings[direction] = nearestMm < wallDistanceMm ? WallReading::kWall : WallReading::kOpen;
    } else if (first.noEcho() || second.noEcho()) {
      readings[direction] = WallReading::kOpen;
    } else if (Debug::kDebugWalls && side == 3 && vlxID::connectors[slots[0]] != vlxID::kNone) {
      Serial.printf(
          "VLX%u left side unknown: initialized=%s, no-echo samples=%u, unread samples=%u.\n",
          unsigned(vlxID::connectors[slots[0]]), vlx[slots[0]].initialized ? "yes" : "no",
          unsigned(first.misses), unsigned(first.remaining));
    }
  }
}

void Robot::sampleRanges(uint8_t slotMask, RangeScan (&samples)[VLX::kSlotCount]) {
  constexpr uint32_t kScanTimeoutMs = (RangeScan::kSamples + 2) * VlxConfig::kRangePeriodMs;
  unsigned pendingSensors = 0;
  for (uint8_t slot = 0; slot < VLX::kSlotCount; ++slot) {
    samples[slot] = RangeScan{};
    if (!(slotMask & (1u << slot)) || !vlx[slot].initialized)
      continue;
    // Discard a queued result and the conversion started before this scan.
    uint16_t unused = 0;
    vlx[slot].pollRange(unused);
    samples[slot].remaining = RangeScan::kSamples;
    ++pendingSensors;
  }

  const uint32_t startedMs = millis();
  while (pendingSensors && !buttonPressed && millis() - startedMs < kScanTimeoutMs) {
    for (uint8_t slot = 0; slot < VLX::kSlotCount; ++slot) {
      RangeScan &sample = samples[slot];
      if (!sample.remaining)
        continue;
      uint16_t millimeters = 0;
      const RangeReading reading = vlx[slot].pollRange(millimeters);
      if (reading == RangeReading::kPending)
        continue;
      if (sample.discard) {
        sample.discard = false;
        continue;
      }
      if (reading == RangeReading::kDistance && millimeters < sample.nearestMm) {
        sample.nearestMm = millimeters;
      } else if (reading == RangeReading::kNoEcho) {
        ++sample.misses;
      }
      if (--sample.remaining == 0)
        --pendingSensors;
    }
    if (pendingSensors)
      waitMs(1);
  }
}
