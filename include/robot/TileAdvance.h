#pragma once

#include "config.h"

// kBlocked: a wall or obstacle stopped the robot before half a tile, and it returned to the start
// tile.
enum class AdvanceStatus {
  kInterrupted,
  kCompleted,
  kBlackTile,
  kTimedOut,
  kNoAdvance,
  kRampCompleted,
  kBlocked
};

class TileAdvance {
public:
  enum class Reference { kEncoder, kFront, kBack };

  TileAdvance(Reference reference, float targetCm, float encoderTargetCm)
      : reference_(reference), targetCm_(targetCm), encoderTargetCm_(encoderTargetCm) {}

  Reference reference() const { return reference_; }
  void useEncoderReference() { reference_ = Reference::kEncoder; }
  // Stop when the front wall reads targetCm, for a wall that came into range mid-advance.
  void useFrontReference(float targetCm) {
    reference_ = Reference::kFront;
    targetCm_ = targetCm;
  }

  float remainingCm(float encoderCm, bool validWall, float wallCm) {
    if (reference_ != Reference::kEncoder && !validWall) {
      reference_ = Reference::kEncoder;
    }
    if (reference_ == Reference::kEncoder)
      return encoderTargetCm_ - encoderCm;
    const float wallRemaining =
        reference_ == Reference::kFront ? wallCm - targetCm_ : targetCm_ - wallCm;
    return wallRemaining;
  }

  bool done(float remaining) const {
    if (reference_ == Reference::kEncoder)
      return remaining <= Motion::kEncoderStopToleranceCm;
    return remaining <= MazeConfig::kCenterToleranceMm / 10.0f;
  }

  AdvanceStatus completionStatus(float remainingCm, float traveledCm) const {
    if (!done(remainingCm))
      return AdvanceStatus::kInterrupted;
    if (traveledCm <= 0.0f)
      return AdvanceStatus::kNoAdvance;
    return AdvanceStatus::kCompleted;
  }

private:
  Reference reference_;
  float targetCm_;
  float encoderTargetCm_;
};
