#pragma once

#include <Arduino.h>
#include "config.h"
#include "maze/TileDirection.h"
#include "maze/coord.h"
#include <cstdint>

// Bits 0-3 are reserved for the walls.
constexpr uint8_t kVictimBit = 4;
constexpr uint8_t kObstacleBit = 5;
constexpr uint8_t kBlackTileBit = 6;
constexpr uint8_t kCheckpointBit = 7;

constexpr uint8_t kNumberOfDirections = 4;

constexpr uint8_t kWallTileWeight = 100;  // max weight
constexpr uint8_t kBlackTileWeight = MazeConfig::kBlackTileCost; // no pass
constexpr uint8_t kWhiteTileWeight = MazeConfig::kWhiteTileCost;   // min weight
constexpr uint8_t kBlueTileWeight = MazeConfig::kBlueTileCost;
constexpr uint8_t kRampWeight = MazeConfig::kRampTileCost;

constexpr coord kInvalidPosition = coord{255, 255, 255};
constexpr uint8_t kMaxInt = 255;
constexpr uint8_t kBaseCoord = 128;

class Tile {
public:
  // TODO: SAVE RAMP INFORMATION.
  coord position_;
  Tile *adjacentTiles_[kNumberOfDirections];
  uint8_t weights_[kNumberOfDirections];
  char data_;
  bool blueFloor = false;
  Tile();
  Tile(const coord &position);
  void addAdjacentTile(const TileDirection direction, Tile *tile,
                       const bool wall, const bool blue);
  void setWall(const TileDirection direction, const bool wall);
  bool hasWall(const TileDirection direction) const;
  bool hasVictim() const;
  void setVictim();
  bool hasObstacle() const;
  void setObstacle();
  bool hasBlackTile() const;
  void setBlackTile();
  bool hasCheckpoint() const;
  void setCheckpoint();
};
