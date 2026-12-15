#include "maze/Maze.h"
#include "Arduino.h"
#include "Pins_ID.h"
#include <climits>

coord startCoord = {kBaseCoord, kBaseCoord, kBaseCoord};
coord robotCoord = {kBaseCoord, kBaseCoord, kBaseCoord};
TileDirection directions[4] = {TileDirection::kLeft, TileDirection::kDown, TileDirection::kRight,
                               TileDirection::kUp};
coord checkpointCoord = {kBaseCoord, kBaseCoord, kBaseCoord};
int robotOrientation = 0;

namespace {
void MazeDebug(const char *message) {
  if (Debug::kDebugNavigation) {
    Serial.println(message);
  }
}

const char *directionName(TileDirection direction) {
  switch (direction) {
  case TileDirection::kUp:
    return "up";
  case TileDirection::kRight:
    return "right";
  case TileDirection::kDown:
    return "down";
  case TileDirection::kLeft:
    return "left";
  default:
    return "none";
  }
}

void MazeDebugCoord(const char *label, const coord &value) {
  if (!Debug::kDebugNavigation) {
    return;
  }

  Serial.print(label);
  Serial.print(" (");
  Serial.print(static_cast<int>(value.x));
  Serial.print(", ");
  Serial.print(static_cast<int>(value.y));
  Serial.print(", ");
  Serial.print(static_cast<int>(value.z));
  Serial.println(")");
}

void setWallBetween(Tile &from, Tile &to, uint8_t side) {
  const uint8_t reverse = (side + 2) % kNumberOfDirections;
  from.setWall(static_cast<TileDirection>(side), true);
  from.weights_[side] = kWallTileWeight;
  // Do not overwrite an unrelated reverse edge at a ramp.
  if (to.adjacentTiles_[reverse] == nullptr || to.adjacentTiles_[reverse] == &from ||
      to.adjacentTiles_[reverse] == &to) {
    to.setWall(static_cast<TileDirection>(reverse), true);
    to.weights_[reverse] = kWallTileWeight;
  }
}
// Make every known edge into a blue tile cost kBlueTileWeight, so routes avoid revisiting it.
// Neighbors linked before the tile was found blue still carry the white weight.
void markBlueTile(Tile &blue) {
  blue.blueFloor = true;
  for (uint8_t side = 0; side < kNumberOfDirections; ++side) {
    Tile *neighbor = blue.adjacentTiles_[side];
    if (neighbor == nullptr || neighbor == &blue)
      continue;
    const uint8_t reverse = (side + 2) % kNumberOfDirections;
    // Only plain edges: walls, black tiles and ramps keep their own weight.
    if (neighbor->adjacentTiles_[reverse] == &blue &&
        neighbor->weights_[reverse] == kWhiteTileWeight) {
      neighbor->weights_[reverse] = kBlueTileWeight;
    }
  }
}
} // namespace

Maze::Maze() {}

Maze::MoveResult Maze::stopWithUncertainPosition(const char *message) {
  robot.stop();
  stopped_ = true;
  MazeDebug(message);
  return MoveResult::kInterrupted;
}

Maze::MoveResult Maze::followStep(Tile &from, Tile &to, arrCustom<coord> &tilesMap,
                                  arrCustom<Tile> &tiles) {
  const coord &next = to.position_;
  const int dx = int(next.x) - int(robotCoord.x);
  const int dy = int(next.y) - int(robotCoord.y);
  TileDirection direction = TileDirection::kNone;
  if (dx == 1 && dy == 0)
    direction = TileDirection::kRight;
  if (dx == -1 && dy == 0)
    direction = TileDirection::kLeft;
  if (dx == 0 && dy == 1)
    direction = TileDirection::kUp;
  if (dx == 0 && dy == -1)
    direction = TileDirection::kDown;
  if (direction == TileDirection::kNone)
    return MoveResult::kUnknown;

  const uint8_t side = static_cast<uint8_t>(direction);
  if (from.adjacentTiles_[side] != &to)
    return MoveResult::kUnknown;
  const int heading = side * 90;
  if (robot.buttonPressed)
    return MoveResult::kInterrupted;
  // In a dead end (walls on every other side) turn 180 degrees at once; elsewhere keep two turns.
  bool deadEnd = true;
  for (const TileDirection other : directions) {
    if (other != direction && !from.hasWall(other))
      deadEnd = false;
  }
  if ((heading + 180) % 360 == robotOrientation && !deadEnd) {
    if (!robot.rotate(heading % 180 == 0 ? 90 : 180)) {
      if (robot.buttonPressed)
        return MoveResult::kInterrupted;
      return stopWithUncertainPosition("Stopped: intermediate turn failed.");
    }
  }
  if (heading == robotOrientation) {
    // Going straight: no turn in place. The advance corrects the heading while it drives.
    robot.holdHeading(heading);
  } else if (!robot.rotate(heading)) {
    if (robot.buttonPressed)
      return MoveResult::kInterrupted;
    return stopWithUncertainPosition("Stopped: turn failed.");
  }
  if (robot.buttonPressed)
    return MoveResult::kInterrupted;
  robotOrientation = heading;

  // Recheck the planned edge with the front sensors while still on this tile.
  const WallReading reading = robot.readWall(side);
  if (robot.buttonPressed)
    return MoveResult::kInterrupted;
  if (reading == WallReading::kUnknown) {
    MazeDebug("Front reading unknown; deferring this exit.");
    return MoveResult::kUnknown;
  }
  if (reading == WallReading::kWall) {
    setWallBetween(from, to, side);
    MazeDebug("Front wall confirmed; update map and replan.");
    return MoveResult::kBlocked;
  }

  MazeDebugCoord("Next tile", next);
  const AdvanceResult advance = robot.advanceTile();
  if (robot.buttonPressed)
    return MoveResult::kInterrupted;
  if (advance.status == AdvanceStatus::kNoAdvance)
    return MoveResult::kUnknown;
  if (advance.status == AdvanceStatus::kBlocked) {
    // The robot returned to the start tile; record the obstacle as a wall.
    setWallBetween(from, to, side);
    MazeDebug("Wall reached inside the tile; update map and replan.");
    return MoveResult::kBlocked;
  }
  if (advance.status == AdvanceStatus::kBlackTile) {
    to.setBlackTile();
    robot.blackTile = false;
    if (advance.blackTileRetreat.status != BlackTileRetreatStatus::kReturned) {
      return stopWithUncertainPosition("Stopped: black-tile retreat incomplete.");
    }
    return MoveResult::kBlocked;
  }
  if (advance.status == AdvanceStatus::kRampCompleted) {
    const int floorDelta = robot.rampState == RampState::kUp ? 1 : -1;
    robot.rampState = RampState::kNone;
    const int landingFloor = int(robotCoord.z) + floorDelta;
    if (landingFloor < 0 || landingFloor >= kInvalidPosition.z) {
      return stopWithUncertainPosition("Stopped: ramp landing is outside the map.");
    }
    const coord landing{next.x, next.y, static_cast<uint8_t>(landingFloor)};
    if (next == landing) {
      robotCoord = landing;
      return MoveResult::kAdvanced;
    }
    if (next.z != robotCoord.z) {
      return stopWithUncertainPosition("Stopped: ramp did not reach the expected floor.");
    }
    uint8_t landingIndex = tilesMap.getIndex(landing);
    if (landingIndex == kMaxInt) {
      if (tilesMap.count() >= kMaxInt) {
        return stopWithUncertainPosition("Stopped: no space to map the ramp landing.");
      }
      tilesMap.push_back(landing);
      landingIndex = tilesMap.getIndex(landing);
      tiles.set(landingIndex, Tile(landing));
    }
    Tile &landingTile = tiles.getValue(landingIndex);
    const uint8_t reverse = (side + 2) % kNumberOfDirections;
    if (landingTile.adjacentTiles_[reverse] != nullptr &&
        landingTile.adjacentTiles_[reverse] != &from) {
      return stopWithUncertainPosition("Stopped: ramp landing conflicts with the map.");
    }
    if (to.adjacentTiles_[reverse] == &from) {
      to.adjacentTiles_[reverse] = nullptr;
    }
    from.addAdjacentTile(direction, &landingTile, false, false);
    landingTile.addAdjacentTile(static_cast<TileDirection>(reverse), &from, false, false);
    from.weights_[side] = kRampWeight;
    landingTile.weights_[reverse] = kRampWeight;
    robotCoord = landing;
    return MoveResult::kNewRamp;
  }
  if (advance.status != AdvanceStatus::kCompleted || next.z != robotCoord.z) {
    return stopWithUncertainPosition("Stopped: advance did not confirm the expected tile.");
  }
  if (robot.blueTile) {
    markBlueTile(to);
    if (from.weights_[side] == kWhiteTileWeight)
      from.weights_[side] = kBlueTileWeight;
    robot.blueTile = false;
  }
  if (robot.checkpoint) {
    to.setCheckpoint();
    checkpointCoord = next;
    robot.checkpoint = false;
  }
  robotCoord = next;
  return MoveResult::kAdvanced;
}

uint8_t Maze::nextPathStep(uint8_t start, uint8_t goal, const uint8_t *deferred,
                           arrCustom<coord> &tilesMap, arrCustom<Tile> &tiles,
                           arrCustom<coord> &visitedMap) {
  int distance[kMaxInt];
  uint8_t previous[kMaxInt];
  bool explored[kMaxInt] = {};
  const size_t count = tilesMap.count();
  for (size_t index = 0; index < count; ++index) {
    distance[index] = INT_MAX;
    previous[index] = kMaxInt;
  }
  if (start >= count || goal >= count || start == goal)
    return kMaxInt;
  distance[start] = 0;

  while (!robot.buttonPressed) {
    uint8_t current = kMaxInt;
    int minDistance = INT_MAX;
    for (size_t index = 0; index < count; ++index) {
      if (!explored[index] && distance[index] < minDistance) {
        current = static_cast<uint8_t>(index);
        minDistance = distance[index];
      }
    }
    if (current == kMaxInt)
      return kMaxInt;
    if (current == goal) {
      uint8_t step = goal;
      while (previous[step] != start) {
        step = previous[step];
        if (step == kMaxInt)
          return kMaxInt;
      }
      return step;
    }

    explored[current] = true;
    const Tile &tile = tiles.getValue(current);
    for (const TileDirection direction : directions) {
      const uint8_t side = static_cast<uint8_t>(direction);
      if (tile.hasWall(direction) || (deferred[current] & (1u << side)))
        continue;
      const Tile *adjacent = tile.adjacentTiles_[side];
      if (adjacent == nullptr || adjacent->hasBlackTile())
        continue;
      const uint8_t candidate = tilesMap.getIndex(adjacent->position_);
      if (candidate >= count || explored[candidate])
        continue;
      if (candidate != goal && visitedMap.getIndex(adjacent->position_) == kMaxInt)
        continue;
      const int weight = minDistance + tile.weights_[side];
      if (weight < distance[candidate]) {
        distance[candidate] = weight;
        previous[candidate] = current;
      }
    }
  }
  return kMaxInt;
}

Maze::RouteResult Maze::dijkstra(const coord &goal, arrCustom<coord> &tilesMap,
                                 arrCustom<Tile> &tiles, arrCustom<coord> &visitedMap) {
  // An inconclusive edge is excluded only for this goal, not added as a wall.
  uint8_t deferred[kMaxInt] = {};
  while (!robot.buttonPressed && robotCoord != goal) {
    const uint8_t start = tilesMap.getIndex(robotCoord);
    const uint8_t step =
        nextPathStep(start, tilesMap.getIndex(goal), deferred, tilesMap, tiles, visitedMap);
    if (step == kMaxInt)
      return RouteResult::kUnreachable;
    Tile &from = tiles.getValue(start);
    Tile &to = tiles.getValue(step);
    const MoveResult result = followStep(from, to, tilesMap, tiles);
    if (result == MoveResult::kInterrupted)
      return RouteResult::kUnreachable;
    if (result == MoveResult::kNewRamp)
      return RouteResult::kNewRamp;
    if (result == MoveResult::kUnknown) {
      for (const TileDirection direction : directions) {
        const uint8_t side = static_cast<uint8_t>(direction);
        if (from.adjacentTiles_[side] == &to)
          deferred[start] |= 1u << side;
      }
    }
  }
  return !robot.buttonPressed && robotCoord == goal ? RouteResult::kReached
                                                    : RouteResult::kUnreachable;
}

void Maze::dfs(arrCustom<coord> &visitedMap, arrCustom<Tile> &tiles, arrCustom<coord> &tilesMap) {
  Stack unvisited;
  Stack unreachable;
  unvisited.push(robotCoord);
  coord next;
  Tile *currentTile;
  TileDirection oppositeDirection = TileDirection::kNone;
  bool atStartTile = true;

  while (!unvisited.empty()) {
    coord current = unvisited.top();
    unvisited.pop();
    if (visitedMap.getIndex(current) != kMaxInt)
      continue;
    const RouteResult route = dijkstra(current, tilesMap, tiles, visitedMap);
    if (stopped_)
      return;
    if (route == RouteResult::kUnreachable && !robot.buttonPressed) {
      unreachable.push(current);
      continue;
    }
    if (route == RouteResult::kNewRamp) {
      if (current != robotCoord)
        unvisited.push(current);
      current = robotCoord;
    }
    if (robot.buttonPressed) {
      delay(Comms::kButtonConfirmMs);
      if (Pins::checkpointActive()) {
        MazeDebug("Lack of progress: button pressed; the map restarts at the checkpoint tile.");
        robotCoord = startCoord;
        robotOrientation = 0;
        MazeDebug("Waiting for the button release (hold it to reboot the Teensy).");
        bool rebooting = false;
        while (true) {
          if (!robot.buttonPressed) {
            unsigned long time = millis();
            while (Pins::checkpointActive()) {
              if ((millis() - time) > Comms::kRebootHoldMs) {
                // Print before the reset; nothing after it runs.
                MazeDebug("Button held: rebooting the Teensy.");
                Serial.flush();
                SCB_AIRCR = 0x05FA0004; // Teensy system reset.
                delay(Comms::kRebootWaitMs);
                rebooting = true;
                break;
              }
            }
            break;
          }
        }
        visitedMap.reset();
        tilesMap.reset();
        tiles.reset();
        current = robotCoord;
        unvisited.clear();
        unreachable.clear();
        unvisited.push(robotCoord);
        tilesMap.push_back(robotCoord);
        tiles.push_back(Tile(robotCoord));
        MazeDebug("Map cleared; exploration restarts from this tile.");
        if (!rebooting)
          robot.alignAtCheckpoint();
        robot.resetOrientation();
        robot.buttonPressed = false;
        continue;
      } else {
        robot.buttonPressed = false;
      }
    }
    if (route == RouteResult::kUnreachable)
      continue;
    while (!unreachable.empty()) {
      unvisited.push(unreachable.top());
      unreachable.pop();
    }
    currentTile = &tiles.getValue(tilesMap.getIndex(current));
    uint8_t unknownEdges = 0;
    for (const TileDirection direction : directions) {
      const uint8_t side = static_cast<uint8_t>(direction);
      if (currentTile->adjacentTiles_[side] == nullptr && !currentTile->hasWall(direction)) {
        unknownEdges |= 1u << side;
      }
    }
    // Center along the robot axis before reading walls, so errors do not accumulate.
    // Not on the start tile: the robot stays where it was placed.
    if (!atStartTile)
      robot.centerOnTile();
    atStartTile = false;
    WallReading readings[kNumberOfDirections];
    robot.scanWalls(unknownEdges, readings);
    if (robot.buttonPressed) {
      unvisited.remove(current);
      unvisited.push(current);
      continue;
    }
    for (const TileDirection direction : directions) {
      const uint8_t side = static_cast<uint8_t>(direction);
      if (!(unknownEdges & (1u << side)))
        continue;
      switch (direction) {
      case TileDirection::kRight:
        next =
            coord{static_cast<uint8_t>(current.x + 1), current.y, static_cast<uint8_t>(current.z)};
        oppositeDirection = TileDirection::kLeft;
        break;
      case TileDirection::kUp:
        next =
            coord{current.x, static_cast<uint8_t>(current.y + 1), static_cast<uint8_t>(current.z)};
        oppositeDirection = TileDirection::kDown;
        break;
      case TileDirection::kLeft:
        next =
            coord{static_cast<uint8_t>(current.x - 1), current.y, static_cast<uint8_t>(current.z)};
        oppositeDirection = TileDirection::kRight;
        break;
      case TileDirection::kDown:
        next =
            coord{current.x, static_cast<uint8_t>(current.y - 1), static_cast<uint8_t>(current.z)};
        oppositeDirection = TileDirection::kUp;
        break;
      case TileDirection::kNone:
        continue;
      }
      const WallReading reading = readings[side];
      if (Debug::kDebugNavigation && current == startCoord) {
        const char *state = reading == WallReading::kOpen   ? "open"
                            : reading == WallReading::kWall ? "wall"
                                                            : "unknown";
        Serial.printf("Start tile, %s side: %s.\n", directionName(direction), state);
      }
      // A side without a measurement is explored as open. followStep() reads the front sensor
      // after turning toward it, and a wall found there is recorded before the robot advances.
      if (reading == WallReading::kUnknown) {
        MazeDebug(
            "Wall without a measurement; exploring it as open until the front sensor checks it.");
      }

      uint8_t index = tilesMap.getIndex(next);
      const uint8_t reverse = static_cast<uint8_t>(oppositeDirection);
      if (index != kMaxInt) {
        const Tile &neighbor = tiles.getValue(index);
        if (neighbor.adjacentTiles_[reverse] != nullptr &&
            neighbor.adjacentTiles_[reverse] != currentTile)
          continue;
      }
      if (reading == WallReading::kWall) {
        currentTile->setWall(direction, true);
        if (index != kMaxInt)
          tiles.getValue(index).setWall(oppositeDirection, true);
        continue;
      }
      if (index == kMaxInt) {
        if (tilesMap.count() >= kMaxInt) {
          stopWithUncertainPosition("Stopped: no space for another map tile.");
          return;
        }
        index = tilesMap.count();
        tilesMap.push_back(next);
        tiles.set(index, Tile(next));
      }
      Tile &neighbor = tiles.getValue(index);
      if (neighbor.hasWall(oppositeDirection)) {
        currentTile->setWall(direction, true);
        continue;
      }
      currentTile->addAdjacentTile(direction, &neighbor, false, false);
      neighbor.addAdjacentTile(oppositeDirection, currentTile, false, false);
      if (visitedMap.getIndex(next) == kMaxInt && !neighbor.hasBlackTile()) {
        unvisited.remove(next);
        unvisited.push(next);
      }
    }
    if (visitedMap.getIndex(current) == kMaxInt)
      visitedMap.push_back(current);
  }

  if (robot.buttonPressed)
    return;
  RouteResult returnRoute = dijkstra(startCoord, tilesMap, tiles, visitedMap);
  while (!stopped_ && !robot.buttonPressed && returnRoute == RouteResult::kNewRamp) {
    returnRoute = dijkstra(startCoord, tilesMap, tiles, visitedMap);
  }
  if (stopped_ || robot.buttonPressed)
    return;
  robot.stop();
  stopped_ = true;
  if (returnRoute == RouteResult::kReached) {
    bool unresolved = !unreachable.empty();
    for (uint8_t index = 0; !unresolved && index < visitedMap.count(); ++index) {
      const Tile &tile = tiles.getValue(tilesMap.getIndex(visitedMap.getValue(index)));
      for (const TileDirection direction : directions) {
        if (!tile.hasWall(direction) &&
            tile.adjacentTiles_[static_cast<uint8_t>(direction)] == nullptr) {
          unresolved = true;
          break;
        }
      }
    }
    if (unresolved) {
      Serial.println("Stopped at the start tile with unresolved exits.");
      return;
    }
    Serial.println("Exploration complete. Robot stopped at the start tile.");
  } else {
    Serial.println("Stopped: no confirmed route back to the start.");
  }
}
void Maze::explore() {
  if (stopped_)
    return;
  MazeDebug("Exploration started.");
  // Reserve all representable slots so tile links remain valid as the map grows.
  arrCustom<coord> visitedMap(kMaxInt, kInvalidPosition);
  arrCustom<coord> tilesMap(kMaxInt, kInvalidPosition);
  arrCustom<Tile> tiles(kMaxInt, Tile(kInvalidPosition));
  tilesMap.push_back(robotCoord);
  tiles.getValue(tilesMap.getIndex(robotCoord)) = Tile(robotCoord);
  dfs(visitedMap, tiles, tilesMap);
}
