#pragma once

#include "robot/Robot.h"
#include "maze/Stack.h"
#include "maze/Tile.h"
#include "maze/arrCustom.h"
#include "maze/coord.h"

class Maze {
public:
  void explore();
  Maze();

private:
  enum class MoveResult : uint8_t { kAdvanced, kBlocked, kUnknown, kInterrupted, kNewRamp };
  enum class RouteResult : uint8_t { kReached, kUnreachable, kNewRamp };
  MoveResult stopWithUncertainPosition(const char *message);
  MoveResult followStep(Tile &from, Tile &to, arrCustom<coord> &tilesMap,
                        arrCustom<Tile> &tiles);
  uint8_t nextPathStep(uint8_t start, uint8_t goal, const uint8_t *deferred,
                       arrCustom<coord> &tilesMap, arrCustom<Tile> &tiles,
                       arrCustom<coord> &visitedMap);
  RouteResult dijkstra(const coord &goal, arrCustom<coord> &tilesMap,
                       arrCustom<Tile> &tiles, arrCustom<coord> &visitedMap);
  bool stopped_ = false;
  void dfs(arrCustom<coord> &visitedMap, arrCustom<Tile> &tiles, arrCustom<coord> &tilesMap);
};
