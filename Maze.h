#pragma once
#include <vector>
#include <queue>
#include <string>
#include "Global.h"

using std::vector;
using std::pair;

struct Cell {
  char walls;  // Bitmask: 1 có tường
  char open;   // Bitmask: 1 đã xác nhận thông
  int dist;    // Khoảng cách flood fill
  Cell();
};

struct Maze {
  int W, H;
  vector<vector<Cell>> cells;

  Maze(int w, int h);

  bool in(int x, int y) const;

  // Cập nhật tường
  void setWall(int x, int y, int d);
  // Đánh dấu đường thông
  void markOpen(int x, int y, int d);

  void printWalls(int x, int y);
  void printMaze();
  bool hasWall(int x, int y, int d) const;
  bool canMoveExploring(int x, int y, int d) const;
  bool canMoveConfirmed(int x, int y, int d) const;

  // Thuật toán chính
  void floodFill(const vector<pair<int, int>>& goals, bool isExploring);
  int bestDirFrom(int x, int y, int curDir, bool exploring) const;
};