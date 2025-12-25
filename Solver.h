#pragma once
#include <vector>
#include "Maze.h"
#include "Mouse.h"

using std::vector;
using std::pair;

// Helper tìm các ô đích
vector<pair<int, int>> getGoalCells(int W, int H);

bool isGoalCell(int x, int y, const vector<pair<int, int>>& goals);

// Đọc cảm biến và cập nhật tường
void senseAndUpdate(Maze& M, Mouse& R);

// Chạy khám phá
bool runByFlood(Maze& M, Mouse& R, const vector<pair<int, int>>& goals, bool exploring);

void returnStart(Maze& M, Mouse& R);

// Tìm đường đi ngắn nhất đã xác nhận
vector<pair<int, int>> shortestConfirmedPath(Maze& M, int sx, int sy, const vector<pair<int, int>>& goals);

// Chuột chạy theo đường dẫn có sẵn
void followPath(Mouse& R, const vector<pair<int, int>>& path);
void runSmoothPath(Mouse& R, const vector<pair<int, int>>& path);