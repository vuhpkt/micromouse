#include "Maze.h"

Cell::Cell() {
  walls = 0;
  open = 0;
  dist = INF;
}

Maze::Maze(int w, int h)
  : W(w), H(h), cells(w, vector<Cell>(h, Cell())) {
  // Khởi tạo tường biên
  for (int x = 0; x < W; x++) {
    setWall(x, 0, SOUTH);
    setWall(x, H - 1, NORTH);
  }
  for (int y = 0; y < H; y++) {
    setWall(0, y, WEST);
    setWall(W - 1, y, EAST);
  }
}

bool Maze::in(int x, int y) const {
  return 0 <= x && x < W && 0 <= y && y < H;
}

void Maze::setWall(int x, int y, int d) {
  if (!in(x, y)) return;
  cells[x][y].walls |= (1 << d);

  int nx = x + dx[d], ny = y + dy[d], od = (d + 2) % 4;
  if (in(nx, ny)) {
    cells[nx][ny].walls |= (1 << od);
  }
}

void Maze::markOpen(int x, int y, int d) {
  if (!in(x, y)) return;
  cells[x][y].open |= (1 << d);
  int nx = x + dx[d], ny = y + dy[d], od = (d + 2) % 4;
  if (in(nx, ny)) {
    cells[nx][ny].open |= (1 << od);
  }
}

void Maze::printWalls(int x, int y) {
  SerialBT.printf("Walls : %d\n", cells[x][y].walls);
}

void Maze::printMaze() {
  SerialBT.println("\n--- MAZE MAP ---");

  // Duyệt từ hàng trên cùng (H-1) xuống 0
  for (int y = H - 1; y >= 0; y--) {

    // --- PHẦN 1: Chuẩn bị đường bao trên (Tường Bắc) ---
    // Chỉ in tường Bắc nếu là hàng trên cùng (mái nhà)
    if (y == H - 1) {
      String lineTop = "";  // Dùng String để gom buffer
      for (int x = 0; x < W; x++) {
        lineTop += "+";
        if (hasWall(x, y, 0)) lineTop += "---";  // 0 là NORTH
        else lineTop += "   ";
      }
      lineTop += "+";
      SerialBT.println(lineTop);  // Gửi 1 lần
    }

    // --- PHẦN 2: Chuẩn bị thân ô (Tường Tây + Dist + Tường Đông) ---
    String lineMid = "";

    // Tường biên trái (Tây) của ô đầu tiên
    if (hasWall(0, y, 3)) lineMid += "|";  // 3 là WEST
    else lineMid += " ";

    for (int x = 0; x < W; x++) {
      // Format giá trị dist
      if (cells[x][y].dist >= INF) {
        lineMid += " . ";
      } else {
        // Format số thủ công để tránh dùng printf nhiều lần
        char numStr[5];
        sprintf(numStr, "%3d", cells[x][y].dist);
        lineMid += String(numStr);
      }

      // In tường Đông (1 là EAST)
      // Lưu ý: Tường Đông của ô x chính là tường Tây của ô x+1
      // Nhưng để vẽ đẹp ta vẽ tường bên phải của mỗi ô
      if (hasWall(x, y, 1)) lineMid += "|";
      else lineMid += " ";
    }
    SerialBT.println(lineMid);  // Gửi 1 lần

    // --- PHẦN 3: Chuẩn bị đường bao dưới (Tường Nam) ---
    String lineBot = "";
    for (int x = 0; x < W; x++) {
      lineBot += "+";
      if (hasWall(x, y, 2)) lineBot += "---";  // 2 là SOUTH
      else lineBot += "   ";
    }
    lineBot += "+";
    SerialBT.println(lineBot);  // Gửi 1 lần
  }
  SerialBT.println("----------------");
}

bool Maze::hasWall(int x, int y, int d) const {
  if (!in(x, y)) return true;
  return (cells[x][y].walls >> d) & 1;
}

bool Maze::canMoveExploring(int x, int y, int d) const {
  if (!in(x, y)) return false;
  if (hasWall(x, y, d)) return false;
  int nx = x + dx[d], ny = y + dy[d];
  return in(nx, ny);
}

bool Maze::canMoveConfirmed(int x, int y, int d) const {
  if (!in(x, y)) return false;
  if (hasWall(x, y, d)) return false;
  if (((cells[x][y].open >> d) & 1) == 0) return false;
  int nx = x + dx[d], ny = y + dy[d];
  return in(nx, ny);
}

void Maze::floodFill(const vector<pair<int, int>>& goals, bool isExploring) {
  for (int x = 0; x < W; ++x)
    for (int y = 0; y < H; ++y)
      cells[x][y].dist = INF;

  std::queue<pair<int, int>> q;
  for (auto g : goals) {
    cells[g.first][g.second].dist = 0;
    q.push(g);
  }

  while (!q.empty()) {
    auto [x, y] = q.front();
    q.pop();
    int d0 = cells[x][y].dist;

    for (int d = 0; d < 4; ++d) {
      bool ok = isExploring ? canMoveExploring(x, y, d) : canMoveConfirmed(x, y, d);
      if (!ok) continue;

      int nx = x + dx[d], ny = y + dy[d];
      if (cells[nx][ny].dist > d0 + 1) {
        cells[nx][ny].dist = d0 + 1;
        q.push({ nx, ny });
      }
    }
  }
}

int Maze::bestDirFrom(int x, int y, int curDir, bool exploring) const {
  int bestD = -1, bestVal = INF, bestPenalty = 10;
  // SerialBT.printf("x : %d, y : %d\n", x, y);
  // SerialBT.printf("in(x, y) ? %d\n", in(x, y));
  for (int d = 0; d < 4; ++d) {
    // SerialBT.printf("d : %d, hasWall(x, y, d) ? %d\n", hasWall(x, y, d));
    // SerialBT.printf("nx : %d, ny : %d, in(nx, ny) ? %d\n\n", x + dx[d], y + dy[d], in(x + dx[d], y + dy[d]));
    bool ok = exploring ? canMoveExploring(x, y, d) : canMoveConfirmed(x, y, d);
    // SerialBT.printf("Can move %d ? %d\n", d, ok);
    if (!ok) continue;
    int nx = x + dx[d], ny = y + dy[d];
    int val = cells[nx][ny].dist;
    int penalty = (((d - curDir + 4) % 4) ? 1 : 0);

    if (val < bestVal || (val == bestVal && penalty < bestPenalty)) {
      bestVal = val;
      bestPenalty = penalty;
      bestD = d;
    }
  }
  return bestD;
}