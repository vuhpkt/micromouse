#include "Solver.h"
#include <algorithm>
#include "Tca.h"
#include "Global.h"
#include <cassert>

struct MotionStep {
  int cells;      // Số ô cần chạy thẳng
  char nextTurn;  // Hành động tiếp theo: 'S' (Stop/Finish), 'L' (Left), 'R' (Right)
};

vector<pair<int, int>> startGoal = { { 0, 0 } };
vector<pair<int, int>> getGoalCells(int W, int H) {
  vector<pair<int, int>> g;
  // int cx0 = (W - 1) / 2, cx1 = W / 2;
  // int cy0 = (H - 1) / 2, cy1 = H / 2;
  // for (int x = cx0; x <= cx1; ++x)
  //   for (int y = cy0; y <= cy1; ++y)
  //     g.push_back({ x, y });
  g.push_back({ W - 1, 0 });
  return g;
}

bool isGoalCell(int x, int y, const vector<pair<int, int>>& goals) {
  for (auto [gx, gy] : goals)
    if (x == gx && y == gy) return true;
  return false;
}

void senseAndUpdate(Maze& M, Mouse& R) {
  int L = (R.dir + 3) % 4;
  int F = R.dir;
  int Rg = (R.dir + 1) % 4;

  bool wl = isWallLeft();
  bool wf = isWallFront();
  bool wr = isWallRight();

  if (wl) M.setWall(R.x, R.y, L);
  else M.markOpen(R.x, R.y, L);
  if (wf) M.setWall(R.x, R.y, F);
  else M.markOpen(R.x, R.y, F);
  if (wr) M.setWall(R.x, R.y, Rg);
  else M.markOpen(R.x, R.y, Rg);
}

bool runByFlood(Maze& M, Mouse& R, const vector<pair<int, int>>& goals, bool exploring) {
  while (!isGoalCell(R.x, R.y, goals)) {
    senseAndUpdate(M, R);
    M.floodFill(goals, exploring);
    int d = M.bestDirFrom(R.x, R.y, R.dir, exploring);

    // SerialBT.printf("d : %d, x : %d, y : %d\n", d, R.x, R.y);
    // waitForBt('C');
    M.printMaze();
    // Nếu kẹt, logic hiện tại chưa xử lý triệt để, nhưng floodFill lại có thể giúp
    if (d == -1) break;
    // waitForBt('C');
    R.face(d);
    R.stepForward();
  }
  // Cập nhật lần cuối tại đích
  senseAndUpdate(M, R);
  M.floodFill(goals, exploring);
  return true;
}

void returnStart(Maze& M, Mouse& R) {
  runByFlood(M, R, startGoal, /*exploring=*/true);
  R.turnAround();
}

vector<pair<int, int>> shortestConfirmedPath(Maze& M, int sx, int sy, const vector<pair<int, int>>& goals) {
  vector<vector<int>> vis(M.W, vector<int>(M.H, 0));
  vector<vector<pair<int, int>>> parent(M.W, vector<pair<int, int>>(M.H, { -1, -1 }));
  std::queue<pair<int, int>> q;

  q.push({ sx, sy });
  vis[sx][sy] = 1;
  pair<int, int> target = { -1, -1 };

  while (!q.empty()) {
    auto [x, y] = q.front();
    q.pop();
    if (isGoalCell(x, y, goals)) {
      target = { x, y };
      break;
    }

    for (int d = 0; d < 4; ++d) {
      if (!M.canMoveConfirmed(x, y, d)) continue;
      int nx = x + dx[d], ny = y + dy[d];
      if (!M.in(nx, ny) || vis[nx][ny]) continue;

      vis[nx][ny] = 1;
      parent[nx][ny] = { x, y };
      q.push({ nx, ny });
    }
  }

  vector<pair<int, int>> path;
  if (target.first == -1) return path;

  for (auto cur = target; cur.first != -1; cur = parent[cur.first][cur.second])
    path.push_back(cur);

  std::reverse(path.begin(), path.end());
  return path;
}

void followPath(Mouse& R, const vector<pair<int, int>>& path) {
  if (path.empty()) return;
  for (size_t i = 1; i < path.size(); ++i) {
    int nx = path[i].first, ny = path[i].second;
    int dxv = nx - R.x, dyv = ny - R.y;
    int d = -1;
    for (int k = 0; k < 4; ++k)
      if (dx[k] == dxv && dy[k] == dyv) {
        d = k;
        break;
      }

    assert(d != -1);
    R.face(d);
    R.stepForward();
  }
}

vector<MotionStep> parsePath(Mouse& R, const vector<pair<int, int>>& path) {
  vector<MotionStep> commands;
  if (path.empty()) return commands;

  int currentDir = R.dir;  // Hướng hiện tại của chuột
  int straightCount = 0;

  // Bắt đầu từ 1 vì path[0] là vị trí hiện tại
  for (size_t i = 1; i < path.size(); ++i) {
    int nx = path[i].first;
    int ny = path[i].second;
    int px = path[i - 1].first;
    int py = path[i - 1].second;

    // Xác định hướng di chuyển giữa 2 ô
    int moveDir = -1;
    if (nx - px == 0 && ny - py == 1) moveDir = 0;        // North
    else if (nx - px == 1 && ny - py == 0) moveDir = 1;   // East
    else if (nx - px == 0 && ny - py == -1) moveDir = 2;  // South
    else if (nx - px == -1 && ny - py == 0) moveDir = 3;  // West

    // Nếu cùng hướng đang đi -> Cộng dồn quãng đường
    if (moveDir == currentDir) {
      straightCount++;
    }
    // Nếu đổi hướng -> Chốt đoạn thẳng cũ, ghi nhận cua
    else {
      char turnType = ' ';
      int diff = (moveDir - currentDir + 4) % 4;
      if (diff == 1) turnType = 'R';
      else if (diff == 3) turnType = 'L';

      // Đẩy lệnh vào danh sách
      commands.push_back({ straightCount, turnType });

      // Reset cho đoạn mới
      straightCount = 1;  // Ô hiện tại đã tính là 1 bước của hướng mới
      currentDir = moveDir;
    }
  }

  // Đẩy đoạn thẳng cuối cùng (về đích)
  if (straightCount > 0) {
    commands.push_back({ straightCount, 'S' });
  }
// --- THÊM ĐOẠN NÀY ĐỂ DEBUG ---
  SerialBT.println("==== PARSED PATH ====");
  for (size_t i = 0; i < commands.size(); i++) {
    // %d: số nguyên (int), %c: ký tự (char)
    SerialBT.printf("Step %d: Straight %d cells -> Turn '%c'\n", (int)i, commands[i].cells, commands[i].nextTurn);
  }
  SerialBT.println("=====================");
  // ------------------------------
  return commands;
}

void runSmoothPath(Mouse& R, const vector<pair<int, int>>& path) {
  auto steps = parsePath(R, path);

  // Cấu hình thông số (Cần tinh chỉnh thực tế)
  int ONE_CELL_TICKS = 612;
  int OFFSET_TICKS = 306;  // Tương đương 90mm (nửa ô) - dùng cho Slalom 90mm
  int MAX_SPEED = 500;    // Tốc độ chạy thẳng cao hơn (cần test motor)
  int TURN_SPEED = 500;    // Tốc độ khi vào cua

  for (size_t i = 0; i < steps.size(); i++) {
    MotionStep step = steps[i];

    long targetTicks = step.cells * ONE_CELL_TICKS;

    // --- XỬ LÝ BÙ TRỪ SLALOM ---

    // 1. Nếu đây KHÔNG phải đoạn đầu tiên, ta đã "ăn gian"
    // một đoạn OFFSET từ cú Slalom trước đó -> Cần trừ đi.
    if (i > 0) {
      targetTicks -= OFFSET_TICKS;
    }

    // 2. Nếu sắp tới là cua (không phải đích 'S'),
    // ta cần dừng sớm để vào cua -> Trừ tiếp OFFSET.
    if (step.nextTurn != 'S') {
      targetTicks -= OFFSET_TICKS;
    }

    // --- THỰC THI CHẠY THẲNG ---
    if (targetTicks > 0) {
      // Chạy thẳng quãng đường đã tính toán
      // Lưu ý: Cần sửa hàm moveStraight để KHÔNG phanh gấp (brake)
      // nếu sắp tới là cua (để giữ đà).
      R.chassis->moveStraight(targetTicks, MAX_SPEED, false);
    }

    // --- THỰC THI CUA (SLALOM) ---
    if (step.nextTurn == 'L') {
      // Slalom Trái: Bán kính 90mm
      R.chassis->slalomTurn(90, TURN_SPEED, false);
      // Cập nhật hướng logic của Mouse
      R.dir = (R.dir + 3) % 4;
    } else if (step.nextTurn == 'R') {
      // Slalom Phải: Bán kính 90mm
      R.chassis->slalomTurn(90, TURN_SPEED, true);
      R.dir = (R.dir + 1) % 4;
    }
  }

  // Về đích: Phanh lại
  R.chassis->brake();

  // Cập nhật tọa độ cuối cùng cho Mouse (để đồng bộ logic)
  if (!path.empty()) {
    R.x = path.back().first;
    R.y = path.back().second;
  }
}
