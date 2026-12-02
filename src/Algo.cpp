#include "Algo.h"
#include "PathNode.h"
#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <string>
#include <vector>

// Task helpers
std::string formatCoord2D(int coords[100][2], int idx) {
  return "(" + std::to_string(coords[idx][0]) + "," +
         std::to_string(coords[idx][1]) + ")";
}

std::string formatGridCoord2D(int x, int y) {
  return "(" + std::to_string(x) + "," + std::to_string(y) + ")";
}

std::string formatCoord3D(int coords[100][3], int idx) {
  return "(" + std::to_string(coords[idx][0]) + "," +
         std::to_string(coords[idx][1]) + "," + std::to_string(coords[idx][2]) +
         ")";
}

// Task 1 — Mesh Network Packet Routing:
int computeNodeDegree(double weightMatrix[100][100], int nodeCount, int node) {
  int degree = 0;
  for (int other = 0; other < nodeCount; other++) {
    if (other == node) {
      continue;
    }

    if (weightMatrix[node][other] > 0) {
      degree++;
    }
  }

  return degree;
}

std::vector<double> computeMinHopHeuristic(double weightMatrix[100][100],
                                           const std::vector<int> &degree,
                                           int nodeCount, int goalNode,
                                           double congestionWeight) {
  constexpr int K_INF_HOPS = 1000000000;
  constexpr double K_INF_COST = 1e300;
  std::vector<int> hopDistance(nodeCount, K_INF_HOPS);
  std::vector<int> queue;
  queue.reserve(nodeCount);

  hopDistance[goalNode] = 0;
  queue.push_back(goalNode);

  size_t headIdx = 0;
  while (headIdx < queue.size()) {
    const int CURRENT = queue[headIdx++];
    for (int previous = 0; previous < nodeCount; ++previous) {
      if (previous == CURRENT || hopDistance[previous] != K_INF_HOPS) {
        continue;
      }

      if (weightMatrix[previous][CURRENT] > 0.0 ||
          weightMatrix[CURRENT][previous] > 0.0) {
        hopDistance[previous] = hopDistance[CURRENT] + 1;
        queue.push_back(previous);
      }
    }
  }

  double minStepCost = K_INF_COST;
  for (int u = 0; u < nodeCount; ++u) {
    for (int v = 0; v < nodeCount; ++v) {
      if (u != v && weightMatrix[u][v] > 0.0) {
        const double STEP = weightMatrix[u][v] +
                            congestionWeight * static_cast<double>(degree[v]);
        if (STEP < minStepCost) {
          minStepCost = STEP;
        }
      }
    }
  }
  const double HOP_WEIGHT = (minStepCost < K_INF_COST) ? minStepCost : 1.0;

  std::vector<double> hScore(nodeCount, 0.0);
  for (int i = 0; i < nodeCount; ++i) {
    hScore[i] = (hopDistance[i] < K_INF_HOPS)
                    ? static_cast<double>(hopDistance[i]) * HOP_WEIGHT
                    : 0.0;
  }
  return hScore;
}

PathNode *findMeshPath(double weightMatrix[100][100], int startNode,
                       int goalNode) {
  constexpr int K_MAX_NODES = 100;
  constexpr double K_CONGESTION_WEIGHT = 0.1;
  constexpr double K_INF = 1e300;

  if (startNode < 0 || startNode >= K_MAX_NODES || goalNode < 0 ||
      goalNode >= K_MAX_NODES) {
    return nullptr;
  }

  int maxIdx = std::max({0, startNode, goalNode});
  for (int i = 0; i < K_MAX_NODES; ++i) {
    for (int j = 0; j < K_MAX_NODES; ++j) {
      if (weightMatrix[i][j] > 0.0) {
        maxIdx = std::max({maxIdx, i, j});
      }
    }
  }
  const int NUM_NODES = std::min(K_MAX_NODES, maxIdx + 1);

  std::vector<int> degree(NUM_NODES, 0);
  for (int i = 0; i < NUM_NODES; ++i) {
    degree[i] = computeNodeDegree(weightMatrix, NUM_NODES, i);
  }

  const std::vector<double> H_SCORE = computeMinHopHeuristic(
      weightMatrix, degree, NUM_NODES, goalNode, K_CONGESTION_WEIGHT);

  if (startNode == goalNode) {
    return new PathNode(std::to_string(startNode), H_SCORE[startNode], 0.0,
                        H_SCORE[startNode], 1.0, nullptr);
  }

  std::vector<double> gScore(NUM_NODES, K_INF);
  std::vector<int> parent(NUM_NODES, -1);
  std::vector<bool> isClosed(NUM_NODES, false);

  struct HeapNode {
    int id;
    double f;
    double g;
  };

  auto minHeapCmp = [](const HeapNode &a, const HeapNode &b) {
    if (a.f != b.f) {
      return a.f > b.f;
    }
    if (a.g != b.g) {
      return a.g > b.g;
    }
    return a.id > b.id;
  };

  std::vector<HeapNode> openSet;
  gScore[startNode] = 0.0;
  openSet.push_back({startNode, H_SCORE[startNode], 0.0});
  std::push_heap(openSet.begin(), openSet.end(), minHeapCmp);

  bool isFound = false;
  while (!openSet.empty()) {
    std::pop_heap(openSet.begin(), openSet.end(), minHeapCmp);
    const HeapNode CURRENT = openSet.back();
    openSet.pop_back();

    const int U = CURRENT.id;
    if (isClosed[U]) {
      continue;
    }
    isClosed[U] = true;

    if (U == goalNode) {
      isFound = true;
      break;
    }

    for (int v = 0; v < NUM_NODES; ++v) {
      if (U == v || isClosed[v] || weightMatrix[U][v] <= 0.0) {
        continue;
      }

      const double STEP_COST =
          weightMatrix[U][v] +
          K_CONGESTION_WEIGHT * static_cast<double>(degree[v]);
      const double TENTATIVE_G = gScore[U] + STEP_COST;

      if (TENTATIVE_G < gScore[v]) {
        gScore[v] = TENTATIVE_G;
        parent[v] = U;
        openSet.push_back({v, TENTATIVE_G + H_SCORE[v], TENTATIVE_G});
        std::push_heap(openSet.begin(), openSet.end(), minHeapCmp);
      }
    }
  }

  if (!isFound) {
    return nullptr;
  }

  PathNode *head = nullptr;
  for (int current = goalNode; current != -1; current = parent[current]) {
    head = prependNode(head, std::to_string(current),
                       gScore[current] + H_SCORE[current], gScore[current],
                       H_SCORE[current], 1.0);
  }
  return head;
}

// Task 2 — AUV Submarine Navigation in 3D Space:
double auvHeuristic(int coords[100][3], int curr, int goal, int mode) {
  const double DX = static_cast<double>(coords[curr][0] - coords[goal][0]);
  const double DY = static_cast<double>(coords[curr][1] - coords[goal][1]);
  const double DZ = static_cast<double>(coords[curr][2] - coords[goal][2]);

  if (mode == 1) {
    return std::abs(DX) + std::abs(DY) + std::abs(DZ);
  }

  if (mode == 2) {
    return std::sqrt(DX * DX + DY * DY + DZ * DZ);
  }

  if (mode == 3) {
    return std::max({std::abs(DX), std::abs(DY), std::abs(DZ)});
  }

  return 0;
}

PathNode *findAUVPath(double weightMatrix[100][100], int coords[100][3],
                      int startPoint, int goalPoint, int mode) {
  const int K_MAX_NODES = 100;

  if (startPoint < 0 || startPoint >= K_MAX_NODES || goalPoint < 0 ||
      goalPoint >= K_MAX_NODES) {
    return nullptr;
  }

  if (startPoint == goalPoint) {
    const double H_START = auvHeuristic(coords, startPoint, goalPoint, mode);
    return new PathNode(formatCoord3D(coords, startPoint), H_START, 0, H_START,
                        1.0, nullptr);
  }

  int maxIdx = std::max({0, startPoint, goalPoint});
  for (int i = 0; i < K_MAX_NODES; i++) {
    for (int j = 0; j < K_MAX_NODES; j++) {
      if (weightMatrix[i][j] > 0) {
        maxIdx = std::max({maxIdx, i, j});
      }
    }
  }
  const int NUM_NODES = std::min({K_MAX_NODES, maxIdx + 1});

  std::vector<double> gScore(NUM_NODES, MAXFLOAT);
  std::vector<double> hScore(NUM_NODES, 0);
  std::vector<int> parent(NUM_NODES, -1);
  std::vector<bool> isClosed(NUM_NODES, false);
  for (int i = 0; i < NUM_NODES; i++) {
    hScore[i] = auvHeuristic(coords, i, goalPoint, mode);
  }

  struct HeapNode {
    int id;
    double f;
    double g;
  };
  auto minHeapCmp = [](const HeapNode &a, const HeapNode &b) {
    if (a.f != b.f) {
      return (a.f > b.f);
    }

    return (a.g > b.g);
  };

  std::vector<HeapNode> openSet;
  gScore[startPoint] = 0;
  openSet.push_back({startPoint, hScore[startPoint], 0});
  std::push_heap(openSet.begin(), openSet.end(), minHeapCmp);

  bool isFound = false;
  while (!openSet.empty()) {
    std::pop_heap(openSet.begin(), openSet.end(), minHeapCmp);
    const HeapNode CURRENT = openSet.back();
    openSet.pop_back();

    const int U = CURRENT.id;
    if (isClosed[U]) {
      continue;
    }
    isClosed[U] = true;

    if (U == goalPoint) {
      isFound = true;
      break;
    }

    const double Z_U = static_cast<double>(coords[U][2]);
    for (int v = 0; v < NUM_NODES; v++) {
      if (U == v || isClosed[v] || weightMatrix[U][v] <= 0) {
        continue;
      }

      const double Z_V = static_cast<double>(coords[v][2]);
      const double DEPTH_FACTOR = 1.0 + std::abs(Z_U - Z_V) / 100.0;
      const double TENTATIVE_G = gScore[U] + weightMatrix[U][v] * DEPTH_FACTOR;
      if (TENTATIVE_G < gScore[v]) {
        gScore[v] = TENTATIVE_G;
        parent[v] = U;
        openSet.push_back({v, TENTATIVE_G + hScore[v], TENTATIVE_G});
        std::push_heap(openSet.begin(), openSet.end(), minHeapCmp);
      }
    }
  }

  if (!isFound) {
    return nullptr;
  }

  PathNode *head = nullptr;
  for (int current = goalPoint; current != -1; current = parent[current]) {
    head = prependNode(head, formatCoord3D(coords, current),
                       gScore[current] + hScore[current], gScore[current],
                       hScore[current], 1.0);
  }
  return head;
}

// Task 3 — Probabilistic Pathfinding under Hazard Risk:
double probStepCost(double distMatrix[100][100], double riskMatrix[100][100],
                    int u, int v, double lambda) {
  return (distMatrix[u][v] + lambda * riskMatrix[u][v]);
}

double probHeuristic(int coords[100][2], int current, int goal, int mode) {
  const double D_X = static_cast<double>(coords[current][0] - coords[goal][0]);
  const double D_Y = static_cast<double>(coords[current][1] - coords[goal][1]);

  if (mode == 1) {
    return (std::abs(D_X) + std::abs(D_Y));
  }

  if (mode == 2) {
    return std::sqrt(D_X * D_X + D_Y * D_Y);
  }

  if (mode == 3) {
    return std::max(std::abs(D_X), std::abs(D_Y));
  }

  return 0;
}

PathNode *findProbabilisticPath(double distMatrix[100][100],
                                double riskMatrix[100][100], int coords[100][2],
                                int startPoint, int goalPoint, double lambda,
                                int mode) {
  const int K_MAX_NODES = 100;
  if (startPoint < 0 || startPoint >= K_MAX_NODES || goalPoint < 0 ||
      goalPoint >= K_MAX_NODES) {
    return nullptr;
  }

  if (startPoint == goalPoint) {
    const double H_START = probHeuristic(coords, startPoint, goalPoint, mode);
    return new PathNode(formatCoord2D(coords, startPoint), H_START, 0, H_START,
                        1.0, nullptr);
  }

  int maxIdx = std::max({0, startPoint, goalPoint});
  for (int i = 0; i < K_MAX_NODES; i++) {
    if (coords[i][0] != 0 || coords[i][1] != 0) {
      maxIdx = std::max(maxIdx, i);
    }

    for (int j = 0; j < K_MAX_NODES; j++) {
      if (distMatrix[i][j] > 0) {
        maxIdx = std::max({maxIdx, i, j});
      }
    }
  }
  const int NUM_NODES = std::min({K_MAX_NODES, maxIdx + 1});

  std::vector<double> gScore(NUM_NODES, MAXFLOAT);
  std::vector<double> hScore(NUM_NODES, 0);
  std::vector<double> pSafeScore(NUM_NODES, 0);
  std::vector<int> parent(NUM_NODES, -1);
  std::vector<bool> isClosed(NUM_NODES, false);
  for (int i = 0; i < NUM_NODES; i++) {
    hScore[i] = probHeuristic(coords, i, goalPoint, mode);
  }

  struct HeapNode {
    int id;
    double f;
    double g;
  };
  auto minHeapCmp = [](const HeapNode &a, const HeapNode &b) {
    if (a.f != b.f) {
      return (a.f > b.f);
    }

    return (a.g > b.g);
  };

  std::vector<HeapNode> openSet;
  gScore[startPoint] = 0;
  pSafeScore[startPoint] = 1.0;
  openSet.push_back({startPoint, hScore[startPoint], 0});
  std::push_heap(openSet.begin(), openSet.end(), minHeapCmp);

  bool isFound = false;
  while (!openSet.empty()) {
    std::pop_heap(openSet.begin(), openSet.end(), minHeapCmp);
    const HeapNode CURRENT = openSet.back();
    openSet.pop_back();

    const int U = CURRENT.id;
    if (isClosed[U]) {
      continue;
    }
    isClosed[U] = true;

    if (U == goalPoint) {
      isFound = true;
      break;
    }

    for (int v = 0; v < NUM_NODES; v++) {
      if (U == v || isClosed[v] || distMatrix[U][v] <= 0) {
        continue;
      }

      const double TENTATIVE_G =
          gScore[U] + probStepCost(distMatrix, riskMatrix, U, v, lambda);
      if (TENTATIVE_G < gScore[v]) {
        gScore[v] = TENTATIVE_G;
        pSafeScore[v] = pSafeScore[U] * (1.0 - riskMatrix[U][v]);
        parent[v] = U;
        openSet.push_back({v, TENTATIVE_G + hScore[v], TENTATIVE_G});
        std::push_heap(openSet.begin(), openSet.end(), minHeapCmp);
      }
    }
  }

  if (!isFound) {
    return nullptr;
  }

  PathNode *head = nullptr;
  for (int current = goalPoint; current != -1; current = parent[current]) {
    head = prependNode(head, formatCoord2D(coords, current),
                       gScore[current] + hScore[current], gScore[current],
                       hScore[current], pSafeScore[current]);
  }
  return head;
}

// Task 4 — Game Character Navigation with Multi-Terrain Obstacles:
double gameHeuristic(int currentX, int currentY, int goalX, int goalY,
                     int mode) {
  const double DX = static_cast<double>(currentX - goalX);
  const double DY = static_cast<double>(currentY - goalY);

  if (mode == 1) {
    return std::abs(DX) + std::abs(DY);
  }
  if (mode == 2) {
    return std::max(std::abs(DX), std::abs(DY));
  }
  return 0;
}

PathNode *findGamePath(int mapGrid[100][100], int m, int n, int startX,
                       int startY, int goalX, int goalY, int mode) {
  const int K_MAX_DIM = 100;
  const int K_NUM_DIRS = 8;
  const double K_DIAG_MULT = 1.5;

  if (m <= 0 || m > K_MAX_DIM || n <= 0 || n > K_MAX_DIM) {
    return nullptr;
  }
  if (startX < 0 || startX >= m || startY < 0 || startY >= n || goalX < 0 ||
      goalX >= m || goalY < 0 || goalY >= n) {
    return nullptr;
  }
  if (mapGrid[startX][startY] == 1 || mapGrid[goalX][goalY] == 1) {
    return nullptr;
  }

  const int TOTAL_CELLS = m * n;
  auto toId = [n](int x, int y) { return x * n + y; };

  const int START_ID = toId(startX, startY);
  const int GOAL_ID = toId(goalX, goalY);

  if (START_ID == GOAL_ID) {
    const double H_START = gameHeuristic(startX, startY, goalX, goalY, mode);
    return new PathNode("Start", H_START, 0, H_START, 1.0, nullptr);
  }

  std::vector<double> gScore(TOTAL_CELLS, MAXFLOAT);
  std::vector<double> hScore(TOTAL_CELLS, 0);
  std::vector<int> parent(TOTAL_CELLS, -1);
  std::vector<std::string> arrivalAction(TOTAL_CELLS, "Start");
  std::vector<bool> isClosed(TOTAL_CELLS, false);

  for (int x = 0; x < m; ++x) {
    for (int y = 0; y < n; ++y) {
      hScore[toId(x, y)] = gameHeuristic(x, y, goalX, goalY, mode);
    }
  }

  struct HeapNode {
    int id;
    double f;
    double g;
  };

  auto minHeapCmp = [](const HeapNode &a, const HeapNode &b) {
    if (a.f != b.f) {
      return a.f > b.f;
    }
    if (a.g != b.g) {
      return a.g > b.g;
    }
    return a.id > b.id;
  };

  std::vector<HeapNode> openSet;
  gScore[START_ID] = 0;
  openSet.push_back({START_ID, hScore[START_ID], 0});
  std::push_heap(openSet.begin(), openSet.end(), minHeapCmp);

  const int DX[K_NUM_DIRS] = {-1, 1, 0, 0, -1, -1, 1, 1};
  const int DY[K_NUM_DIRS] = {0, 0, -1, 1, -1, 1, -1, 1};
  const char *actionNames[K_NUM_DIRS] = {"Up",        "Down",      "Left",
                                         "Right",     "Up-Left",   "Up-Right",
                                         "Down-Left", "Down-Right"};

  bool isFound = false;
  while (!openSet.empty()) {
    std::pop_heap(openSet.begin(), openSet.end(), minHeapCmp);
    const HeapNode CURRENT = openSet.back();
    openSet.pop_back();

    const int U = CURRENT.id;
    if (isClosed[U]) {
      continue;
    }
    isClosed[U] = true;

    if (U == GOAL_ID) {
      isFound = true;
      break;
    }

    const int UX = U / n;
    const int UY = U % n;

    for (int dir = 0; dir < K_NUM_DIRS; ++dir) {
      const int NX = UX + DX[dir];
      const int NY = UY + DY[dir];
      if (NX < 0 || NX >= m || NY < 0 || NY >= n) {
        continue;
      }

      const int TARGET_CELL = mapGrid[NX][NY];
      if (TARGET_CELL == 1) {
        continue;
      }

      const bool IS_DIAGONAL = (DX[dir] != 0 && DY[dir] != 0);
      if (IS_DIAGONAL) {
        if (mapGrid[NX][UY] == 1 || mapGrid[UX][NY] == 1) {
          continue;
        }
      }

      const int V = toId(NX, NY);
      if (isClosed[V]) {
        continue;
      }

      double baseCost = 1.0;
      if (TARGET_CELL == 2) {
        baseCost = 2.0;
      } else if (TARGET_CELL != 0) {
        baseCost = static_cast<double>(TARGET_CELL);
      }

      const double STEP_COST =
          IS_DIAGONAL ? (baseCost * K_DIAG_MULT) : baseCost;
      const double TENTATIVE_G = gScore[U] + STEP_COST;

      if (TENTATIVE_G < gScore[V]) {
        gScore[V] = TENTATIVE_G;
        parent[V] = U;
        arrivalAction[V] = actionNames[dir];
        openSet.push_back({V, TENTATIVE_G + hScore[V], TENTATIVE_G});
        std::push_heap(openSet.begin(), openSet.end(), minHeapCmp);
      }
    }
  }

  if (!isFound) {
    return nullptr;
  }

  PathNode *head = nullptr;
  for (int curr = GOAL_ID; curr != -1; curr = parent[curr]) {
    const std::string LABEL =
        (curr == START_ID) ? std::string("Start") : arrivalAction[curr];
    const double G_VAL = gScore[curr];
    const double H_VAL = hScore[curr];
    head = prependNode(head, LABEL, G_VAL + H_VAL, G_VAL, H_VAL, 1.0);
  }
  return head;
}

// Task 5 — VLSI PCB Wire Routing:
double pcbHeuristic(int currentX, int currentY, int exitX, int exitY,
                    int mode) {
  const double D_X = static_cast<double>(currentX - exitX);
  const double D_Y = static_cast<double>(currentY - exitY);

  if (mode == 1) {
    return (std::abs(D_X) + std::abs(D_Y));
  }

  if (mode == 2) {
    return std::max(std::abs(D_X), std::abs(D_Y));
  }

  return 0;
}

PathNode *findPCBPath(int pcbGrid[100][100], int m, int n, int startX,
                      int startY, int exitX, int exitY,
                      double weightMatrix[100][100], int mode) {
  const int K_MAX_DIM = 100;
  const int K_NUM_DIRS = 4;
  const int K_NONE_DIRS = 4; // initial start state
  const int K_DIR_SLOTS = 5;
  const double K_BEND_PENALTY = 0.5;
  const double K_STEP_COST = 1.0;

  if (m <= 0 || m > K_MAX_DIM || n <= 0 || n > K_MAX_DIM) {
    return nullptr;
  }

  if (startX < 0 || startX >= m || startY < 0 || startY >= n || exitX < 0 ||
      exitX >= m || exitY < 0 || exitY >= n) {
    return nullptr;
  }

  if (pcbGrid[startX][startY] != 0 || pcbGrid[exitX][exitY] != 0) {
    return nullptr;
  }

  const int TOTAL_CELLS = m * n;
  auto toCellId = [n](int x, int y) { return x * n + y; };
  auto toStateId = [](int cellId, int dirSlot) {
    return cellId * K_DIR_SLOTS + dirSlot;
  };

  const int START_CELL = toCellId(startX, startY);
  const int GOAL_CELL = toCellId(exitX, exitY);
  if (START_CELL == GOAL_CELL) {
    const double H_START = pcbHeuristic(startX, startY, exitX, exitY, mode);
    return new PathNode(formatGridCoord2D(startX, startY), H_START, 0, H_START,
                        1.0, nullptr);
  }

  // NOTE: 0=Up, 1=Down, 2=Left, 3=Right
  const int DX[K_NUM_DIRS] = {-1, 1, 0, 0};
  const int DY[K_NUM_DIRS] = {0, 0, -1, 1};
  for (int x = 0; x < m; x++) {
    for (int y = 0; y < n; y++) {
      if (pcbGrid[x][y] != 0) {
        continue;
      }

      const int U = toCellId(x, y);
      for (int dir = 0; dir < K_NUM_DIRS; dir++) {
        const int NX = x + DX[dir];
        const int NY = y + DY[dir];
        if (NX < 0 || NX >= m || NY < 0 || NY >= n || pcbGrid[NX][NY] != 0) {
          continue;
        }

        const int V = toCellId(NX, NY);
        if (U < K_MAX_DIM && V < K_MAX_DIM) {
          weightMatrix[U][V] = K_STEP_COST;
        }
      }
    }
  }

  const int TOTAL_STATES = TOTAL_CELLS * K_DIR_SLOTS;
  std::vector<double> hScore(TOTAL_STATES, 0);
  std::vector<double> gScore(TOTAL_STATES, MAXFLOAT);
  std::vector<int> parentState(TOTAL_STATES, -1);
  std::vector<bool> isClosed(TOTAL_STATES, false);
  for (int x = 0; x < m; x++) {
    for (int y = 0; y < n; y++) {
      hScore[toCellId(x, y)] = pcbHeuristic(x, y, exitX, exitY, mode);
    }
  }

  struct HeapNode {
    int id;
    double f;
    double g;
  };
  auto minHeapCmp = [](const HeapNode &a, const HeapNode &b) {
    if (a.f != b.f) {
      return (a.f > b.f);
    }

    return (a.g > b.g);
  };

  const int START_STATE = toStateId(START_CELL, K_NONE_DIRS);
  std::vector<HeapNode> openSet;
  gScore[START_STATE] = 0;
  openSet.push_back({START_STATE, hScore[START_CELL], 0});
  std::push_heap(openSet.begin(), openSet.end(), minHeapCmp);

  int bestGoalState = -1;
  while (!openSet.empty()) {
    std::pop_heap(openSet.begin(), openSet.end(), minHeapCmp);
    const HeapNode CURRENT = openSet.back();
    openSet.pop_back();

    const int CUR_STATE = CURRENT.id;
    if (isClosed[CUR_STATE]) {
      continue;
    }
    isClosed[CUR_STATE] = true;

    const int CUR_CELL = CUR_STATE / K_DIR_SLOTS;
    const int CUR_DIR = CUR_STATE % K_DIR_SLOTS;

    if (CUR_CELL == GOAL_CELL) {
      bestGoalState = CUR_STATE;
      break;
    }

    const int CX = CUR_CELL / n;
    const int CY = CUR_CELL % n;

    for (int dir = 0; dir < K_NUM_DIRS; ++dir) {
      const int NX = CX + DX[dir];
      const int NY = CY + DY[dir];
      if (NX < 0 || NX >= m || NY < 0 || NY >= n || pcbGrid[NX][NY] != 0) {
        continue;
      }

      const int NEXT_CELL = toCellId(NX, NY);
      const int NEXT_STATE = toStateId(NEXT_CELL, dir);
      if (isClosed[NEXT_STATE]) {
        continue;
      }

      double edgeCost = K_STEP_COST;
      if (CUR_CELL < K_MAX_DIM && NEXT_CELL < K_MAX_DIM &&
          weightMatrix[CUR_CELL][NEXT_CELL] > 0) {
        edgeCost = weightMatrix[CUR_CELL][NEXT_CELL];
      }

      const double BEND_COST =
          (CUR_DIR != K_NONE_DIRS && CUR_DIR != dir) ? K_BEND_PENALTY : 0;
      const double TENTATIVE_G = gScore[CUR_STATE] + edgeCost + BEND_COST;

      if (TENTATIVE_G < gScore[NEXT_STATE]) {
        gScore[NEXT_STATE] = TENTATIVE_G;
        parentState[NEXT_STATE] = CUR_STATE;
        openSet.push_back(
            {NEXT_STATE, TENTATIVE_G + hScore[NEXT_CELL], TENTATIVE_G});
        std::push_heap(openSet.begin(), openSet.end(), minHeapCmp);
      }
    }
  }

  if (bestGoalState == -1) {
    return nullptr;
  }

  PathNode *head = nullptr;
  for (int st = bestGoalState; st != -1; st = parentState[st]) {
    const int CELL = st / K_DIR_SLOTS;
    const int CX = CELL / n;
    const int CY = CELL % n;
    const double G_VAL = gScore[st];
    const double H_VAL = hScore[CELL];
    head = prependNode(head, formatGridCoord2D(CX, CY), G_VAL + H_VAL, G_VAL,
                       H_VAL, 1.0);
  }
  return head;
}
