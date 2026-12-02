#include "Algo.h"
#include "PathNode.h"
#include <algorithm>
#include <cmath>
#include <string>
#include <vector>

// // Task 1 — Mesh Network Packet Routing:
// PathNode *findMeshPath(double weightMatrix[100][100], int startNode,
//                        int goalNode) {}

// Task 2 — AUV Submarine Navigation in 3D Space:
std::string formatCoord3D(int coords[100][3], int idx) {
  return "(" + std::to_string(coords[idx][0]) + "," +
         std::to_string(coords[idx][1]) + "," + std::to_string(coords[idx][2]) +
         ")";
}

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
  std::vector<double> hScore(NUM_NODES, 0.0);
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
  gScore[startPoint] = 0.0;
  openSet.push_back({startPoint, hScore[startPoint], 0.0});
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
std::string formatCoord2D(int coords[100][2], int idx) {
  return "(" + std::to_string(coords[idx][0]) + "," +
         std::to_string(coords[idx][1]) + ")";
}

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
    return new PathNode(formatCoord2D(coords, startPoint), H_START, 0.0,
                        H_START, 1.0, nullptr);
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
  std::vector<double> hScore(NUM_NODES, 0.0);
  std::vector<double> pSafeScore(NUM_NODES, 0.0);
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
  gScore[startPoint] = 0.0;
  pSafeScore[startPoint] = 1.0;
  openSet.push_back({startPoint, hScore[startPoint], 0.0});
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

// // Task 4 — Game Character Navigation with Multi-Terrain Obstacles:
// PathNode *findGamePath(int mapGrid[100][100], int m, int n, int startX,
//                        int startY, int goalX, int goalY, int mode) {}

// // Task 5 — VLSI PCB Wire Routing:
// PathNode *findPCBPath(int pcbGrid[100][100], int m, int n, int startX,
//                       int startY, int exitX, int exitY,
//                       double weightMatrix[100][100], int mode) {}
