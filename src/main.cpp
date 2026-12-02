#include "Algo.h"
#include "PathNode.h"
#include <iostream>

static void printPath(PathNode *head, bool showProb = false) {
  std::cout << "Solution Path:\n";
  while (head != nullptr) {
    std::cout << "Node: " << head->name << " | f: " << head->f
              << " | g: " << head->g << " | h: " << head->h;
    if (showProb) {
      std::cout << " | pSafe: " << head->pSafe;
    }
    std::cout << "\n";
    head = head->next;
  }
}

int main() {

  // === Task 1
  double meshMatrix[100][100] = {};
  meshMatrix[0][1] = meshMatrix[1][0] = 4.0;
  meshMatrix[0][2] = meshMatrix[2][0] = 4.2;
  meshMatrix[0][3] = meshMatrix[3][0] = 10.0;
  meshMatrix[1][2] = meshMatrix[2][1] = 2.0;
  meshMatrix[1][3] = meshMatrix[3][1] = 4.0;

  std::cout << "=== Task 1: Mesh Path (0 -> 3) ===\n";
  PathNode *meshPath = findMeshPath(meshMatrix, 0, 3);
  printPath(meshPath, false);
  freePathList(meshPath);
  std::cout << "\n";

  // === Task 2
  double weightMatrix[100][100] = {};
  int coords[100][3] = {};

  // Sample 3D AUV stations: 0: (0, 0, 0), 1: (3, 4, 0), 2: (6, 4, 50), 3: (3,
  // 4, 50)
  coords[0][0] = 0;
  coords[0][1] = 0;
  coords[0][2] = 0;

  coords[1][0] = 3;
  coords[1][1] = 4;
  coords[1][2] = 0;

  coords[2][0] = 6;
  coords[2][1] = 4;
  coords[2][2] = 50;

  coords[3][0] = 3;
  coords[3][1] = 4;
  coords[3][2] = 50;

  weightMatrix[0][1] = 5.0;
  weightMatrix[0][2] = 12.0;
  weightMatrix[1][3] = 4.0;
  weightMatrix[2][3] = 2.0;

  for (int mode = 1; mode <= 3; ++mode) {
    std::cout << "=== Task 2: AUV Path (mode " << mode << ") ===\n";
    PathNode *path = findAUVPath(weightMatrix, coords, 0, 3, mode);
    printPath(path, false);
    freePathList(path);
    std::cout << "\n";
  }

  // === Task 3
  double distMatrix[100][100] = {};
  double riskMatrix[100][100] = {};
  int probCoords[100][2] = {};

  // Stations: 0=(0,0), 1=(5,0), 2=(5,5), 3=(10,0)
  probCoords[0][0] = 0;
  probCoords[0][1] = 0;
  probCoords[1][0] = 5;
  probCoords[1][1] = 0;
  probCoords[2][0] = 5;
  probCoords[2][1] = 5;
  probCoords[3][0] = 10;
  probCoords[3][1] = 0;

  // Route A (longer, low risk): 0 -> 1 -> 3 (dist 7 + 7 = 14, risk 0.05 + 0.05)
  distMatrix[0][1] = 7.0;
  riskMatrix[0][1] = 0.05;
  distMatrix[1][3] = 7.0;
  riskMatrix[1][3] = 0.05;

  // Route B (shorter, higher risk): 0 -> 2 -> 3 (dist 5 + 5 = 10, risk 0.40 +
  // 0.30)
  distMatrix[0][2] = 5.0;
  riskMatrix[0][2] = 0.40;
  distMatrix[2][3] = 5.0;
  riskMatrix[2][3] = 0.30;

  const double LAMBDAS[] = {1.0, 30.0};
  for (double lam : LAMBDAS) {
    std::cout << "=== Task 3: Probabilistic Path (lambda = " << lam
              << ", mode = 1) ===\n";
    PathNode *probPath =
        findProbabilisticPath(distMatrix, riskMatrix, probCoords, 0, 3, lam, 1);
    printPath(probPath, true);
    freePathList(probPath);
    std::cout << "\n";
  };

  // === Task 4
  // 0 = flat , 1 = obstacle, 2 = swamp
  int mapGrid[100][100] = {};
  mapGrid[0][1] = 2;
  mapGrid[1][0] = 1;
  mapGrid[1][2] = 2;

  for (int mode = 1; mode <= 2; ++mode) {
    std::cout << "=== Task 4: Game Path (0,0) -> (2,2), mode " << mode
              << " ===\n";
    PathNode *gamePath = findGamePath(mapGrid, 4, 4, 0, 0, 2, 2, mode);
    printPath(gamePath, false);
    freePathList(gamePath);
    std::cout << "\n";
  }

  // === Task 5
  int pcbGrid[100][100] = {};
  double pcbWeights[100][100] = {};
  pcbGrid[1][0] = 1;
  pcbGrid[1][1] = 1;
  pcbGrid[1][2] = 1;

  for (int mode = 1; mode <= 2; ++mode) {
    std::cout << "=== Task 5: PCB Path (0,0) -> (2,2), mode " << mode
              << " ===\n";
    PathNode *pcbPath =
        findPCBPath(pcbGrid, 5, 5, 0, 0, 2, 2, pcbWeights, mode);
    printPath(pcbPath, false);
    freePathList(pcbPath);
    std::cout << "\n";
  }

  return 0;
}
