// NOTE: Headers allowed:
// <iostream>, <fstream>, <string>, <cmath>, <vector>, and <algorithm>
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
  // Task 2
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

  return 0;
}
