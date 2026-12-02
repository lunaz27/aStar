#ifndef ALGO_H
#define ALGO_H

#include "PathNode.h"
#include <vector>

// Task helpers
std::string formatCoord2D(int coords[100][2], int idx);
std::string formatGridCoord2D(int x, int y);
std::string formatCoord3D(int coords[100][3], int idx);

// Task 1 - Mesh Network Packet Routing:
int computeNodeDegree(double weightMatrix[100][100], int numNodes, int node);
std::vector<double> computeMinHopHeuristic(double weightMatrix[100][100],
                                           int nodeCount, int goalNode);
PathNode *findMeshPath(double weightMatrix[100][100], int startNode,
                       int goalNode);

// Task 2 - AUV Submarine Navigation in 3D Space:
double auvHeuristic(int coords[100][3], int curr, int goal, int mode);
PathNode *findAUVPath(double weightMatrix[100][100], int coords[100][3],
                      int startPoint, int goalPoint, int mode);

// Task 3 - Probabilistic Pathfinding under Hazard Risk:
double probStepCost(double distMatrix[100][100], double riskMatrix[100][100],
                    int u, int v, double lambda);
double probHeuristic(int coords[100][2], int current, int goal, int mode);
PathNode *findProbabilisticPath(double distMatrix[100][100],
                                double riskMatrix[100][100], int coords[100][2],
                                int startPoint, int goalPoint, double lambda,
                                int mode);

// Task 4 - Game Character Navigation with Multi-Terrain Obstacles:
double gameHeuristic(int currentX, int currentY, int goalX, int goalY,
                     int mode);
PathNode *findGamePath(int mapGrid[100][100], int m, int n, int startX,
                       int startY, int goalX, int goalY, int mode);

// Task 5 - VLSI PCB Wire Routing:
double pcbHeuristic(int currentX, int currently, int exitX, int exitY,
                    int mode);

PathNode *findPCBPath(int pcbGrid[100][100], int m, int n, int startX,
                      int startY, int exitX, int exitY,
                      double weightMatrix[100][100], int mode);

#endif // !ALGO_H
