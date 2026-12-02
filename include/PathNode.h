#ifndef PATHNODE_H
#define PATHNODE_H

#include <string>

struct PathNode {
  std::string name;
  double f;
  double g;
  double h;
  double pSafe = 1.0;
  PathNode *next;

  PathNode(const std::string &nodeName = "", double fVal = 0.0,
           double gVal = 0.0, double hVal = 0.0, double safeProb = 1.0,
           PathNode *nextNode = nullptr)
      : name(nodeName), f(fVal), g(gVal), h(hVal), pSafe(safeProb),
        next(nextNode) {}
};

PathNode *prependNode(PathNode *head, const std::string &name, double f,
                      double g, double h, double pSafe = 1.0);

void freePathList(PathNode *head);

#endif // !PATHNODE_H
