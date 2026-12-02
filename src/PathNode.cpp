#include "PathNode.h"

PathNode *prependNode(PathNode *head, const std::string &name, double f,
                      double g, double h, double pSafe) {
  return new PathNode(name, f, g, h, pSafe, head);
}

void freePathList(PathNode *head) {
  while (head != nullptr) {
    PathNode *next = head->next;
    delete head;
    head = next;
  }
}
