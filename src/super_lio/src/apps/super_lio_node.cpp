#include "super_lio/lio/super_lio.h"
#include "run_node.h"

int main(int argc, char** argv) {
  return LI2Sup::runNode<LI2Sup::SuperLIO>(argc, argv, "super_lio_node");
}
