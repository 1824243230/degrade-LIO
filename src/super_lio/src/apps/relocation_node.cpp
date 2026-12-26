#include "super_lio/lio/super_lio_reloc.h"
#include "run_node.h"

int main(int argc, char** argv) {
  return LI2Sup::runNode<LI2Sup::SuperLIOReLoc>(argc, argv, "relocation_node");
}
