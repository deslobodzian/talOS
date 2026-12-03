// Prints naming::CheckNodeName's verdict on each line of stdin, one line
// each: `ok`, or the problem it states. //tools:new_subsystem_test compares
// these with new_subsystem.check_node_name, its copy for names whose
// package does not exist yet, so the copy cannot drift from names.h.

#include <iostream>
#include <string>

#include "talOS/introspection/names.h"

int main() {
  std::string name;
  while (std::getline(std::cin, name)) {
    const auto problem = talos::introspect::naming::CheckNodeName(name);
    std::cout << (problem ? *problem : std::string{"ok"}) << '\n';
  }
  return 0;
}
