#include <hypha/hypha.h>

#include <control_host/control_host.h>

int main(int argc, char **argv) {
  return hypha::runNode<control_host::ControlHost>(argc, argv, "control_host");
}
