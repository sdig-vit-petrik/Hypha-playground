#include <hypha/hypha.h>

#include <tracker_host/tracker_host.h>

int main(int argc, char **argv) {
  return hypha::runNode<tracker_host::TrackerHost>(argc, argv, "tracker_host");
}
