// diagnostics_probe: a bus peer for the run of aggregator_node. It publishes the input of the
// upstream test publisher diag_pub.py on /diagnostics with the send time as the header stamp.
// The arguments: the number of seconds to publish (default 10), and the rate in Hz (default 1).

#include <hypha/hypha.h>
#include <hypha/testing/bus.h>

#include "diag_pub_input.h"

#include <cstdlib>


int main(int argc, char** argv)
{
    const long seconds = argc > 1 ? std::strtol(argv[1], nullptr, 10) : 10;
    const double rate = argc > 2 ? std::strtod(argv[2], nullptr) : 1.0;
    hypha::testing::Bus node("diagnostics_probe");
    auto publisher = node.advertise<diagnostic_msgs::DiagnosticArray>(hypha::Topic{"/diagnostics"});
    const auto period = hypha::Duration::fromSeconds(1.0 / rate);
    const long count = static_cast<long>(static_cast<double>(seconds) * rate);
    for (long sent = 0; sent < count; ++sent) {
        diagnostic_msgs::DiagnosticArray array = diagnostic_aggregator::test::diagPubInput();
        array.header.stamp = hypha::toRosTime(hypha::now());
        if (!publisher.publish(array)) {
            return 1;
        }
        if (!node.runFor(period).ok()) {
            return 1;
        }
    }
    return 0;
}
