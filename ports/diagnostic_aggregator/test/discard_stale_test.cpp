// test_discard_stale_not_published (discard_stale_not_published_test.py,
// discard_stale_not_published_analyzers.yaml, discard_stale_not_published_pub.py): an item that
// stops being published is discarded once its timeout has passed, and its header is removed
// once the header has been stale for its timeout.

#include "aggregator_step.h"

using diagnostic_msgs::DiagnosticStatus;

namespace {

using diagnostic_aggregator::test::AggregatorStep;

// discard_stale_not_published_pub.py publishes the item for three seconds, then an empty array.
inline constexpr int64_t kLastSecond = 15;
inline constexpr int64_t kItemSeconds = 3;

diagnostic_msgs::DiagnosticArray discardStalePubInput(int64_t second)
{
    diagnostic_msgs::DiagnosticArray array;
    if (second < kItemSeconds) {
        array.status = {{.level = 1, .name = "nonexistent2", .message = "WARN"}};
    }
    return array;
}

}  // namespace

TEST_F(AggregatorStep, AnItemNoLongerPublishedIsDiscardedAndItsHeaderFollows)
{
    std::map<int64_t, std::vector<DiagnosticStatus>> seen;
    for (int64_t second = 0; second <= kLastSecond; ++second) {
        this->runStep(second, {discardStalePubInput(second)});
        seen[second] = this->aggregate().status;
    }

    // Eight seconds in: the item is stale and discarded; the header alone is reported as stale.
    ASSERT_EQ(seen.at(8).size(), 1U);
    EXPECT_EQ(seen.at(8).front().name, "/Nonexistent2");
    EXPECT_EQ(seen.at(8).front().level, DiagnosticStatus::STALE);

    // At the end the stale header has timed out too.
    EXPECT_TRUE(seen.at(kLastSecond).empty());
}
