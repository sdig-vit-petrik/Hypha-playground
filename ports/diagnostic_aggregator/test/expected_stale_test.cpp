// test_expected_stale_items_not_missing (expected_stale_test.py, expected_stale_analyzers.yaml,
// expected_stale_pub.py): an expected item that stops being published is reported as stale, not
// as missing from the aggregate, and the items that keep coming keep their levels.

#include "aggregator_step.h"

using diagnostic_msgs::DiagnosticStatus;

namespace {

using diagnostic_aggregator::test::AggregatorStep;

// expected_stale_pub.py runs for 15 seconds; expected4 and expected5 are published for 5.
inline constexpr int64_t kLastSecond = 15;
inline constexpr int64_t kStopSecond = 5;

DiagnosticStatus status(int8_t level, const char* name, const char* message)
{
    DiagnosticStatus item;
    item.level = level;
    item.name = name;
    item.message = message;
    return item;
}

diagnostic_msgs::DiagnosticArray expectedStalePubInput(int64_t second)
{
    diagnostic_msgs::DiagnosticArray array;
    array.status = {
        // GenericAnalyzer my_path
        status(0, "expected1", "OK"),
        status(1, "expected2", "OK"),
        status(2, "expected3", "OK"),
        status(0, "startswith1", "OK"),
        status(0, "startswith2", "OK"),
        status(1, "startswith3", "OK"),
        // OtherAnalyzer for Other
        status(2, "other2", "OK"),
        status(0, "other3", "OK"),
    };
    if (second < kStopSecond) {
        // Shouldn't disappear
        array.status.push_back(status(0, "expected4", "I will be stale"));
        array.status.push_back(status(0, "expected5", "I will be stale"));
        // Should disappear
        array.status.push_back(status(2, "other1", "Error"));
    }
    return array;
}

}  // namespace

TEST_F(AggregatorStep, ExpectedItemsThatStopArriveStaleNotMissing)
{
    for (int64_t second = 0; second <= kLastSecond; ++second) {
        this->runStep(second, {expectedStalePubInput(second)});
    }
    const std::map<std::string, DiagnosticStatus> byName = this->aggregateByName();

    // Items still published keep their level.
    ASSERT_TRUE(byName.count("/My Path/expected1"));
    EXPECT_EQ(byName.at("/My Path/expected1").level, 0);
    EXPECT_EQ(byName.at("/My Path/expected2").level, 1);
    EXPECT_EQ(byName.at("/My Path/expected3").level, 2);

    // expected4 and expected5 stopped at the fifth second: stale, and reported as missing.
    ASSERT_TRUE(byName.count("/My Path/expected4"));
    ASSERT_TRUE(byName.count("/My Path/expected5"));
    EXPECT_EQ(byName.at("/My Path/expected4").level, DiagnosticStatus::STALE);
    EXPECT_EQ(byName.at("/My Path/expected5").level, DiagnosticStatus::STALE);
}
