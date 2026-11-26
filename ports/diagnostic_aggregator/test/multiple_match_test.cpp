// test_multiple_match (multiple_match_test.py, multiple_match_analyzers.yaml, multiple_match_pub.py):
// an item that two analyzers match is reported under the header of each of them.

#include "aggregator_step.h"

using diagnostic_msgs::DiagnosticStatus;

namespace {

using diagnostic_aggregator::test::AggregatorStep;

diagnostic_msgs::DiagnosticArray multipleMatchInput()
{
    diagnostic_msgs::DiagnosticArray array;
    array.status = {
        // GenericAnalyzer my_path
        {.level = 0, .name = "multi", .message = "OK"},
        {.level = 1, .name = "Something", .message = "OK"},
        {.level = 2, .name = "Something Else", .message = "OK"},
        // OtherAnalyzer for Other
        {.level = 2, .name = "other2", .message = "OK"},
        {.level = 0, .name = "other3", .message = "OK"},
    };
    return array;
}

}  // namespace

TEST_F(AggregatorStep, AMatchedItemIsCheckedUnderEveryHeader)
{
    this->runStep(1, {multipleMatchInput()});
    const std::map<std::string, DiagnosticStatus> byName = this->aggregateByName();

    // Header1 matches "multi" by name and "Something" by prefix; Header2 matches "multi" by name.
    ASSERT_TRUE(byName.count("/Header1/multi"));
    ASSERT_TRUE(byName.count("/Header2/multi"));
    EXPECT_EQ(byName.at("/Header1/multi").level, 0);
    EXPECT_EQ(byName.at("/Header2/multi").level, 0);
    EXPECT_EQ(byName.at("/Header1/Something").level, 1);
    EXPECT_EQ(byName.at("/Header1/Something Else").level, 2);
}
