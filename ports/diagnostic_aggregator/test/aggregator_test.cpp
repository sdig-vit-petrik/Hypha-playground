// test_agg (aggregator_test.py, simple_analyzers.yaml, diag_pub.py): the aggregate of the status
// list of diag_pub.py is the one the upstream test checks, name by name, level by level.

#include "aggregator_step.h"
#include "diag_pub_input.h"

using diagnostic_msgs::DiagnosticStatus;

namespace {

using diagnostic_aggregator::test::AggregatorStep;
using diagnostic_aggregator::test::diagPubInput;

struct Expected
{
    const char* name;
    int8_t      level;
    const char* message;
};

}  // namespace

TEST_F(AggregatorStep, DiagPubInputGivesTheAggregateOfTheUpstreamTest)
{
    this->runStep(1, {diagPubInput()});
    const std::map<std::string, DiagnosticStatus> byName = this->aggregateByName();

    // The analyzers' names (First: prefix1, Second: prefix2) and the headers of Other.
    const std::vector<Expected> expected = {
        {"/First/pref1a", 0, "OK"},
        {"/First/pref1b", 1, "Warning"},
        {"/First/contains1a", 0, "OK"},
        {"/First/contains1b", 0, "OK"},
        {"/First/name1", 0, "OK"},
        {"/First/expected1a", 0, "OK"},
        {"/First/expected1b", 0, "OK"},
        {"/First/expected1c", 0, "OK"},
        {"/First/expected1d", 0, "OK"},
        {"/First/find_remove1a", 0, "OK"},
        {"/First/find_remove1b", 0, "OK"},
        {"/Second/contain2a", 0, "OK"},
        {"/Second/contain2b", 0, "OK"},
        {"/Second/name2", 0, "OK"},
        {"/Other/other1", 2, "Error"},
        {"/Other/other2", 0, "OK"},
        {"/Other/other3", 0, "OK"},
        {"/First", 1, "Warning"},
        {"/Second", 0, "OK"},
        {"/Other", 2, "Error"},
    };
    EXPECT_EQ(byName.size(), expected.size());
    for (const Expected& item : expected) {
        ASSERT_TRUE(byName.count(item.name)) << "no aggregated status " << item.name;
        EXPECT_EQ(byName.at(item.name).level, item.level) << item.name;
        EXPECT_EQ(byName.at(item.name).message, item.message) << item.name;
    }
}

TEST_F(AggregatorStep, TheTopLevelStateIsTheWorstLevelOfTheAggregate)
{
    this->runStep(1, {diagPubInput()});
    const DiagnosticStatus& toplevel =
        this->harness->sent(this->node->diagnostics_toplevel_state).back();
    EXPECT_EQ(toplevel.name, "toplevel_state");
    EXPECT_EQ(toplevel.level, DiagnosticStatus::ERROR);
}

TEST_F(AggregatorStep, AStepWithNoInputStillPublishesTheAggregate)
{
    this->harness->setNeverArrived(this->node->diagnostics);
    this->runStep(1);
    EXPECT_EQ(this->harness->sent(this->node->diagnostics_agg).size(), 1U);
    EXPECT_EQ(this->harness->sent(this->node->diagnostics_toplevel_state).size(), 1U);
}

TEST_F(AggregatorStep, AStepWithAStaleInputStillPublishesTheAggregate)
{
    this->harness->setStale(this->node->diagnostics);
    this->runStep(1);
    EXPECT_EQ(this->harness->sent(this->node->diagnostics_agg).size(), 1U);
    EXPECT_EQ(this->harness->sent(this->node->diagnostics_toplevel_state).size(), 1U);
}
