#pragma once

/// The status list of diag_pub.py (the upstream test publisher), as a DiagnosticArray. Shared by
/// the step tests and by diagnostics_probe, the bus peer.

#include <diagnostic_msgs/DiagnosticArray.h>
#include <diagnostic_msgs/DiagnosticStatus.h>

#include <vector>

namespace diagnostic_aggregator::test {

inline diagnostic_msgs::DiagnosticArray diagPubInput()
{
    using diagnostic_msgs::DiagnosticStatus;
    diagnostic_msgs::DiagnosticArray array;
    array.status = {
        // GenericAnalyzer prefix1
        {.level = 0, .name = "pref1a", .message = "OK"},
        {.level = 1, .name = "pref1b", .message = "Warning"},
        {.level = 0, .name = "contains1a", .message = "OK"},
        {.level = 0, .name = "prefix1: contains1b", .message = "OK"},
        {.level = 0, .name = "name1", .message = "OK"},
        {.level = 0, .name = "prefix1: expected1a", .message = "OK"},
        {.level = 0, .name = "prefix1: expected1b", .message = "OK"},
        {.level = 0, .name = "prefix1: expected1c", .message = "OK"},
        {.level = 0, .name = "prefix1: expected1d", .message = "OK"},
        {.level = 0, .name = "find1_items: find_remove1a", .message = "OK"},
        {.level = 0, .name = "find1_items: find_remove1b", .message = "OK"},
        // GenericAnalyzer prefix2
        {.level = 0, .name = "contain2a", .message = "OK"},
        {.level = 0, .name = "contain2b", .message = "OK"},
        {.level = 0, .name = "name2", .message = "OK"},
        // OtherAnalyzer for Other
        {.level = 2, .name = "other1", .message = "Error"},
        {.level = 0, .name = "other2", .message = "OK"},
        {.level = 0, .name = "other3", .message = "OK"},
    };
    return array;
}

}  // namespace diagnostic_aggregator::test
