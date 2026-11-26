// test_loader (analyzer_loader.cpp, all_basic_analyzers.yaml): every analyzer type of the
// library initializes from its table of the parameter file.

#include "diagnostic_aggregator/analyzer_group.h"

#include <hypha/hypha.h>

#include <gtest/gtest.h>

#include <string>

// Uses AnalyzerGroup to load analyzers
TEST(AnalyzerLoader, analyzerLoading)
{
    hypha::ConfigContext configuration(DIAGNOSTIC_AGGREGATOR_TEST_CONFIG);

    diagnostic_aggregator::AnalyzerGroup analyzer_group;
    std::string path = "base_path";
    EXPECT_TRUE(analyzer_group.init(path, hypha::config()));
}
