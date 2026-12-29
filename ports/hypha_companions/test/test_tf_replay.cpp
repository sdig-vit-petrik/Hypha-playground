// testing::feed(McapReplay&, Transforms&) replays the `/tf` of test/data/mcap_replay_fixture.mcap
// (Hypha's fixture of its McapReplay tests) into a Transforms port. Base B = 100 s, a 50 ms
// period; `map` -> `base` is x = 1.0 at B+20 and x = 2.0 at B+120.

#include "hypha/cycle_node.h"
#include "hypha/hypha.h"
#include "hypha/testing.h"
#include "hypha/testing/mcap_replay.h"
#include "hypha/tf/replay.h"

#include <gtest/gtest.h>

#include <cstdint>
#include <optional>
#include <string>

namespace {

const std::string kFixture = std::string(HYPHA_COMPANIONS_TEST_DATA_DIR) + "/mcap_replay_fixture.mcap";

constexpr int64_t kBase = 100'000'000'000;
constexpr int64_t kMilli = 1'000'000;
const hypha::Hz   kRate{20.0};

/// Looks up `map` -> `base` at the fixture's two TF stamps and between them, each step.
class TfReader final : public hypha::CycleNode
{
  public:
    hypha::Transforms tf{*this};

    std::optional<double> atFirst;
    std::optional<double> atSecond;
    std::optional<double> between;

    hypha::State step(const hypha::CycleTime&) override
    {
        const auto x = [this](int64_t ms) -> std::optional<double> {
            const auto found =
                this->tf.lookup("map", "base", hypha::Time::fromNanos(kBase + ms * kMilli));
            return found ? std::optional<double>(found->transform.translation.x) : std::nullopt;
        };
        this->atFirst = x(20);
        this->atSecond = x(120);
        this->between = x(70);
        return hypha::ready();
    }
};

}  // namespace

TEST(TfReplay, ATransformsPortIsFedTheTfOfTheRecording)
{
    TfReader                          reader;
    hypha::testing::StepHarness       harness{reader};
    hypha::testing::McapReplay        replay{kFixture, kRate};
    hypha::testing::feed(replay, reader.tf);
    // The first step after B+120, the second transform's send time, finds both.
    while (replay.stepDue() && !reader.atSecond.has_value()) {
        harness.step(reader, replay.next(harness));
    }
    ASSERT_TRUE(reader.atSecond.has_value()) << "the recording's second /tf reached the port";
    EXPECT_EQ(reader.atFirst, std::optional<double>(1.0));
    EXPECT_EQ(reader.atSecond, std::optional<double>(2.0));
    EXPECT_EQ(reader.between, std::optional<double>(1.5)) << "interpolated between the stamps";
}
