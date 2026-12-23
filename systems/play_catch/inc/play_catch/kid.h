#pragma once

/// @file
/// Kid: throws the ball at random, and judges what comes back. It is part of the world and knows the truth.

#include "play_catch/plant.h"

#include <string>

namespace play_catch {

/// What became of one throw.
struct Score
{
  bool   within_reach{true};  ///< of the aircraft, as it was thrown
  double time{0.0};           ///< of the release, s
  Vec3   aim{Vec3::Zero()};   ///< where it would pass the height of the waiting net
  bool   caught{false};       ///< it lay in the net for a while
  bool   returned{false};     ///< it came to the kid's arms, not too fast, without touching the ground
  double miss{1e9};           ///< how near it came to the chest after it left the net, m
  double speed{0.0};          ///< there, m/s
  double nearest_kid{1e9};    ///< an aircraft to the kid, m, on the ground plan
  double nearest_other{1e9};  ///< two aircraft to each other, m
  bool   crash{false};
};

class Kid
{
public:
  Kid(const Setup& setup, unsigned seed);

  /// Before each step of the plant: moves the ball while the kid has it.
  void act(Plant& plant);
  /// After it.
  void judge(const Plant& plant);

  /// The next throw comes as soon as the kid has had the ball for the least time it waits.
  void throwNow(bool within_reach);
  /// Without: only throws that are asked for.
  void playAlone(bool alone)
  {
    alone_ = alone;
  }

  /// Of the throws that are over.
  const std::vector<Score>& scores() const
  {
    return scores_;
  }
  bool hasBall() const
  {
    return state_ != State::kPlaying;
  }

  /// A throw: where and how the ball leaves the hand.
  struct Throw
  {
    Flight release;
    Vec3   aim;
    double flight;
  };
  Throw draw(bool within_reach);

private:
  enum class State
  {
    kHolding,
    kSwinging,
    kPlaying
  };
  void rest(double now);

  Setup                setup_;
  slung_load::Random   random_;
  State                state_{State::kHolding};
  double               since_{0.0}, until_{0.0};
  bool                 alone_{true};
  std::optional<bool>  asked_;  ///< for a throw within reach, or not
  Throw                throw_{};
  Score                score_;
  double               lain_{0.0};   ///< s in the net
  bool                 left_{false};  ///< the net, after it was caught
  std::optional<double> lost_;        ///< since when the ball is on the ground
  std::vector<Score>   scores_;
};

}  // namespace play_catch
