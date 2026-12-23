#pragma once

/// @file
/// Network: a small fully connected neural network. Its layers but the last go through tanh.

#include <filesystem>
#include <span>
#include <vector>

namespace play_catch {

class Network
{
public:
  /// @p sizes from the inputs to the outputs; all weights are zero.
  explicit Network(std::vector<int> sizes);
  /// @throws std::runtime_error for a file that is not one, or that holds what is not finite
  static Network load(const std::filesystem::path& path);
  void           save(const std::filesystem::path& path) const;

  const std::vector<int>& sizes() const
  {
    return sizes_;
  }
  /// Layer by layer: for each output its weights of the inputs, then the offsets of all outputs.
  std::span<float> weights()
  {
    return weights_;
  }
  std::vector<float> operator()(std::span<const float> input) const;

private:
  std::vector<int>   sizes_;
  std::vector<float> weights_;
};

}  // namespace play_catch
