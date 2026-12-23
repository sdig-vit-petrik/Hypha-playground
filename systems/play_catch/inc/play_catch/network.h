#pragma once

/// @file
/// Network: a small neural network: fully connected layers, all but the last through tanh, and beside their inputs a memory (a gated recurrent
/// unit) that sees the same inputs. Without a memory it is only the layers.

#include <filesystem>
#include <span>
#include <vector>

namespace play_catch {

class Network
{
public:
  /// What it remembers; empty: nothing yet.
  using Memory = std::vector<float>;

  /// @p sizes from the inputs to the outputs, @p memory the number of values that it remembers; all weights are zero.
  explicit Network(std::vector<int> sizes, int memory = 0);
  /// @throws std::runtime_error for a file that is not one, or that holds what is not finite
  static Network load(const std::filesystem::path& path);
  void           save(const std::filesystem::path& path) const;

  const std::vector<int>& sizes() const
  {
    return sizes_;
  }
  /// Layer by layer: for each output its weights of the inputs, then the offsets of all outputs. The first layer has the memory after the inputs.
  /// Then, of the memory, as PyTorch orders them: the weights of the inputs, those of the memory itself, and the offsets of both; in each
  /// first what is reset, then what is kept, then what is new.
  std::span<float> weights()
  {
    return weights_;
  }
  int memory() const
  {
    return memory_;
  }
  std::vector<float> operator()(std::span<const float> input, Memory& memory) const;

private:
  std::vector<int>   sizes_;
  int                memory_;
  std::vector<float> weights_;
};

}  // namespace play_catch
