#include "play_catch/network.h"

#include <Eigen/Core>

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <fstream>
#include <stdexcept>

namespace play_catch {

namespace {

// The file: this, the size of the memory, the number of layers and their sizes as 32-bit integers, and the weights as 32-bit floats, little-endian.
constexpr std::uint32_t kMagic = 0x32574350;  // "PCW2"
constexpr std::uint32_t kLayersMost = 8, kWidest = 4096;
using Matrix = Eigen::Map<const Eigen::Matrix<float, Eigen::Dynamic, Eigen::Dynamic, Eigen::RowMajor>>;
using Vector = Eigen::Map<const Eigen::VectorXf>;

size_t count(const std::vector<int>& sizes, int memory)
{
  const auto   m = static_cast<size_t>(memory);
  const size_t inputs = static_cast<size_t>(sizes.front());
  size_t       all = m * static_cast<size_t>(sizes[1]) + 3 * m * (inputs + m + 2);
  for (size_t l = 1; l < sizes.size(); ++l) {
    all += static_cast<size_t>(sizes[l]) * static_cast<size_t>(sizes[l - 1] + 1);
  }
  return all;
}

}  // namespace

Network::Network(std::vector<int> sizes, int memory) : sizes_(std::move(sizes)), memory_(memory), weights_(count(sizes_, memory), 0.0F) {}

Network Network::load(const std::filesystem::path& path)
{
  std::ifstream file(path, std::ios::binary);
  const auto    wrong = [&](const char* what) { return std::runtime_error(path.string() + ": " + what); };
  const auto    number = [&] {
    std::uint32_t value = 0;
    file.read(reinterpret_cast<char*>(&value), sizeof value);
    return file ? value : 0;
  };
  if (number() != kMagic) {
    throw wrong("is no network");
  }
  const std::uint32_t memory = number();
  if (memory > kWidest) {
    throw wrong("has too large a memory");
  }
  const std::uint32_t layers = number();
  if (layers < 2 || layers > kLayersMost) {
    throw wrong("has a wrong number of layers");
  }
  std::vector<int> sizes;
  for (std::uint32_t l = 0; l < layers; ++l) {
    const std::uint32_t size = number();
    if (size < 1 || size > kWidest) {
      throw wrong("has a layer of a wrong size");
    }
    sizes.push_back(static_cast<int>(size));
  }
  Network network(sizes, static_cast<int>(memory));
  file.read(reinterpret_cast<char*>(network.weights_.data()), static_cast<std::streamsize>(network.weights_.size() * sizeof(float)));
  if (!file || file.peek() != std::ifstream::traits_type::eof()) {
    throw wrong("is shorter or longer than its layers");
  }
  if (!std::ranges::all_of(network.weights_, [](float w) { return std::isfinite(w); })) {
    throw wrong("holds a weight that is not finite");
  }
  return network;
}

void Network::save(const std::filesystem::path& path) const
{
  std::ofstream file(path, std::ios::binary);
  const auto    number = [&](std::uint32_t value) { file.write(reinterpret_cast<const char*>(&value), sizeof value); };
  number(kMagic);
  number(static_cast<std::uint32_t>(memory_));
  number(static_cast<std::uint32_t>(sizes_.size()));
  std::ranges::for_each(sizes_, [&](int size) { number(static_cast<std::uint32_t>(size)); });
  file.write(reinterpret_cast<const char*>(weights_.data()), static_cast<std::streamsize>(weights_.size() * sizeof(float)));
  if (!file.flush()) {
    throw std::runtime_error(path.string() + ": cannot be written");
  }
}

std::vector<float> Network::operator()(std::span<const float> input, Memory& memory) const
{
  if (input.size() != static_cast<size_t>(sizes_.front())) {
    throw std::invalid_argument("a network is given a wrong number of inputs");
  }
  memory.resize(static_cast<size_t>(memory_), 0.0F);
  const Vector          seen(input.data(), sizes_.front());
  Eigen::Map<Eigen::VectorXf> kept(memory.data(), memory_);
  if (memory_ > 0) {
    const Eigen::Index m = memory_, all = 3 * m;
    const float*       next = weights_.data() + (weights_.size() - static_cast<size_t>(all * (seen.size() + m + 2)));
    const Matrix       of_input(next, all, seen.size());
    const Matrix       of_memory(next += of_input.size(), all, m);
    const Vector       input_offset(next += of_memory.size(), all), memory_offset(next += all, all);
    const Eigen::VectorXf a = of_input * seen + input_offset, b = of_memory * kept + memory_offset;
    const auto            gate = [&](Eigen::Index k) { return (1 / (1 + (-(a + b).segment(k * m, m).array()).exp())).eval(); };
    const Eigen::ArrayXf  reset = gate(0), keep = gate(1);
    const Eigen::ArrayXf  fresh = (a.tail(m).array() + reset * b.tail(m).array()).tanh();
    kept = ((1 - keep) * fresh + keep * kept.array()).matrix().eval();
  }
  Eigen::VectorXf values(seen.size() + memory_);
  values << seen, kept;
  const float* next = weights_.data();
  for (size_t l = 1; l < sizes_.size(); ++l) {
    const Matrix weights(next, sizes_[l], values.size());
    const Vector offsets(next + weights.size(), sizes_[l]);
    next += weights.size() + offsets.size();
    values = (weights * values + offsets).eval();
    if (l + 1 < sizes_.size()) {
      values = values.array().tanh();
    }
  }
  return {values.begin(), values.end()};
}

}  // namespace play_catch
