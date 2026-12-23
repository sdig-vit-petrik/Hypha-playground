#include "play_catch/network.h"

#include <Eigen/Core>

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <fstream>
#include <stdexcept>

namespace play_catch {

namespace {

// The file: this, the number of layers and their sizes as 32-bit integers, and the weights as 32-bit floats, little-endian.
constexpr std::uint32_t kMagic = 0x4e574350;  // "PCWN"
constexpr std::uint32_t kLayersMost = 8, kWidest = 4096;

size_t count(const std::vector<int>& sizes)
{
  size_t all = 0;
  for (size_t l = 1; l < sizes.size(); ++l) {
    all += static_cast<size_t>(sizes[l]) * static_cast<size_t>(sizes[l - 1] + 1);
  }
  return all;
}

}  // namespace

Network::Network(std::vector<int> sizes) : sizes_(std::move(sizes)), weights_(count(sizes_), 0.0F) {}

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
  Network network(sizes);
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
  number(static_cast<std::uint32_t>(sizes_.size()));
  std::ranges::for_each(sizes_, [&](int size) { number(static_cast<std::uint32_t>(size)); });
  file.write(reinterpret_cast<const char*>(weights_.data()), static_cast<std::streamsize>(weights_.size() * sizeof(float)));
  if (!file.flush()) {
    throw std::runtime_error(path.string() + ": cannot be written");
  }
}

std::vector<float> Network::operator()(std::span<const float> input) const
{
  if (input.size() != static_cast<size_t>(sizes_.front())) {
    throw std::invalid_argument("a network is given a wrong number of inputs");
  }
  Eigen::VectorXf values = Eigen::Map<const Eigen::VectorXf>(input.data(), sizes_.front());
  const float*    next = weights_.data();
  for (size_t l = 1; l < sizes_.size(); ++l) {
    using Matrix = Eigen::Matrix<float, Eigen::Dynamic, Eigen::Dynamic, Eigen::RowMajor>;
    const Eigen::Map<const Matrix>          weights(next, sizes_[l], sizes_[l - 1]);
    const Eigen::Map<const Eigen::VectorXf> offsets(next + weights.size(), sizes_[l]);
    next += weights.size() + offsets.size();
    values = (weights * values + offsets).eval();
    if (l + 1 < sizes_.size()) {
      values = values.array().tanh();
    }
  }
  return {values.begin(), values.end()};
}

}  // namespace play_catch
