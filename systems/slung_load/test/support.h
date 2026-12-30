#pragma once

#include <fstream>
#include <sstream>
#include <string>
#include <vector>

namespace slung_load::test {

inline std::vector<std::vector<double>> readCsv(const std::string& path)
{
  std::ifstream                    file(path);
  std::vector<std::vector<double>> rows;
  for (std::string line; std::getline(file, line);) {
    std::istringstream cells(line);
    rows.emplace_back();
    for (std::string cell; std::getline(cells, cell, ',');) {
      rows.back().push_back(std::stod(cell));
    }
  }
  return rows;
}

}  // namespace slung_load::test
