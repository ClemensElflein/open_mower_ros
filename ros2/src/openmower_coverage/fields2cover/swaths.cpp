// SPDX-License-Identifier: GPL-3.0-or-later
#include <cmath>
#include <iomanip>
#include <iostream>
#include <limits>
#include <stdexcept>
#include <string>

#include "fields2cover/swath_generator/brute_force.h"

/// Read swath settings and WKT cells from stdin and write bounded, vertex-counted XY paths.
int main() {
  try {
    double angle, spacing;
    std::size_t islands;
    if (!(std::cin >> angle >> spacing >> islands) || !std::isfinite(angle) ||
        !std::isfinite(spacing) || spacing < 0.02 || spacing > 10.0 || islands > 10'000) {
      throw std::invalid_argument("Invalid Fields2Cover parameters");
    }
    std::cin.ignore(std::numeric_limits<std::streamsize>::max(), '\n');
    std::cout << std::setprecision(std::numeric_limits<double>::max_digits10);
    f2c::sg::BruteForce generator;
    std::size_t segment_count = 0;
    std::size_t sample_count = 0;
    for (std::size_t index = 0; index < islands; ++index) {
      std::string wkt;
      if (!std::getline(std::cin, wkt) || wkt.size() > 5'000'000) {
        throw std::invalid_argument("Invalid Fields2Cover cell geometry");
      }
      F2CCell cell;
      cell.importFromWkt(wkt);
      if (cell.area() <= 0.0) throw std::invalid_argument("Fields2Cover cell has no area");
      const auto swaths = generator.generateSwaths(angle, spacing, cell);
      for (const auto& swath : swaths) {
        const auto line = swath.getPath();
        const auto size = line.size();
        if (size < 2) continue;
        sample_count += size;
        if (++segment_count > 10'000 || sample_count > 250'000) {
          throw std::invalid_argument("Fields2Cover swath limit exceeded");
        }
        std::cout << size;
        for (std::size_t sample = 0; sample < size; ++sample) {
          std::cout << ' ' << line.getX(sample) << ' ' << line.getY(sample);
        }
        std::cout << '\n';
      }
    }
  } catch (const std::exception& error) {
    std::cerr << error.what() << '\n';
    return 1;
  }
}
