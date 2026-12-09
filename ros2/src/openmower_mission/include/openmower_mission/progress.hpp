#pragma once

#include <chrono>
#include <cstddef>
#include <string_view>
#include <vector>

namespace openmower_mission {

using Clock = std::chrono::steady_clock;

struct Point {
  double x{};
  double y{};
};

double distance(Point first, Point second);

struct Observation {
  Point position;
  std::chrono::nanoseconds sampled;
  std::size_t controller_index{};
};

class Progress {
 public:
  Progress(std::vector<Point> samples, std::size_t suffix, Observation start, double corridor, double sample_tolerance,
           double max_speed);
  [[nodiscard]] bool observe(const Observation& observation);
  [[nodiscard]] bool complete() const;
  [[nodiscard]] std::string_view failure() const;
  [[nodiscard]] std::size_t confirmed() const {
    return confirmed_;
  }

 private:
  std::vector<Point> samples_;
  std::vector<double> arc_length_;
  std::size_t suffix_;
  Observation previous_;
  double corridor_;
  double tolerance_;
  double max_speed_;
  std::size_t confirmed_;
  std::string_view failure_;
};

}  // namespace openmower_mission
