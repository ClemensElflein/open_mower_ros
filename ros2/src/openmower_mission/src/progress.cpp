#include "openmower_mission/progress.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <utility>

namespace openmower_mission {
namespace {

double along(Point position, Point start, Point end) {
  const auto dx = end.x - start.x;
  const auto dy = end.y - start.y;
  return ((position.x - start.x) * dx + (position.y - start.y) * dy) / (dx * dx + dy * dy);
}

double edge_distance(Point position, Point start, Point end) {
  const auto fraction = std::clamp(along(position, start, end), 0.0, 1.0);
  return distance(position, {start.x + fraction * (end.x - start.x), start.y + fraction * (end.y - start.y)});
}

}  // namespace

double distance(Point first, Point second) {
  return std::hypot(first.x - second.x, first.y - second.y);
}

Progress::Progress(std::vector<Point> samples, std::size_t suffix, Observation start, double corridor,
                   double sample_tolerance, double max_speed)
    : samples_(std::move(samples)),
      suffix_(suffix),
      previous_(start),
      corridor_(corridor),
      tolerance_(sample_tolerance),
      max_speed_(max_speed),
      confirmed_(suffix) {
  if (samples_.size() < 2 || suffix >= samples_.size() - 1 || corridor <= 0 || sample_tolerance <= 0 ||
      max_speed <= 0 || !(distance(start.position, samples_[suffix]) <= tolerance_)) {
    throw std::invalid_argument("Tracking requires a fresh pose near the start of the submitted suffix");
  }
  for (std::size_t i = 1; i < samples_.size(); ++i) {
    if (!(distance(samples_[i - 1], samples_[i]) > 1e-5)) {
      throw std::invalid_argument("Tracking samples must be finite and distinct");
    }
  }
}

bool Progress::observe(const Observation& observation) {
  if (!continuous_) return false;
  if (observation.sampled <= previous_.sampled) return true;
  const double elapsed = std::chrono::duration<double>(observation.sampled - previous_.sampled).count();
  const double change = distance(previous_.position, observation.position);
  if (!std::isfinite(change) || elapsed > 0.75 || change > max_speed_ * elapsed + 0.035 ||
      observation.controller_index >= samples_.size() - suffix_) {
    return continuous_ = false;
  }

  if (complete()) {
    previous_ = observation;
    return continuous_ = distance(observation.position, samples_.back()) <= corridor_;
  }

  const auto start = samples_[confirmed_];
  const auto next = samples_[confirmed_ + 1];
  const auto index = suffix_ + observation.controller_index;
  const auto expected = confirmed_;
  if (index + 1 < expected || index > expected + 1 || edge_distance(observation.position, start, next) > corridor_) {
    return continuous_ = false;
  }

  // A mower can cut parallel to the centreline within the tracking corridor.
  // Verify a crossing of each sample's normal plane against the observed
  // motion, even when no individual fix lands on the sample. At the final
  // sample the controller can stop just short of that plane.
  const double step = distance(start, next);
  const double before = along(previous_.position, start, next);
  const double after = along(observation.position, start, next);
  const bool crossed = before < 1.0 && after >= 1.0 && change > 1e-6 &&
                       edge_distance(next, previous_.position, observation.position) <= corridor_;
  const bool near = distance(observation.position, next) <= std::min(tolerance_, step * 0.3);
  if (index >= expected && after > before && (crossed || near)) {
    ++confirmed_;
  }

  previous_ = observation;
  return true;
}

bool Progress::complete() const {
  return continuous_ && confirmed_ == samples_.size() - 1;
}

}  // namespace openmower_mission
