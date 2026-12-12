#include "openmower_mission/progress.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <utility>

namespace openmower_mission {
namespace {

/// Project a point onto a nondegenerate edge as an unclamped fraction of its length.
double along(Point position, Point start, Point end) {
  const auto dx = end.x - start.x;
  const auto dy = end.y - start.y;
  return ((position.x - start.x) * dx + (position.y - start.y) * dy) / (dx * dx + dy * dy);
}

/// Return distance to the finite edge, clamping the closest point to its endpoints.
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
  arc_length_.reserve(samples_.size());
  arc_length_.push_back(0.);
  for (std::size_t i = 1; i < samples_.size(); ++i) {
    const auto length = distance(samples_[i - 1], samples_[i]);
    if (!std::isfinite(length) || length <= 1e-5) {
      throw std::invalid_argument("Tracking samples must be finite and distinct");
    }
    arc_length_.push_back(arc_length_.back() + length);
  }
}

bool Progress::observe(const Observation& observation) {
  const auto reject = [this](std::string_view reason) {
    failure_ = reason;
    return false;
  };
  if (!failure_.empty()) return false;
  if (observation.sampled <= previous_.sampled) return true;
  const double elapsed = std::chrono::duration<double>(observation.sampled - previous_.sampled).count();
  const double change = distance(previous_.position, observation.position);
  if (!std::isfinite(change) || elapsed > 0.75 || change > max_speed_ * elapsed + 0.035) {
    return reject("The independent pose moved too far or arrived too late.");
  }
  if (observation.controller_index >= samples_.size() - suffix_) {
    return reject("The controller reported an index outside the active suffix.");
  }
  if (complete()) {
    previous_ = observation;
    return distance(observation.position, samples_.back()) <= corridor_ ||
           reject("The mower left the verified endpoint.");
  }

  const auto index = suffix_ + observation.controller_index;
  const std::size_t index_difference = index > confirmed_ ? index - confirmed_ : confirmed_ - index;
  if (index_difference > 1 && std::abs(arc_length_[index] - arc_length_[confirmed_]) > corridor_) {
    return reject("The controller jumped outside the independently confirmed path interval.");
  }

  // An observation can cross several dense vertices. Verify each crossing in
  // order on the measured chord before committing any of them to the checkpoint.
  auto verified = confirmed_;
  double last_crossing = -1.;
  while (verified < samples_.size() - 1 && index >= verified) {
    const auto start = samples_[verified];
    const auto next = samples_[verified + 1];
    const double before = along(previous_.position, start, next);
    const double after = along(observation.position, start, next);
    if (after <= before) break;
    if (before < 1.0 && after >= 1.0 && change > 1e-6) {
      const auto fraction = (1.0 - before) / (after - before);
      const Point crossing{previous_.position.x + fraction * (observation.position.x - previous_.position.x),
                           previous_.position.y + fraction * (observation.position.y - previous_.position.y)};
      if (fraction <= last_crossing || distance(next, crossing) > corridor_) break;
      last_crossing = fraction;
      ++verified;
      continue;
    }
    const double step = distance(start, next);
    const double near_tolerance = verified + 2 == samples_.size() ? std::min(0.025, step * 0.7) : step * 0.3;
    if (distance(observation.position, next) <= std::min(tolerance_, near_tolerance)) ++verified;
    break;
  }

  const auto end = std::min(verified + 1, samples_.size() - 1);
  const auto error = verified == end ? distance(observation.position, samples_[end])
                                     : edge_distance(observation.position, samples_[verified], samples_[end]);
  if (error > corridor_) return reject("The independent pose left the next confirmed path edge.");

  confirmed_ = verified;
  previous_ = observation;
  return true;
}

bool Progress::complete() const {
  return failure_.empty() && confirmed_ == samples_.size() - 1;
}

std::string_view Progress::failure() const {
  return failure_;
}

}  // namespace openmower_mission
