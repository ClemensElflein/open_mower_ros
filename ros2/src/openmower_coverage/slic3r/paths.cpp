// SPDX-License-Identifier: AGPL-3.0-or-later
// Outline traversal and fill adapted from OpenMower’s Slic3r coverage planner (commit 99a9fdf).

#include <algorithm>
#include <cmath>
#include <iomanip>
#include <iostream>
#include <limits>
#include <memory>
#include <stdexcept>
#include <vector>

#include "ClipperUtils.hpp"
#include "ExPolygon.hpp"
#include "Fill/FillConcentric.hpp"
#include "Fill/FillRectilinear.hpp"
#include "Polyline.hpp"
#include "Surface.hpp"

namespace {
using namespace Slic3r;

struct Settings {
  unsigned int fill_type;
  double angle;
  double spacing;
  double outer_offset;
  int outline_count;
  int overlap_count;
  bool skip_area;
  bool skip_holes;
  bool skip_fill;
};

struct Loop {
  Polygon polygon;
  std::vector<Loop> children;
};

using Groups = std::vector<Polygons>;

/// Visit nested loops child first, starting a path group at each leaf.
void collect(const Loop &loop, bool reverse, Groups &groups) {
  if (loop.children.empty()) {
    groups.emplace_back();
  } else if (reverse) {
    for (auto child = loop.children.rbegin(); child != loop.children.rend(); ++child) {
      collect(*child, reverse, groups);
    }
  } else {
    for (const auto &child : loop.children) {
      collect(child, reverse, groups);
    }
  }
  groups.back().push_back(loop.polygon);
}

/// Move a loop into the first parent containing its starting vertex, if any.
bool move_to_parent(Loop &loop, std::vector<Loop> &parents) {
  for (auto &parent : parents) {
    if (parent.polygon.contains(loop.polygon.first_point())) {
      parent.children.push_back(std::move(loop));
      return true;
    }
  }
  return false;
}

/// Read and scale an input ring, removing duplicates and normalizing winding for holes.
Polygon read_ring(bool is_hole) {
  size_t count = 0;
  if (!(std::cin >> count) || count < 3 || count > 100'000) {
    throw std::invalid_argument("invalid vertex count");
  }
  Polygon polygon;
  for (size_t i = 0; i < count; ++i) {
    double x, y;
    if (!(std::cin >> x >> y) || !std::isfinite(x) || !std::isfinite(y) ||
        std::abs(x) > 10'000 || std::abs(y) > 10'000) {
      throw std::invalid_argument("polygon vertices exceed Slic3r's supported coordinate range");
    }
    polygon.points.emplace_back(scale_(x), scale_(y));
  }
  polygon.remove_duplicate_points();
  if (polygon.points.size() < 3) {
    throw std::invalid_argument("polygon collapses at Slic3r coordinate precision");
  }
  if (is_hole) {
    polygon.make_clockwise();
  } else {
    polygon.make_counter_clockwise();
  }
  return polygon;
}

struct PlannedPath {
  Polyline line;
  bool outline;
};
using PlannedPaths = std::vector<PlannedPath>;

/// Append separate cuts starting near the prior endpoint. Transit between loops belongs to the controller.
void add_group(const Polygons &group, bool obstacle, Point *last_point, PlannedPaths &paths) {
  for (const auto &polygon : group) {
    Polyline line = polygon.split_at_first_point();
    if (last_point != nullptr && line.points.size() > 2) {
      line = polygon.split_at_index(last_point->nearest_point_index(polygon));
    }
    if (obstacle) {
      line.reverse();
    }
    if (line.points.size() > 1) {
      if (last_point != nullptr) {
        *last_point = line.points.back();
      }
      paths.push_back({std::move(line), true});
    }
  }
}

/// Generate nested boundary passes, order obstacle loops and fill the remaining interior.
void plan(const ExPolygon &area, const Settings &settings, PlannedPaths &paths) {
  Polygons last = area;
  Polygons inner = last;
  const int count = settings.outline_count;
  std::vector<std::vector<Loop>> contours(count), holes(count);
  for (int depth = 0; depth < count; ++depth) {
    last = offset(last, -scale_(depth == 0 ? settings.outer_offset : settings.spacing));
    if (last.empty()) {
      break;
    }
    if (depth < count - settings.overlap_count) {
      inner = last;
    }
    for (const auto &polygon : last) {
      auto &destination = polygon.is_counter_clockwise() ? contours : holes;
      destination[depth].push_back({polygon, {}});
    }
  }

  for (int depth = 0; depth < count; ++depth) {
    auto &loops = holes[depth];
    loops.erase(std::remove_if(loops.begin(), loops.end(), [&](Loop &loop) {
      for (int parent = depth + 1; parent < count; ++parent) {
        if (move_to_parent(loop, holes[parent])) {
          return true;
        }
      }
      return false;
    }), loops.end());
  }
  for (int depth = count - 1; depth > 0; --depth) {
    auto &loops = contours[depth];
    loops.erase(std::remove_if(loops.begin(), loops.end(), [&](Loop &loop) {
      for (int parent = depth - 1; parent >= 0; --parent) {
        if (move_to_parent(loop, contours[parent])) {
          return true;
        }
      }
      return false;
    }), loops.end());
  }

  Point last_point = area.contour.first_point();
  if (!settings.skip_area && count > 0) {
    Groups groups;
    for (auto contour = contours.front().rbegin(); contour != contours.front().rend(); ++contour) {
      collect(*contour, true, groups);
    }
    for (const auto &group : groups) {
      add_group(group, false, &last_point, paths);
    }
  }
  if (!settings.skip_holes && count > 0) {
    Groups groups;
    for (const auto &depth : holes) {
      for (const auto &hole : depth) {
        collect(hole, false, groups);
      }
    }
    // Visit the nearest remaining obstacle first and then move inward.
    while (!groups.empty()) {
      auto nearest = std::min_element(groups.begin(), groups.end(), [&](const Polygons &a, const Polygons &b) {
        return (a.back().first_point() - last_point).distance_to(Point(0, 0)) <
               (b.back().first_point() - last_point).distance_to(Point(0, 0));
      });
      std::reverse(nearest->begin(), nearest->end());
      add_group(*nearest, true, &last_point, paths);
      groups.erase(nearest);
    }
  }
  if (settings.skip_fill) {
    return;
  }
  for (const auto &polygon : union_ex(inner)) {
    const Surface surface(SurfaceType::stBottom, polygon);
    std::unique_ptr<Fill> fill;
    if (settings.fill_type == 0) {
      fill = std::make_unique<FillRectilinear>();
    } else {
      fill = std::make_unique<FillConcentric>();
    }
    fill->angle = settings.angle;
    fill->z = scale_(1.0);
    fill->endpoints_overlap = 0;
    fill->density = 1.0;
    fill->dont_connect = true;
    fill->dont_adjust = true;
    fill->min_spacing = settings.spacing;
    fill->complete = false;
    fill->link_max_length = 0;
    for (auto &line : fill->fill_surface(surface)) {
      paths.push_back({std::move(line), false});
    }
  }
}
}  // namespace

/// Validate planner settings and island geometry, then write outline flags and unscaled XY paths.
int main() {
  try {
    Settings settings{};
    size_t islands = 0;
    if (!(std::cin >> settings.fill_type >> settings.angle >> settings.spacing >> settings.outer_offset >>
          settings.outline_count >> settings.overlap_count >> settings.skip_area >> settings.skip_holes >>
          settings.skip_fill >> islands) ||
        settings.fill_type > 1 || !std::isfinite(settings.angle) || !std::isfinite(settings.spacing) ||
        settings.spacing < 0.02 || settings.spacing > 10.0 || !std::isfinite(settings.outer_offset) ||
        settings.outer_offset < 0.0 || settings.outer_offset > 100.0 || settings.outline_count < 0 ||
        settings.outline_count > 255 || settings.overlap_count < 0 || settings.overlap_count > settings.outline_count ||
        islands > 10'000) {
      throw std::invalid_argument("invalid Slic3r options");
    }
    PlannedPaths paths;
    for (size_t i = 0; i < islands; ++i) {
      ExPolygon polygon(read_ring(false));
      size_t holes;
      if (!(std::cin >> holes) || holes > 10'000) {
        throw std::invalid_argument("invalid hole count");
      }
      for (size_t j = 0; j < holes; ++j) {
        polygon.holes.push_back(read_ring(true));
      }
      plan(polygon, settings, paths);
      if (paths.size() > 10'000) {
        throw std::invalid_argument("Slic3r segment limit exceeded");
      }
    }
    size_t samples = 0;
    for (const auto &path : paths) {
      samples += path.line.points.size();
      if (samples > 250'000) {
        throw std::invalid_argument("Slic3r sample limit exceeded");
      }
    }
    std::cout << std::setprecision(std::numeric_limits<double>::max_digits10);
    for (auto &path : paths) {
      path.line.remove_duplicate_points();
      if (path.line.points.size() < 2) {
        continue;
      }
      std::cout << path.outline << ' ' << path.line.points.size();
      for (const auto &point : path.line.points) {
        std::cout << ' ' << unscale(point.x) << ' ' << unscale(point.y);
      }
      std::cout << '\n';
    }
  } catch (const std::exception &error) {
    std::cerr << error.what() << '\n';
    return 1;
  }
}
