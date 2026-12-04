// Copyright (c) TrajoptLib contributors

#pragma once

#include <sleipnir/autodiff/real.hpp>
#include <sleipnir/autodiff/translation2.hpp>

namespace trajopt::detail {

/// Returns the squared distance from a point to a line segment.
///
/// https://www.desmos.com/calculator/cqmc1tjtsv
///
/// @param line_start The start of the line segment.
/// @param line_end The end of the line segment.
/// @param point The point.
/// @return The squared distance from the point to the line segment.
inline slp::Real<double> line_point_squared_distance(
    const slp::Translation2<double>& line_start,
    const slp::Translation2<double>& line_end,
    const slp::Translation2<double>& point) {
  auto lerp = [](const auto& a, const auto& b, const auto& t) {
    return a + (b - a) * t;
  };

  auto clamp = [](const auto& value, const auto& low, const auto& high) {
    return slp::max(slp::min(value, high), low);
  };

  auto line = line_end - line_start;
  auto start_to_point = point - line_start;

  // Fraction along the line segment of the point's projection onto the line
  auto projection_fraction = start_to_point.dot(line) / line.squared_norm();
  auto bounded_fraction = clamp(projection_fraction, 0.0, 1.0);

  auto closest_point = lerp(line_start, line_end, bounded_fraction);
  return (closest_point - point).squared_norm();
}

}  // namespace trajopt::detail
