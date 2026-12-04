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
  auto l = line_end - line_start;
  auto v = point - line_start;

  auto t = v.dot(l) / l.squared_norm();
  auto t_bounded = slp::max(slp::min(t, 1.0), 0.0);

  auto i = line_start + l * t_bounded;
  return (i - point).squared_norm();
}

}  // namespace trajopt::detail
