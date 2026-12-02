#include "social_nav_baselines/orca.hpp"

#include <algorithm>
#include <cmath>

namespace social_nav_baselines
{
namespace
{
constexpr double kEps = 1e-5;

// Optimise on line `line_no`, subject to the lines before it (RVO2 linearProgram1).
bool linearProgram1(
  const std::vector<Line> & lines, std::size_t line_no, double radius, const Vec2 & opt,
  bool direction_opt, Vec2 & result)
{
  const Line & line = lines[line_no];
  const double dot_product = dot(line.point, line.direction);
  const double discriminant = dot_product * dot_product + radius * radius - absSq(line.point);
  if (discriminant < 0.0) {
    return false;   // the speed circle misses the line entirely
  }
  const double sqrt_disc = std::sqrt(discriminant);
  double t_left = -dot_product - sqrt_disc;
  double t_right = -dot_product + sqrt_disc;
  for (std::size_t i = 0; i < line_no; ++i) {
    const double denominator = det(line.direction, lines[i].direction);
    const double numerator = det(lines[i].direction, line.point - lines[i].point);
    if (std::abs(denominator) <= kEps) {
      if (numerator < 0.0) {
        return false;   // parallel and on the wrong side
      }
      continue;
    }
    const double t = numerator / denominator;
    if (denominator >= 0.0) {
      t_right = std::min(t_right, t);
    } else {
      t_left = std::max(t_left, t);
    }
    if (t_left > t_right) {
      return false;
    }
  }
  if (direction_opt) {
    result = line.point + line.direction * (dot(opt, line.direction) > 0.0 ? t_right : t_left);
  } else {
    const double t = std::clamp(dot(line.direction, opt - line.point), t_left, t_right);
    result = line.point + line.direction * t;
  }
  return true;
}

// Returns lines.size() on success, otherwise the index of the line that made it fail.
std::size_t linearProgram2(
  const std::vector<Line> & lines, double radius, const Vec2 & opt, bool direction_opt, Vec2 & result)
{
  if (direction_opt) {
    result = opt * radius;   // opt is a unit vector
  } else if (absSq(opt) > radius * radius) {
    result = normalize(opt) * radius;
  } else {
    result = opt;
  }
  for (std::size_t i = 0; i < lines.size(); ++i) {
    if (det(lines[i].direction, lines[i].point - result) > 0.0) {
      const Vec2 previous = result;
      if (!linearProgram1(lines, i, radius, opt, direction_opt, result)) {
        result = previous;
        return i;
      }
    }
  }
  return lines.size();
}

// Infeasible case: minimise the largest violation (RVO2 linearProgram3, no static obstacles).
void linearProgram3(const std::vector<Line> & lines, std::size_t begin, double radius, Vec2 & result)
{
  double distance = 0.0;
  for (std::size_t i = begin; i < lines.size(); ++i) {
    if (det(lines[i].direction, lines[i].point - result) <= distance) {
      continue;
    }
    std::vector<Line> projected;
    for (std::size_t j = 0; j < i; ++j) {
      Line line;
      const double determinant = det(lines[i].direction, lines[j].direction);
      if (std::abs(determinant) <= kEps) {
        if (dot(lines[i].direction, lines[j].direction) > 0.0) {
          continue;   // same direction
        }
        line.point = (lines[i].point + lines[j].point) * 0.5;
      } else {
        line.point = lines[i].point + lines[i].direction *
          (det(lines[j].direction, lines[i].point - lines[j].point) / determinant);
      }
      line.direction = normalize(lines[j].direction - lines[i].direction);
      projected.push_back(line);
    }
    const Vec2 previous = result;
    if (linearProgram2(projected, radius, Vec2{-lines[i].direction.y, lines[i].direction.x}, true,
      result) < projected.size())
    {
      result = previous;   // numerical failure: keep the previous solution
    }
    distance = det(lines[i].direction, lines[i].point - result);
  }
}
}  // namespace

double dot(const Vec2 & a, const Vec2 & b) {return a.x * b.x + a.y * b.y;}
double det(const Vec2 & a, const Vec2 & b) {return a.x * b.y - a.y * b.x;}
double absSq(const Vec2 & a) {return dot(a, a);}
Vec2 normalize(const Vec2 & a)
{
  const double n = std::sqrt(absSq(a));
  return n > 0.0 ? a * (1.0 / n) : Vec2{};
}

Line orcaLine(const Vec2 & position, const Vec2 & velocity, const Neighbour & other, const OrcaParams & p)
{
  const Vec2 rel_pos = other.position - position;
  const Vec2 rel_vel = velocity - other.velocity;
  const double dist_sq = absSq(rel_pos);
  const double radius = p.robot_radius + other.radius;
  const double radius_sq = radius * radius;
  Line line;
  Vec2 u;
  if (dist_sq > radius_sq) {
    const double inv_horizon = 1.0 / p.time_horizon;
    const Vec2 w = rel_vel - rel_pos * inv_horizon;   // from the cut-off circle centre
    const double w_len_sq = absSq(w);
    const double dot1 = dot(w, rel_pos);
    if (dot1 < 0.0 && dot1 * dot1 > radius_sq * w_len_sq) {
      // Closest boundary point is on the cut-off circle.
      const double w_len = std::sqrt(w_len_sq);
      const Vec2 unit_w = w * (1.0 / w_len);
      line.direction = {unit_w.y, -unit_w.x};
      u = unit_w * (radius * inv_horizon - w_len);
    } else {
      // Closest boundary point is on one of the legs of the velocity-obstacle cone.
      const double leg = std::sqrt(dist_sq - radius_sq);
      if (det(rel_pos, w) > 0.0) {
        line.direction = Vec2{rel_pos.x * leg - rel_pos.y * radius, rel_pos.x * radius + rel_pos.y * leg} *
          (1.0 / dist_sq);
      } else {
        line.direction = -(Vec2{rel_pos.x * leg + rel_pos.y * radius, -rel_pos.x * radius + rel_pos.y * leg} *
          (1.0 / dist_sq));
      }
      u = line.direction * dot(rel_vel, line.direction) - rel_vel;
    }
  } else {
    // Already overlapping: separate within one time step.
    const double inv_step = 1.0 / p.time_step;
    const Vec2 w = rel_vel - rel_pos * inv_step;
    const double w_len = std::sqrt(absSq(w));
    const Vec2 unit_w = w_len > 0.0 ? w * (1.0 / w_len) : Vec2{1.0, 0.0};
    line.direction = {unit_w.y, -unit_w.x};
    u = unit_w * (radius * inv_step - w_len);
  }
  line.point = velocity + u * p.responsibility;
  return line;
}

Vec2 solve(const std::vector<Line> & lines, const Vec2 & preferred, double max_speed)
{
  Vec2 result;
  const std::size_t failed = linearProgram2(lines, max_speed, preferred, false, result);
  if (failed < lines.size()) {
    linearProgram3(lines, failed, max_speed, result);
  }
  return result;
}

}  // namespace social_nav_baselines
