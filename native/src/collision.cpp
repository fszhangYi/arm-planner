#include "arm_native/collision.hpp"
#include "arm_native/robot.hpp"
#include <algorithm>
#include <cmath>
#include <unordered_map>

namespace arm_native {
namespace {

bool aabb_overlap(const Vec3& ca, const Vec3& ha, const Vec3& cb, const Vec3& hb) {
  return std::abs(ca.x - cb.x) <= (ha.x + hb.x) && std::abs(ca.y - cb.y) <= (ha.y + hb.y) &&
         std::abs(ca.z - cb.z) <= (ha.z + hb.z);
}

Vec3 capsule_center(const Vec3& p0, const Vec3& p1) {
  return {(p0.x + p1.x) * 0.5, (p0.y + p1.y) * 0.5, (p0.z + p1.z) * 0.5};
}

void capsule_outer_aabb(const Vec3& p0, const Vec3& p1, double radius, Vec3& c, Vec3& h) {
  const double lo_x = std::min(p0.x, p1.x) - radius;
  const double lo_y = std::min(p0.y, p1.y) - radius;
  const double lo_z = std::min(p0.z, p1.z) - radius;
  const double hi_x = std::max(p0.x, p1.x) + radius;
  const double hi_y = std::max(p0.y, p1.y) + radius;
  const double hi_z = std::max(p0.z, p1.z) + radius;
  c = {(lo_x + hi_x) * 0.5, (lo_y + hi_y) * 0.5, (lo_z + hi_z) * 0.5};
  h = {(hi_x - lo_x) * 0.5, (hi_y - lo_y) * 0.5, (hi_z - lo_z) * 0.5};
}

bool segment_intersects_aabb(const Vec3& p0, const Vec3& p1, const Vec3& c, const Vec3& half) {
  const Vec3 mn{c.x - half.x, c.y - half.y, c.z - half.z};
  const Vec3 mx{c.x + half.x, c.y + half.y, c.z + half.z};
  double t_enter = 0.0, t_exit = 1.0;
  const double d[3] = {p1.x - p0.x, p1.y - p0.y, p1.z - p0.z};
  const double o[3] = {p0.x, p0.y, p0.z};
  const double bmin[3] = {mn.x, mn.y, mn.z};
  const double bmax[3] = {mx.x, mx.y, mx.z};
  for (int i = 0; i < 3; ++i) {
    if (std::abs(d[i]) < 1e-12) {
      if (o[i] < bmin[i] || o[i] > bmax[i]) return false;
      continue;
    }
    double inv = 1.0 / d[i];
    double t0 = (bmin[i] - o[i]) * inv;
    double t1 = (bmax[i] - o[i]) * inv;
    if (t0 > t1) std::swap(t0, t1);
    t_enter = std::max(t_enter, t0);
    t_exit = std::min(t_exit, t1);
    if (t_enter > t_exit) return false;
  }
  return true;
}

double point_aabb_dist2(const Vec3& p, const Vec3& c, const Vec3& half) {
  const double dx = std::max(std::abs(p.x - c.x) - half.x, 0.0);
  const double dy = std::max(std::abs(p.y - c.y) - half.y, 0.0);
  const double dz = std::max(std::abs(p.z - c.z) - half.z, 0.0);
  return dx * dx + dy * dy + dz * dz;
}

double segment_aabb_dist2(const Vec3& p0, const Vec3& p1, const Vec3& c, const Vec3& size) {
  const Vec3 half{size.x * 0.5, size.y * 0.5, size.z * 0.5};
  if (segment_intersects_aabb(p0, p1, c, half)) return 0.0;
  const Vec3 delta = p1 - p0;
  auto f = [&](double t) {
    Vec3 p{p0.x + t * delta.x, p0.y + t * delta.y, p0.z + t * delta.z};
    return point_aabb_dist2(p, c, half);
  };
  double lo = 0.0, hi = 1.0;
  for (int i = 0; i < 40; ++i) {
    double m1 = lo + (hi - lo) / 3.0;
    double m2 = hi - (hi - lo) / 3.0;
    if (f(m1) < f(m2))
      hi = m2;
    else
      lo = m1;
  }
  return f(0.5 * (lo + hi));
}

bool capsule_hits_obstacle(const Vec3& p0, const Vec3& p1, double radius, const Obstacle& obs) {
  Vec3 cap_c, cap_h;
  capsule_outer_aabb(p0, p1, radius, cap_c, cap_h);
  if (obs.type == 1) {
    const double orad = obs.size.x;
    if (!aabb_overlap(cap_c, cap_h, obs.center, {orad, orad, orad})) return false;
    const Vec3 v = p1 - p0;
    const double L2 = v.norm2();
    double d;
    if (L2 < 1e-12) {
      d = (obs.center - p0).norm();
    } else {
      double t = (obs.center - p0).dot(v) / L2;
      t = std::max(0.0, std::min(1.0, t));
      Vec3 closest{p0.x + t * v.x, p0.y + t * v.y, p0.z + t * v.z};
      d = (obs.center - closest).norm();
    }
    return d < (orad + radius);
  }
  // aabb
  const Vec3 box_half{obs.size.x * 0.5, obs.size.y * 0.5, obs.size.z * 0.5};
  if (!aabb_overlap(cap_c, cap_h, obs.center, box_half)) return false;
  return segment_aabb_dist2(p0, p1, obs.center, obs.size) < (radius * radius);
}

bool intervals_overlap(double a0, double a1, double b0, double b1) {
  return !(a1 < b0 || b1 < a0);
}

bool obb_hits_aabb(const Vec3& center, const Mat4& axes_T, const Vec3& half, const Vec3& box_c,
                   const Vec3& box_size) {
  // axes from tool transform columns of R
  Vec3 ax[3] = {{axes_T.m[0], axes_T.m[4], axes_T.m[8]},
                {axes_T.m[1], axes_T.m[5], axes_T.m[9]},
                {axes_T.m[2], axes_T.m[6], axes_T.m[10]}};
  const Vec3 box_half{box_size.x * 0.5, box_size.y * 0.5, box_size.z * 0.5};
  // broadphase
  Vec3 world_half{
      std::abs(ax[0].x) * half.x + std::abs(ax[1].x) * half.y + std::abs(ax[2].x) * half.z,
      std::abs(ax[0].y) * half.x + std::abs(ax[1].y) * half.y + std::abs(ax[2].y) * half.z,
      std::abs(ax[0].z) * half.x + std::abs(ax[1].z) * half.y + std::abs(ax[2].z) * half.z};
  if (!aabb_overlap(center, world_half, box_c, box_half)) return false;

  auto project = [](const Vec3& axis, const Vec3& c, const Vec3 a[3], const Vec3& h) {
    return std::abs(axis.dot(a[0])) * h.x + std::abs(axis.dot(a[1])) * h.y +
           std::abs(axis.dot(a[2])) * h.z;
  };
  Vec3 b_ax[3] = {{1, 0, 0}, {0, 1, 0}, {0, 0, 1}};
  const Vec3 d = box_c - center;
  for (int i = 0; i < 3; ++i) {
    double ra = half.x * (i == 0) + half.y * (i == 1) + half.z * (i == 2);
    // better: project onto ax[i]
    ra = project(ax[i], center, ax, half);
    double rb = project(ax[i], box_c, b_ax, box_half);
    if (std::abs(d.dot(ax[i])) > ra + rb) return false;
  }
  for (int i = 0; i < 3; ++i) {
    double ra = project(b_ax[i], center, ax, half);
    double rb = box_half.x * (i == 0) + box_half.y * (i == 1) + box_half.z * (i == 2);
    if (std::abs(d.dot(b_ax[i])) > ra + rb) return false;
  }
  for (int i = 0; i < 3; ++i) {
    for (int j = 0; j < 3; ++j) {
      Vec3 axis{ax[i].y * b_ax[j].z - ax[i].z * b_ax[j].y,
                ax[i].z * b_ax[j].x - ax[i].x * b_ax[j].z,
                ax[i].x * b_ax[j].y - ax[i].y * b_ax[j].x};
      const double n2 = axis.norm2();
      if (n2 < 1e-12) continue;
      const double inv = 1.0 / std::sqrt(n2);
      axis = axis * inv;
      double ra = project(axis, center, ax, half);
      double rb = project(axis, box_c, b_ax, box_half);
      if (std::abs(d.dot(axis)) > ra + rb) return false;
    }
  }
  return true;
}

bool tool_hits(const RobotModel& robot, const std::vector<Mat4>& frames,
               const std::vector<Obstacle>& obstacles) {
  if (!robot.tool.enabled || frames.empty()) return false;
  Mat4 T_ee = frames.back();
  Mat4 T_tool = mul(T_ee, T_from_pose(robot.tool.pose_xyz, robot.tool.pose_rpy));
  Vec3 center = T_tool.translation();
  Vec3 half = robot.tool.size;
  if (robot.tool.type == 0) {
    half = {std::abs(half.x) * 0.5, std::abs(half.y) * 0.5, std::abs(half.z) * 0.5};
  } else {
    const double r = robot.tool.radius;
    half = {r, r, r};
  }
  half = {std::max(half.x, 1e-4), std::max(half.y, 1e-4), std::max(half.z, 1e-4)};
  for (const auto& obs : obstacles) {
    if (!obs.enabled) continue;
    if (obs.type == 1) {
      const double orad = obs.size.x;
      // sphere vs OBB: local clamp
      Mat4 Rinv = Mat4::identity();
      // R^T from T_tool
      Rinv.m[0] = T_tool.m[0];
      Rinv.m[1] = T_tool.m[4];
      Rinv.m[2] = T_tool.m[8];
      Rinv.m[4] = T_tool.m[1];
      Rinv.m[5] = T_tool.m[5];
      Rinv.m[6] = T_tool.m[9];
      Rinv.m[8] = T_tool.m[2];
      Rinv.m[9] = T_tool.m[6];
      Rinv.m[10] = T_tool.m[10];
      Vec3 d = obs.center - center;
      Vec3 local{Rinv.m[0] * d.x + Rinv.m[1] * d.y + Rinv.m[2] * d.z,
                 Rinv.m[4] * d.x + Rinv.m[5] * d.y + Rinv.m[6] * d.z,
                 Rinv.m[8] * d.x + Rinv.m[9] * d.y + Rinv.m[10] * d.z};
      Vec3 clamped{std::max(-half.x, std::min(half.x, local.x)),
                   std::max(-half.y, std::min(half.y, local.y)),
                   std::max(-half.z, std::min(half.z, local.z))};
      Vec3 delta = local - clamped;
      if (delta.norm2() < orad * orad) return true;
    } else {
      if (obb_hits_aabb(center, T_tool, half, obs.center, obs.size)) return true;
    }
  }
  return false;
}

}  // namespace

std::string CollisionWorld::invalid_reason(const std::vector<double>& q) const {
  if (!in_limits(robot, q)) return "joint_limit";
  const auto frames = fk(robot, q);
  const double r = robot.link_radius;
  for (size_t i = 1; i < frames.size(); ++i) {
    const Vec3 p0 = frames[i - 1].translation();
    const Vec3 p1 = frames[i].translation();
    for (const auto& obs : obstacles) {
      if (!obs.enabled) continue;
      if (capsule_hits_obstacle(p0, p1, r, obs)) return "link_obstacle";
    }
  }
  if (tool_hits(robot, frames, obstacles)) return "tool_obstacle";
  return {};
}

bool CollisionWorld::is_state_valid(const std::vector<double>& q) const {
  return invalid_reason(q).empty();
}

bool CollisionWorld::is_segment_valid(const std::vector<double>& a, const std::vector<double>& b,
                                      double resolution) const {
  if (a.size() != b.size()) return false;
  double dist2 = 0.0;
  for (size_t i = 0; i < a.size(); ++i) {
    const double d = a[i] - b[i];
    dist2 += d * d;
  }
  const double dist = std::sqrt(dist2);
  if (dist < 1e-12) return is_state_valid(a);
  const double step = std::max(resolution, 1e-6);
  const int n = std::max(1, static_cast<int>(std::ceil(dist / step)));
  if (!is_state_valid(a) || !is_state_valid(b)) return false;
  if (n <= 1) return true;

  std::vector<int> order;
  std::unordered_map<int, char> seen;
  seen[0] = 1;
  seen[n] = 1;
  std::vector<std::pair<int, int>> stack;
  stack.push_back({0, n});
  while (!stack.empty()) {
    auto [lo, hi] = stack.back();
    stack.pop_back();
    if (hi - lo <= 1) continue;
    const int mid = (lo + hi) / 2;
    if (!seen.count(mid)) {
      seen[mid] = 1;
      order.push_back(mid);
    }
    stack.push_back({mid, hi});
    stack.push_back({lo, mid});
  }
  std::vector<double> q(a.size());
  for (int i : order) {
    const double t = static_cast<double>(i) / static_cast<double>(n);
    for (size_t k = 0; k < a.size(); ++k) q[k] = (1.0 - t) * a[k] + t * b[k];
    if (!is_state_valid(q)) return false;
  }
  return true;
}

}  // namespace arm_native
