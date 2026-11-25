#pragma once
#include <array>
#include <cmath>
#include <cstdint>
#include <string>
#include <vector>

namespace arm_native {

constexpr int kMaxDof = 12;

struct Vec3 {
  double x{0}, y{0}, z{0};
  Vec3() = default;
  Vec3(double x_, double y_, double z_) : x(x_), y(y_), z(z_) {}
  Vec3 operator+(const Vec3& o) const { return {x + o.x, y + o.y, z + o.z}; }
  Vec3 operator-(const Vec3& o) const { return {x - o.x, y - o.y, z - o.z}; }
  Vec3 operator*(double s) const { return {x * s, y * s, z * s}; }
  double dot(const Vec3& o) const { return x * o.x + y * o.y + z * o.z; }
  double norm2() const { return dot(*this); }
  double norm() const { return std::sqrt(norm2()); }
};

struct Mat4 {
  double m[16]{};
  static Mat4 identity() {
    Mat4 t;
    t.m[0] = t.m[5] = t.m[10] = t.m[15] = 1.0;
    return t;
  }
  Vec3 translation() const { return {m[3], m[7], m[11]}; }
};

inline Mat4 mul(const Mat4& a, const Mat4& b) {
  Mat4 c;
  for (int r = 0; r < 4; ++r) {
    for (int col = 0; col < 4; ++col) {
      c.m[r * 4 + col] = a.m[r * 4 + 0] * b.m[0 * 4 + col] + a.m[r * 4 + 1] * b.m[1 * 4 + col] +
                         a.m[r * 4 + 2] * b.m[2 * 4 + col] + a.m[r * 4 + 3] * b.m[3 * 4 + col];
    }
  }
  return c;
}

struct DhRow {
  double alpha{0}, a{0}, d{0}, theta_offset{0};
};

struct Obstacle {
  int type{0};  // 0=aabb, 1=sphere
  Vec3 center;
  Vec3 size;  // aabb full extents; sphere uses size.x as radius
  bool enabled{true};
};

struct ToolSpec {
  bool enabled{false};
  int type{0};  // 0=aabb, 1=sphere
  Vec3 pose_xyz;
  Vec3 pose_rpy;
  Vec3 size{0.05, 0.05, 0.05};
  double radius{0.05};
};

struct RobotModel {
  int dof{0};
  int convention{0};  // 0=standard DH, 1=mdh
  double link_radius{0.04};
  std::vector<double> q_min;
  std::vector<double> q_max;
  std::vector<DhRow> dh;
  ToolSpec tool;
};

struct PlanParams {
  int seed{0};
  int max_iterations{5000};
  double goal_tolerance{0.12};
  double step_size{0.18};
  double collision_resolution{0.08};
  double timeout_s{30.0};
  double goal_bias{0.25};
};

struct PlanResult {
  bool success{false};
  std::string message;
  int n_iterations{0};
  int n_nodes{0};
  double time_ms{0};
  std::vector<std::vector<double>> path;
};

}  // namespace arm_native
