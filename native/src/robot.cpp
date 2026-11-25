#include "arm_native/robot.hpp"
#include <cmath>
#include <stdexcept>

namespace arm_native {

Mat4 rotx(double a) {
  const double c = std::cos(a), s = std::sin(a);
  Mat4 t = Mat4::identity();
  t.m[5] = c;
  t.m[6] = -s;
  t.m[9] = s;
  t.m[10] = c;
  return t;
}

Mat4 rotz(double a) {
  const double c = std::cos(a), s = std::sin(a);
  Mat4 t = Mat4::identity();
  t.m[0] = c;
  t.m[1] = -s;
  t.m[4] = s;
  t.m[5] = c;
  return t;
}

Mat4 transl(double x, double y, double z) {
  Mat4 t = Mat4::identity();
  t.m[3] = x;
  t.m[7] = y;
  t.m[11] = z;
  return t;
}

Mat4 T_from_pose(const Vec3& xyz, const Vec3& rpy) {
  // ZYX intrinsic ≈ R = Rz(yaw) * Ry(pitch) * Rx(roll)
  const double cr = std::cos(rpy.x), sr = std::sin(rpy.x);
  const double cp = std::cos(rpy.y), sp = std::sin(rpy.y);
  const double cy = std::cos(rpy.z), sy = std::sin(rpy.z);
  Mat4 t = Mat4::identity();
  t.m[0] = cy * cp;
  t.m[1] = cy * sp * sr - sy * cr;
  t.m[2] = cy * sp * cr + sy * sr;
  t.m[4] = sy * cp;
  t.m[5] = sy * sp * sr + cy * cr;
  t.m[6] = sy * sp * cr - cy * sr;
  t.m[8] = -sp;
  t.m[9] = cp * sr;
  t.m[10] = cp * cr;
  t.m[3] = xyz.x;
  t.m[7] = xyz.y;
  t.m[11] = xyz.z;
  return t;
}

static Mat4 dh_standard(double alpha, double a, double d, double theta) {
  return mul(mul(mul(rotz(theta), transl(0, 0, d)), transl(a, 0, 0)), rotx(alpha));
}

std::vector<Mat4> fk(const RobotModel& robot, const std::vector<double>& q) {
  if (static_cast<int>(q.size()) != robot.dof) {
    throw std::runtime_error("q length != dof");
  }
  std::vector<Mat4> frames;
  frames.reserve(robot.dof + 1);
  frames.push_back(Mat4::identity());
  Mat4 t = Mat4::identity();
  if (robot.convention == 1) {
    for (int i = 0; i < robot.dof; ++i) {
      const auto& row = robot.dh[static_cast<size_t>(i)];
      const double theta = q[static_cast<size_t>(i)] + row.theta_offset;
      Mat4 ti = mul(mul(rotx(row.alpha), transl(row.a, 0, row.d)), rotz(theta));
      t = mul(t, ti);
      frames.push_back(t);
    }
  } else {
    for (int i = 0; i < robot.dof; ++i) {
      const auto& row = robot.dh[static_cast<size_t>(i)];
      const double theta = q[static_cast<size_t>(i)] + row.theta_offset;
      Mat4 ti = dh_standard(row.alpha, row.a, row.d, theta);
      t = mul(t, ti);
      frames.push_back(t);
    }
  }
  return frames;
}

bool in_limits(const RobotModel& robot, const std::vector<double>& q) {
  if (static_cast<int>(q.size()) != robot.dof) return false;
  for (int i = 0; i < robot.dof; ++i) {
    const double qi = q[static_cast<size_t>(i)];
    if (qi < robot.q_min[static_cast<size_t>(i)] - 1e-9 ||
        qi > robot.q_max[static_cast<size_t>(i)] + 1e-9) {
      return false;
    }
  }
  return true;
}

}  // namespace arm_native
