#pragma once
#include "arm_native/types.hpp"
#include <vector>

namespace arm_native {

Mat4 rotx(double a);
Mat4 rotz(double a);
Mat4 transl(double x, double y, double z);
Mat4 T_from_pose(const Vec3& xyz, const Vec3& rpy);

std::vector<Mat4> fk(const RobotModel& robot, const std::vector<double>& q);
bool in_limits(const RobotModel& robot, const std::vector<double>& q);

}  // namespace arm_native
