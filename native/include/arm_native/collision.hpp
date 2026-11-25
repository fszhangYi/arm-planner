#pragma once
#include "arm_native/types.hpp"
#include <string>
#include <vector>

namespace arm_native {

class CollisionWorld {
 public:
  RobotModel robot;
  std::vector<Obstacle> obstacles;

  void set_robot(RobotModel r) { robot = std::move(r); }
  void set_obstacles(std::vector<Obstacle> o) { obstacles = std::move(o); }

  // Returns empty if valid, else short reason (UTF-8 ascii-ish).
  std::string invalid_reason(const std::vector<double>& q) const;
  bool is_state_valid(const std::vector<double>& q) const;
  bool is_segment_valid(const std::vector<double>& a, const std::vector<double>& b,
                        double resolution) const;
};

}  // namespace arm_native
