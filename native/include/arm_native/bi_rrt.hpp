#pragma once
#include "arm_native/collision.hpp"
#include "arm_native/types.hpp"
#include <atomic>
#include <vector>

namespace arm_native {

PlanResult plan_bi_rrt(const CollisionWorld& world, const std::vector<double>& start,
                       const std::vector<double>& goal, const PlanParams& params,
                       std::atomic_bool* cancel);

}  // namespace arm_native
