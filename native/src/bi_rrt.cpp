#include "arm_native/bi_rrt.hpp"
#include "arm_native/nn_index.hpp"
#include <algorithm>
#include <chrono>
#include <cmath>
#include <random>
#include <utility>

namespace arm_native {
namespace {

std::vector<double> steer(const std::vector<double>& q_near, const std::vector<double>& target,
                          double step) {
  double dist2 = 0.0;
  for (size_t i = 0; i < q_near.size(); ++i) {
    const double d = target[i] - q_near[i];
    dist2 += d * d;
  }
  const double dist = std::sqrt(dist2);
  if (dist <= step || dist < 1e-12) return target;
  const double s = step / dist;
  std::vector<double> out(q_near.size());
  for (size_t i = 0; i < q_near.size(); ++i) out[i] = q_near[i] + s * (target[i] - q_near[i]);
  return out;
}

std::vector<double> clip(const std::vector<double>& q, const RobotModel& robot) {
  std::vector<double> out = q;
  for (size_t i = 0; i < out.size(); ++i) {
    out[i] = std::max(robot.q_min[i], std::min(robot.q_max[i], out[i]));
  }
  return out;
}

std::vector<double> sample_uniform(std::mt19937_64& rng, const RobotModel& robot) {
  std::vector<double> q(static_cast<size_t>(robot.dof));
  for (int i = 0; i < robot.dof; ++i) {
    std::uniform_real_distribution<double> dist(robot.q_min[static_cast<size_t>(i)],
                                                robot.q_max[static_cast<size_t>(i)]);
    q[static_cast<size_t>(i)] = dist(rng);
  }
  return q;
}

std::vector<std::vector<double>> reconstruct(const NearestIndex& tree, const std::vector<int>& parents,
                                             int idx) {
  std::vector<std::vector<double>> path;
  for (int i = idx; i >= 0; i = parents[static_cast<size_t>(i)]) {
    path.push_back(tree.get(i));
    if (parents[static_cast<size_t>(i)] < 0) break;
  }
  std::reverse(path.begin(), path.end());
  return path;
}

}  // namespace

PlanResult plan_bi_rrt(const CollisionWorld& world, const std::vector<double>& start,
                       const std::vector<double>& goal, const PlanParams& params,
                       std::atomic_bool* cancel) {
  using clock = std::chrono::steady_clock;
  const auto t0 = clock::now();
  PlanResult out;
  const auto& robot = world.robot;
  if (static_cast<int>(start.size()) != robot.dof || static_cast<int>(goal.size()) != robot.dof) {
    out.message = "dof_mismatch";
    return out;
  }
  if (!world.is_state_valid(start)) {
    out.message = "start_invalid";
    return out;
  }
  if (!world.is_state_valid(goal)) {
    out.message = "goal_invalid";
    return out;
  }

  const double reso = params.collision_resolution;
  if (world.is_segment_valid(start, goal, reso)) {
    out.success = true;
    out.message = "direct";
    out.path = {start, goal};
    out.n_nodes = 2;
    out.n_iterations = 0;
    out.time_ms = std::chrono::duration<double, std::milli>(clock::now() - t0).count();
    return out;
  }

  std::mt19937_64 rng(static_cast<uint64_t>(params.seed));
  std::uniform_real_distribution<double> uni(0.0, 1.0);

  NearestIndex tree_a(robot.dof), tree_b(robot.dof);
  std::vector<int> par_a{-1}, par_b{-1};
  tree_a.add(start);
  tree_b.add(goal);

  bool success = false;
  int meet_a = -1, meet_b = -1;
  int iterations = 0;

  auto extend = [&](NearestIndex& tree, std::vector<int>& parents,
                    const std::vector<double>& target) -> int {
    const int near_i = tree.nearest(target);
    auto q_near = tree.get(near_i);
    auto q_new = clip(steer(q_near, target, params.step_size), robot);
    if (!world.is_segment_valid(q_near, q_new, reso)) return -1;
    const int idx = tree.add(q_new);
    parents.push_back(near_i);
    return idx;
  };

  auto try_bridge = [&](NearestIndex& ta, std::vector<int>& /*pa*/, NearestIndex& tb,
                        std::vector<int>& pb, int ia) -> bool {
    const int jb = extend(tb, pb, ta.get(ia));
    if (jb >= 0 && world.is_segment_valid(ta.get(ia), tb.get(jb), reso)) {
      meet_a = ia;
      meet_b = jb;
      success = true;
      return true;
    }
    const int jb2 = tb.nearest(ta.get(ia));
    if (world.is_segment_valid(ta.get(ia), tb.get(jb2), reso)) {
      meet_a = ia;
      meet_b = jb2;
      success = true;
      return true;
    }
    return false;
  };

  for (iterations = 1; iterations <= params.max_iterations; ++iterations) {
    if (cancel && cancel->load()) {
      out.message = "cancelled";
      break;
    }
    if (params.timeout_s > 0) {
      const double ms = std::chrono::duration<double, std::milli>(clock::now() - t0).count();
      if (ms > params.timeout_s * 1000.0) {
        out.message = "timeout";
        break;
      }
    }

    std::vector<double> q_rand;
    if (uni(rng) < params.goal_bias) {
      auto tip = tree_a.get(tree_a.size() - 1);
      q_rand = tree_b.get(tree_b.nearest(tip));
    } else {
      q_rand = sample_uniform(rng, robot);
    }

    const int ia = extend(tree_a, par_a, q_rand);
    if (ia >= 0 && try_bridge(tree_a, par_a, tree_b, par_b, ia)) {
      // success with current labeling
    }

    std::swap(tree_a, tree_b);
    std::swap(par_a, par_b);
    if (success) {
      std::swap(meet_a, meet_b);
      break;
    }
  }

  out.n_iterations = iterations;
  out.n_nodes = tree_a.size() + tree_b.size();
  out.time_ms = std::chrono::duration<double, std::milli>(clock::now() - t0).count();
  if (!success) {
    if (out.message.empty()) out.message = "goal not reached";
    return out;
  }

  // After possible final swap, tree_a root may be goal — match Python reconstruction.
  NearestIndex *ta = &tree_a, *tb = &tree_b;
  std::vector<int> *pa = &par_a, *pb = &par_b;
  int ia = meet_a, ib = meet_b;
  auto root0 = tree_a.get(0);
  double d_start = 0.0;
  for (size_t i = 0; i < start.size(); ++i) {
    const double d = root0[i] - start[i];
    d_start += d * d;
  }
  if (d_start >= 1e-18) {
    ta = &tree_b;
    tb = &tree_a;
    pa = &par_b;
    pb = &par_a;
    ia = meet_b;
    ib = meet_a;
  }
  auto path_a = reconstruct(*ta, *pa, ia);
  auto path_b = reconstruct(*tb, *pb, ib);
  std::reverse(path_b.begin(), path_b.end());
  out.path = std::move(path_a);
  if (!path_b.empty()) {
    out.path.insert(out.path.end(), path_b.begin() + 1, path_b.end());
  }
  out.success = true;
  out.message = "ok";
  return out;
}

}  // namespace arm_native
