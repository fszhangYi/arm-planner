#include <pybind11/numpy.h>
#include <pybind11/pybind11.h>
#include <pybind11/stl.h>

#include "arm_native/bi_rrt.hpp"
#include "arm_native/collision.hpp"
#include "arm_native/robot.hpp"

#include <atomic>
#include <chrono>
#include <thread>

namespace py = pybind11;

namespace {

arm_native::RobotModel robot_from_dict(const py::dict& d) {
  arm_native::RobotModel r;
  r.dof = d["dof"].cast<int>();
  r.convention = d.contains("convention") ? (d["convention"].cast<std::string>() == "mdh" ? 1 : 0) : 0;
  r.link_radius = d.contains("link_radius") ? d["link_radius"].cast<double>() : 0.04;
  r.q_min = d["q_min"].cast<std::vector<double>>();
  r.q_max = d["q_max"].cast<std::vector<double>>();
  py::list rows = d["dh"];
  r.dh.reserve(rows.size());
  for (auto item : rows) {
    py::dict row = item.cast<py::dict>();
    arm_native::DhRow dr;
    dr.alpha = row["alpha"].cast<double>();
    dr.a = row["a"].cast<double>();
    dr.d = row["d"].cast<double>();
    dr.theta_offset = row.contains("theta_offset") ? row["theta_offset"].cast<double>() : 0.0;
    r.dh.push_back(dr);
  }
  if (d.contains("tool") && !d["tool"].is_none()) {
    py::dict t = d["tool"].cast<py::dict>();
    r.tool.enabled = t.contains("enabled") ? t["enabled"].cast<bool>() : false;
    std::string typ = t.contains("type") ? t["type"].cast<std::string>() : "aabb";
    r.tool.type = (typ == "sphere") ? 1 : 0;
    if (t.contains("pose")) {
      py::dict p = t["pose"].cast<py::dict>();
      auto xyz = p["xyz"].cast<std::vector<double>>();
      auto rpy = p["rpy"].cast<std::vector<double>>();
      r.tool.pose_xyz = {xyz[0], xyz[1], xyz[2]};
      r.tool.pose_rpy = {rpy[0], rpy[1], rpy[2]};
    }
    if (t.contains("size") && !t["size"].is_none()) {
      auto s = t["size"].cast<std::vector<double>>();
      r.tool.size = {s[0], s[1], s[2]};
    }
    if (t.contains("radius") && !t["radius"].is_none()) {
      r.tool.radius = t["radius"].cast<double>();
    }
  }
  return r;
}

std::vector<arm_native::Obstacle> obstacles_from_list(const py::list& lst) {
  std::vector<arm_native::Obstacle> out;
  for (auto item : lst) {
    py::dict d = item.cast<py::dict>();
    arm_native::Obstacle o;
    std::string typ = d.contains("type") ? d["type"].cast<std::string>() : "aabb";
    o.type = (typ == "sphere") ? 1 : 0;
    auto xyz = d["xyz"].cast<std::vector<double>>();
    o.center = {xyz[0], xyz[1], xyz[2]};
    if (o.type == 1) {
      double rad = d.contains("radius") ? d["radius"].cast<double>() : 0.05;
      o.size = {rad, rad, rad};
    } else {
      auto s = d["size"].cast<std::vector<double>>();
      o.size = {s[0], s[1], s[2]};
    }
    o.enabled = d.contains("enabled") ? d["enabled"].cast<bool>() : true;
    out.push_back(o);
  }
  return out;
}

class NativeEngine {
 public:
  void load(const py::dict& robot, const py::list& obstacles) {
    world_.set_robot(robot_from_dict(robot));
    world_.set_obstacles(obstacles_from_list(obstacles));
  }

  bool is_state_valid(const std::vector<double>& q) const { return world_.is_state_valid(q); }

  std::string invalid_reason(const std::vector<double>& q) const {
    return world_.invalid_reason(q);
  }

  bool is_segment_valid(const std::vector<double>& a, const std::vector<double>& b,
                        double resolution) const {
    return world_.is_segment_valid(a, b, resolution);
  }

  py::dict plan_bi_rrt(const std::vector<double>& start, const std::vector<double>& goal,
                       const py::dict& params) {
    arm_native::PlanParams p;
    if (params.contains("seed")) p.seed = params["seed"].cast<int>();
    if (params.contains("max_iterations")) p.max_iterations = params["max_iterations"].cast<int>();
    if (params.contains("goal_tolerance")) p.goal_tolerance = params["goal_tolerance"].cast<double>();
    if (params.contains("step_size")) p.step_size = params["step_size"].cast<double>();
    if (params.contains("collision_resolution"))
      p.collision_resolution = params["collision_resolution"].cast<double>();
    if (params.contains("timeout_s")) p.timeout_s = params["timeout_s"].cast<double>();
    if (params.contains("goal_bias")) p.goal_bias = params["goal_bias"].cast<double>();

    cancel_.store(false);
    arm_native::PlanResult r;
    {
      py::gil_scoped_release release;
      r = arm_native::plan_bi_rrt(world_, start, goal, p, &cancel_);
    }
    py::dict out;
    out["success"] = r.success;
    out["message"] = r.message;
    out["n_iterations"] = r.n_iterations;
    out["n_nodes"] = r.n_nodes;
    out["time_ms"] = r.time_ms;
    out["path"] = r.path;
    out["backend"] = "native";
    return out;
  }

  void request_cancel() { cancel_.store(true); }

  py::list fk_positions(const std::vector<double>& q) const {
    auto frames = arm_native::fk(world_.robot, q);
    py::list out;
    for (const auto& f : frames) {
      auto t = f.translation();
      out.append(py::make_tuple(t.x, t.y, t.z));
    }
    return out;
  }

 private:
  arm_native::CollisionWorld world_;
  std::atomic_bool cancel_{false};
};

void sleep_nogil(int ms) {
  py::gil_scoped_release release;
  std::this_thread::sleep_for(std::chrono::milliseconds(ms));
}

int parallel_sleep_demo(int workers, int ms) {
  // Wall-clock of N threads each sleeping ms; with GIL release should ~ ms not N*ms.
  const auto t0 = std::chrono::steady_clock::now();
  std::vector<std::thread> threads;
  threads.reserve(static_cast<size_t>(workers));
  for (int i = 0; i < workers; ++i) {
    threads.emplace_back([ms]() {
      std::this_thread::sleep_for(std::chrono::milliseconds(ms));
    });
  }
  for (auto& th : threads) th.join();
  return static_cast<int>(
      std::chrono::duration_cast<std::chrono::milliseconds>(std::chrono::steady_clock::now() - t0)
          .count());
}

}  // namespace

PYBIND11_MODULE(arm_planner_native, m) {
  m.doc() = "arm-planner native C++ backend (FK + L0 collision + Bi-RRT, GIL-releasing)";
  m.def("sleep_nogil", &sleep_nogil, py::arg("ms"),
        "Sleep while releasing the GIL (Phase A threading demo helper)");
  m.def("parallel_sleep_demo", &parallel_sleep_demo, py::arg("workers"), py::arg("ms"),
        "C++ threads sleep in parallel; returns wall ms");
  m.attr("available") = true;

  py::class_<NativeEngine>(m, "NativeEngine")
      .def(py::init<>())
      .def("load", &NativeEngine::load, py::arg("robot"), py::arg("obstacles"))
      .def("is_state_valid", &NativeEngine::is_state_valid)
      .def("invalid_reason", &NativeEngine::invalid_reason)
      .def("is_segment_valid", &NativeEngine::is_segment_valid)
      .def("plan_bi_rrt", &NativeEngine::plan_bi_rrt, py::arg("start"), py::arg("goal"),
           py::arg("params"))
      .def("request_cancel", &NativeEngine::request_cancel)
      .def("fk_positions", &NativeEngine::fk_positions);
}
