# Contributing to `autonomous_drone_ws`

We follow industrial ROS 2 C++ engineering standards modeled after **Nav2** and **Autoware**.

---

## 1. Repository Layout & Naming Rules

- Place every new package under its REP-144 category directory in `src/`:
  `interfaces/`, `common/`, `perception/`, `navigation/`, `planning/`, `control/`, `hardware/`, `bringup/`, `tests/`.
- Keep pure algorithmic logic free of `rclcpp::Node` boilerplate:
  - Headers in `include/<pkg_name>/*.hpp`
  - Pure C++ implementations in `src/core/*.cpp` or `src/plugins/*.cpp`
  - Thin ROS 2 component / lifecycle wrappers in `src/nodes/*.cpp` + 10-line `*_main.cpp`
- File target size: **80–200 lines** per `.cpp`/`.hpp` module.
- Trailing underscores (`member_`) on private class members; `PascalCase` classes/structs; `camelCase` or `snake_case` matching the package interface.

---

## 2. How to Add a New Vision Detector Plugin (`IDetector`)

1. Subclass `vision_pkg::IDetector` (`include/vision_pkg/detector_interface.hpp`) in `src/perception/vision_pkg/src/plugins/my_detector.cpp`.
2. Export it with `PLUGINLIB_EXPORT_CLASS(vision_pkg::MyDetector, vision_pkg::IDetector)`.
3. Register the class in `src/perception/vision_pkg/plugins.xml` and add its `.cpp` to `CMakeLists.txt`.
4. Point `detector_plugin` in your YAML config (e.g. `config/detector_pi4b.yaml`) to `vision_pkg::MyDetector` — zero changes to `DetectorNode` required!

---

## 3. How to Add a New Global Planner Plugin (`IGlobalPlanner`)

1. Subclass `planning_pkg::IGlobalPlanner` (`include/planning_pkg/planner_interface.hpp`).
2. Export via `PLUGINLIB_EXPORT_CLASS(planning_pkg::MyPlanner, planning_pkg::IGlobalPlanner)` and register in `src/planning/planning_pkg/plugins.xml`.
3. Set `planner_plugin` in `config/planner.yaml`.

---

## 4. Verification Checklist Before Committing

```bash
source /opt/ros/lyrical/setup.bash
colcon build --symlink-install --cmake-args -Wall -Wextra -Wpedantic
source install/setup.bash
colcon test --event-handlers console_direct+
colcon test-result --all --verbose
python3 run_full_sim_test.py
```

- All unit tests (`ament_cmake_gtest`) and `ament_lint_auto` checks must pass.
- Compiler warnings must be clean under `-Wall -Wextra -Wpedantic`.
- Update `ARCHITECTURE.md` / `TEACHING_GUIDE.md` / `docs/adr/` whenever pipeline behavior changes.
