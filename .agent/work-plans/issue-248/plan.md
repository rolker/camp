# Plan: Port camp to ROS 2 Rolling and Qt 6

## Issue

https://github.com/rolker/camp/issues/248  (tracking issue, delivered in parts A to E, each a pull request to `rolling` saying `Part of #248`)

## Context

Part A (both-distro source fixes, Qt rosdep keys, CMake 3.28 and C++20 floors) is merged: pull request 255, `4fd89ca`, backport with the agent on the owner's Jazzy machine. This plan gives the full approach for **part B: the ROS API changes Rolling needs, each written so it also builds on Jazzy** (Jazzy: rclcpp 28.1, geometry2 0.36.23, message_filters 4.11.18, rqt 1.6.4, grid_map 2.2.2, the versions `ros/rosdistro` `jazzy/distribution.yaml` releases on 2026-12-03; Rolling: what is installed here). The list is taken from the tree at `4fd89ca`, not from the issue: the per-file syntax check of part A, re-run here, and the 24 `ament_target_dependencies` calls in `CMakeLists.txt`.

### Parts (overview)

| Part | Content | State |
|---|---|---|
| A | Both-distro source fixes, Qt rosdep keys, `cmake_minimum_required(3.28)`, C++20 | merged (#255); Jazzy backport with the Jazzy machine |
| B | This plan: `ament_target_dependencies` replaced (24 calls); the `tf2_ros` `.h` includes (19 lines); `tf2_ros` node-interfaces constructors (`CreateTimerROS` 3 sites, `TransformListener` 3 sites, `MessageFilter` 1); `message_filters::Subscriber::subscribe` QoS; `rclcpp::get_log_directory`; `rqt_gui_cpp/plugin.hpp` | this plan |
| C | Qt selection in CMake (follow `qt_gui_cpp` as marine_colormap does), versionless `Qt::` targets, per-major components, `retrieveData` guard (`map_item_mime_data`), `surveypatterndetails.cpp:28` Qt 5-only guard, `package.xml` format 3 and the missing entries (`qt_gui_cpp`, `rclcpp`, `tf2_ros`, `visualization_msgs`, ...), "Qt5" wording in the docs | after B |
| D | CI: `rolling` trigger and a Rolling job | |
| E | Operator test on Rolling (High-DPI, Wayland, saved window state, QList) | a person |

## Approach (part B)

One fix per commit, code only, in this order (commit 1 first: the new header in 6 includes the `.hpp` names). No `.agent/` file in these commits. Every guard is the smallest one that picks the right call; a guard is used only where no single form compiles on both.

| # | Commit | Site(s) | Before → after | Why valid on Jazzy too |
|---|---|---|---|---|
| 1 | Include the `tf2_ros` headers by their `.hpp` names | 19 lines in 14 files: `buffer.h` 12 (`camp/ros/{ros_common,ros_context,tf_dispatcher,topic_bridge}.h`, `camp/collision_monitor/collision_monitor_converter.h`, `camp_map/ros/{ros_common,transform_cache}.h`, `test/test_{collision_monitor_converter,grid_layer_visibility,layer_draw_class,topic_bridge,transform_cache}.cpp`), `transform_listener.h` 3 (both `ros_common.h`, `test_topic_bridge.cpp`), `create_timer_ros.h` 3 (both `node_thread.cpp`, `test_topic_bridge.cpp`), `message_filter.h` 1 (`tf_dispatcher.h`) | `tf2_ros/<name>.h` → `tf2_ros/<name>.hpp` | On Rolling the `.h` forms still exist but print `#warning ..._HEADER_DEPRECATION` (102 warnings over the 180 files). All four `.hpp` names first appear in geometry2 **0.36.13** (absent at 0.36.12, checked at the tags) and are in the release Jazzy ships now, **0.36.23** (`ros2-gbp/geometry2-release` tag `release/jazzy/tf2_ros/0.36.23-1`). So no guard: the commit raises camp's Jazzy floor to `tf2_ros` 0.36.13 (part A already needs `tf2` 0.36.7). Warnings only, not a build break; it is in B because the host's checkpoint put it here. |
| 2 | Link the ROS dependencies with `target_link_libraries` | `CMakeLists.txt`, 24 calls (executable 1, `rqt_helm_manager` 1, `camp_map_ros` 1, tests 21) | `ament_target_dependencies(T pkgs...)` → `target_link_libraries(T ...)`, plain signature as before, with `${<pkg>_TARGETS}` for message packages (geometry_msgs, nav_msgs, nav2_msgs, std_msgs, std_srvs, visualization_msgs, marine_ais_msgs, marine_interfaces, marine_nav_interfaces) and `<pkg>::<pkg>` for libraries (rclcpp, tf2, tf2_ros, tf2_geometry_msgs, message_filters, rqt_gui_cpp, marine_autonomy, marine_colormap, marine_nav_tasks, marine_tiled_raster_store). `grid_map_ros` exports no target on either distro (`ament_export_libraries` only, Rolling 2.5.0 and `jazzy` branch), so its 6 targets get `target_include_directories(T PUBLIC ${grid_map_ros_INCLUDE_DIRS})` and `${grid_map_ros_LIBRARIES}`, as s57_tools does. The comment above `camp_map_ros`'s link line (it names `ament_target_dependencies`) is reworded to stay true. | Rolling has no `ament_target_dependencies` (cause 1 of unh_marine_autonomy#415). The form is the tracking issue's and the ported repositories' (`marine_sidescan_mosaic`, `helm_manager`, `s57_layer`). Every target named exists on Jazzy: each library package exports it on its `jazzy` branch / Jazzy release (read: message_filters 4.11.18, rqt_gui_cpp, tf2_ros, tf2_geometry_msgs, marine_autonomy, marine_colormap, marine_nav_tasks, marine_tiled_raster_store), and the Jazzy function itself linked exactly `${pkg}_TARGETS` when set (read on ament_cmake `jazzy`), so the link set is the same except `tf2_ros::static_transform_broadcaster_node`, which camp does not use. A package not found would have stopped Jazzy's configure (the function checks `${pkg}_FOUND`), so today's Jazzy build proves every name is found where it is used. Dropped: the function's extra `PRIVATE` include of the targets' include directories in ament order (the targets carry them). |
| 3 | `crash_log_path`: Rolling's log-directory function | `src/camp/crash_log_path.cpp:8,22` | `#if __has_include("rclcpp/log_directory.hpp")`: include it and call `rclcpp::get_log_directory()`; `#else` the existing `rclcpp/logger.hpp` and `rclcpp::get_logging_directory()`. Both `.string()`, inside the existing `try`. | Rolling removed `get_logging_directory` and added `log_directory.hpp` (`std::filesystem::path`); Jazzy has no `log_directory.hpp`, so it keeps today's line. Considered: calling `rcl_logging_get_logging_directory` (C, on both) needs a new direct dependency and the allocator handling rclcpp does; larger. |
| 4 | `rqt_helm_manager`: `plugin.hpp` on Rolling | `src/camp/helm_manager/rqt_helm_manager.h:4` | `#if __has_include(<rqt_gui_cpp/plugin.hpp>)` `.hpp` `#else` `plugin.h` | Rolling's rqt_gui_cpp has only `plugin.hpp`, Jazzy's (1.6.4) only `plugin.h`. |
| 5 | `topic_bridge`: pass `rclcpp::QoS` to `subscribe` on Rolling | `src/camp/ros/topic_bridge.h:125` | `if constexpr (requires { subscriber_.subscribe(node_, topic, qos, options); })` the QoS call, `else` today's `qos.get_rmw_qos_profile()` call | Rolling's message_filters (8.0) takes only `const rclcpp::QoS &`, Jazzy's (4.11.18) only `rmw_qos_profile_t`; message_filters has no version header on either. The constructor is a class-template member and `subscriber_` depends on `MsgT`, so the branch not taken is never instantiated. This is camp's first C++20-only construct (C++20 is the floor since part A); a C++17 `decltype` trait would do the same in more lines. |
| 6 | `tf2_ros_compat.h`: `CreateTimerROS` from node interfaces | new `src/camp_map/ros/tf2_ros_compat.h`; `camp/ros/node_thread.cpp:33`, `camp_map/ros/node_thread.cpp:27`, `test/test_topic_bridge.cpp:135`; `CMakeLists.txt`: `src/camp_map` added to `test_topic_bridge`'s include directories | `std::make_shared<tf2_ros::CreateTimerROS>(base, timers)` → `tf2_ros_compat::makeCreateTimerROS(node_)` | Rolling's (geometry2 0.45.0 and later) takes `RequiredInterfaces` (`NodeInterfaces<Base, Timers>`, built from `*node`); Jazzy's the two interface pointers. No call compiles on both. The header holds the trait `TakesNodeInterfaces<T>` (`std::void_t<typename T::RequiredInterfaces>`), the form mru_transform uses (cause 14), and a template helper so both branches are dependent. Why not a version macro: `tf2_ros/version.h` exists on Jazzy only from 0.36.22 (`ament_generate_version_header` first in that tag's `CMakeLists.txt`; absent at 0.36.21), which would raise the floor again; `__has_include` cannot tell (both have every `.hpp`). All three classes changed at 0.45.0 (checked at tags 0.44.0 and 0.45.0). Header in `camp_map/ros` (the ROS library both executables and the test can reach; ADR-0002 keeps only `camp_map`'s core ROS-free). |
| 7 | `TransformListener` on the node itself, both distros | same three files: `node_thread.cpp:39` / `:33`, `test_topic_bridge.cpp:138`; a new test in `test_topic_bridge.cpp` | `std::make_unique<tf2_ros::TransformListener>(*buffer_, node_)` → `tf2_ros_compat::makeTransformListener(*buffer_, node_, true)` (Rolling: `(buffer, *node, spin_thread)`; Jazzy: `(buffer, node, spin_thread)`) | Not in the checkpoint's list; found by the syntax check: on Rolling a `shared_ptr` node does not compile (cause 14). `spin_thread` is `true`, Jazzy's default that today's call used, so the listener keeps its own thread on both. New test `TopicBridgeTest.transformListenerSubscribesFromTheNodeItself`: the `/tf` subscription is on the fixture's node (the silent raw-pointer form makes a hidden node and fails it on Rolling). |
| 8 | `tf_dispatcher`: `MessageFilter` from node interfaces | `src/camp/ros/tf_dispatcher.h:61` | `if constexpr (tf2_ros_compat::TakesNodeInterfaces<Filter>::value)` `make_shared<Filter>(*buffer_, frame, queue, *node_, timeout)`, `else` today's logging/clock-interface call | Same change in geometry2 0.45.0; `MessageFilter<MsgT>` depends on `MsgT`, so in place, no helper. |

Part B: **8 code commits**, 18 files (17 changed, 1 new). All 8 were applied together to a scratch copy for the checks below; the per-commit runs are the implementation's. Then the records in their own commit(s).

## Checked and left

- `rclcpp::spin_some` (free function) deprecated on Rolling: `test/test_grid_layer_visibility.cpp:106,466`, warning only; proposed issue (as in mru_transform's follow-up).
- `cmake/check_crash_lib_deps.cmake:11` mentions `ament_target_dependencies` in a narrative comment about how the boundary could erode; left as it is.
- No `Waitable` subclass, Nav2 node type, `declareParameter`, `create_client` on Nav2, or `TransformBroadcaster` in camp (causes 7, 13, 16, 17 do not apply).
- Nothing moved to part C or out. The Rolling generate error on the Qt 5 / Qt 6 mix (`rqt_gui_cpp` and `marine_colormap_widgets` are Qt 6) stays part C.

## Verification here

Machine: Ubuntu 26.04, GCC 15, CMake 4.2.3, Qt 5.15.18 and 6.10.2, Rolling; `marine_ais_msgs`, `marine_colormap` and `marine_colormap_widgets` built into the session scratchpad (nothing in the owner's trees written).

**Per-file `g++ -fsyntax-only`**, part A's method (script rebuilt in the scratchpad: same flags, Rolling includes, `uic` and `moc` regenerated into a fresh output directory per run, `xargs -P 4`), at `4fd89ca` and on a scratch copy with all 8 changes:

| Configuration | Pass at `4fd89ca` | With the 8 changes | Newly failing | Still failing |
|---|---|---|---|---|
| Qt 5.15, C++20 | 173 / 180 | **180 / 180** | none | none |
| Qt 6.10, C++20 | 169 / 180 | 176 / 180 | none | 4, all part C: `map_item_mime_data`, `map`, `layer_list`, `surveypatterndetails` |
| Qt 5.15, C++17 | 170 / 180 | 173 / 180 | none | 7: Rolling's `message_filters`/`class_loader` headers need C++20, and commit 5's `requires`. No longer a target configuration: camp builds as C++20 on both distros since part A. Kept for comparison with part A's tables. |

Fixed in both C++20 configurations: `crash_log_path`, `rqt_helm_manager`, both `node_thread`, `collision_monitor`, `footprint`, `test_topic_bridge`. The `tf2_ros` header deprecation warnings go from 612 lines in the logs to 0.

**The Jazzy branches, against Jazzy headers**: geometry2 0.36.23's `tf2_ros` and message_filters 4.11.18's headers (fetched from their tags into the scratchpad, put before Rolling's include directories; rclcpp is still Rolling's): the five files with the new branches (`node_thread.cpp` ×2, `test_topic_bridge.cpp`, `collision_monitor.cpp`, `footprint.cpp`) compile, and a probe with `static_assert`s shows the trait and the `requires` pick the Jazzy branch there and the Rolling branch on Rolling's headers, for all four classes. Not checked this way: commits 3 and 4 (Jazzy rclcpp and rqt_gui_cpp headers not mixed in; their `#else` branches are today's unchanged lines).

**CMake configure on Rolling, with commit 2** (scratch copy, `BUILD_TESTING` ON and OFF): configure completes with **no stand-in** for `ament_target_dependencies` (part A needed one). Generate stops only on the two Qt-mix errors (`rqt_helm_manager`, `camp_map`), which are part C. To show part B's link lines resolve, a second scratch copy with `Qt5` swapped for `Qt6` (part C's job, not proposed here) generates with no error in both modes, and the executable's link line names every package (visualization_msgs included with tests off).

**Built and run on Rolling** (same Qt 6 scratch copy, so a part C stand-in, not a claim about part C): `test_topic_bridge` (14 tests, the new one included) and `test_crash_handler` (12) build and pass. Mutation check of the new test: the listener helper's Rolling branch changed to `node.get()` (the silent form) fails it ("no /tf subscription on /camp_topic_bridge_test_0"); restored, it passes. Nothing else was built; the application was not run. Nothing here is a Jazzy build.

**During implementation**: per commit, the syntax check on that commit's files in the three configurations (fresh output directory), before = parent; once on the finished branch, the full run and both configures above, which must match this plan's results; `cmake -DSOURCE_DIR=. -P cmake/check_worker_alt_stacks.cmake`; `git diff --check`.

## Left for the Jazzy machine (list for the pull request body)

1. Check `ros-jazzy-tf2-ros` is 0.36.13 or later (Jazzy releases 0.36.23); commit 1 does not build against older.
2. Cherry-pick the 8 code commits onto `jazzy` (after part A's backport) and `colcon build --packages-up-to camp`: the real compile of every `#else` / Jazzy branch (`get_logging_directory`, `plugin.h`, the `rmw_qos_profile_t` subscribe, the two-pointer `CreateTimerROS`, the pointer `TransformListener`, the interface-pointer `MessageFilter`), and that the trait picks them (Jazzy declares no `RequiredInterfaces`; a wrong pick would not compile).
3. Before and after the cherry-pick, compare the libraries on `CCOMAutonomousMissionPlanner`'s and `camp_map_ros`'s link lines (`build/camp/CMakeFiles/<target>.dir/link.txt`); expected the same set, order aside. And configure + generate with no new warning or error.
4. `colcon test --packages-select camp`: all tests, in particular `test_topic_bridge` (with the new listener test), `test_crash_handler` (`crash_log_path`), `test_transform_cache`, `check_crash_lib_deps`, `check_dynamic_symbols`.
5. Start the application once: TF-gated displays (footprint, collision monitor) still update, and `rqt --list-plugins` or the rqt menu still shows the helm manager plugin.
6. CI (`ros:jazzy-ros-core`) green on the backport branch.

## Files to Change

| File | Change |
|------|--------|
| 14 files with `tf2_ros/*.h` includes | commit 1 |
| `CMakeLists.txt` | commits 2 and 6 (one include line) |
| `src/camp/crash_log_path.cpp`, `src/camp/helm_manager/rqt_helm_manager.h`, `src/camp/ros/topic_bridge.h` | commits 3, 4, 5 |
| `src/camp_map/ros/tf2_ros_compat.h` (new), both `node_thread.cpp`, `test/test_topic_bridge.cpp` | commits 6, 7 |
| `src/camp/ros/tf_dispatcher.h` | commit 8 |
| `.agent/work-plans/issue-248/` | records, separate commits |

## Prior Art

The tracking issue rolker/unh_marine_autonomy#415 and the ported repositories: `ament_target_dependencies` → `target_link_libraries` with `${msgs_TARGETS}` / `pkg::pkg` (`helm_manager`, `marine_sidescan_mosaic`), classic variables for `grid_map_ros` and `geodesy` (`s57_layer`, `s57_grids`, `marine_sidescan_mosaic`); cause 14's `RequiredInterfaces` detection and explicit `spin_thread` (`mru_transform/src/mru_transform.cpp`), and its subscription-from-the-node test; `__has_include` guards for headers that exist on one distro only (cause 13). Taken as they are. Not taken: a `tf2_ros/version.h` macro (Jazzy floor 0.36.22).

## Serves

Goal: the Rolling port, rolker/unh_marine_autonomy#415 (camp has no goals document; `.agents/README.md` is its guide). Design section: none.

## Design Picture

No change to the design picture. One new header-only file in `camp_map/ros` (ROS side of ADR-0002's boundary).

## Principles Self-Check

| Principle | Consideration |
|---|---|
| Only what's needed | Each commit is a Rolling build break, except commit 1 (warnings; placed in B by the host); no deprecation clean-up (`spin_some` proposed instead). |
| Smallest change / no refactoring | Single forms where they exist (commits 1, 2); guards only where no common call exists, each the narrowest test of the change itself. |
| Code and records separate | 8 code commits, none touching `.agent/`. |
| A change is tested before it is claimed | Before/after syntax check, Rolling configure, and (scratch Qt 6 swap) a Rolling build and run of the touched tests; Jazzy left as a numbered list. |

## ADR Compliance

| ADR | Triggered | How addressed |
|---|---|---|
| camp ADR-0001 (TopicBridge and executor contract) | Yes | Bridge and dispatcher keep their constructors, callback groups and QoS; the listener keeps `spin_thread = true`. |
| camp ADR-0002 (`camp_map` ROS-free) | Yes | New header in `camp_map/ros`, the ROS library; `camp_map` core untouched. |
| camp #217 crash-library boundary | Yes | `camp_crash` untouched; `crash_log_path.cpp` stays in the executable. |
| workspace ADR-0013 | Yes | One `## Plan Authored` entry. |

## Consequences

| If we change... | Also update... | Included? |
|---|---|---|
| Link lines (commit 2) | `ament_export_targets(... HAS_LIBRARY_TARGET)` for `rqt_helm_manager`: unchanged | Checked |
| `tf2_ros` `.hpp` floor | Jazzy machine list item 1 | Yes |
| Listener construction | a test of where `/tf` is subscribed | Yes (commit 7) |

## Open Questions

- For the owner: commit 7 adds one test (the listener's `/tf` subscription is on camp's node), as mru_transform did for the same cause, because a wrong form compiles silently on Rolling. Veto if the port should add no tests.
- Proposed issue (not filed): "camp: replace the deprecated free `rclcpp::spin_some` in `test_grid_layer_visibility`" (Rolling deprecation warning; `SingleThreadedExecutor::spin_some`).

## Estimated Scope

Single pull request to `rolling` (8 code commits plus records), cherry-picked to `jazzy` by the Jazzy machine's agent.
