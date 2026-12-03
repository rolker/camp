# Plan: Port camp to ROS 2 Rolling and Qt 6

## Issue

https://github.com/rolker/camp/issues/248  (tracking issue, delivered in parts A to E, each a pull request to `rolling` saying `Part of #248`)

## Context

Parts A (#255, `4fd89ca`) and B (#257, `ff3acd5`) are merged into `rolling`. This revision gives the full approach for **part C: Qt 6 on Rolling, Qt 5 on Jazzy, from one tree**. Part B's detail is in git history (this file at `f81ae51`). State at `ff3acd5`: `CMakeLists.txt` still has `find_package(Qt5 5.15 ...)` (line 48) and 176 `Qt5::` references; `package.xml` has the Qt 5 and Qt 6 rosdep keys (part A) and `tf2_ros >= 0.36.13` and `visualization_msgs` (part B). Facts taken from `/home/roland/project11/.notes/camp-qt6-survey.md` (Qt 6.10 syntax check: only 4 translation units fail on Qt, all in this part) and re-checked here where noted.

### Parts (overview)

| Part | Content | State |
|---|---|---|
| A | Both-distro source fixes, Qt rosdep keys, `cmake_minimum_required(3.28)`, C++20 | merged (#255); Jazzy backport with the Jazzy machine |
| B | `ament_target_dependencies` replaced; `tf2_ros` `.hpp`; node-interfaces constructors; `message_filters` QoS; `get_log_directory`; `rqt_gui_cpp/plugin.hpp` | merged (#257, `ff3acd5`) |
| C | This plan: Qt selection in CMake, versioned `Qt${CAMP_QT_MAJOR}::` targets (first versionless `Qt::`, corrected in review), Qt 6 modules, two Qt 6 source guards, `package.xml` format 3 and missing entries, "Qt5" wording | this plan |
| D | CI: `rolling` trigger and a Rolling job | |
| E | Operator test on Rolling (High-DPI, Wayland, saved window state, QList) | a person |

## Approach (part C)

One fix per commit, code only (no `.agent/` file), in this order. After commit 1 every commit builds on Jazzy exactly as before (Qt 5); only on Rolling does the result change.

| # | Commit | Site(s) | Before -> after | Why valid on both |
|---|---|---|---|---|
| 1 | Pick the Qt major from `qt_gui_cpp` | `CMakeLists.txt:28` and `:48-58` | Keep `find_package(qt_gui_cpp REQUIRED)`; add `CAMP_QT_MAJOR`: `qt_gui_cpp_USE_QT_MAJOR_VERSION` if numeric, else `6` if `TARGET Qt6::Widgets`, else `FATAL_ERROR` naming both inputs (the rule and wording of `marine_colormap_widgets/CMakeLists.txt:29-49`, ADR-0003 there). Then `find_package(Qt${CAMP_QT_MAJOR} REQUIRED COMPONENTS Core Gui Widgets Test Concurrent Positioning Network Svg Xml)`; Qt 6 adds `OpenGL SvgWidgets`. The 5.15 floor check becomes `if(CAMP_QT_MAJOR EQUAL 5 AND Qt5Widgets_VERSION VERSION_LESS 5.15)`; its `SEND_ERROR` else branch goes (REQUIRED covers it). `message(STATUS ...)` names the major. | Jazzy's `qt_gui_cpp` sets the variable to 5 (survey, read from its `jazzy` file); Rolling's no longer sets it and defines `Qt6::Widgets`. Not "Qt 6 if found": Ubuntu 24.04 has Qt 6 too while rqt is Qt 5. This also removes Rolling's Qt 5 / Qt 6 mix error on `rqt_helm_manager` and `camp_map`. |
| 2 | Link the versionless `Qt::` targets | `CMakeLists.txt`, 176 `Qt5::X` lines (all `target_link_libraries`, including `rqt_helm_manager`, `camp_map`, 40-odd tests); drop the two empty `${QT_LIBRARIES}` (lines 239, 282) | `Qt5::X` -> `Qt::X` | Qt 5.15 defines `Qt::Core`, `Qt::Widgets`, ... (verified in the survey against 5.15.18); Qt 6 does too. Only one major is ever found in camp, so a versionless name cannot resolve to the wrong one (marine_colormap's caution is for a package that exports it). A mechanical `sed`, checked by `grep -c 'Qt5::'` = 0. **Corrected after the pre-push review (d93efb2):** camp does export a target — `rqt_helm_manager` is installed into `export_camp` (`ament_export_targets`), so its Qt links are part of the exported interface and ADR-0003's rule applies. The links are now the versioned `Qt${CAMP_QT_MAJOR}::X` on every link line (superseding `Qt::X`). |
| 3 | Link Qt 6's extra modules | `camp_map` (PUBLIC list, ~line 364): `QOpenGLTexture`, `QOpenGLShaderProgram`, `QOpenGLFramebufferObject` are in Qt 6's `OpenGL` module (Qt 5: in Gui); executable (line 232): `QGraphicsSvgItem` (`roslink.cpp`, `point.cpp`) is in `SvgWidgets`; the three GL tests (`test_gggs_render`, `test_raster_gl_renderer`, `test_gggs_band_select`) get `Qt${CAMP_QT_MAJOR}::OpenGL` through `camp_map` or their own line | `if(CAMP_QT_MAJOR EQUAL 6)` `Qt${CAMP_QT_MAJOR}::OpenGL` / `Qt${CAMP_QT_MAJOR}::SvgWidgets` appended (versioned names since 59b7bd1) | Qt 5 branch links nothing new. One guarded block per target, not an interface variable. |
| 4 | `MapItemMimeData::retrieveData` on Qt 6 | `src/camp_map/map/map_item_mime_data.h:20`, `.cpp:24` | `QVariant::Type type` -> the member alias `MapItemMimeData::RetrieveDataType` in the header (a namespace-scope `MimeDataType` until 590c25d; used by the declaration, the definition and `test_map_model`), chosen by `#if QT_VERSION >= QT_VERSION_CHECK(6,0,0)` (`QMetaType`, else `QVariant::Type`); one declaration and one definition use the alias; the body is unchanged (`ret.setValue(map_item_)`, base call). | Qt 6 changed the virtual's parameter type, so no single signature overrides on both (survey: breaks `map_item_mime_data`, `map`, `layer_list`). This and commit 5 are the only `QT_VERSION` guards in camp. |
| 5 | `SurveyPatternDetails`: Qt 5-only call | `src/camp/surveypatterndetails.cpp:28` | wrap `setAutoCompletion(alignment())` in `#if QT_VERSION < QT_VERSION_CHECK(6,0,0)`, with a comment saying why | `QComboBox::setAutoCompletion` is removed in Qt 6. The call passes an `Alignment` enum to a bool setter on a non-editable combo (`surveypatterndetails.ui:74`, no items added there): it reads like a slip for `setCurrentIndex`. Minimal change keeps Qt 5 behaviour and drops a call that has no effect on a non-editable combo; the intent question goes to the owner (below), not fixed here. |
| 6 | `package.xml` format 3 and the missing entries | `package.xml`; `CMakeLists.txt:29` | `format="2"` -> `"3"`. Each addition below was checked against a direct `#include` in `src/` or `test/` (or a `find_package`). `<depend>`: `rclcpp` and `qt_gui_cpp` (both `find_package(... REQUIRED)`; `rclcpp` included throughout), `std_msgs` (main code: `roslink.{h,cpp}`, `helm_manager.{h,cpp}`, `mission_manager.h`, `sonar_live_tile.h`; its `find_package` stays in the tests block, which is a CMake matter outside this part), `sensor_msgs` (`nav_source.h`, `roslink.h`), `geographic_msgs` (`nav_source.h`, `roslink.cpp`), `builtin_interfaces` (`sonar_live_tile.h`, `test_sonar_live_cache.cpp`), `grid_map_msgs` (`ros/grids/grid_map.h`), `grid_map_core` (`ros/grids/bathymetry_render.h`). `<build_depend>libboost-dev</build_depend>` (header-only Boost.Geometry: `surveypattern.cpp`, `searchpattern.cpp`, `surveyarea.h`; no runtime library). `<test_depend>ament_cmake_gtest</test_depend>` before `<export>`. **`rosgraph_msgs` is not declared; its unused `find_package(rosgraph_msgs REQUIRED)` (line 29) is dropped** (nothing in `src/` or `test/` includes or links it; checked with grep). Qt keys stay unconditional (part A decision). | Format 3 is read by Jazzy and Rolling tooling; no new key needs it. Every key is an ordinary rosdep or ROS package key on both distros, except `grid_map_msgs` and `grid_map_core` (like the already declared `grid_map_ros`): grid_map has no Rolling release, so on Rolling they come from the underlay source checkout and the Rolling rosdep check passes the underlay in `--from-paths`. Each key names what the code includes directly, so a build no longer depends on a sibling pulling it in. `tf2_ros`, `visualization_msgs` already there (part B). `sound_play` stays commented. `tf2` was added to CMake in part B; `geodesy` is not included anywhere (checked). `xmllint` checks the file. |
| 7 | Say Qt 6 where the docs say Qt5 | `README.md:26`, `AGENTS.md:46`, `.agents/README.md:3`, comment `src/camp/main.cpp:36` | "Qt5" / "QT5" -> "Qt (5 on Jazzy, 6 on Rolling)" | Docs only. The Qt 5.15 comments in `vector_layer.cpp` and `grid_map.cpp` describe Qt 5.15 behaviour specifically and stay. |

Part C: **7 code and doc commits**, then the records in their own commit(s). The `.agent/work-plans/issue-*` mentions of Qt5 are history and stay.

## Verification (planned)

The package cannot be built as a whole here (`marine_ais_msgs`, `marine_colormap` missing from the hosted Rolling core/ui layers; `ros-rolling-sound-play` not installed), so:

1. **Per-file `g++ -fsyntax-only`**, part A/B's method (survey `run_check.sh`, C++20, fresh output directory), Qt 6.10 and Qt 5.15, before = `ff3acd5`: expected Qt 5 stays 180/180 and Qt 6 goes 176 -> 180 (commits 4 and 5 fix exactly the four failing files). Commit 4 and 5 are also checked individually this way.
2. **CMake configure and generate on Rolling** in a scratch copy with `marine_ais_msgs` and `marine_colormap(_widgets)` built into the scratchpad (as in part B): expect no Qt-mix error and the status line "Qt 6" (this is the first real check of commits 1-3, including `Qt::OpenGL`, `Qt::SvgWidgets`, `Qt::Positioning` resolving). If a still-missing package blocks generate, say so and cut the check to configure.
3. **The Qt 5 branch** cannot be generated on Rolling (rqt is Qt 6). Configure-level only: a stub `qt_gui_cpp` config setting `qt_gui_cpp_USE_QT_MAJOR_VERSION=5` (scratchpad, nothing installed) shows the selection takes the Qt 5 path, finds Qt 5.15 and defines the `Qt::` targets used; and the FATAL branch fires when neither input is present. Not a Jazzy build.
4. **Build and run** on the scratch Qt 6 copy the tests that touch the changed sites: `test_map_model` (its drag-reorder at `test/test_map_model.cpp:182-189` calls `Map::mimeData` and `dropMimeData`), plus the GL tests under `QT_QPA_PLATFORM=offscreen`. Checked in the source: `Map::dropMimeData` and `LayerList` read the item through `mapItem()` (`map.cpp:267`, `layer_list.cpp:27`), not through `retrieveData`, so that test shows the header compiles and the class works on Qt 6 but does **not** reach the overridden function. Nothing in camp calls `retrieveData` directly, but Qt does (`QMimeData::text()`/`data()`, drag and drop); commit 4 adds a `test_map_model` test that reaches the override through `mime->text()` and calls its map-item branch with the alias, so it runs on both majors (Checkpoint `a044313`). Nothing else is claimed built.
5. `xmllint --noout` on `package.xml` (cause 9 ordering), and a grep of every `<depend>` against the includes for each key commit 6 adds, `git diff --check`, `cmake -DSOURCE_DIR=. -P cmake/check_worker_alt_stacks.cmake`, `grep -c 'Qt5::' CMakeLists.txt` = 0.

## Left for the Jazzy machine (list for the pull request body)

1. Cherry-pick the 7 commits onto `jazzy` (after A and B) and `colcon build --packages-up-to camp`: configure prints "Qt 5", links the same libraries as before (compare `link.txt` of `CCOMAutonomousMissionPlanner`, `camp_map`, `rqt_helm_manager`), no new warning.
2. `colcon test --packages-select camp`, in particular the GL and mime-data tests (Qt 5 `QVariant::Type` branch of commit 4, the kept `setAutoCompletion` call of commit 5).
3. `rosdep install` resolves every `package.xml` key on Jazzy and Rolling, including the keys commit 6 adds (`rclcpp`, `qt_gui_cpp`, `std_msgs`, `sensor_msgs`, `geographic_msgs`, `builtin_interfaces`, `grid_map_msgs`, `grid_map_core`, `libboost-dev`, `ament_cmake_gtest`). On Rolling, `grid_map_*` have no rosdep rule: run it with the underlay in `--from-paths`.
4. Start the application; the helm manager plugin still loads in rqt.

## Files to Change

| File | Change |
|------|--------|
| `CMakeLists.txt` | commits 1, 2, 3, 6 |
| `src/camp_map/map/map_item_mime_data.{h,cpp}`, `test/test_map_model.cpp` | commit 4 |
| `src/camp/surveypatterndetails.cpp` | commit 5 |
| `package.xml` | commit 6 |
| `README.md`, `AGENTS.md`, `.agents/README.md`, `src/camp/main.cpp` (comment) | commit 7 |
| `.agent/work-plans/issue-248/` | records, separate commits |

## Prior Art

`marine_colormap_widgets` (read only, `rolling/ui/src/marine_colormap`): the `qt_gui_cpp` selection rule and the ADR-0003 reasoning, taken as is (copied, three lines of rule, not shared: no common CMake package exists). Upstream `rviz`/`rqt` `lyrical` use "Qt 6 if found" with a Qt 5 fallback: rejected (survey: wrong on a Jazzy machine with Qt 6 installed). Versionless `Qt::` targets and the `QT_VERSION` guard form from the survey. Not taken: moving `rqt_helm_manager` to its own package (the survey's alternative; bigger, proposed only if wanted).

## Serves

Goal: the Rolling port, rolker/unh_marine_autonomy#415 (camp has no goals document; `.agents/README.md` is its guide). Design section: none.

## Design Picture

No change to the design picture. `camp_map` keeps its ROS-free boundary (ADR-0002); it gains only Qt modules.

## Principles Self-Check

| Principle | Consideration |
|---|---|
| Only what's needed | Seven commits, each a Qt 6 build break or an unmet declared dependency; the survey's other deprecation warnings (18 sites) are left. |
| Smallest change / no refactoring | Two `QT_VERSION` guards, only where no common form exists; `Qt5::` -> `Qt::` is mechanical. |
| Code and records separate | No `.agent/` file in the 7 commits. |
| A change is tested before it is claimed | Before/after syntax check, Rolling configure/generate, Qt 5 path at configure level; Jazzy listed, not claimed. |

## ADR Compliance

| ADR | Triggered | How addressed |
|---|---|---|
| camp ADR-0002 (`camp_map` ROS-free) | Yes | `camp_map` links Qt modules only. |
| camp #217 crash-library boundary | Yes | `camp_crash` stays Qt-free; `check_crash_lib_deps` untouched. |
| marine_colormap ADR-0003 (follow ROS's Qt) | Yes (the rule is borrowed) | Commit 1. |
| workspace ADR-0013 | Yes | One `## Plan Authored` entry per revision. |

## Consequences

| If we change... | Also update... | Included? |
|---|---|---|
| Qt selection | `marine_colormap_widgets` already follows `qt_gui_cpp`, so camp and it agree by the same rule | Yes (checked) |
| `QtConcurrent::run` text count | `cmake/check_worker_alt_stacks.cmake` counts it; no change here | Checked |
| CI (`ros:jazzy-ros-core`, Qt 5) | Rolling job | No: part D |
| `package.xml` keys | rosdep on both distros | Jazzy list item 3 |

## Open Questions

- For the owner: `surveypatterndetails.cpp:28` passes an alignment to `setAutoCompletion` (a bool setter). Commit 5 only guards it. Was `setCurrentIndex` intended? If so, a separate issue (a behaviour change, not for the port).
- For the owner: Qt 6 floor. The plan sets none (the 5.15 check stays, Qt 6 takes what is found); say if a floor (for example 6.4, Ubuntu 24.04's, from memory, unchecked) is wanted.
- Not proposed again: the Qt 6 deprecation warnings are tracked in camp#256; the `QList` audit and the `setAutoCompletion` intent are already known to the owner.
- Left for #256 (not declared in commit 6): none of the directly included packages; only `rosgraph_msgs` is dropped as unused.

## Estimated Scope

Single pull request to `rolling` (7 commits plus records), cherry-picked to `jazzy` by the Jazzy machine's agent.
