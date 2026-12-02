# Plan: Port camp to ROS 2 Rolling and Qt 6

## Issue

https://github.com/rolker/camp/issues/248  (tracking issue, delivered in parts A to E, each a pull request to `rolling` saying `Part of #248`)

## Context

camp builds on Qt 5.15 / Jazzy / C++17. On Rolling (Qt 6.10, C++20, GCC 15) it does not. The Issue Review and Checkpoint in `progress.md` split the work into five parts. This plan gives the full approach for **part A only**: changes that are valid on Qt 5.15 / Jazzy / C++17 today and are also needed for Qt 6 / Rolling. The tree is `rolling` at `fb2e9de` (the issue's counts are stale; every site below was read in this tree).

### Parts (overview; B to E get their own plans)

| Part | Content | Needs |
|---|---|---|
| A | This plan: both-distro source fixes and the Qt rosdep keys | nothing |
| B | ROS API on both distros: `ament_target_dependencies` replacement, `CreateTimerROS` (3 sites), `MessageFilter` (`tf_dispatcher.h:61`), `message_filters::Subscriber::subscribe` (`topic_bridge.h:125`), `get_logging_directory` (`crash_log_path.cpp:22`), `rqt_gui_cpp/plugin.h` (`rqt_helm_manager.h:4`) | ROS API guards |
| C | Qt selection in CMake (follow `qt_gui_cpp` as marine_colormap does), versionless `Qt::` targets, per-major components (OpenGL, SvgWidgets), `retrieveData` guard (`map_item_mime_data.{h,cpp}`), the `surveypatterndetails.cpp:28` Qt 5-only guard, `package.xml` entries that CMake needs (`qt_gui_cpp`, `rclcpp`, ...), the "Qt5" wording in `README.md`, `AGENTS.md`, `.agents/README.md` | Qt version guards; `marine_colormap(_widgets)` built here for a full configure |
| D | CI: `rolling` trigger and a Rolling job (separate commit; cannot be run here) | |
| E | Operator test on Rolling (High-DPI, Wayland, saved window state, QList) | a person |

## Approach (part A)

One fix per commit, code only, in this order. No `.agent/` file and no CI file in these commits. Every change is the smallest text that is valid on both; no deprecation clean-up.

| # | Commit | File:line (now) | Before | After | Why valid on Qt 5.15 / Jazzy / C++17 and on Qt 6.10 / Rolling / C++20 |
|---|---|---|---|---|---|
| 1 | `vector_layer`: QtConcurrent lambda | `src/camp_map/vector/vector_layer.cpp:132` | `QtConcurrent::run(this, &VectorLayer::loadVectorFile, filename)` | `QtConcurrent::run([this, filename]() { return loadVectorFile(filename); })` | Qt 5.15 and Qt 6 both accept `run(callable)` and deduce `QFuture<LoadResult>` from the lambda's return. Qt 6 removed the `(object*, member, args...)` overload (error `no type named 'PromiseType' in ArgResolver<VectorLayer*>`). `filename` is copied at the call, as `run` copied its arguments before. `grid_map.cpp:86` already uses a lambda here. |
| 2 | `raster_layer`: same | `src/camp_map/raster/raster_layer.cpp:181` | `run(this, &RasterLayer::loadAndReprojectFile, filename)` | `run([this, filename]() { return loadAndReprojectFile(filename); })` | as 1 |
| 3 | `gggs_tile_layer`: same | `src/camp_map/raster/gggs_tile_layer.cpp:542-543` | `run(\n this, &GggsTileLayer::loadTilesWorker, selected_level_, load_viewport_)` | `run(\n [this, level = selected_level_, viewport = load_viewport_]() { loadTilesWorker(level, viewport); })` | as 1; init-captures copy the two members at the call, which keeps the snapshot the comment above the call describes (C++14 syntax). Worker returns `void`. |
| 4 | `occupancy_grid`: same | `src/camp_map/ros/grids/occupancy_grid.cpp:150` | `run(this, &OccupancyGrid::processOccupancyGrid, grid)` | `run([this, grid]() { processOccupancyGrid(grid); })` | as 1; `grid` (a `const&` parameter) is captured by copy, as `run` copied it. |
| 5 | `polygon`: same | `src/camp_map/ros/geometry/polygon.cpp:67` | `run(this, &Polygon::processPolygon, data)` | `run([this, data]() { processPolygon(data); })` | as 1; `data` is a `shared_ptr`, copied. |
| 6 | `projectview`: `matrix()` | `src/camp/projectview.cpp:58` | `matrix().m11()` | `transform().m11()` | `QGraphicsView::matrix()` is removed in Qt 6; `transform()` exists in Qt 5.15 and 6, and `QTransform::m11()` is the same value (`matrix()` was `transform().toAffine()`-equivalent). |
| 7 | `mainwindow.ui`: removed render hint | `src/camp/mainwindow.ui:175` | `Antialiasing\|HighQualityAntialiasing\|SmoothPixmapTransform\|TextAntialiasing` | drop `QPainter::HighQualityAntialiasing\|` | The enumerator is gone in Qt 6 (generated `ui_mainwindow.h` fails). Since Qt 5.14 it is documented obsolete and ignored (Antialiasing does the work), so on 5.15 behaviour is unchanged. |
| 8 | `mainwindow.cpp`: unused include | `src/camp/mainwindow.cpp:7` | `#include <QOpenGLWidget>` | removed | Nothing in the file or `mainwindow.h` uses `QOpenGLWidget` (grep: only this line). On Qt 6 the header is in the separate OpenGLWidgets module, which camp does not link. Removing it is valid on both. |
| 9 | `vector_layer`: aggregate | `src/camp_map/vector/vector_layer.cpp:231-238` (`FutureRelease`) | struct with a reference member, a destructor and deleted copy operations, initialised `release_future{future_watcher_}` | add `explicit FutureRelease(QFutureWatcher<LoadResult>& w) : watcher(w) {}` | C++20 (P1008) no longer treats a struct with user-declared constructors (even deleted) as an aggregate, so brace-init fails. With a constructor, `release_future{future_watcher_}` is valid in C++17 and C++20. Same behaviour. |
| 10 | `vector_parse`: GDAL const | `src/camp_map/vector/vector_parse.cpp:686` | `OGRSpatialReference *projected = layer->GetSpatialRef()` | `const OGRSpatialReference *projected = ...` | GDAL 3.12 returns `const OGRSpatialReference*`. A `const` pointer also accepts the non-const pointer GDAL 3.8 (Jazzy's) returns, and `OGRCreateCoordinateTransformation` takes `const OGRSpatialReference*` (read in GDAL v3.8.4 `ogr_spatialref.h:958`); the only other use is `projected->GetName()`, a const method. |
| 11 | `mission_manager`: `<iomanip>` | `src/camp/mission_manager/mission_manager.cpp:99,107` | `std::setprecision` with no `<iomanip>` | add `#include <iomanip>` after `<QGeoCoordinate>` | It compiles today only because another header happens to pull it in; fails under GCC 15 / C++17 (baseline). The include is valid everywhere. |
| 12 | tf2 headers `.h` to `.hpp` | 11 lines in 8 files: `camp/roslink.cpp:14`, `camp/nav_source.cpp:2`, `camp/ais/ais_contact.cpp:3,4,6`, `camp_map/ros/layer.cpp:6`, `camp_map/ros/markers/markers.cpp:2`, `camp_map/ros/grids/grid_map.cpp:8`, `camp_map/ros/transform_cache.cpp:3,4`, `test/test_transform_cache.cpp:16` | `tf2/utils.h`, `tf2/time.h`, `tf2/exceptions.h`, `tf2/LinearMath/Quaternion.h`, `.../Vector3.h` | the same names with `.hpp` | Rolling has only `.hpp`. Jazzy has both: checked with `gh api repos/ros2/geometry2/contents/tf2/include/tf2/<name>?ref=jazzy` for `utils.hpp`, `time.hpp`, `exceptions.hpp`, `LinearMath/Quaternion.hpp`, `LinearMath/Vector3.hpp` (all exist; the `.h` forms exist there too). Jazzy's tf2 sources are not installed here, so this is upstream's `jazzy` branch, not a Jazzy build. `tf2_ros/*.h` still exist on Rolling and are not touched. One commit: one rename done in 8 files. |
| 13 | `package.xml`: Qt rosdep keys | `package.xml:12-13` | `<build_depend>qtpositioning5-dev</build_depend>` and `<build_depend>libqt5-svg-dev</build_depend>`; `qtbase5-dev` not listed | see "Qt dependency keys" below | Only dependency keys change; nothing CMake does changes. Valid on Jazzy. |

### Qt dependency keys (owner's direction: "the qt6 dep has been installed. Make sure it gets added to the proper places in the package so rosdep picks it up")

Where camp declares Qt dependencies today: only `package.xml` (format 2): `build_depend` `qtpositioning5-dev` and `libqt5-svg-dev`. `qtbase5-dev` is missing (it arrives by luck through sibling packages). There is no other list: `.github/workflows/ci.yml` installs `ros-dev-tools` and then runs `rosdep install`, with no apt line for Qt; `README.md`, `AGENTS.md` and `.agents/README.md` have no install instructions (only the word "Qt5", which is part C); no Dockerfile; the project manifest and `.repos` files are not the place.

CMake's modules (`find_package(Qt5 ... Core Gui Widgets Test Concurrent Positioning Network Svg Xml)`, plus on Qt 6 OpenGL, OpenGLWidgets (not needed once commit 8 lands), SvgWidgets) mapped to the package that owns each config file (`dpkg -S` on this machine) and its rosdep key (`rosdep resolve` here, and read in `ros/rosdistro` `rosdep/base.yaml`, where each key is `ubuntu: '*'`, `focal: null` or a `debian:` entry that Ubuntu inherits, so Ubuntu 24.04 `noble` and 26.04 are covered):

| Qt module | Qt 5 package / rosdep key | Qt 6 package / rosdep key |
|---|---|---|
| Core, Gui, Widgets, Test, Concurrent, Network, Xml, OpenGL (Qt 6: also OpenGLWidgets) | `qtbase5-dev` / `qtbase5-dev` | `qt6-base-dev` / `qt6-base-dev` |
| Svg (Qt 6: also SvgWidgets) | `libqt5svg5-dev` / `libqt5-svg-dev` | `qt6-svg-dev` / `qt6-svg-dev` |
| Positioning | `qtpositioning5-dev` / `qtpositioning5-dev` | `qt6-positioning-dev` / `qt6-positioning-dev` |

(Qt 5's separate `Qt5OpenGL` module, `libqt5opengl5-dev`, is not needed: camp's `QOpenGL*` classes are in Qt5Gui.) All six keys resolve here with `rosdep resolve`. On noble the three Qt 6 packages exist (6.4.2, checked on packages.ubuntu.com); the Qt 5 ones are what the Jazzy CI installs today.

Decision: list **both majors, unconditionally, all as `<depend>`**, in format 2. Reasons: (1) it is what the sibling does and its reasoning holds here: `marine_colormap_widgets/package.xml` lists `qtbase5-dev` and `qt6-base-dev` with no condition and a comment citing its ADR-0003, because the build uses only the major `qt_gui_cpp` names and rosdep cannot know which; (2) format 3 `condition="$ROS_DISTRO == ..."` would need the format bump (part C's job), and a condition on `ROS_DISTRO` would be a second rule for the Qt major next to part C's "follow `qt_gui_cpp`", which can disagree; (3) it changes nothing CMake does, so it is valid on Jazzy today, and the cost (both Qt sets installed on both distros) is the cost the sibling already accepts; Qt 5 and Qt 6 development packages install side by side. `depend` rather than `build_depend`: the runtime libraries and the offscreen platform plugin the tests need must come with `rosdep install` for an exec-only install too. The `-dev` packages depend on their runtime libraries. The existing two keys change from `build_depend` to `depend`, which is the "runtime must come too" part of the direction and is stated in the commit message. Nothing else in `package.xml` changes in part A (the missing `rclcpp`, `tf2_ros`, `qt_gui_cpp`, etc. stay in part C).

Checked with a scratch copy: `rosdep keys --from-paths <dir> --ignore-src` lists all six, `rosdep resolve` resolves them (`qtbase5-dev`, `libqt5svg5-dev`, `qtpositioning5-dev`, `qt6-base-dev`, `qt6-svg-dev`, `qt6-positioning-dev`), and the file parses as XML. Why part A: it only adds or re-tags dependency keys, so it is valid on Jazzy as is, and rosdep should pick the Qt 6 packages up from now on without waiting for part C.

Part A: **13 code commits**, 19 distinct files (`vector_layer.cpp` twice; `mainwindow.ui` and `mainwindow.cpp` are two commits). Then records in their own commit(s) (`progress.md`, plan edits), never mixed with code.

## Moved out of part A

- **`cmake_minimum_required(VERSION 3.5.1)`** (`CMakeLists.txt:1`): not part A. Tested here: CMake 4.2.3 configures a project with `cmake_minimum_required(VERSION 3.5.1)` and prints only a deprecation warning ("will be removed from a future version"), no error; `marine_ais_msgs` (`3.8`) also configures here from scratch with only that warning. The Issue Review's statement that 4.2 rejects it is not reproduced. Changing it also moves camp's policy defaults, which is not "smallest change". It is a proposed issue (below). The owner may veto.
- `QtConcurrent::run` in `sonar_live_cache_layer.cpp:780,1390` (free functions first): already fine on Qt 6; untouched.
- `surveypatterndetails.cpp:28`, `retrieveData` (`map_item_mime_data`), `Qt5::` to `Qt::`, `ament_target_dependencies`, CMake Qt choice, ROS API guards: parts B and C, as listed above.

## Verification here

Machine: Ubuntu 26.04, GCC 15, Qt 5.15.18 and Qt 6.10.2 (now with `qt6-positioning-dev`), Rolling. camp cannot be configured as a package here (siblings unbuilt), so the check is per-file `g++ -fsyntax-only`.

**Method** (script kept in the session scratchpad; this is its content, so it can be rebuilt):

- Per file `f` (relative to the camp root), configuration `(Qt, std)` = `(5, c++17)`, `(5, c++20)`, `(6, c++20)`:
  `g++ -fsyntax-only -std=$STD -fPIC -I$(dirname f) -Itest -Isrc/camp -Isrc/camp_map -Isrc/camp_crash -I$GEN $QT_INCS $ROS_INCS $(pkg-config --cflags gdal) '-DCAMP_TEST_FIXTURE_DIR="/x"' f`
- `QT_INCS`: `-I/usr/include/x86_64-linux-gnu/qt{5,6}` plus `-I` of each `Qt*` module directory under it.
- `ROS_INCS` (Rolling): `-isystem` for every `/opt/ros/rolling/include/*`; for each of `/home/roland/project11/rolling/{underlay,core,platforms,sensors}/install/*/include` and `.../include/*`; `.../rolling/ui/src/marine_colormap/marine_colormap_widgets/include` and `marine_colormap/include` (not built, headers only); `/usr/include/eigen3`, `/usr/include/opencv4`. `marine_ais_msgs` is not built under `core/install`, so its headers were generated in the scratchpad (`cmake -S .../core/src/marine_ais/marine_ais_msgs -B <scratch> ... && cmake --install`) and its include directory added; nothing in the owner's trees is written.
- `uic` for every `.ui` into `$GEN` first (`/usr/lib/qt5/bin/uic`, `/usr/lib/qt6/libexec/uic`), so `ui_*.h` is current; this is how commit 7 is checked (the Qt 6 `ui_mainwindow.h` must compile in `mainwindow.cpp`). Files that `#include "x.moc"` get `moc` output generated into `$GEN/m`.
- Run on all 180 `.cpp` (`git ls-files 'src/*.cpp' 'test/*.cpp'`), `xargs -P 4`, about 1 minute per configuration.
- `(5, c++17)` is the Jazzy language level. Rolling's headers (`message_filters`, `class_loader`) need C++20, so under `(5, c++17)` some files fail on a Rolling header whatever camp does; those are listed as baseline noise. `(5, c++20)` separates that: Qt 5 headers, C++20. A Qt 5 compile against Rolling ROS headers is not a Jazzy build.
- Qt Positioning on Qt 6: installed now, so Qt 6 checks of files that include `QGeoCoordinate` run for real. What cannot be shown: linking, running, and anything about Qt 5.15.13 or GCC 13 (Jazzy's).

**Baseline before, and a dry run of the 13 changes on a scratch copy of the tree** (same script):

| Configuration | Pass / 180 before | After the changes | Newly failing | Failing files that remain |
|---|---|---|---|---|
| Qt 5.15, C++17 | 160 | 170 | none | 10, all parts B/C (Rolling header needs C++20 or ROS API) |
| Qt 5.15, C++20 | 163 | 173 | none | 7, all part B (`CreateTimerROS`, `subscribe`, `get_logging_directory`, `plugin.h`) |
| Qt 6.10, C++20 | 153 | 169 | none | 11: part B as above, plus `map_item_mime_data.{h,cpp}` and its two includers (`map.cpp`, `layer_list.cpp`) and `surveypatterndetails.cpp:28` (part C) |

Files that go from fail to pass on Qt 6.10 by this part: `projectview.cpp`, `mainwindow.cpp`, `vector_layer.cpp`, `raster_layer.cpp`, `gggs_tile_layer.cpp`, `occupancy_grid.cpp`, `polygon.cpp`, `vector_parse.cpp`, plus the eight tf2 files. On Qt 5 (C++17 or 20) they fix `vector_parse.cpp`, `mission_manager.cpp` (C++17) and the tf2 files. Commit 9 (`FutureRelease`) shows as `vector_layer.cpp` passing under C++20 (it failed under `(5, c++20)` before). Commits 8 and 10 are visible only in the per-commit runs below.

**During implementation**: after each commit run the script on that commit's files in all three configurations and write the before/after into the commit message or the progress entry (before = the files' result at the parent commit). Also, once, on the finished branch: the full 180-file run in all three configurations, which must show no newly failing file against the baseline above. Also `cmake -DSOURCE_DIR=<root> -P cmake/check_worker_alt_stacks.cmake`: it counts, per `.cpp`, non-comment lines matching `QtConcurrent::run[ \t]*\(` against non-comment `install_thread_alt_stack()` calls and fails if installs are fewer. The lambdas keep `QtConcurrent::run(` on the line (one per site, count unchanged) and the `install_thread_alt_stack()` call stays as the first statement of the worker member (the lambda only calls it), so the counts do not move; on the dry-run copy it prints `OK — 8 file(s) starting worker threads, all guarded`, as on the unchanged tree. Also `rosdep keys --from-paths . --ignore-src` and an XML parse for commit 13, and `pre-commit run --files <files>` (the repo's hooks: whitespace, `cmake-lint`, `yamllint`).

## Left for the Jazzy machine (list for the pull request body)

1. Cherry-pick the 13 code commits to `jazzy` and run `colcon build --packages-up-to camp` (Qt 5.15.13, GCC 13, C++17): the real compile of all lambdas, the `FutureRelease` constructor, `const OGRSpatialReference*` against GDAL 3.8, and the `.hpp` includes against Jazzy's tf2.
2. `colcon test --packages-select camp`: all gtests, including the layer teardown, vector and raster layer tests that exercise the five worker lambdas, and `check_worker_alt_stacks`.
3. `rosdep install --from-paths ... --ignore-src` on a clean Ubuntu 24.04: confirm the six Qt keys resolve and install (Qt 6.4.2 packages included) and that installing both majors does not change what CMake finds (it still calls `find_package(Qt5 ...)`).
4. Start the application once and open a vector layer and a raster layer on Jazzy, as a smoke test of the lambdas and the `mainwindow.ui` change (the render hint was ignored on 5.15 already, so no visual change is expected); the map zoom indicator uses `transform().m11()`.
5. Confirm the CI job (`ros:jazzy-ros-core`) is green for the cherry-picked branch; the Rolling CI is part D.

## Files to Change

| File | Change |
|------|--------|
| `src/camp_map/vector/vector_layer.cpp` | commits 1 and 9 |
| `src/camp_map/raster/raster_layer.cpp`, `raster/gggs_tile_layer.cpp`, `ros/grids/occupancy_grid.cpp`, `ros/geometry/polygon.cpp` | commits 2 to 5 |
| `src/camp/projectview.cpp`, `src/camp/mainwindow.ui`, `src/camp/mainwindow.cpp` | commits 6 to 8 |
| `src/camp_map/vector/vector_parse.cpp`, `src/camp/mission_manager/mission_manager.cpp` | commits 10, 11 |
| 8 files with tf2 includes (commit 12) | rename |
| `package.xml` | commit 13 |
| `.agent/work-plans/issue-248/` | records, separate commits |

## Prior Art

The survey (`/home/roland/project11/.notes/camp-qt6-survey.md`, section 2) found and trial-fixed the same sites on `8d44eb8` using the Qt 6 forms; this plan takes its both-version forms instead (its text says these forms were not compiled on either Qt, now they are compiled on Qt 5.15.18 and 6.10.2). `grid_map.cpp:86` is the in-tree precedent for the lambda. `marine_colormap_widgets/package.xml` (ADR-0003) is the precedent for both-major Qt keys. Upstream rqt/rviz `lyrical` do the Qt choice in CMake, which is part C.

## Serves

Goal: the Rolling port, rolker/unh_marine_autonomy#415 (camp has no goals document of its own written down; `.agents/README.md` is its guide). Design section: none.

## Design Picture

No change to the design picture. (The "Qt5" wording in `README.md`, `AGENTS.md` and `.agents/README.md` is changed with part C.)

## Principles Self-Check

| Principle | Consideration |
|---|---|
| Only what's needed | Each change is a build break on Qt 6 or Rolling (or the missing dependency key the owner asked for); deprecation warnings (18 Qt 6 sites) and the QList audit stay out. |
| Smallest change / no refactoring | Lambdas wrap the existing call; no signature changes; `cmake_minimum_required` moved out as a warning-only clean-up. |
| Code and records separate | 13 code commits, none touching `.agent/`; records in their own commits. |
| A change is tested before it is claimed | Baseline taken, dry run shows no newly failing file, remaining failures named; what only Jazzy can show is listed. |

## ADR Compliance

| ADR | Triggered | How addressed |
|---|---|---|
| camp ADR-0002 (`camp_map` ROS-free) | Yes | Lambdas and includes added in `camp_map` use no ROS. `camp_map/ros/*` already holds ROS code. |
| marine_colormap ADR-0003 (Qt major follows `qt_gui_cpp`) | Yes | `package.xml` lists both majors as the sibling does; the choice stays in part C. |
| camp #217 alt-stack rule | Yes | Workers keep `install_thread_alt_stack()` as first statement; `check_worker_alt_stacks` verified (above). |
| workspace ADR-0013 | Yes | One `## Plan Authored` entry. |

## Consequences

| If we change... | Also update... | Included? |
|---|---|---|
| `package.xml` Qt keys | CI installs through `rosdep`, no separate list | Nothing else to update |
| `QtConcurrent::run` call sites | `cmake/check_worker_alt_stacks.cmake` counts | Checked, no change needed |
| `.ui` | generated header only (AUTOUIC) | Yes |
| tf2 includes | none (headers only) | Yes |

## Open Questions

- Question for the owner: `cmake_minimum_required(VERSION 3.5.1)` is moved out of part A because CMake 4.2.3 only warns. Veto if you want it in part A (it would be commit 14, `3.10`, whose side effect is newer policy defaults).
- Proposed issues (title and a few lines; not part A):
  1. "camp: raise `cmake_minimum_required` from 3.5.1" — CMake 4.2 warns that < 3.10 will be removed; a one-line change but it changes policy defaults, so it needs a build and test on both distros.
  2. "camp: clear the Qt 6 deprecation warnings (18 sites)" — `QVariant::type()`, `stateChanged`, `QDomDocument::setContent`, `[=]` capturing `this`, redundant `constexpr` redeclarations, `qsizetype` narrowing.
  3. "camp: audit references into `QList` for Qt 6 contiguity" — 87 uses; a reference held across an insert no longer survives.
  4. "camp: move `rqt_helm_manager` to its own package" — it is the only thing tying camp's Qt major to ROS.
  5. "camp: what was `surveypatterndetails.cpp:28` meant to do" — it passes an alignment value to the bool setter `setAutoCompletion`; part C will only guard it for Qt 5.
  6. "marine_ais: `marine_ais_msgs` shows `AMENT_IGNORE` in `rolling/core/build`" — cause not found: it configures here from a clean directory with only a deprecation warning, so the earlier failure needs another look (not camp's issue).

## Estimated Scope

Single pull request to `rolling` (13 code commits plus records), cherry-picked to `jazzy` by the Jazzy machine's agent.
