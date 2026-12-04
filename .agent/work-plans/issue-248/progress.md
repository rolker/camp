---
issue: 248
---

# Issue #248 — Port camp to ROS 2 Rolling and Qt 6

## Issue Review
**Status**: complete
**When**: 2026-12-02 13:36 -05:00
**By**: Claude Code Agent (claude-sonnet-5-5)

**Issue**: #248

### Scope Assessment

**Well-scoped?** Yes as a tracking issue, No as a single PR. The survey's finding (one source tree builds on Qt 5/Jazzy and Qt 6/Rolling) still holds, but the work is several independent changes and should land as several `Part of #248` pull requests (split below). Its counts are stale (see Stale items).
**Right repo?** Yes (camp). The `marine_colormap_widgets` prerequisite is done: rolker/marine_colormap#26 closed, and the hosted clone `/home/roland/project11/rolling/ui/src/marine_colormap` is on `rolling` at `12ba15f` (its package.xml selects Qt 5 or 6 by the major `qt_gui_cpp` uses, ADR-0003). It is NOT built here: `rolling/ui/install` does not exist.
**Serves**: none written down for camp (no goals check made); it serves the Rolling port, rolker/unh_marine_autonomy#415.
**Design picture?** No change to how the parts fit. The rqt_helm_manager placement question (decision 2) can stay as is for the port.
**Dependencies**: marine_ais_msgs (see Build state), unh_marine_navigation Nav2 port for runtime/CI, `qt6-positioning-dev` (owner's sudo).

**Stale items (sampled against the tree at `8637172`, jazzy 66 commits past `8d44eb8`)**
- `Qt5::` references: 175 (issue 154). `ament_target_dependencies` calls: 24 (issue 20). tf2/LinearMath `.h` includes: 10 lines in 8 files (issue 11 lines). `.cpp` files: 180 (issue 166). `Q_OBJECT` headers: 83 (issue 78). The syntax-check table and "33 of 33 tests" were not re-run and do not cover the ~14 new files.
- `QtConcurrent::run(this, &C::fn, ...)` lines moved: `vector_layer.cpp:132`, `raster_layer.cpp:181`, `gggs_tile_layer.cpp:542`, `occupancy_grid.cpp:150`, `polygon.cpp:67`. `grid_map.cpp` already uses a lambda (line 86), so 5 sites remain, not 6. The two new `QtConcurrent::run` calls in `sonar_live_cache_layer.cpp` (780, 1390) pass a free function first and are fine on Qt 6.
- Still at the stated place: `projectview.cpp:58` (`matrix()`), `mainwindow.ui:175`, `surveypatterndetails.cpp:28`, `map_item_mime_data.{h,cpp}:24/20`, `crash_log_path.cpp:22`, `node_thread.cpp` (camp:33, camp_map:27) and `test_topic_bridge.cpp:135` (`CreateTimerROS`), `rqt_helm_manager.h:4` (`plugin.h`). Not re-checked: `vector_layer.cpp:237`, `tf_dispatcher.h:61`, `topic_bridge.h:125`, `vector_parse.cpp:686`, `mission_manager.cpp:99`.
- `CMakeLists.txt` also has `cmake_minimum_required(VERSION 3.5.1)`, which CMake 4.2 on this machine rejects (marine_ais_msgs, `3.8`, is already unbuilt for that reason). The survey did not list it; it is a version-neutral one-line fix needed on Rolling.
- The statement that Nav2 and `grid_map_ros` are not available is out of date for this machine: `nav2_msgs`, `nav2_*`, `grid_map_*` are installed under `rolling/underlay/install`.
- `.github/workflows/ci.yml` triggers only on `jazzy` and uses `ros:jazzy-ros-core`; a `rolling` branch gets no CI until a job is added.

**Build state on this machine today** (Ubuntu 26.04, Rolling, Qt 5.15.18 and 6.10.2, GDAL 3.12.2)
- Installed and usable: `marine_autonomy` (headers `gggs.h`, `gz4d_geo.h` present), `marine_interfaces`, `marine_tiled_raster_store`, `marine_nav_interfaces`, `marine_nav_tasks`, `marine_nav_utilities`, `nav2_msgs`, `grid_map_ros` and `grid_map_core`; from `/opt/ros/rolling`: `marine_sensor_msgs`, `rqt_gui_cpp`, `qt_gui_cpp`, `message_filters`, `pluginlib`, `tf2_geometry_msgs`, `rosgraph_msgs`.
- Not built: `marine_colormap`, `marine_colormap_widgets` (sources present, no `ui/install`), and `marine_ais_msgs` (`core/build/marine_ais_msgs` carries `AMENT_IGNORE`; its CMake fails on `cmake_minimum_required(3.8)` under CMake 4). `find_package(marine_ais_msgs REQUIRED)` therefore stops a full camp configure. Both are outside camp; the first two only need a build here, the third needs a fix in rolker/marine_ais.
- `qt6-positioning-dev` is not installed (candidate 6.10.2-1 available). Without it a Qt 6 configure of camp fails at `Positioning`. So today: Qt 5 / Jazzy-form checks and `g++ -fsyntax-only` of individual files against Qt 6 and Rolling headers can be done; a Qt 6 configure, build or test of camp cannot. After the owner installs it (and marine_colormap and marine_ais_msgs are built), the whole package could in principle configure and build here, since the Nav2 and marine_nav_tasks packages the issue called unported are present in the install trees; this is untested.
- Jazzy cannot be built here; every Qt 5 / Jazzy claim is verified only by the Jazzy machine.

**Question 4 (`surveypatterndetails.cpp:28`)**: the smallest both-distro change that needs no answer is to leave the line byte-for-byte unchanged and put `#if QT_VERSION < QT_VERSION_CHECK(6,0,0)` around it with a comment, preserving Qt 5 behaviour exactly (on Qt 5 `setAutoCompletion(bool)` is a no-op-like call with an alignment cast to bool). Do not guess `setCurrentIndex`: that changes behaviour. File the question as a follow-up issue.

### Principle Alignment

| Principle | Status | Notes |
|---|---|---|
| Only what's needed | Watch | Eighteen Qt 6 warning sites and the QList-contiguity audit should stay out of the port; propose them as issues. |
| Smallest change / no refactoring | Action needed | The issue's "Decisions needed" 2 (moving `rqt_helm_manager` to its own package) is a restructuring; keep it inside camp for the port and make the split a proposed issue. |
| Code and records separate | Watch | Each part: code commit, CI commit, `.agent/` records in their own commits. |

### ADR Applicability

| ADR | Triggered | Notes |
|---|---|---|
| marine_colormap ADR-0003 (Qt major follows `qt_gui_cpp`) | Yes | Decision 1 is effectively answered by marine_colormap#26; camp should use the same rule so both agree. |
| ADR-0013 | Yes | Progress entries, one per phase. |

### Consequences

- `.agents/README.md`, `AGENTS.md`, `README.md` say "Qt5"; update with the Qt selection part.
- `package.xml` omits `rclcpp`, `tf2_ros`, `visualization_msgs`, `std_msgs`, `rosgraph_msgs`, `qt_gui_cpp` that CMake finds; add with the package.xml part.

### Recommendations

- Part A, valid on Qt 5/Jazzy today, one commit per fix: five `QtConcurrent::run` lambdas, `transform().m11()`, drop `HighQualityAntialiasing` from the `.ui`, aggregate-with-deleted-copy constructor, GDAL `const`, `<iomanip>`, tf2 `.hpp` renames, `cmake_minimum_required`. Verify here by the Rolling headers `g++ -fsyntax-only` per file and the existing ROS-free Qt 5 test build; Jazzy machine builds the lot.
- Part B, ROS API on both distros: the 20+ `ament_target_dependencies` replacements (`target_link_libraries` with `ament_target_dependencies`-free form is valid on Jazzy), `CreateTimerROS`, `MessageFilter`, `Subscriber::subscribe`, `get_log_directory`, `rqt_gui_cpp/plugin` `__has_include`. Verify here by syntax-check against Rolling headers; full link needs Part C and the missing packages.
- Part C, Qt selection: follow `qt_gui_cpp` as marine_colormap does, versionless `Qt::` targets, per-major components (OpenGL, SvgWidgets on Qt 6), `retrieveData` guard, the `surveypatterndetails.cpp:28` guard above, conditional `package.xml` keys and the missing deps. Verifiable here only after `qt6-positioning-dev` is installed and `marine_colormap(_widgets)` is built; Qt 5 regression is a Jazzy-machine check.
- Part D, CI: `rolling` branch trigger plus a Rolling job (Nav2 and grid_map are source builds there). Separate commit; cannot be verified locally.
- Part E, operator test (High-DPI, Wayland, saved window state, QList) by a person on Rolling; new issues for anything found.
- Blocked outside camp: `marine_ais_msgs` build failure under CMake 4 (rolker/marine_ais, owner's call to fix or ignore); `marine_colormap` build on this machine; `qt6-positioning-dev` install (owner's sudo); rolker/unh_marine_autonomy#418 for `gz4d_geo.h` under GCC 15 (the installed header exists, check whether it compiles).
- Re-run the 180-file syntax check on the current tree before Part A so the sets of failing sites are current rather than inherited from `8d44eb8`.

### Actions
- [ ] The issue's "Decisions needed" 2 (moving `rqt_helm_manager` to its own package) is a restructuring; keep it inside camp for the port and make the split a proposed issue.
- [ ] Part A, valid on Qt 5/Jazzy today, one commit per fix: five `QtConcurrent::run` lambdas, `transform().m11()`, drop `HighQualityAntialiasing` from the `.ui`, aggregate-with-deleted-copy constructor, GDAL `const`, `<iomanip>`, tf2 `.hpp` renames, `cmake_minimum_required`. Verify here by the Rolling headers `g++ -fsyntax-only` per file and the existing ROS-free Qt 5 test build; Jazzy machine builds the lot.
- [ ] Part B, ROS API on both distros: the 20+ `ament_target_dependencies` replacements (`target_link_libraries` with `ament_target_dependencies`-free form is valid on Jazzy), `CreateTimerROS`, `MessageFilter`, `Subscriber::subscribe`, `get_log_directory`, `rqt_gui_cpp/plugin` `__has_include`. Verify here by syntax-check against Rolling headers; full link needs Part C and the missing packages.
- [ ] Part C, Qt selection: follow `qt_gui_cpp` as marine_colormap does, versionless `Qt::` targets, per-major components (OpenGL, SvgWidgets on Qt 6), `retrieveData` guard, the `surveypatterndetails.cpp:28` guard above, conditional `package.xml` keys and the missing deps. Verifiable here only after `qt6-positioning-dev` is installed and `marine_colormap(_widgets)` is built; Qt 5 regression is a Jazzy-machine check.
- [ ] Part D, CI: `rolling` branch trigger plus a Rolling job (Nav2 and grid_map are source builds there). Separate commit; cannot be verified locally.
- [ ] Part E, operator test (High-DPI, Wayland, saved window state, QList) by a person on Rolling; new issues for anything found.
- [ ] Blocked outside camp: `marine_ais_msgs` build failure under CMake 4 (rolker/marine_ais, owner's call to fix or ignore); `marine_colormap` build on this machine; `qt6-positioning-dev` install (owner's sudo); rolker/unh_marine_autonomy#418 for `gz4d_geo.h` under GCC 15 (the installed header exists, check whether it compiles).
- [ ] Re-run the 180-file syntax check on the current tree before Part A so the sets of failing sites are current rather than inherited from `8d44eb8`.

## Checkpoint
**Status**: complete
**When**: 2026-12-02 13:36 -05:00
**By**: Claude Code Agent (claude-fable-5-2)
**Decided-by**: host (the review's actions change how the issue is delivered, not what it is for)
**After**: issue-actions
**Decision**: proceed

The issue stays as the tracking issue and is delivered in parts, each a pull request to `rolling` saying `Part of #248`, as the Issue Review at `869b6e0` proposes. This drive's first part is **part A: the changes that are valid on Qt 5 and Jazzy today** (the five `QtConcurrent::run` lambdas, `transform().m11()`, the removed `.ui` flag, the aggregate's constructor, the GDAL `const`, `<iomanip>`, the tf2 `.hpp` renames, `cmake_minimum_required`), one fix per commit, each written to build on both distros. It needs nothing installed: it is checked here by per-file `g++ -fsyntax-only` against Qt 5, Qt 6 and Rolling headers, and built and tested on the owner's Jazzy machine when backported. Parts B (ROS API guards and `ament_target_dependencies`), C (Qt selection; needs `qt6-positioning-dev`, which the owner has been asked to install, and a local build of marine_colormap), D (CI) and E (the operator's hands-on test) follow.

Host decisions within the review's actions, open to the owner's veto: `rqt_helm_manager` stays inside camp for the port (splitting it out would be a proposed issue); the Qt major is chosen as marine_colormap chooses it (rolker/marine_colormap#26); `surveypatterndetails.cpp:28` (`setAutoCompletion` given an alignment value) is not guessed at: it is left for part C, guarded for Qt 5 only, and the question in the issue stays the owner's. The counts in the issue body are stale against `8637172` (the review lists them); the plan uses the tree, not the issue's numbers.

## Plan Authored
**Status**: complete
**When**: 2026-12-02 13:52 -05:00
**By**: Claude Code Agent (claude-sonnet-5-5)
**Plan**: `.agent/work-plans/issue-248/plan.md` at `fcfc48a`

Part A is 13 code commits (19 files): five `QtConcurrent::run` lambdas, `transform().m11()`, the `.ui` render hint, the unused `QOpenGLWidget` include, the `FutureRelease` constructor, GDAL `const`, `<iomanip>`, the tf2 `.hpp` renames, and the Qt rosdep keys in `package.xml`. Parts B to E are an overview only. Verified here by per-file `g++ -fsyntax-only` (Qt 5.15/C++17, Qt 5.15/C++20, Qt 6.10/C++20, Rolling includes, `uic` run): baseline 160/163/153 of 180 pass, dry run 170/173/169, nothing newly failing, remaining failures belong to parts B and C. `cmake_minimum_required` is moved out (CMake 4.2.3 only warns; owner may veto).

Owner direction recorded (via the coordinator, 2026-12-02): "the qt6 dep has been installed. Make sure it gets added to the proper places in the package so rosdep picks it up". Handled as commit 13 in part A: `package.xml` is the only place camp declares dependencies (CI uses rosdep, no other list); all six keys (`qtbase5-dev`, `libqt5-svg-dev`, `qtpositioning5-dev`, `qt6-base-dev`, `qt6-svg-dev`, `qt6-positioning-dev`) listed unconditionally as `depend`, following the sibling marine_colormap_widgets; keys verified with `rosdep resolve` and rosdistro `base.yaml`.

Left for the Jazzy machine: the real Qt 5 build and test run, rosdep on Ubuntu 24.04, an application smoke test, CI (numbered list is in the plan).

## Plan Review
**Status**: complete
**When**: 2026-12-02 13:56 -05:00
**By**: Claude Code Agent (claude-opus-5-5)
**Verdict**: ready

**Issue**: #248 — Port camp to ROS 2 Rolling and Qt 6
**Plan**: `.agent/work-plans/issue-248/plan.md` at `fcfc48a`
**Branch**: `feature/issue-248`
**Repository**: rolker/camp

### Evaluation

| Dimension | Verdict | Notes |
|---|---|---|
| Scope | Good | Part A only, 13 one-fix commits in 19 files, every one a build break on Qt 6 / Rolling (or the owner-directed rosdep keys). Parts B to E are overview only. |
| Issue alignment | Good | Covers the Issue Review's part A list except `cmake_minimum_required`, moved out with a reproduced reason (below). Owner's Qt 6 rosdep direction answered by commit 13. Serves: "Goal: the Rolling port, rolker/unh_marine_autonomy#415 (camp has no goals document of its own written down; `.agents/README.md` is its guide). Design section: none." |
| File targeting | Good | Every site re-read at `fb2e9de`: the five `run(this, &C::fn, ...)` lines, `projectview.cpp:58`, `mainwindow.ui:175`, `mainwindow.cpp:7` (only `QOpenGLWidget` use in file and header), `FutureRelease` at `vector_layer.cpp:231-238`, `vector_parse.cpp:686`, `mission_manager.cpp:99,107`, and the 11 tf2 `.h` lines in 8 files (grep finds no others; `tf2_ros/*.h` still exist on Rolling). |
| Consequences | Good | Alt-stack check counts unchanged (one `QtConcurrent::run(` line per site, `install_thread_alt_stack()` stays first in each worker). No other dependency list (CI uses rosdep). |
| Principle alignment | Good | Smallest both-distro text, no refactoring, code and records separate. No new tests: each fix is a compile break, and the existing gtests (`test_grid_layer_visibility`, `test_layer_draw_class`, the `test_gggs_*` and vector tests) run every touched worker on Jazzy. |
| ADR compliance | Good | camp ADR-0002 (camp_map ROS-free) kept; marine_colormap ADR-0003 followed for the keys; #217 alt-stack rule kept; ADR-0013 entries. |
| ROS conventions | Good | Format-2 `<depend>` on system rosdep keys is valid; tf2 `.hpp` names are the current upstream names (all five exist on geometry2 `jazzy`, re-checked with `gh api`). |

### Checks made for the host's questions

1. **Both distros, no behaviour change.**
   - Lambdas: Qt 5.15 `run(Functor)` returns `QFuture<decltype(functor())>`, so `QFuture<LoadResult>` (vector, raster) and `QFuture<void>` (gggs, occupancy, polygon) are unchanged and match `future_watcher_` / `process_future_`. `this` is captured as the member-pointer form stored it; the workers are joined in the destructors either way. Arguments are captured by copy, as the member-pointer form copied them (`filename` QString, `grid` message, `data` shared_ptr; gggs init-captures snapshot the two members at the call, as before). `grid_map.cpp:86` is the in-tree precedent that already builds on Jazzy.
   - `matrix()` to `transform()`: Qt 5 `QGraphicsView::matrix()` is `transform().toAffine()`, which copies m11 unchanged, so the value is identical under rotation or shear. ProjectView only scales anyway (`scale(1,-1)`, wheel zoom).
   - `FutureRelease`: a local struct in `loadFinished()`, initialised once (`release_future{future_watcher_}`), no designated init anywhere. C++17 counts a deleted copy constructor as user-declared, not user-provided, so it is an aggregate there today. With the explicit constructor the same braces are direct-list-init in C++17 and C++20.
   - GDAL `const`: `OGRCreateCoordinateTransformation(const OGRSpatialReference*, ...)` and `GetName() const` (header read here). The only other use in scope is `projected->GetName()`.
   - Render hint: the viewport is never set to OpenGL (`setViewport` not used), and nothing reads `renderHints()` back, so dropping the deprecated 0x08 bit changes nothing on 5.15.
2. **`package.xml`.** All nine keys involved resolve with `rosdep resolve --os=ubuntu:noble`: the six Qt keys, plus `libgdal-dev`, `libqt5-opengl-dev` and `opengl`. The Qt CMake configs map to the three packages per major (`dpkg -S`; Qt6 OpenGL, OpenGLWidgets, Concurrent, Xml and Test are in `qt6-base-dev`). The GL headers come in through `qtbase5-dev` and `qt6-base-dev`, which depend on `libgl-dev`, so no OpenGL key is missing. It is harmless today. Installing the other major does not change `find_package(Qt5 ...)`. The sibling's `jazzy` branch (`origin/jazzy`, 2026-11-23) already lists `qt6-base-dev`, and camp's Jazzy CI clones it and runs `rosdep install --from-paths src`, so Jazzy CI already installs Qt 6 base. Part C's rule is unaffected, as ADR-0003 says: "the build uses only the one `qt_gui_cpp` names". Format 2 allows unconditional `<depend>`. No condition is needed.
3. **Verification.** The per-file method is sound: the same script, include set and flags both times, and moc regenerated per file. Every touched `.cpp` passes in all three configurations after the change except `mainwindow.cpp` under (Qt 5, C++17), which fails before and after on Rolling's `message_filters` `concept`. See finding 2.
4. **`cmake_minimum_required`.** Reproduced with CMake 4.2.3 in a scratch dir: `VERSION 3.5.1` configures with only the deprecation warning, and `VERSION 3.4` is a hard error. CMake 4 removed compatibility below 3.5 only; 3.5 to 3.10 is deprecated, not removed. It is safe to leave for this part, and the proposed issue is the right place for it.
5. **Jazzy list.** Complete for part A. `rolling` contains `jazzy`'s head `8637172`, so the 13 commits should cherry-pick cleanly. Item 2's gtests cover all five workers, including occupancy grid and polygon (`test_grid_layer_visibility`, `test_layer_draw_class`).

### Findings

1. **[Verification] Minor**: `syncheck.sh` runs `uic` once per output dir (`$OUT/gen/.done`). A per-commit before/after run that reuses an output dir compiles `mainwindow.cpp` against a stale `ui_mainwindow.h`, and then commit 7 is not checked. The plan should say that each run uses a fresh output dir, or deletes `.done`.
2. **[Verification] Minor**: a pass/fail count cannot show anything about a touched file that fails both before and after. `mainwindow.cpp` (commits 7 and 8) is the only such file, under (Qt 5, C++17). The plan should name it as covered by (Qt 5, C++20) and (Qt 6, C++20) instead, so "each touched file in all three configurations" is not claimed for it.
3. **[Consequences] Info**: on Qt 5 the lambda form copies a captured `OccupancyGrid` message up to three times: the capture, the by-value `run(Functor)` parameter, and the `StoredFunctorCall0` member. The member-pointer form copied it once. Behaviour is the same and the cost is small at grid rates. It can be noted in commit 4's message. Not a blocker.
4. **[Consequences] Info**: ADR-0003's consequence ("`qtbase5-dev` must go when Rolling moves to an Ubuntu without Qt 5") now applies to camp's three Qt 5 keys too. Worth one line in commit 13's message.
5. **[Scope] Info**: `libgdal-dev` stays a `build_depend`. The plan's "runtime must come too" reasoning applies to GDAL as well, but the owner's direction was about Qt, so it is out of part A. It is a candidate for the proposed-issue list, not a change here.

### Summary

Ready. All 13 changes are valid text on Qt 5.15 / C++17 and Qt 6.10 / C++20 and change no behaviour. The `package.xml` commit matches the sibling and is already exercised by Jazzy CI through `marine_colormap_widgets`. The two verification notes are small additions to the method, not blockers.

### Recommended Actions

- [ ] State in the plan or the implementation notes that each per-commit syntax-check run uses a fresh output dir, so `uic` runs again.
- [ ] Name `mainwindow.cpp` under (Qt 5, C++17) as a known before-and-after failure, covered by the C++20 configurations.
- [ ] Optional: in commit 13's message, mention the ADR-0003 consequence that the Qt 5 keys are dropped when Rolling's Ubuntu loses Qt 5. In commit 4's message, mention the extra copies on Qt 5.

## Checkpoint
**Status**: complete
**When**: 2026-12-02 13:56 -05:00
**By**: Claude Code Agent (claude-opus-5-5)
**Decided-by**: host (the plan review's verdict is ready; its two minor findings are verification method and go to the implementation as corrections)
**After**: plan
**Decision**: proceed

Plan `fcfc48a`, Plan Review `d3dc5a8` (ready). Corrections for the implementation: a fresh output directory for every syntax-check run so `uic` regenerates; name `mainwindow.cpp` under Qt 5 / C++17 as a known before-and-after failure (Rolling's `message_filters` needs C++20), covered by the two C++20 configurations. The two info items become one line each in commit messages (commit 4: the occupancy-grid lambda may copy the message up to three times on Qt 5; commit 13: drop the Qt 5 keys when Rolling's Ubuntu no longer has Qt 5, as ADR-0003 of marine_colormap says). `libgdal-dev` build-only goes on the proposed-issue list. `cmake_minimum_required` stays out of part A (owner asked; no answer yet; the review confirms CMake 4 only warns from 3.5 up).

## Implementation
**Status**: complete
**When**: 2026-12-02 14:10 -05:00
**By**: Claude Code Agent (claude-opus-5-5)
**Branch**: feature/issue-248 at `12da6d6`

Part A of #248: the plan's 13 commits (`fcfc48a`, with the corrections of the Plan Review `d3dc5a8` and the Checkpoint after it), in the plan's order, one fix each, code only. Then commits 14 and 15 on the owner's direction that arrived during this pass, verbatim: "cmake minimum and simlar setting like c++ version can be raised to what jazzy supports". It replaces correction 6 (`cmake_minimum_required` out of part A). This entry is the only `.agent/` change, in its own commit. Nothing pushed, nothing posted.

### Commits

| # | Hash | Subject |
|---|---|---|
| 1 | `a07eed5` | vector_layer: start the loader through a lambda |
| 2 | `0d9e228` | raster_layer: start the loader through a lambda |
| 3 | `15f23a7` | gggs_tile_layer: start the tile loader through a lambda |
| 4 | `b57eea6` | occupancy_grid: start the processing through a lambda (message notes the up-to-three copies on Qt 5) |
| 5 | `2d5c212` | polygon: start the processing through a lambda |
| 6 | `5914e99` | projectview: read the scale from transform() |
| 7 | `b8235d2` | mainwindow.ui: drop the HighQualityAntialiasing render hint |
| 8 | `f486e31` | mainwindow: remove the unused QOpenGLWidget include |
| 9 | `398d346` | vector_layer: give FutureRelease a constructor |
| 10 | `fa65ce2` | vector_parse: hold the layer's spatial reference as const |
| 11 | `2823835` | mission_manager: include <iomanip> for std::setprecision |
| 12 | `036b5cf` | Include the tf2 headers by their .hpp names (11 lines, 8 files) |
| 13 | `d21c597` | package.xml: declare the Qt 5 and Qt 6 rosdep keys (message quotes the owner's direction and says the Qt 5 keys go when Rolling's Ubuntu loses Qt 5, per marine_colormap ADR-0003) |
| 14 | `ad72b7d` | Raise cmake_minimum_required to 3.28, Jazzy's CMake |
| 15 | `12da6d6` | Build as C++20 |

Differences from the plan: commit 13 adds a three-line XML comment above the six keys (why both majors, why `depend`), as the sibling `marine_colormap_widgets/package.xml` has; otherwise the keys are exactly the plan's. Commits 14 and 15 are new (owner's direction). Every commit message ends with `Part of #248`.

### Commits 14 and 15 (owner's direction)

- **14**: noble ships `cmake` 3.28.3 (packages.ubuntu.com `noble`; no `noble-updates` entry), so `VERSION 3.28`. That turns CMP0066 to CMP0155 NEW. I read them against `CMakeLists.txt`. The `cmake/*.cmake` checks run with `-P` and set no policy, so they are unaffected. I configured camp's CMake here before and after, on Rolling, with marine_colormap(_widgets) built into the scratchpad, the scratch `marine_ais_msgs`, and a scratch stand-in for the removed `ament_target_dependencies`. The configure output is identical except for the 3.5.1 deprecation warning. The cache differs only by the legacy `_LIB_DEPENDS` entries that CMP0073 drops. Generation stops in both runs on the Qt 5/Qt 6 target mix, which is part C. Policies that touch what camp uses: CMP0128 (the `-std=gnu++NN` flag is still added, because the standard is above GCC's default); CMP0151 (the AUTOGEN include directory becomes a system include, so warnings inside generated moc/ui headers are hidden); CMP0155 (C++20 module scanning, Ninja with GCC 14 or later only: a C++20 test project here with CMake 4.2.3 and GCC 15 under colcon's default Unix Makefiles does not scan). CMP0072 (GLVND) is moot: camp does not call FindOpenGL, and Qt 6's config sets its own policies. The rest cover commands, modules or generators camp does not use. None changes camp's build behaviour beyond those notes.
- **15**: `CMAKE_CXX_STANDARD` 17 to 20. GCC 13 (noble `g++` 4:13.2.0) supports it, and Rolling's headers need it. Evidence: in the full run below, no file passes under (Qt 5, C++17) and fails under (Qt 5, C++20). The source has no `u8` literals and no library features C++20 removed. `CMAKE_CXX_EXTENSIONS` is unset, so the flag is `gnu++20`, as it was `gnu++17` (the syntax check uses `-std=c++20`).
- **Similar settings, considered and left**: `package.xml` `format="2"`: Jazzy supports format 3, but the plan gives the format change to part C together with any conditional keys, and nothing needs it now (owner may want it raised here; see Owner decisions). `CMAKE_CXX_STANDARD_REQUIRED` and `CMAKE_CXX_EXTENSIONS`: not set; adding them would be new settings, not raised ones. `cmake_policy` calls: none. `find_package(Qt5 5.15 ...)` and the `VERSION_LESS 5.15.0` check: already Jazzy's Qt 5.15. `if(CMAKE_VERSION VERSION_LESS "3.7.0")` (`CMakeLists.txt:40`): unreachable after commit 14 and left as it is (removing it is clean-up; listed as a proposed issue).

### Before/after, per-file `g++ -fsyntax-only` (180 `.cpp`)

Before = `e9bbbcf`, after = `12da6d6`. Each run used a fresh output directory, so `uic` regenerated every time. Rolling ROS includes; `xargs -P 4`.

| Configuration | Pass before | Pass after | Newly failing | Still failing (part) |
|---|---|---|---|---|
| Qt 5.15, C++17 | 160 | 170 | none | 10: `collision_monitor{,_manager}`, `crash_log_path`, `footprint{,_manager}`, `rqt_helm_manager`, `mainwindow`, both `node_thread`, `test_topic_bridge`. Rolling headers need C++20, or ROS API (B). |
| Qt 5.15, C++20 | 163 | 173 | none | 7: `collision_monitor`, `crash_log_path`, `footprint`, `rqt_helm_manager`, both `node_thread`, `test_topic_bridge` (B) |
| Qt 6.10, C++20 | 153 | 169 | none | 11: the 7 above (B), `map_item_mime_data`, `map`, `layer_list`, `surveypatterndetails` (C) |

Touched files, before>after, in (Qt 5, C++17) / (Qt 5, C++20) / (Qt 6, C++20):

| File (commit) | 5/17 | 5/20 | 6/20 |
|---|---|---|---|
| `vector_layer.cpp` (1, 9) | P>P | F>P | F>P |
| `raster_layer.cpp` (2) | P>P | P>P | F>P |
| `gggs_tile_layer.cpp` (3) | P>P | P>P | F>P |
| `occupancy_grid.cpp` (4) | P>P | P>P | F>P |
| `polygon.cpp` (5) | P>P | P>P | F>P |
| `projectview.cpp` (6) | P>P | P>P | F>P |
| `mainwindow.cpp` (7, 8) | F>F (known: Rolling `message_filters` needs C++20; covered by the two C++20 columns) | P>P | F>P |
| `vector_parse.cpp` (10) | F>P | F>P | F>P |
| `mission_manager.cpp` (11) | F>P | P>P | P>P |
| 8 tf2 files (12) | F>P | F>P | F>P |

Per-commit checks for the two commits the full run cannot isolate:
- Commit 9: at commit 1 (`a07eed5`), `vector_layer.cpp` still fails on (Qt 5, C++20) and (Qt 6, C++20) at `FutureRelease` (`cannot convert ... to const FutureRelease&`).
- Commit 8: the script puts every Qt 6 module directory on the include path, so `mainwindow.cpp` passes at commit 7 even with the include. With `QtOpenGLWidgets` dropped from the path (camp does not link that module), it fails at commit 7 (`QOpenGLWidget: No such file or directory`) and passes at commit 8.

`package.xml`, `mainwindow.ui` (through the regenerated `ui_mainwindow.h`) and `CMakeLists.txt` are covered by the checks below.

### Other checks here

- `cmake -DSOURCE_DIR=. -P cmake/check_worker_alt_stacks.cmake`: `OK — 8 file(s) starting worker threads, all guarded`.
- `rosdep keys --from-paths . --ignore-src` lists all six Qt keys. `rosdep resolve`, here and with `--os=ubuntu:noble`: `qtbase5-dev`→`qtbase5-dev`, `libqt5-svg-dev`→`libqt5svg5-dev`, `qtpositioning5-dev`→`qtpositioning5-dev`, `qt6-base-dev`, `qt6-svg-dev`, `qt6-positioning-dev`→same names. `rosdep check --from-paths . --ignore-src`: "All system dependencies have been satisfied". The one error is `marine_nav_tasks`, a workspace package outside the given path. Nothing installed.
- `package.xml` parses as XML; `git diff --check` is clean. `pre-commit` is not installed on this machine and no hook is installed in the clone, so the repo's hooks did not run.
- CMake configure of camp at the 3.5.1/C++17 tree and after each of commits 14 and 15, as described above (configure only).

**Not built, linked or run here**: camp was not built or linked, and no test ran, on either distro. Generation fails on Rolling until parts B and C land. Nothing was checked against Jazzy's headers, Qt 5.15.13, GCC 13, GDAL 3.8 or CMake 3.28. The CMake checks used CMake 4.2.3 with `cmake_minimum_required` set to 3.28. The application was not started.

### Left for the Jazzy machine (for the pull request body)

1. Cherry-pick the 15 code commits to `jazzy` and run `colcon build --packages-up-to camp` (Qt 5.15.13, GCC 13, CMake 3.28.3). This is now a C++20 build: the first build of camp with C++20 against Jazzy's headers, and the real compile of the five lambdas, the `FutureRelease` constructor, `const OGRSpatialReference*` against GDAL 3.8 and the tf2 `.hpp` includes. Also the first configure with `cmake_minimum_required(VERSION 3.28)`: check that it brings no new configure warning.
2. `colcon test --packages-select camp`: all gtests, including the layer teardown, vector and raster tests that run the five worker lambdas, and `check_worker_alt_stacks`.
3. `rosdep install --from-paths ... --ignore-src` on a clean Ubuntu 24.04. Confirm the six Qt keys resolve and install (the Qt 6.4.2 packages included), and that installing both majors does not change what CMake finds (it still calls `find_package(Qt5 ...)`).
4. Start the application once and open a vector layer and a raster layer, as a smoke test of the lambdas and the `mainwindow.ui` change. The render hint was already ignored on 5.15, so no visual change is expected. The map zoom indicator now reads `transform().m11()`.
5. Confirm the CI job (`ros:jazzy-ros-core`) is green for the cherry-picked branch; the Rolling CI is part D.

### Proposed issues (not filed)

1. **camp: remove the unreachable `CMAKE_VERSION VERSION_LESS 3.7.0` block** (replaces the plan's "raise `cmake_minimum_required`", done here as commit 14). `CMakeLists.txt:40-42` sets `CMAKE_INCLUDE_CURRENT_DIR` only on CMake older than 3.7. With a 3.28 minimum it can never run. Removing it is clean-up.
2. **camp: clear the Qt 6 deprecation warnings (18 sites)**: `QVariant::type()`, `stateChanged`, `QDomDocument::setContent`, `[=]` capturing `this` (also deprecated in C++20, so now on Jazzy too), redundant `constexpr` redeclarations, `qsizetype` narrowing.
3. **camp: audit references into `QList` for Qt 6 contiguity**: 87 uses. On Qt 6, a reference held across an insert is no longer valid.
4. **camp: move `rqt_helm_manager` to its own package**: it is the only thing tying camp's Qt major to ROS.
5. **camp: what was `surveypatterndetails.cpp:28` meant to do**: it passes an alignment value to the bool setter `setAutoCompletion`. Part C will only guard it for Qt 5.
6. **marine_ais: `marine_ais_msgs` shows `AMENT_IGNORE` in `rolling/core/build`**: cause not found. It configures from a clean directory with only a deprecation warning (not camp's issue).
7. **camp: `libgdal-dev` is `build_depend` only, though the GDAL library is needed at runtime**: an exec-only `rosdep install` does not bring `libgdal`. It should be `depend`, as the Qt keys now are. Left out because the owner's direction covered Qt.
8. **camp: decide whether C++20 module scanning (CMP0155) should be off**: with Ninja and GCC 14 or later (Rolling), CMake now adds a scan step per C++20 source. camp has no modules; `CMAKE_CXX_SCAN_FOR_MODULES OFF` would skip it. It is harmless under colcon's default Makefiles, so this only matters if a Ninja build is used.

### Owner decisions

- `package.xml` format 2 to 3: Jazzy supports format 3, so it falls under "similar settings". It is left for part C, which owns the format choice. Say if you want it raised in part A instead.

## Local Review (Pre-Push)
**Status**: complete
**When**: 2026-12-02 14:22 -05:00
**By**: Claude Code Agent (claude-opus-5-5)
**Verdict**: approved

**Branch**: feature/issue-248 at `0690583`
**Base**: origin/rolling
**Depth**: Standard (reason: 21 code/build files across camp, camp_map and the build; build-system and language-standard change; small line count)
**Must-fix**: 0 | **Suggestions**: 4
**Round**: 1 | **Ship**: recommended — no must-fix findings

### What was checked
- Lambdas (commits 1-5): each captures by copy what Qt 5's member-pointer `run` copied (`filename`, `level`/`viewport`, the `SharedPtr`, `grid`); `this` lifetime unchanged; Qt 5.15's `run(Functor)` returns `QFuture<decltype(functor())>`, so `QFuture<LoadResult>` (vector, raster) and `QFuture<void>` (gggs, occupancy, polygon) match their watchers/members; exceptions take the same `RunFunctionTask` path, so `loadFinished`'s no-result branch holds. The only cost: one extra `OccupancyGrid` copy on Qt 5 (already in the commit message). `check_worker_alt_stacks`, `check_pan_mode_at_launch`, `check_project_view_resize_anchor`, `check_hide_left_panel` run here: all OK.
- Commits 6-11: `transform().m11()` equals `matrix().m11()`; `HighQualityAntialiasing` is ignored on 5.15; no OpenGL use left in `mainwindow.*`; `FutureRelease` is no longer an aggregate in C++20, so the constructor is needed; `OGRCreateCoordinateTransformation` and `GetName()` take const since GDAL 3.0; `<iomanip>` is used at lines 100/108.
- Commit 12: all five tf2 `.hpp` exist on geometry2 `jazzy` (backport ros2/geometry2#723, 2024-12-19, first in 0.36.7); a Jazzy install older than that sync will not build.
- Commit 15 (C++20): camp's own source has no `u8` literals, `std::result_of`, removed allocator members, `std::iterator`, enum-enum key arithmetic, compound ops on `volatile` (`crash_handler.cpp` only compares/assigns `volatile sig_atomic_t`), or C++20 library/language features; its `operator==` members (`astar.h:39`, `tile_address.h:43`) are const and symmetric, so no reversed-candidate ambiguity. It compiles old code in a new mode and relies on no feature GCC 13 lacks. `gz4d_geo.h` is identical on marine_autonomy `jazzy` and `rolling` and already passes the C++20 syntax check here; its `Angle` `operator==` templates resolve by partial ordering. Qt 5.15's `QtConcurrent` uses `decltype`, not `std::result_of`. New warnings only: `[=]` capturing `this` (`mainwindow.cpp:395,484`, `opacity_range_dialog.cpp`); no `-Werror`. No known C++20 break in Jazzy's rclcpp, tf2, message_filters, grid_map (Eigen 3.4), GDAL 3.8 or yaml-cpp 0.8; only the Jazzy build proves it.
- Commit 14 (3.28): no extensionless sources (CMP0115); no `option()`, `CACHE`, `target_sources`, `add_subdirectory`, Boost, RPATH, Dart, FindCUDA, `exec_program`; no dependency config here uses FindPythonInterp/FindPythonLibs (CMP0148), and Jazzy's ament `python.cmake` sets CMP0094 itself; `IN_LIST` (CMP0057) was already NEW at 3.5.1. CMP0128 still yields `-std=gnu++20`; CMP0151 makes the AUTOGEN include a system include; CMP0155 scans only with Ninja and GCC 14+; CMP0111 (imported target with no location) is diagnosed at generate time, which the Rolling configure here never reached. The `VERSION_LESS 3.7.0` block tests the running CMake, so it was already dead on both distros before commit 14; the commit does not change it.

### Cross-model
- Codex: failed (usage limit).
- Gemini: ran; four suggestions, two of substance (tf2_ros `.h`, the extra grid copy); the rosdep and Qt-major ones are settled or part C.
- Claude adversarial (fresh subagent): no must-fix; agreed on the lambdas, `FutureRelease`, GDAL, CMake; raised module scanning and `[=]`.

### Findings
- [ ] (suggestion) The 17 `tf2_ros/*.h` includes (`buffer.h` 12, `transform_listener.h` 3, `message_filter.h`, `create_timer_ros.h`) emit `#warning` on Rolling, and their `.hpp` forms exist on Jazzy: widen commit 12 or note them for part B — `test/test_transform_cache.cpp:15` and others
- [ ] (suggestion) Set `CMAKE_CXX_SCAN_FOR_MODULES OFF` next to the C++20 line so Rolling (GCC 15, Ninja) and Jazzy build the same way; now proposed issue 8 — `CMakeLists.txt:5`
- [ ] (suggestion) Jazzy-machine list: require Jazzy tf2 0.36.7 or later; check configure AND generate (CMP0111, CMP0151) with no new errors; compare the warning set before/after the cherry-pick (expect only `[=]`-captures-`this` deprecations) — progress.md Implementation, "Left for the Jazzy machine"
- [ ] (suggestion) Proposed issue 1 wording: the `VERSION_LESS 3.7.0` block was dead before commit 14 (it tests the running CMake, 3.28.3 on Jazzy), not made dead by it — progress.md Implementation, "Proposed issues"

## Checkpoint
**Status**: complete
**When**: 2026-12-02 14:17 -05:00
**By**: Claude Code Agent (claude-opus-5-5)
**Decided-by**: host (round 1 approved with no must-fix)
**After**: publish
**Decision**: publish

Local Review `5ba2a53` approved. Its four suggestions are not fixed on this branch and go into the pull request: (1) the 17 `tf2_ros/*.h` includes go to part B with the other ROS API items (renaming them needs Jazzy tf2 0.36.7 or later, a constraint part B must state); (2) `CMAKE_CXX_SCAN_FOR_MODULES OFF` stays proposed issue 8, since it adds a setting rather than raising one; (3) the three additions to the Jazzy list are taken into the pull request body; (4) proposed issue 1 is reworded: the `VERSION_LESS 3.7.0` block was already dead on every CMake this project uses before commit 14. Codex failed (usage limit); Gemini and the adversarial pass ran.

## Integrated Review
**Status**: complete
**When**: 2026-12-02 14:18 -05:00
**By**: Claude Code Agent (claude-opus-5-5)
**Reviews-read**: none

**PR**: #255 at `b4ad260`
**Sources**: 2 (Local Review (Pre-Push) @ `0690583` (covers `b4ad260` via bookkeeping), CI rollup); no GitHub reviews, inline comments or conversation comments yet
**Cross-source confirmations**: 0
**CI**: none

The pre-push review's four suggestions were each decided in the newest `## Checkpoint` and are not re-opened: (1) the 17 `tf2_ros/*.h` includes go to part B; (2) `CMAKE_CXX_SCAN_FOR_MODULES OFF` stays proposed issue 8; (3) the Jazzy-list additions are in the PR body as items 6-8; (4) proposed issue 1 is reworded (PR body item 1 under "Proposed issues"). Checking (3) against geometry2's tags found the tf2 version claim inverted, below. `gh pr checks 255`: "no checks reported" (camp's workflow runs only on `jazzy`; Rolling CI is part D).

### Findings
- [ ] (suggestion, triage: Local Review @ `0690583` follow-up) PR body "Left for the Jazzy machine" item 6 says part A needs no newer Jazzy tf2 and only part B's `tf2_ros` renames need 0.36.7. geometry2 tags show the opposite: `tf2/utils.hpp` and `tf2/LinearMath/Quaternion.hpp` are absent at 0.36.0 and 0.36.6 and first present at 0.36.7, so part A's commit `036b5cf` needs Jazzy `tf2` 0.36.7 or later (as the review said); `tf2_ros/buffer.hpp` is absent through 0.36.12 and first present at 0.36.13, so part B's rename needs 0.36.13 or later (the Checkpoint's "0.36.7" for part B is also low). Fix the PR body item 6 (and the part B note at its end); while there, body line "`if(CMAKE_VERSION VERSION_LESS \"3.7.0\")` ... unreachable after commit 14" can match the reworded proposed issue 1 (already unreachable before it). PR-body-only edit; no code change — PR #255 body

## Checkpoint
**Status**: complete
**When**: 2026-12-02 14:45 -05:00
**By**: Claude Code Agent (claude-opus-5-5)
**Decided-by**: owner
**After**: findings
**Decision**: merge

Asked "Shall I merge camp#255 into `rolling` and hand the backport to deadpool?", the owner answered: "yes, mere camp". The triage's one finding (the tf2 version note in the pull request body) was corrected in the body before the question. Merged without waiting for CI, per the port rule; no checks are reported on this pull request (camp's CI runs only on `jazzy` until part D). Part A of #248; the issue stays open for parts B to E.

## Checkpoint
**Status**: complete
**When**: 2026-12-03 08:25 -05:00
**By**: Claude Code Agent (claude-opus-5-5)
**Decided-by**: host (the plan covers part A, which is merged; part B needs its own plan)
**After**: plan
**Decision**: revise

Part A merged as pull request 255 (`4fd89ca`) on the owner's word; its backport to `jazzy` is with the agent on his Jazzy machine. Part B is next: the ROS API changes, each written to build on both distros. From the Issue Review and part A's records: the 24 `ament_target_dependencies` calls (port cause 1); `tf2_ros::CreateTimerROS` (3 sites); the `tf2_ros::MessageFilter` constructor; `message_filters::Subscriber::subscribe` taking `rclcpp::QoS`; `rclcpp::get_logging_directory` renamed; `rqt_gui_cpp/plugin.h` behind `__has_include`; and the 17 `tf2_ros/*.h` includes, which need Jazzy `tf2_ros` 0.36.13 or later (`buffer.hpp` first appears there), a constraint the plan must state and check against what Jazzy ships. Also new since part A, by the owner: build floors may be raised to what Jazzy supports (CMake 3.28 and C++20 are in).

## Plan Authored
**Status**: complete
**When**: 2026-12-03 08:42 -05:00
**By**: Claude Code Agent (claude-opus-5-5)
**Plan**: `.agent/work-plans/issue-248/plan.md` at `728a723`

The plan is rewritten for part B (part A merged as #255, `4fd89ca`); the Parts overview is kept and updated. Part B is 8 code commits in 18 files: (1) the 19 `tf2_ros/*.h` includes to `.hpp`, no guard (the `.hpp` names first exist in geometry2 0.36.13; Jazzy releases 0.36.23); (2) the 24 `ament_target_dependencies` calls to `target_link_libraries` (`${msgs_TARGETS}`, `pkg::pkg`, classic variables for `grid_map_ros` as s57_tools does); (3) `rclcpp::get_log_directory` and (4) `rqt_gui_cpp/plugin.hpp` behind `__has_include`; (5) `message_filters` `subscribe` with `rclcpp::QoS` chosen by a `requires` expression; (6-8) a header `camp_map/ros/tf2_ros_compat.h` detecting `RequiredInterfaces` (mru_transform's form, cause 14) for `CreateTimerROS`, `TransformListener` (newly found: the `shared_ptr` node does not compile on Rolling; `spin_thread = true` kept, with a new subscription-from-the-node test) and `MessageFilter`. A `tf2_ros/version.h` guard was rejected: Jazzy has it only from 0.36.22.

Checked here on a scratch copy with all 8: syntax check 180/180 (Qt 5, C++20) and 176/180 (Qt 6, C++20; the 4 left are part C), nothing newly failing; the Jazzy branches compile against geometry2 0.36.23 and message_filters 4.11.18 headers and are the ones selected there. CMake configure on Rolling completes with no stand-in; generate stops only on the Qt 5/Qt 6 mix (part C). With a scratch-only Qt 6 swap it generates, and `test_topic_bridge` and `test_crash_handler` build and pass on Rolling; the new test fails when the listener is given `node.get()`. Nothing moved to part C or out. Jazzy machine list: 6 items in the plan. Owner question: keep the one new test in commit 7.

## Plan Review
**Status**: complete
**When**: 2026-12-03 08:47 -05:00
**By**: Claude Code Agent (claude-opus-5-5)
**Verdict**: ready

**Issue**: #248 — Port camp to ROS 2 Rolling and Qt 6
**Plan**: `.agent/work-plans/issue-248/plan.md` at `728a723`
**Branch**: `feature/issue-248`
**Repository**: rolker/camp

### Evaluation

| Dimension | Verdict | Notes |
|---|---|---|
| Scope | Good | Part B only: 8 one-fix commits in 18 files, each a Rolling build break except commit 1 (warnings; host placed it here). |
| Issue alignment | Good | Covers the Issue Review's part B list and the last Checkpoint's (24 calls, `CreateTimerROS`, `MessageFilter`, `subscribe` QoS, log directory, `plugin.hpp`, 19 `tf2_ros/*.h` lines with the 0.36.13 floor stated), plus `TransformListener`, which the syntax check found. Serves: "Goal: the Rolling port, rolker/unh_marine_autonomy#415 (camp has no goals document; `.agents/README.md` is its guide). Design section: none." |
| File targeting | Good | Re-counted at `4fd89ca`: 19 `tf2_ros/*.h` lines in 14 files (`buffer.h` 12, `transform_listener.h` 3, `create_timer_ros.h` 3, `message_filter.h` 1), 24 `ament_target_dependencies(` calls, and the sites `topic_bridge.h:125`, `tf_dispatcher.h:61`, `node_thread.cpp` 33/39 and 27/33, `test_topic_bridge.cpp:135/138`, `crash_log_path.cpp:8,22`, `rqt_helm_manager.h:4`. `rqt_helm_manager`'s sources never reach `tf2_ros_compat.h`. The executable gets `src/camp_map` through `camp_map_ros`. The test is the only target that needs the new include line. |
| Consequences | Good | Two small consequences (findings 1 and 2) |
| Principle alignment | Good | Each guard is the narrowest available test. The single forms are used where they exist. Commit 7 brings its test, settled by the host. |
| ADR compliance | Good | camp ADR-0001: QoS, callback groups and `spin_thread = true` kept. ADR-0002: the header goes in `camp_map/ros`, the ROS library. #217: `camp_crash` untouched. ADR-0013: entries are kept in separate commits. |
| ROS conventions | Good | Follows upstream's `NodeInterfaces` move (geometry2 0.45) and #415 cause 1's `${msgs_TARGETS}` / `pkg::pkg` form. Listener and timer QoS are the library defaults on both distros. |

### Checks made for the host's questions

1. **Same on Jazzy.** The Jazzy headers were read at the release tags: geometry2 0.36.23 and message_filters 4.11.18. rosdistro `jazzy/distribution.yaml` today lists geometry2 0.36.23-1, message_filters 4.11.18-1, rclcpp 28.1.23-1, rqt 1.6.4-1 and grid_map 2.2.2-2.
   - **`requires` (commit 5).** Jazzy's `Subscriber::subscribe` takes only `rmw_qos_profile_t`, in four overloads, and `rclcpp::QoS` does not convert to it. The `requires` is false there and today's line is compiled. The expression sits in a constructor of a class template and names `subscriber_` (`Subscriber<MsgT>`), so it is a requires-expression inside a templated entity. Its invalid requirement yields `false`, not an ill-formed program ([expr.prim.req]), and the discarded `if constexpr` branch is not instantiated. This is valid C++20 for GCC 13 (Jazzy) and GCC 15. The effective QoS is the same: Jazzy turns the rmw profile back into `rclcpp::QoS` with `QoSInitialization::from_rmw`, which keeps history and depth.
   - **Trait (commits 6-8).** No class in Jazzy's `transform_listener.hpp`, `create_timer_ros.hpp` or `message_filter.hpp` declares `RequiredInterfaces`. Rolling 0.46.5 declares it on all three. The trait therefore picks today's calls on Jazzy.
   - **Listener behaviour.** The Rolling listener uses the same node and the same `spin_thread` path as Jazzy. A non-auto-added MutuallyExclusive group on the camp node is spun by its own `SingleThreadedExecutor` thread, and `buffer.setUsingDedicatedThread(true)` is set. The QoS is `DynamicListenerQoS(100)` and `StaticListenerQoS(100)`, transient-local, on both distros.
   - **`MessageFilter` and `CreateTimerROS`.** On Rolling, `RequiredInterfaces` is `<Logging, Clock>` for `MessageFilter` and `<Base, Timers>` for `CreateTimerROS`: the same interfaces today's calls pass.
   - **Guards (commits 3 and 4).** rclcpp 28.1.23 has no `log_directory.hpp`, and rqt 1.6.4's `rqt_gui_cpp` has only `plugin.h`. A future Jazzy backport of either header would still pick a working call. Rolling's `get_log_directory()` has the same contract (rcl-based, throws `RCLError`), so the existing `try` and `test_crash_handler` still apply.
2. **CMake.** Jazzy's `ament_target_dependencies` was read on ament_cmake `jazzy`. For a package with `_TARGETS` it links exactly those, and the plan's `pkg::pkg` names equal `_TARGETS` on Rolling for every library package except `tf2_ros`, which adds `static_transform_broadcaster_node`, as the plan says; marine_colormap exports `marine_colormap::marine_colormap` on `jazzy`. For a classic package it adds `_DEFINITIONS`, `_INCLUDE_DIRS` (as **PUBLIC**) and the deduplicated `_LIBRARIES`. For `grid_map_ros`, Rolling 2.5.0 has empty `_DEFINITIONS`, `_LINK_FLAGS` and `_TARGETS`. Jazzy 2.2.2's `grid_map_ros/CMakeLists.txt` exports only include dirs, dependencies and libraries, so the plan's `PUBLIC` include plus `${grid_map_ros_LIBRARIES}` is the same set; #415 shows `PRIVATE` for geodesy, and `PUBLIC` is the one that keeps today's propagation from `camp_map_ros`. `_LIBRARIES` and `_INCLUDE_DIRS` already carry the transitive dependencies (the export-dependencies extras flatten them in).
3. **`tf2_ros` 0.36.23.** Confirmed: rosdistro lists 0.36.23-1. The tag holds `buffer.hpp`, `transform_listener.hpp`, `create_timer_ros.hpp` and `message_filter.hpp`. None of the four is at 0.36.12; all four are at 0.36.13.
4. **B/C boundary.** The 4 Qt 6 failures are Qt-only: `retrieveData(..., QVariant::Type)` in `map_item_mime_data.{h,cpp}`, which `map.cpp` and `layer_list.cpp` include, plus `surveypatterndetails`. They belong to part C. No other ROS API site was found: no other deprecated ROS `.h` include, `pluginlib/class_list_macros.hpp` is already used, and the launch file uses the current `Node(executable=...)`. Nothing in B belongs to C.
5. **Method.** The method is sound for what it claims. The syntax check runs with one shared include set, so a per-target include gap shows up only in the two tests built and in the Jazzy build. That build is item 2 of the Jazzy list.

### Findings

1. **[Consequences] Minor**: `test/test_crash_handler.cpp:532` names `rclcpp::get_logging_directory()`. On Rolling, commit 3 makes that name wrong. In commit 3, reword it to "the rclcpp log-directory call". `crash_log_path.h:50` names the rcl function, which is still true.
2. **[CMake] Minor**: `tf2` has no `find_package`, and `visualization_msgs` is found only under `BUILD_TESTING`. Both are found today through `tf2_ros` and `grid_map_ros`. Before, the macro stopped configure on a package it could not find. After the change, an unfound `tf2::tf2` fails at generate, but an empty `${visualization_msgs_TARGETS}` (executable, tests off) is dropped without a word. Either add `find_package(tf2 REQUIRED)` and move `find_package(visualization_msgs REQUIRED)` to the top in commit 2, or state the transitive reliance in the commit message.
3. **[CMake] Info**: on Rolling, `${grid_map_ros_LIBRARIES}` has 1387 entries, 320 of them unique and none of them keywords. The macro deduplicated the list; the plain variable does not, so the link command for the 6 targets gets longer. The link set is the same, and s57_tools does the same. Jazzy item 3 compares sets, so no action is needed.
4. **[Verification] Info**: the macro's dropped `PRIVATE` include directories, sorted in ament order, change the compile include order. Jazzy item 3 should also diff the include flags before and after the cherry-pick (`flags.make` or `compile_commands.json`), not only `link.txt`.
5. **[Verification] Info**: the new listener test reads the ROS graph. If it uses `get_subscriptions_info_by_topic` or something similar, it should wait with a bounded poll, not read once. On Jazzy CI the default RMW may differ from the one used here.

### Summary

Ready. Each of the 8 commits picks today's exact call on Jazzy. This was checked against the released Jazzy headers. The Rolling branches keep the same node, thread and QoS. The CMake rewrite links the same set the Jazzy macro linked. The two minor items are one-line additions inside commits 2 and 3.

### Recommended Actions

- [ ] Commit 3: reword the `get_logging_directory` mention in `test_crash_handler.cpp:532`.
- [ ] Commit 2: `find_package(tf2 REQUIRED)` and an unconditional `find_package(visualization_msgs REQUIRED)`, or say in the message that both are found transitively.
- [ ] Jazzy list item 3: also diff the compile include flags.
- [ ] New test: poll the graph with a timeout.

## Checkpoint
**Status**: complete
**When**: 2026-12-03 08:48 -05:00
**By**: Claude Code Agent (claude-opus-5-5)
**Decided-by**: host (plan review verdict ready; its findings are corrections for the implementation)
**After**: plan
**Decision**: proceed

Plan `728a723`, Plan Review `7e77c14` (ready). Corrections: (1) reword `test/test_crash_handler.cpp:532` in commit 3; (2) in commit 2, add `find_package(tf2 REQUIRED)` and move `find_package(visualization_msgs REQUIRED)` out of the tests-only block, so a missing package stops configure as the old macro did (code, not a commit-message note: the old behaviour was a hard stop); (4) the Jazzy list compares compile include flags as well as link lines; (5) the new listener test waits for the ROS graph with a time limit. Finding 3 (longer link line from `grid_map_ros`) is information only. The new test in commit 7 stays (host decision, recorded earlier).

## Implementation
**Status**: complete
**When**: 2026-12-03 09:19 -05:00
**By**: Claude Code Agent (claude-opus-5-5)
**Branch**: feature/issue-248 at `ff119b1`

Part B of #248: the ROS API changes Rolling needs, each written so it also builds on Jazzy. These are the plan's 8 code commits (`728a723`), in the plan's order, one fix each. The Checkpoint's corrections are in commits 2, 3 and 7. No `.agent/` file is in a code commit. This entry is the only record commit.

### Commits

| # | Hash | Subject |
|---|---|---|
| 1 | `12955f3` | Include the tf2_ros headers by their .hpp names |
| 2 | `d5ead85` | Link the ROS dependencies with target_link_libraries |
| 3 | `a4c1801` | crash_log_path: use Rolling's log-directory function |
| 4 | `52c719c` | rqt_helm_manager: include plugin.hpp on Rolling |
| 5 | `8dd4f95` | topic_bridge: pass rclcpp::QoS to subscribe on Rolling |
| 6 | `3e54909` | tf2_ros_compat.h: build CreateTimerROS from node interfaces |
| 7 | `21709cb` | Construct the TransformListener on the node itself on both distros |
| 8 | `ff119b1` | tf_dispatcher: build the MessageFilter from node interfaces on Rolling |

What each commit does:
1. Renames 19 includes in 14 files to the `.hpp` form: `buffer` (12), `transform_listener` (3), `create_timer_ros` (3), `message_filter` (1). There is no guard. This raises the Jazzy floor to `tf2_ros` 0.36.13.
2. Replaces the 24 `ament_target_dependencies` calls with plain-signature `target_link_libraries`:
   - message packages link `${pkg_TARGETS}`;
   - library packages link `pkg::pkg`;
   - `grid_map_ros` has no CMake target, so its 6 users get `target_include_directories(T PUBLIC ${grid_map_ros_INCLUDE_DIRS})` and `${grid_map_ros_LIBRARIES}`.

   Correction 2 is in this commit: `find_package(tf2 REQUIRED)` is added, and `find_package(visualization_msgs REQUIRED)` moves from the tests-only block to the top. The comment above `camp_map_ros`'s link line no longer names the macro.
3. Guards `crash_log_path.cpp` with `__has_include("rclcpp/log_directory.hpp")`: Rolling calls `get_log_directory()`, and the `#else` branch keeps today's include and `get_logging_directory()`. Correction 1 is in this commit: `test_crash_handler.cpp:532` now says "the rclcpp log-directory call".
4. Guards the `rqt_helm_manager.h` include with `__has_include(<rqt_gui_cpp/plugin.hpp>)`, falling back to `plugin.h`.
5. In `topic_bridge.h`, an `if constexpr (requires { subscriber_.subscribe(node_, topic, qos, options); })` picks the `rclcpp::QoS` call. The `else` branch is today's `get_rmw_qos_profile()` call.
6. Adds a new header, `src/camp_map/ros/tf2_ros_compat.h`. It holds:
   - the trait `TakesNodeInterfaces<T>`, which tests `std::void_t<typename T::RequiredInterfaces>`;
   - `makeCreateTimerROS(node)`, a template so that both branches are dependent.

   The 3 call sites use it. `test_topic_bridge` gets `src/camp_map` on its include path.
7. Adds `makeTransformListener(buffer, node, spin_thread)` to the same header. On Rolling it calls `(buffer, *node, spin_thread)`, on Jazzy `(buffer, node, spin_thread)`. It returns `unique_ptr`, so the members keep their types. The 3 sites pass `spin_thread = true`. Correction 4 is in this commit: the new test `TopicBridgeTest.transformListenerSubscribesFromTheNodeItself` polls `get_subscriptions_info_by_topic("/tf")` through the file's `waitForUntil` with a 10 s limit, and expects a subscription from the fixture's node.
8. In `tf_dispatcher.h`, `if constexpr (tf2_ros_compat::TakesNodeInterfaces<Filter>::value)` builds the filter with `(*buffer_, frame, queue, *node_, timeout)`. The `else` branch is today's call with the logging and clock interfaces.

The branch changes 19 files (18 modified, 1 new; 380 lines added, 232 removed). The plan listed 18: the extra file is `test/test_crash_handler.cpp`, from correction 1.

### Before/after: per-file `g++ -fsyntax-only` over 180 `.cpp` files

The script was rebuilt in the scratchpad from part A's method:
- `-std=gnu++NN -fsyntax-only -fPIC`;
- Rolling includes;
- `marine_ais_msgs`, `marine_colormap` and `marine_colormap_widgets` built into the scratchpad;
- `uic` and `moc` regenerated into a fresh output directory on every run;
- `xargs -P 4`.

Before is `4fd89ca`. After is `ff119b1`, run from a `git archive` of each commit.

| Configuration | Pass at `4fd89ca` | Pass at `ff119b1` | Newly failing | Still failing | `tf2_ros` `#warning` |
|---|---|---|---|---|---|
| Qt 5.15, C++20 | 173 / 180 | **180 / 180** | none | none | 102 → 0 |
| Qt 6.10, C++20 | 169 / 180 | 176 / 180 | none | 4, all part C: `map_item_mime_data`, `map`, `layer_list`, `surveypatterndetails` | 102 → 0 |
| Qt 5.15, C++17 | 170 / 180 | 173 / 180 | none | 7: Rolling's `message_filters` and `class_loader` headers need C++20, and commit 5 uses `requires`. This is not a target configuration; it is kept for comparison with part A. | 102 → 0 |

Both C++20 configurations now pass these 7 files: `crash_log_path`, `rqt_helm_manager`, both `node_thread`, `collision_monitor`, `footprint` and `test_topic_bridge`. These are the plan's numbers exactly.

**Per commit:** the full 180-file run in all three configurations, before = the parent commit. No commit made a file fail that passed before.

| Commit | Change in the two C++20 configurations |
|---|---|
| 1 | No pass/fail change. The `tf2_ros` `#warning` count drops from 102 to 0 in each configuration. |
| 2 | CMake only; checked by the configure runs below. |
| 3 | `crash_log_path` now passes, in all three configurations. |
| 4 | `rqt_helm_manager` now passes. |
| 5 | No file passes yet: its files still fail on later sites. The `subscribe`/`rmw_qos` error in `collision_monitor.cpp` goes from 1 to 0. |
| 6 | No file passes yet. `node_thread.cpp` drops from 6 errors to 4, and its `CreateTimerROS` errors are gone. |
| 7 | Both `node_thread` files now pass, in all three configurations. |
| 8 | `collision_monitor`, `footprint` and `test_topic_bridge` now pass. |

### Other checks

- **The Jazzy branches, against Jazzy headers.** I fetched the headers of geometry2 tag `0.36.23` and message_filters tag `4.11.18` into the scratchpad and put them before Rolling's include directories (rclcpp is still Rolling's). Five files compile against them on the finished branch: both `node_thread.cpp`, `test_topic_bridge.cpp`, `collision_monitor.cpp` and `footprint.cpp`.
- **Which branch is selected.** A probe with `static_assert`s shows that the trait (`CreateTimerROS`, `TransformListener`, `MessageFilter<PointStamped>`) and the `subscribe` `requires` are false with the Jazzy headers and true with Rolling's.
- **Not checked this way:** commits 3 and 4. Jazzy's rclcpp and rqt_gui_cpp headers were not mixed in, and their `#else` branches are today's unchanged lines.
- **CMake configure on Rolling** (CMake 4.2.3), at `ff119b1`, with tests ON and with tests OFF:
  - Configure completes with no stand-in. At `4fd89ca` it stops at `CMakeLists.txt:206` with "Unknown CMake command `ament_target_dependencies`".
  - Generate fails only on the two Qt 5/Qt 6 mix errors (`INTERFACE_QT_MAJOR_VERSION` for `rqt_helm_manager` and `camp_map`). Those are part C.
  - The only warning is CMP0167 (FindBoost), which comes from `filters`' export file, not from camp.
- **Throwaway Qt 6 build** (scratchpad copy of `ff119b1` with `Qt5` changed to `Qt6` in `CMakeLists.txt`; that is part C's job and is not proposed here):
  - It configures and generates with no error with tests ON and with tests OFF.
  - With tests OFF, the executable's `link.txt` names every package except `tf2_geometry_msgs`. That package is an INTERFACE (header-only) target on Rolling, so it appears in `flags.make` and not in the link line.
  - `make -j4 test_topic_bridge test_crash_handler` built with 0 warnings under `-Wall -Wextra -Wpedantic`.
  - Run with `QT_QPA_PLATFORM=offscreen`, localhost discovery, the default RMW and `ROS_DOMAIN_ID` 87: `test_topic_bridge` passed 14/14 (the new test included; 5 repeats of the whole suite passed, and 20 repeats of the new test passed). `test_crash_handler` passed 12/12.
- **Mutation check of the new test:** I changed the Rolling branch of `makeTransformListener` to `node.get()`, the form that compiles silently and is wrong. The test failed: "no /tf subscription on /camp_topic_bridge_test_0", after the 10 s limit. With the original restored it passed in 15 ms. This was done in the scratch copy only.
- `cmake -DSOURCE_DIR=. -P cmake/check_worker_alt_stacks.cmake`: "OK — 8 file(s) starting worker threads, all guarded".
- `git diff --check 4fd89ca ff119b1`: clean.

**Not built or run:**
- Nothing was built on Jazzy, and no Jazzy compiler (GCC 13) or CMake (3.28) was used.
- Nothing on the branch itself was built: the build above is a scratch Qt 6 copy, a stand-in for part C. It is not a claim about part C.
- Only `test_topic_bridge` and `test_crash_handler` were built and run. The executable, `camp_map`, `camp_map_ros`, `rqt_helm_manager` and the other tests were not built.
- The application was not started.
- `pre-commit` hooks did not run: none are installed in the clone.

### Left for the Jazzy machine (list for the pull request body)

1. Check that `ros-jazzy-tf2-ros` is 0.36.13 or later (Jazzy releases 0.36.23). Commit 1 does not build against older releases.
2. Cherry-pick the 8 code commits onto `jazzy`, after part A's backport, and run `colcon build --packages-up-to camp`. This is the real compile of every `#else`/Jazzy branch:
   - `get_logging_directory`;
   - `plugin.h`;
   - the `rmw_qos_profile_t` subscribe;
   - the two-pointer `CreateTimerROS`;
   - the pointer `TransformListener`;
   - the interface-pointer `MessageFilter`.

   It also shows that the trait picks them: Jazzy declares no `RequiredInterfaces`, and a wrong pick would not compile.
3. Before and after the cherry-pick, compare for `CCOMAutonomousMissionPlanner` and `camp_map_ros`:
   - the libraries on the link lines (`build/camp/CMakeFiles/<target>.dir/link.txt`); the expected result is the same set, order aside;
   - the compile include flags (`flags.make`, or `compile_commands.json`, which `build.sh` exports). The macro added the targets' include directories as `PRIVATE`, in ament order, and that is gone. The set should be the same, but the order may change.

   Also check that configure and generate give no new warning or error.
4. Run `colcon test --packages-select camp`: all tests, in particular:
   - `test_topic_bridge`, including the new `transformListenerSubscribesFromTheNodeItself`, which polls the ROS graph for up to 10 s (watch it under Jazzy's default RMW);
   - `test_crash_handler` (`crash_log_path`);
   - `test_transform_cache`;
   - `check_crash_lib_deps`;
   - `check_dynamic_symbols`.
5. Start the application once. The TF-gated displays (footprint, collision monitor) should still update, and `rqt --list-plugins` or the rqt menu should still show the helm manager plugin.
6. Check that CI (`ros:jazzy-ros-core`) is green on the backport branch.

### Proposed issues (not filed)

1. **camp: replace the deprecated free `rclcpp::spin_some` in `test_grid_layer_visibility`** (`test/test_grid_layer_visibility.cpp:106,466`). It is a Rolling deprecation warning; use `SingleThreadedExecutor::spin_some`. This one comes from the plan.
2. **camp: `ament_export_targets(export_camp HAS_LIBRARY_TARGET)` has no `ament_export_dependencies`.** The exported `rqt_helm_manager` target names `rclcpp::rclcpp`, `tf2_ros::tf2_ros`, `rqt_gui_cpp::rqt_gui_cpp` and `marine_interfaces` targets. A downstream `find_package(camp)` would not find those packages for itself. This was already true before this branch (the macro linked the same targets). No package uses camp's export today, so the gap has no effect yet.

Nothing else differed from the plan, apart from the Checkpoint's four corrections, which are in.

## Local Review (Pre-Push)
**Status**: complete
**When**: 2026-12-03 12:12 -05:00
**By**: Claude Code Agent (claude-opus-5-5)
**Verdict**: approved

**Branch**: feature/issue-248 at `1d21e36`
**Base**: origin/rolling
**Depth**: Standard (reason: CMakeLists.txt build-system change across 21 files, +662 -331 including records)
**Must-fix**: 0 | **Suggestions**: 2
**Round**: 1 | **Ship**: recommended — no must-fix findings; remaining suggestions can be applied or tracked

Specialists: static analysis (cppcheck on the changed C++ files; no finding on a changed line), governance, plan drift (matches the plan; the one extra file, `test/test_crash_handler.cpp`, is the recorded correction 1), Claude adversarial (no must-fix: it compiled the changed translation units and an instantiation of both `if constexpr` sites against /opt/ros/rolling, and checked the Rolling signatures), cross-model gemini and codex (both completed).

Rejected cross-model findings: gemini's C++17 `requires` concern (C++20 is the floor since part A, `CMakeLists.txt:5`); gemini's claim that Jazzy's rqt_gui_cpp has no `rqt_gui_cpp::rqt_gui_cpp` target (the rqt `jazzy` branch does `ament_export_targets(export_rqt_gui_cpp)`); `package.xml` entries for `visualization_msgs` (part C's list); null-node checks, PUBLIC vs PRIVATE grid_map include dirs and header coupling (no effect).

Not compiled: `./build.sh` stops at `find_package(marine_ais_msgs)` because the hosted Rolling core install does not have that package (the core layer's 2026-11-24 build was interrupted). That is a gap in this instance, not a defect of the branch. The branch was not compiled here as a package. The adversarial pass ran per-file `g++ -fsyntax-only` checks against the Rolling headers only.

### Findings
- [ ] (suggestion) Enforce the new Jazzy floor at configure time with `find_package(tf2_ros 0.36.13 REQUIRED)` (tf2_ros ships a ConfigVersion file), instead of leaving it to a missing-header error. Source: codex — `CMakeLists.txt:36`
- [ ] (suggestion) The new listener test exercises the helper through the fixture, not `NodeThread`. A future `node_.get()` regression in either `node_thread.cpp` would compile on Rolling and still pass this test. Source: codex — `test/test_topic_bridge.cpp:573`

## Checkpoint
**Status**: complete
**When**: 2026-12-03 12:13 -05:00
**By**: Claude Code Agent (claude-opus-5-5)
**Decided-by**: host (orchestrator: round-1 pre-push review approved, no must-fix, ship recommended)
**After**: publish
**Decision**: publish

Part B published to `rolling` as "Part of #248". The two codex suggestions (configure-time tf2_ros 0.36.13 floor, CMakeLists.txt:36; the listener test not exercising NodeThread, test/test_topic_bridge.cpp:573) stay open for triage and the owner's findings/merge question. Not compiled as a package on this machine: the hosted Rolling core and ui layers lack marine_ais_msgs and marine_colormap, and ros-rolling-sound-play is not installed; part A (PR 255) was merged on the same footing.

## Integrated Review
**Status**: complete
**When**: 2026-12-03 12:15 -05:00
**By**: Claude Code Agent (claude-opus-5-5)
**Reviews-read**: none

**PR**: #257 at `f9b1bf1`
**Sources**: 1 (Local Review (Pre-Push) @ `1d21e36`, covers `f9b1bf1` via bookkeeping; no GitHub reviews or conversation comments; no Copilot review requested)
**Cross-source confirmations**: 0
**CI**: none

No check ran on the head: camp's CI has no `rolling` trigger yet (part D). Both open suggestions re-checked against the code at `f9b1bf1`; both stand, neither is a must-fix.

### Findings
- [x] (suggestion, Local Review (Pre-Push) @ `1d21e36` via bookkeeping, codex) `find_package(tf2_ros REQUIRED)` carries no version, so a Jazzy install older than 0.36.13 fails at the first `tf2_ros/*.hpp` include instead of at configure time. Fix: `find_package(tf2_ros 0.36.13 REQUIRED)`; tf2_ros's `tf2_rosConfig-version.cmake` accepts any newer version (checked in /opt/ros/rolling, 0.46.5), so Rolling and Lyrical still configure. — `CMakeLists.txt`
- [x] (suggestion, Local Review (Pre-Push) @ `1d21e36` via bookkeeping, codex) `transformListenerSubscribesFromTheNodeItself` checks the fixture's listener (`test/test_topic_bridge.cpp:138`), not either `NodeThread`; both `node_thread.cpp` call `tf2_ros_compat::makeTransformListener(*buffer_, node_, true)` today, so they are correct, but a later direct `node_.get()` there would compile on Rolling and pass this test. Fix: construct a `NodeThread` (or the camp_map one) in a test and assert the same /tf subscription on its node, or record the gap in the test comment. — `test/test_topic_bridge.cpp`, `src/camp/ros/node_thread.cpp`, `src/camp_map/ros/node_thread.cpp`

### False positives

## Checkpoint
**Status**: complete
**When**: 2026-12-03 12:15 -05:00
**By**: Claude Code Agent (claude-opus-5-5)
**Decided-by**: host (orchestrator: two valid suggestions, each a small change; fixing them is cheaper than carrying them, and merging past open findings is the owner's alone)
**After**: findings
**Decision**: address

Fix both open suggestions of the Integrated Review: (1) find_package(tf2_ros 0.36.13 REQUIRED) in CMakeLists.txt; (2) a test that builds a NodeThread and checks its own node subscribes to /tf (or, if a NodeThread cannot be built in the test without large scaffolding, a narrower test or a stated gap in the test comment, with the reason).

## Implementation
**Status**: complete
**When**: 2026-12-03 12:18 -05:00
**By**: Claude Code Agent (claude-opus-5-5)

**PR**: #257 at `be200a1`
**Addressed**: Integrated Review at `f9b1bf1` (2026-12-03 12:15 -05:00)
**Commits**: `32b2f76`, `be200a1`

### Actions
- [x] `find_package(tf2_ros 0.36.13 REQUIRED)`, with a comment naming why 0.36.13 (first Jazzy release with the `tf2_ros/*.hpp` headers); the config-version file in /opt/ros/rolling (0.46.5) accepts any lower requested version, so Rolling and Lyrical still configure — `CMakeLists.txt:33` (`32b2f76`)
- [x] New `test_node_thread` executable (`test/test_node_thread.cpp`, CMake block after `test_topic_bridge`): runs the real `camp_ros::NodeThread::start()` (camp's, `src/camp/ros/node_thread.cpp`) on a thread, takes the node from `started()` through a direct connection, asserts a /tf subscription on that node, then `rclcpp::shutdown()` stops the executor and the test checks `shuttingDown()` fired. Its own executable because stopping NodeThread needs `rclcpp::shutdown()`, which would end later tests in `test_topic_bridge`. The fixture test's comment now says it covers the fixture only and points here. camp_map's NodeThread is not covered (same `makeTransformListener` call; it lives in `camp_map_ros`, whose dependencies cannot build here) — `test/test_node_thread.cpp`, `test/test_topic_bridge.cpp:567`, `CMakeLists.txt` (`be200a1`)

### Checks
- `g++ -fsyntax-only -std=c++20 -fPIC -Wall -Wextra -Wpedantic` against /opt/ros/rolling headers and Qt 5, with the test target's include dirs: `test/test_node_thread.cpp`, `src/camp/ros/node_thread.cpp`, `src/camp/ros/ros_context.cpp` all clean.
- Built and ran the new test outside the package with a throwaway CMake project in the session scratchpad (rclcpp, `tf2_ros 0.36.13` find, Qt5 Core, GTest, AUTOMOC, camp_crash from source), Rolling, `ROS_DOMAIN_ID=77`: `[  PASSED  ] 1 test` (35 ms). Mutation check: with the listener built as `TransformListener(*buffer_, node_.get())` in a scratch copy of node_thread.cpp, it fails with `no /tf subscription on /camp; subscribers seen: //transform_listener_impl_...`. Scratch removed.
- Not compiled: the camp package itself and its CMakeLists.txt as a whole (marine_ais_msgs, marine_colormap, sound_play missing here); `test_topic_bridge.cpp` changed in a comment only. Jazzy not built here; the test uses only APIs the existing fixture test already uses on Jazzy (`get_subscriptions_info_by_topic`) and NodeThread's unchanged signals.
- Pre-commit hooks ran on both commits (no skips). Both fix commits touch code only, for cherry-pick to `jazzy`.

## Local Review
**Status**: complete
**When**: 2026-12-03 12:20 -05:00
**By**: Claude Code Agent (claude-opus-5-5)
**Verdict**: approved

**PR**: #257 at `6fadeae`
**Depth**: Deep (reason: cold read, cross-model only: codex, per handoff)
**Must-fix**: 0 | **Suggestions**: 2

### Findings
- [ ] (suggestion) package.xml does not declare tf2_ros (now required at >= 0.36.13 by find_package) or visualization_msgs, both used directly; add `<depend version_gte="0.36.13">tf2_ros</depend>` and `<depend>visualization_msgs</depend>` — `package.xml:42`, `CMakeLists.txt:35`
- [ ] (suggestion) test_node_thread matches any /tf subscriber named /camp, so a running CAMP in the same ROS domain could mask a hidden-node regression; isolate the domain or use a unique node name in the test — `test/test_node_thread.cpp:87`

## Integrated Review
**Status**: complete
**When**: 2026-12-03 12:21 -05:00
**By**: Claude Code Agent (claude-opus-5-5)
**Reviews-read**: none

**PR**: #257 at `6fadeae`
**Sources**: 1 (Local Review @ `6fadeae`, codex, covers `a861ea5` via bookkeeping); GitHub: 0 reviews, 0 comments, 0 check-runs
**Cross-source confirmations**: 0
**CI**: none

Both findings of the earlier Integrated Review (`find_package(tf2_ros 0.36.13 REQUIRED)`, a `NodeThread` test) were fixed in `32b2f76` and `be200a1` and closed by the Implementation entry; the Local Review (Pre-Push) @ `1d21e36` is stale (code changed since) and already ruled on. No CI ran: camp has no `rolling` trigger until part D.

### Findings
- [x] (suggestion, Local Review @ `6fadeae` via bookkeeping, codex; defer to part C) `package.xml` (format 2) declares neither `tf2_ros` nor `visualization_msgs`, both used directly, and part B's `find_package(tf2_ros 0.36.13 REQUIRED)` adds a version floor that rosdep and bloom cannot see. Valid, but the plan's part C row already owns `package.xml` format 3 and the missing entries (`qt_gui_cpp`, `rclcpp`, `tf2_ros`, `visualization_msgs`, ...); that row does not name the floor. Action in part B: no `package.xml` edit; record in the part C list (PR body / handoff) that the `tf2_ros` entry must be `<depend version_gte="0.36.13">tf2_ros</depend>`, matching `CMakeLists.txt:33`. — `package.xml`, `CMakeLists.txt`
- [x] (suggestion, Local Review @ `6fadeae` via bookkeeping, codex) `transformListenerSubscribesFromCampsNode` matches a `/tf` subscriber by name and namespace (`/camp`), and `NodeThread` names its node `camp` (`src/camp/ros/node_thread.cpp:27`). A running CAMP in the same ROS domain, which is the usual case on a developer machine, has a `/camp` node with a `/tf` subscription, so a hidden-node regression in `NodeThread` would still pass. Fix: in the test's `main`, give the node a unique name with a global remap before `rclcpp::init`, for example append `--ros-args -r __node:=camp_node_thread_test_<pid>` to argv (as `test_topic_bridge`'s fixture already uses a unique node name), and check that `get_name()` returned the remapped name so the test cannot silently fall back to `camp`; or register it with `ament_add_ros_isolated_gtest` (ament_cmake_ros) for a private domain. — `test/test_node_thread.cpp:73`, `CMakeLists.txt:515`

### False positives

## Checkpoint
**Status**: complete
**When**: 2026-12-03 12:21 -05:00
**By**: Claude Code Agent (claude-opus-5-5)
**Decided-by**: host (orchestrator: two valid suggestions, each a few lines; merging past open findings is the owner's alone)
**After**: findings
**Decision**: address

Fix both open suggestions of the newest Integrated Review: (1) package.xml: add `<depend version_gte="0.36.13">tf2_ros</depend>` and `<depend>visualization_msgs</depend>` now (the smallest entries that match what this PR's CMakeLists.txt requires; the format-3 conversion and the other missing entries stay in part C), in its own code-only commit; (2) test_node_thread: make it unable to pass on another process's /camp node, e.g. a unique node name by remap before rclcpp::init with an assert on get_name(), or ament_add_ros_isolated_gtest if available on both Rolling and Jazzy.

## Implementation
**Status**: complete
**When**: 2026-12-03 12:24 -05:00
**By**: Claude Code Agent (claude-opus-5-5)
**Dispatch**: resumed (agent a4a93d350469ff4a8, resume 1 of 3)

**PR**: #257 at `00b365e`
**Addressed**: Integrated Review at `6fadeae` (2026-12-03 12:21 -05:00)
**Commits**: `5312195`, `00b365e`

### Actions
- [x] `package.xml`: added `<depend version_gte="0.36.13">tf2_ros</depend>` (with a comment matching `CMakeLists.txt:33`) and `<depend>visualization_msgs</depend>`, as the Checkpoint (`e980995`, after: findings, address) decided, instead of the review's deferral. The format 3 conversion and the other missing entries (`qt_gui_cpp`, `rclcpp`, ...) are still part C's — `package.xml:44` (`5312195`)
- [x] `test_node_thread`: `main()` runs `InitGoogleTest` first, then appends `--ros-args -r __node:=camp_node_thread_test_<pid>` and calls `rclcpp::init`. The test does `ASSERT_EQ(node->get_name(), expected_node_name)`, so it cannot fall back to matching `/camp`. I chose the remap over `ament_add_ros_isolated_gtest`: it needs no new test dependency and the same call works on Jazzy — `test/test_node_thread.cpp` (`00b365e`)

### Checks
- `package.xml`: `xmllint --noout` clean. `catkin_pkg.parse_package` reads `tf2_ros` with `version_gte` 0.36.13, and `visualization_msgs`.
- `g++ -fsyntax-only -std=c++20 -fPIC -Wall -Wextra -Wpedantic` on `test/test_node_thread.cpp` against the Rolling and Qt 5 headers: clean.
- Built the test again with a throwaway CMake project in the scratchpad (with `-Wall -Wextra -Wpedantic`: no warnings). It builds two executables, one with the real `node_thread.cpp` and one with a scratch copy that builds the listener from `node_.get()`. Ran on Rolling with `ROS_DOMAIN_ID=78`:
  - Real `node_thread.cpp`: passes, both alone and with a decoy rclpy `/camp` node subscribed to /tf.
  - `node_.get()` copy: fails both ways. With the decoy running it reports `no /tf subscription on /camp_node_thread_test_<pid>; subscribers seen: //camp //transform_listener_impl_...`, so the decoy is seen and does not fool it.
  - The hidden listener node keeps its own name, so the global remap does not mask the regression.
  - The scratch project and the decoy are removed, and the decoy process is stopped.
- Not compiled: the camp package and its full CMakeLists.txt (marine_ais_msgs, marine_colormap and sound_play are missing here). No Jazzy build here.
- Every pre-commit hook ran on both code commits. Both are code only, for cherry-pick to `jazzy`.

## Local Review
**Status**: complete
**When**: 2026-12-03 12:31 -05:00
**By**: Claude Code Agent (claude-opus-5-5)
**Verdict**: approved

**PR**: #257 at `f81ae51`
**Depth**: Deep (reason: whole-diff classification, 23 files +952 -332 with a build-system change; PR-mode round 2, so the full dispatch runs)
**Must-fix**: 0 | **Suggestions**: 1

Specialists: static analysis (xmllint on `package.xml` clean; cppcheck not installed here), governance (no concern; the `package.xml` edit follows the Checkpoint at `e980995`, which overrode the part C deferral and is recorded in the Implementation entry), plan drift (none beyond that recorded decision), Claude adversarial (no findings: it checked that argv outlives `rclcpp::init`, that a repeated `--ros-args` parses, and that tf2_ros gives its hidden listener node a local `__node` remap, which rcl applies before the global one, so the test still catches the regression), cross-model gemini and codex (both completed).

Rejected cross-model findings: gemini's claim that the global `__node` remap could rename the hidden listener node (the local remap takes precedence; the Implementation's decoy and mutation runs also show it); gemini's C++17 `requires` concern (C++20 since part A, rejected before); gemini's `${grid_map_ros_TARGETS}` and PUBLIC include dirs (exported targets are already appended to `_LIBRARIES`; PUBLIC was rejected before); codex's direct `visualization_msgs` link on `camp_map_ros` (the old `ament_target_dependencies` list did not have it either, so nothing regressed); codex's `--gtest_repeat` concern for test_node_thread (ament never repeats; below threshold).

### Findings
- [ ] (suggestion, codex; already there before this PR, so a follow-up rather than part B) `transform_listener_` is declared before `buffer_` in both `node_thread.h`, so the buffer is destroyed before the listener joins its own spin thread. A TF callback still running at teardown could touch a freed Buffer. Other `shared_ptr` owners and the earlier `rclcpp::shutdown` make it unlikely in practice. Fix: declare `buffer_` before `transform_listener_`. — `src/camp/ros/node_thread.h:31`, `src/camp_map/ros/node_thread.h:30`

## Integrated Review
**Status**: complete
**When**: 2026-12-03 12:32 -05:00
**By**: Claude Code Agent (claude-opus-5-5)
**Reviews-read**: none

**PR**: #257 at `f81ae51`
**Sources**: 1 (Local Review @ `f81ae51`, exact; the local record commit `9a8ec8b` on top is bookkeeping only); GitHub: 0 reviews, 0 comments, 0 check-runs
**Cross-source confirmations**: 0
**CI**: none

Both findings of the previous Integrated Review (@ `6fadeae`) were fixed in `5312195` and `00b365e` and closed by the Implementation entry; the Local Review (Pre-Push) @ `1d21e36` and Local Review @ `6fadeae` are stale and already ruled on. No CI ran: camp has no `rolling` trigger until part D. No must-fix is open.

The one open suggestion is valid on its merits: members are destroyed in reverse declaration order, so `buffer_` (declared after `transform_listener_`) is released first. In practice the `Buffer` usually outlives the listener, because `started()` hands `buffer_` to other `shared_ptr` owners and `rclcpp::shutdown` runs earlier. It is pre-existing: neither `node_thread.h` is in this PR's diff (last changed in `675c6f1`), and this PR's `makeTransformListener(*buffer_, node_, true)` keeps the old spin-thread default. It is outside part B's scope (ROS API changes for Rolling). It stays open here and is not fixed in part B; whether to open a follow-up issue is the owner's decision.

### Findings
- [x] (suggestion, Local Review @ `f81ae51`, codex; pre-existing, out of part B scope, follow-up issue is the owner's call) `transform_listener_` is declared before `buffer_`, so the buffer is destroyed before the listener stops its spin thread; a TF callback running at teardown could touch a freed `Buffer`. Fix: declare `buffer_` before `transform_listener_`. — `src/camp/ros/node_thread.h:31`, `src/camp_map/ros/node_thread.h:30`

### False positives
None.

## Checkpoint
**Status**: complete
**When**: 2026-12-03 12:33 -05:00
**By**: Claude Code Agent (claude-opus-5-5)
**Decided-by**: host (orchestrator: the one open finding is a two-line declaration swap that removes a use-after-free window at teardown; merging past it is the owner's alone, fixing it costs less than a follow-up issue)
**After**: findings
**Decision**: address

Swap the declarations of `buffer_` and `transform_listener_` in src/camp/ros/node_thread.h and src/camp_map/ros/node_thread.h so the listener (and its spin thread) is destroyed before the buffer. One code-only commit, valid on Jazzy.

## Implementation
**Status**: complete
**When**: 2026-12-03 12:34 -05:00
**By**: Claude Code Agent (claude-opus-5-5)
**Dispatch**: resumed (agent a4a93d350469ff4a8, resume 2 of 3)

**PR**: #257 at `05253da`
**Addressed**: Integrated Review at `f81ae51` (2026-12-03 12:32 -05:00)
**Commits**: `05253da`

### Actions
- [x] Declared `buffer_` before `transform_listener_` in both NodeThread headers, with a comment saying why. The listener and its spin thread are now destroyed before the buffer. Neither `NodeThread::NodeThread()` has a member-initializer list, so nothing depended on the old order — `src/camp/ros/node_thread.h:31`, `src/camp_map/ros/node_thread.h:30` (`05253da`)

### Checks
- `g++ -fsyntax-only -std=c++20 -fPIC -Wall -Wextra -Wpedantic -Wreorder` against the Rolling and Qt 5 headers: `src/camp/ros/node_thread.cpp`, `src/camp_map/ros/node_thread.cpp` and `test/test_node_thread.cpp` all clean, with no warnings.
- Built `test_node_thread` again with a throwaway CMake project in the scratchpad (`-Wall -Wextra -Wpedantic`: no warnings), on Rolling with `ROS_DOMAIN_ID=79`:
  - The real `node_thread.cpp` passes in each of 3 runs, which includes the new teardown order.
  - The `node_.get()` scratch copy still fails (`subscribers seen: //transform_listener_impl_...`).
  - The scratch project is removed.
- Not compiled: the camp package and its full CMakeLists.txt (marine_ais_msgs, marine_colormap and sound_play are missing here); camp_map's NodeThread is checked for syntax only. No Jazzy build here.
- Every pre-commit hook ran. The commit is code only, for cherry-pick to `jazzy`.

## Local Review
**Status**: complete
**When**: 2026-12-03 12:34 -05:00
**By**: Claude Code Agent (claude-opus-5-5)
**Dispatch**: resumed (agent a5530e23df5d824c9, resume 1 of 3)
**Verdict**: approved

**PR**: #257 at `05253da`
**Depth**: Deep (reason: round 3 convergence check per handoff)
**Must-fix**: 0 | **Suggestions**: 0

Scope: the previous Local Review's one suggestion and `git diff f81ae51 05253da -- ':!.agent'` (both `node_thread.h`). Cross-model: skipped (round-3 convergence check, per handoff). The fix declares `buffer_` before `transform_listener_` in both headers, so the listener and its spin thread are destroyed first. Neither `NodeThread` constructor has a member initializer list, so the new order cannot trigger `-Wreorder`. Both `start()` bodies assign the members in the same order as before. Static analysis: no linter profile ran on the two headers (cppcheck is not installed here); governance and plan drift: no concern.

### Findings
- [ ] No issues found. LGTM.

## Integrated Review
**Status**: complete
**When**: 2026-12-03 12:35 -05:00
**By**: Claude Code Agent (claude-opus-5-5)
**Dispatch**: resumed (agent a59c9aad9ace84906, resume 1 of 3)
**Reviews-read**: none

**PR**: #257 at `bfce7f8`
**Sources**: 1 (Local Review @ `05253da`, covers `bfce7f8` and the local record `4f9e938` via bookkeeping); GitHub: 0 reviews, 0 comments, 0 check-runs
**Cross-source confirmations**: 0
**CI**: none

The one open suggestion of the previous Integrated Review (@ `f81ae51`, member order in both `node_thread.h`) was fixed in `05253da`, as the Checkpoint at `5f25dc5` decided, and closed by the Implementation entry. I checked the diff: `buffer_` is now declared before `transform_listener_` in `src/camp/ros/node_thread.h` and `src/camp_map/ros/node_thread.h`, so the listener and its spin thread are destroyed first. `context_` keeps its place, last. The Local Review @ `05253da` approved it with 0 must-fix and 0 suggestions. The earlier entries @ `1d21e36`, `6fadeae` and `f81ae51` are stale and already ruled on. No CI ran: camp has no `rolling` trigger until part D.

### Findings
No open findings.

### False positives
None.

## Checkpoint
**Status**: complete
**When**: 2026-12-03 12:37 -05:00
**By**: Claude Code Agent (claude-opus-5-5)
**Decided-by**: owner
**After**: merge
**Decision**: merge

Asked "Merge camp#257 into `rolling` now?" with: all reviews clean (codex cold read, gemini, Claude; nothing open), no CI (no `rolling` trigger until part D), the package not built as a whole on this machine (only test_node_thread built and run, plus per-file syntax checks), and that the merge is into `rolling` so issue 248 stays open. The owner answered: "Merge (Recommended)".

## Checkpoint
**Status**: complete
**When**: 2026-12-03 12:40 -05:00
**By**: Claude Code Agent (claude-opus-5-5)
**Decided-by**: host (orchestrator: post-merge plan checkpoint; the plan details part B only, so it is not a reviewed plan for part C)
**After**: plan
**Decision**: revise

Part B merged as PR 257 (`ff3acd5`) into `rolling`; issue 248 stays open (parts C to E). Plan part C: Qt selection in CMake (follow `qt_gui_cpp` as marine_colormap does), versionless `Qt::` targets, per-major components, the `retrieveData` guard (map_item_mime_data), the `surveypatterndetails.cpp:28` Qt 5-only guard, `package.xml` format 3 and the missing entries (qt_gui_cpp, rclcpp, ...; tf2_ros and visualization_msgs were added in part B), and the "Qt5" wording in the docs. Worktree recreated from `origin/rolling` (first attempt took the stale resolved pin `jazzy` and was removed before any commit).

## Plan Authored
**Status**: complete
**When**: 2026-12-03 12:50 -05:00
**By**: Claude Code Agent (claude-sonnet-5-5)
**Plan**: `.agent/work-plans/issue-248/plan.md` at `201bd00`

Revised for part C (parts table kept, B marked merged #257): seven commits - Qt major picked from qt_gui_cpp, versionless Qt:: targets, Qt 6 OpenGL/SvgWidgets modules, retrieveData and setAutoCompletion QT_VERSION guards, package.xml format 3 with rclcpp/rosgraph_msgs/qt_gui_cpp/test deps, Qt5 wording in docs. Verification is per-file syntax checks plus Rolling configure/generate in a scratch copy; the package cannot be built whole here. Open for the owner: intent of the setAutoCompletion call, and whether to set a Qt 6 floor.

## Plan Review
**Status**: complete
**When**: 2026-12-03 12:43 -05:00
**By**: Claude Code Agent (claude-opus-5-5)
**Verdict**: needs-work

**Issue**: #248 — Port camp to ROS 2 Rolling and Qt 6
**Plan**: `.agent/work-plans/issue-248/plan.md` at `201bd00`
**Branch**: `feature/issue-248`

Reviewed: part C (the seven commits). Repository: rolker/camp.

### Evaluation

| Dimension | Verdict | Notes |
|---|---|---|
| Scope | Good | Seven small commits, one fix each; code separate from records. |
| Issue alignment | Good | Covers part C as set by the 12:40 Checkpoint. Serves: "Goal: the Rolling port, rolker/unh_marine_autonomy#415 (camp has no goals document; `.agents/README.md` is its guide). Design section: none." Accepted (camp has no goals or design document). |
| File targeting | Good | Sites checked: `CMakeLists.txt:28`, `:48-58`, 176 `Qt5::` (counted), `${QT_LIBRARIES}` at 239 and 282; `map_item_mime_data.h:19` / `.cpp:24`; `surveypatterndetails.cpp:28` (combo at `.ui:74`, no items); docs at `README.md:26`, `AGENTS.md:46`, `.agents/README.md:3`, `main.cpp:36`. No other Qt5 mention outside work plans. |
| Consequences | Needs work | `package.xml` additions were checked against `find_package` only, not against what the code includes (finding 1, 2, 3). |
| Principle alignment | Good | Minimal; prior art (marine_colormap) named and taken; tests stated as limited and Jazzy left to the Jazzy machine. |
| ADR compliance | Good | camp ADR-0002: `camp_map` gains only `Qt::OpenGL`. marine_colormap ADR-0003 rule copied correctly. |
| ROS conventions | Needs work | REP 149: a package used by the main code is `<depend>`, not `<test_depend>` (finding 1). |

Checked and correct:
- **Qt selection rule**: matches `marine_colormap_widgets/CMakeLists.txt:29-49` exactly (numeric `qt_gui_cpp_USE_QT_MAJOR_VERSION`, else `TARGET Qt6::Widgets`, else FATAL). Installed Rolling `qt_gui_cpp-extras.cmake` sets no major variable and runs `find_package(Qt6 REQUIRED COMPONENTS Widgets Core)`, and its export links `Qt6::Widgets`, so the `TARGET Qt6::Widgets` branch fires on Rolling.
- **Qt 6-only modules**: `QOpenGLTexture`, `QOpenGLShaderProgram`, `QOpenGLFramebufferObject` are used only in `camp_map` sources (`raster/*`, `ros/live_coverage/sonar_live_cache_layer.*`) and the three GL tests, which link `camp_map`, so PUBLIC `Qt::OpenGL` on `camp_map` reaches them. `QGraphicsSvgItem` is used only in `roslink.cpp` and `vector/point.cpp`, both executable sources (lines 146, 163), so `Qt::SvgWidgets` on the executable is right. No `QOpenGLWidget` (which would need `OpenGLWidgets`), no `QRegExp`/`QTextCodec`/`QStringRef` (Core5Compat). `QSvgRenderer` stays in `Svg`; `QDomDocument` in `Xml`; `QGeoCoordinate` in `Positioning`; `QAbstractItemModelTester`/`QSignalSpy` in `Test`: all in the component list.
- **Versionless `Qt::`**: only one major is ever found in camp; fine.
- **Source guards**: Qt 6's `QMimeData::retrieveData(const QString&, QMetaType) const` differs from Qt 5's `QVariant::Type`; one alias in the header serves both the declaration and the definition. `QComboBox::setAutoCompletion` is gone in Qt 6; guarding it keeps Qt 5 unchanged.
- **Verification feasibility**: `qt6-base-dev` 6.10.2 (ships `Qt6OpenGL`, `Qt6Xml`, `Qt6Concurrent`, `Qt6Network`, `Qt6Test`), `qt6-svg-dev` 6.10.2 (ships `Qt6SvgWidgets`), `qt6-positioning-dev` 6.10.2, and Qt 5.15.18 (`qtbase5-dev`, `libqt5svg5-dev`, `qtpositioning5-dev`) are installed; `marine_ais_msgs`, `marine_colormap` and `sound_play` are not in `/opt/ros/rolling`, as the plan says; `cmake/check_worker_alt_stacks.cmake` and the survey's `run_check.sh` exist. The plan is feasible as written.

### Findings

Must-fix:

1. **[ROS conventions / Consequences]** — `std_msgs` is included by the main code, not only tests: `src/camp/roslink.h`, `roslink.cpp`, `helm_manager/helm_manager.{h,cpp}`, `mission_manager/mission_manager.h`, `src/camp_map/ros/live_coverage/sonar_live_tile.h`. Commit 6 should add it as `<depend>std_msgs</depend>`, not `<test_depend>`. (Its `find_package` sitting inside `BUILD_TESTING` is a CMake matter; whether to also find it outside the test block is the implementer's call, but the package.xml tag must say what the code uses.)

Suggestions:

2. **[Consequences]** — Other packages included directly but declared nowhere: `sensor_msgs` and `geographic_msgs` (`src/camp/nav_source.h`, `roslink.h`), `builtin_interfaces` (`sonar_live_tile.h`), `grid_map_msgs` / `grid_map_core` (`ros/grids/grid_map.h`, `bathymetry_render.h`; arguably covered by `grid_map_ros`), Boost.Geometry (`surveypattern.cpp`, `searchpattern.cpp`, `surveyarea.h`). Either add at least `sensor_msgs` and `geographic_msgs` in commit 6 (one line each, same kind of fix) or say in the plan that these are left and add them to #256's list. Do not claim "checked against what the code uses" without one of the two.
3. **[Only what's needed]** — `rosgraph_msgs` is found (`CMakeLists.txt:29`) but nothing in `src/` or `test/` includes or links it. Adding `<depend>rosgraph_msgs</depend>` declares a dependency the code does not have; the smaller true fix is to drop the `find_package` line (or keep both and say why).
4. **[Issue alignment / Verification]** — Open question 3 proposes a new issue for the 18 Qt 6 deprecation warnings: #256 already tracks Qt 6 deprecations, so point there; the `QList` audit and `setAutoCompletion` intent are already known proposals for the owner to file, so the plan need not re-propose them. Also: verification step 4's mime test exists as `test/test_map_model.cpp:182-189` (drag reorder through `mimeData`/`dropMimeData`); name it, and check it actually reaches `retrieveData` (it may use `mapItem()` directly). The alias in commit 4 lives in the header (class or namespace scope), not "file-local".

### Summary

The Qt half of the plan is right: the selection rule matches marine_colormap and installed Rolling `qt_gui_cpp`, the OpenGL and SvgWidgets placement matches the code, the two guards are the only ones needed, and the verification is feasible. The `package.xml` commit needs `std_msgs` as a `<depend>`, and should either cover or explicitly defer the other directly-included but undeclared packages.

### Recommended Actions

- [ ] Commit 6: `<depend>std_msgs</depend>` instead of `<test_depend>`.
- [ ] Commit 6: add `sensor_msgs`, `geographic_msgs` (and the others in finding 2), or record them as left to #256.
- [ ] Decide `rosgraph_msgs`: drop the unused `find_package`, or keep and say why.
- [ ] Point the deprecation-warning follow-up at #256; name `test_map_model` in verification step 4.

## Checkpoint
**Status**: complete
**When**: 2026-12-03 12:44 -05:00
**By**: Claude Code Agent (claude-opus-5-5)
**Decided-by**: host (orchestrator: plan review needs-work, 1 must-fix, all within part C's package.xml and CMake scope)
**After**: plan
**Decision**: revise

Take in the Plan Review's must-fix (std_msgs is a <depend>, used by the main code) and its suggestions: declare sensor_msgs and geographic_msgs in commit 6 (the others the review lists — builtin_interfaces, grid_map_msgs/grid_map_core, Boost.Geometry — also in commit 6 if each is a one-line declaration of something the code includes directly, else listed for #256); drop the unused rosgraph_msgs find_package instead of declaring it; point open question 3 at camp#256 (it already tracks the Qt 6 deprecations); name test/test_map_model.cpp:182-189 as the mime round-trip test and check it reaches retrieveData; the commit 4 alias lives in the header.

## Plan Authored
**Status**: complete
**When**: 2026-12-03 12:58 -05:00
**By**: Claude Code Agent (claude-sonnet-5-5)
**Dispatch**: resumed (agent a075aa9c51124b63e, resume 1 of 3)
**Plan**: `.agent/work-plans/issue-248/plan.md` at `816bdd9`

Part C plan revised for the Plan Review (needs-work) and Checkpoint a5f4791: std_msgs becomes a depend; sensor_msgs, geographic_msgs, builtin_interfaces, grid_map_msgs, grid_map_core and libboost-dev are declared in commit 6, each checked against a direct include; the unused rosgraph_msgs find_package is dropped; the deprecation follow-up points at camp#256; verification names test_map_model, noting it does not reach retrieveData (only mapItem()), so commit 4 is checked by compile; the alias lives in the header.

## Plan Review
**Status**: complete
**When**: 2026-12-03 12:46 -05:00
**By**: Claude Code Agent (claude-opus-5-5)
**Verdict**: ready

**Issue**: #248 — Port camp to ROS 2 Rolling and Qt 6
**Plan**: `.agent/work-plans/issue-248/plan.md` at `816bdd9`
**Branch**: `feature/issue-248`

Reviewed: the revised part C plan, against the previous Plan Review (`e76d1d3`, needs-work) and Checkpoint `a5f4791`. Repository: rolker/camp.

### Evaluation

| Dimension | Verdict | Notes |
|---|---|---|
| Scope | Good | Unchanged: seven small commits, one fix each, records separate. |
| Issue alignment | Good | Every item of the previous review is in: must-fix 1 (`std_msgs` is a `<depend>`), suggestion 2 (`sensor_msgs`, `geographic_msgs`, `builtin_interfaces`, `grid_map_msgs`, `grid_map_core`, `libboost-dev` declared), suggestion 3 (`rosgraph_msgs` `find_package` dropped, not declared), suggestion 4 (deprecations point at camp#256; `test_map_model.cpp:182-189` named; the alias is in the header, namespace `camp::map`). Serves: "Goal: the Rolling port, rolker/unh_marine_autonomy#415 (camp has no goals document; `.agents/README.md` is its guide). Design section: none." Accepted. |
| File targeting | Good | Sites rechecked. `retrieveData` is at `map_item_mime_data.h:20` (plan says 19; trivial). Commit 6 also edits `CMakeLists.txt:29`, which the Files to Change table does not list under commit 6 (finding 1). |
| Consequences | Good | Each new key checked against a direct include: `std_msgs` (`roslink.{h,cpp}`, `helm_manager.{h,cpp}`, `mission_manager.h`, `sonar_live_tile.h`), `sensor_msgs` (`roslink.h`, `nav_source.h`), `geographic_msgs` (`nav_source.h`, `roslink.cpp`), `builtin_interfaces` (`sonar_live_tile.h`, `test_sonar_live_cache.cpp`), `grid_map_msgs` (`ros/grids/grid_map.h`), `grid_map_core` (`ros/grids/bathymetry_render.h`), Boost (only `boost/geometry*` headers, in `surveyarea.h`, `surveypattern.cpp`, `searchpattern.cpp`: header-only, so `build_depend` is right), `rclcpp` (included throughout), `qt_gui_cpp` (`find_package(... REQUIRED)` at line 28; its types are used directly in `rqt_helm_manager.h`), `ament_cmake_gtest` (`find_package` at line 484). `rosgraph_msgs`: no include, no `${rosgraph_msgs_*}` use; dropping line 29 is safe. `geodesy`: no include. |
| Principle alignment | Good | Minimal; one honest note on the limits of the `retrieveData` check (finding 3). |
| ADR compliance | Good | camp ADR-0002, the crash-library boundary and marine_colormap ADR-0003 as before. |
| ROS conventions | Good | REP 149 tags now match use (`depend` for main-code messages, `build_depend` for header-only Boost, `test_depend` for gtest). rosdep: `libboost-dev` resolves to apt `libboost-dev` on Jazzy (noble) and Rolling (resolute and noble); `qt_gui_cpp`, `ament_cmake_gtest` resolve on both. `grid_map_msgs` / `grid_map_core` resolve on Jazzy only (finding 2). |

### Findings

Must-fix: none.

Suggestions:

1. **[Consistency]** — "Left for the Jazzy machine" item 3 still names `rosgraph_msgs` among "the new" keys, but commit 6 no longer declares it (it drops the `find_package`). Replace it with the keys commit 6 does add (`std_msgs`, `sensor_msgs`, `geographic_msgs`, `builtin_interfaces`, `grid_map_msgs`, `grid_map_core`, `libboost-dev`, `ament_cmake_gtest`). In the Files to Change table, add commit 6 to the `CMakeLists.txt` row.
2. **[Consequences / rosdep]** — Commit 6's "Every key is an ordinary rosdep or ROS package key on both distros" is not quite true: `grid_map_msgs` and `grid_map_core` have no rosdep rule for Rolling (`rosdep resolve` errors), as `grid_map_ros`, already declared, does not either. On Rolling they come from the underlay source checkout (`project11.manifest.yaml`: grid_map, released for Jazzy only). Say so, and word Jazzy-machine item 3 so the Rolling rosdep check runs with the underlay in `--from-paths` (or skips those keys). No change to the keys.
3. **[Verification wording]** — "Nothing in the tree calls `retrieveData`" is true of camp's own code, but Qt reaches the override: `QMimeData::text()`, `data()` and platform drag code dispatch to the virtual. The compile check is still sufficient (the declaration keeps `override`, so a wrong alias fails to compile on either major); say "nothing in camp calls it directly" and, if wanted, a one-line `EXPECT_EQ(mime->text(), <layer name>)` in `test_map_model` drives the override at run time on both majors.

### Summary

The revision takes in every previous finding, and each newly declared dependency matches a direct include or `find_package` in the source; `libboost-dev` resolves on Jazzy and Rolling. What remains is wording: a stale `rosgraph_msgs` mention, the grid_map rosdep note for Rolling, and the `retrieveData` reachability phrasing. Ready for implementation; the three suggestions can be taken in while implementing.

### Recommended Actions

- [ ] Jazzy list item 3: drop `rosgraph_msgs`, list the keys commit 6 adds; Files table: `CMakeLists.txt` also commit 6.
- [ ] Note `grid_map_msgs` / `grid_map_core` come from the underlay on Rolling (no rosdep rule), as `grid_map_ros` does.
- [ ] Reword the `retrieveData` claim to "not called directly in camp"; optionally add a `mime->text()` check to `test_map_model`.

## Checkpoint
**Status**: complete
**When**: 2026-12-03 12:47 -05:00
**By**: Claude Code Agent (claude-opus-5-5)
**Decided-by**: host (orchestrator: revised plan review has no must-fix; its suggestions become implement directions)
**After**: plan
**Decision**: proceed

Directions for the implement pass: (1) Jazzy-machine list item 3 must not name rosgraph_msgs; the Files table entry for commit 6 includes CMakeLists.txt. (2) grid_map_msgs/grid_map_core (like grid_map_ros) have no Rolling rosdep rule; on Rolling they come from the underlay source checkout, so the Rolling rosdep check passes the underlay in --from-paths; say so where the plan says "ordinary rosdep key on both distros". (3) retrieveData is not called directly in camp, but Qt calls it (QMimeData::text()/data(), drag and drop): add a mime->text() (or data()) check in test_map_model so the override runs on both Qt versions. (4) retrieveData is at map_item_mime_data.h:20. Host decisions, owner may veto: no Qt 6 version floor in this part; setAutoCompletion is only guarded for Qt 5.

## Implementation
**Status**: complete
**When**: 2026-12-03 13:04 -05:00
**By**: Claude Code Agent (claude-opus-5-5)
**Branch**: feature/issue-248 at `b135d92`

Part C, the plan's seven code commits in order, then one records commit:
- `8c6714d` CMakeLists.txt: `CAMP_QT_MAJOR` from `qt_gui_cpp_USE_QT_MAJOR_VERSION`, else 6 if `Qt6::Widgets`, else FATAL (marine_colormap_widgets' rule); `find_package(Qt${CAMP_QT_MAJOR} REQUIRED ...)`, Qt 6 adds OpenGL and SvgWidgets; 5.15 floor kept for Qt 5; status line names the major.
- `bbfdd15` `Qt5::` -> `Qt::` (176 lines; `grep -c 'Qt5::'` = 0); the two empty `${QT_LIBRARIES}` dropped.
- `180542c` `if(CAMP_QT_MAJOR EQUAL 6)`: executable links `Qt::SvgWidgets`, `camp_map` links `Qt::OpenGL` PUBLIC (the GL tests get it through camp_map).
- `9cb79a9` `camp::map::MimeDataType` alias in `map_item_mime_data.h` (QMetaType / QVariant::Type by QT_VERSION), used by the declaration and definition. Checkpoint direction 3: new `MapModel.MimeDataRetrieveDataOverride` in `test/test_map_model.cpp` reaches the override through `mime->text()` (Qt's dispatch, base branch: returns the layer name) and calls the map-item branch directly with `MimeDataType{}` (returns the layer pointer). `data(MapItem::MimeType)` was tried too: it reaches the override but Qt cannot convert a `MapItem*` to bytes, so it returns empty and is not asserted.
- `12a9ed8` `setAutoCompletion` kept on Qt 5 only, with a comment (items are added in the constructor; the combo is not editable).
- `acb5870` package.xml format 3 (with schema line), adds rclcpp, qt_gui_cpp, std_msgs, sensor_msgs, geographic_msgs, builtin_interfaces, grid_map_core, grid_map_msgs (comment: no Rolling release, underlay), `build_depend` libboost-dev, `test_depend` ament_cmake_gtest; `find_package(rosgraph_msgs)` dropped.
- `6f0205a` "Qt5" wording in README.md, AGENTS.md, .agents/README.md and the main.cpp comment.
- `b135d92` plan.md: checkpoint directions 1, 2 and 4 (Jazzy item 3 lists the added keys, not rosgraph_msgs; grid_map rosdep note on Rolling; `.h:20`; Files table).

Checked here (scratch copies; marine_ais_msgs and marine_colormap(_widgets) built into the scratchpad; hosted clones untouched; scratch removed):
- Per-file `g++ -fsyntax-only -std=c++20` (survey script, fresh output dirs, 181 TUs now): Qt 6.10 176 -> 179 (after commit 4) -> 180 (after 5 and at the end); Qt 5.15 180 at every step. The one remaining "failure" in every run, both majors, is `test_path_clear_monitor.cpp`, a script gap (it generates only `test_topic_bridge.moc`); that test was built and run through CMake below.
- Rolling configure and generate of the finished tree, tests ON and OFF: "camp: Qt 6.10.2 (major 6, from qt_gui_cpp)", no Qt-mix error. Built with `-j 4`: `CCOMAutonomousMissionPlanner` (links Qt6Svg + Qt6SvgWidgets + Qt6OpenGL), `rqt_helm_manager`, `test_map_model` (7/7 pass), `test_gggs_render` (19 pass, 1 skipped: needs a real store), `test_raster_gl_renderer` (15/15), `test_gggs_band_select` (2/2), `test_path_clear_monitor` (6/6), all with `QT_QPA_PLATFORM=offscreen`.
- Qt 5 branch, configure level only: with a stub qt_gui_cpp setting major 5 the real CMakeLists selects Qt 5.15.18 and `Qt::Core` resolves to `Qt5::Core` (generate then stops on Rolling's Qt 6 rqt_gui_cpp/marine_colormap_widgets, expected); a mini project with the extracted block shows `Qt::Widgets -> Qt5::Widgets` and all nine `Qt::` targets defined, and the FATAL branch fires with neither input. On the real Rolling tree the Qt 6 branch is taken through `Qt6::Widgets` even without the variable.
- `xmllint --noout` and `--schema package_format3.xsd`: valid. `git diff --check`: clean. `check_worker_alt_stacks`: OK, 8 files. Includes grepped for each added key; rosgraph_msgs and geodesy have none.

Not done: no Jazzy build (Qt 5 link, `QVariant::Type` branch at run time, `setAutoCompletion` kept call) and no Qt 5 run of the new test; the whole package was not built (only the targets above); rosdep not run. These stay on the plan's Jazzy-machine list. Owner questions unchanged (setAutoCompletion intent, Qt 6 floor).

## Local Review (Pre-Push)
**Status**: complete
**When**: 2026-12-03 13:43 -05:00
**By**: Claude Code Agent (claude-opus-5-5)
**Verdict**: changes-requested

**Branch**: feature/issue-248 at `662dc27`
**Base**: origin/rolling
**Depth**: Deep (reason: 12 files, 500+ changed lines; part C reviewed, ff3acd5..HEAD)
**Must-fix**: 1 | **Suggestions**: 1
**Round**: 1 | **Ship**: continue — round 1: 1 must-fix; first round always re-reviews after fixes

Reviewers: static analysis (xmllint, cppcheck, git diff --check), governance, plan drift, Claude adversarial (fresh subagent; clean colcon build on Rolling, 67/67 ctest pass offscreen, ldd shows only libQt6*), cross-model gemini and codex (both completed).

### Findings
- [x] (must-fix) `rqt_helm_manager` is installed into `export_camp` (`ament_export_targets`), so its plain-signature links to versionless `Qt::Core`/`Qt::Widgets` land in the exported interface; marine_colormap ADR-0003, which the new CMake comment cites ("Same rule as marine_colormap_widgets"), says link and export `Qt<N>::X`, never versionless. The plan's premise that camp exports nothing is wrong. Link `Qt${CAMP_QT_MAJOR}::X` (at least on the exported target; all link lines for consistency with the ADR) or correct the comment and the plan's reasoning. Raised by codex (must-fix), gemini (must-fix) and Claude adversarial (suggestion) — `CMakeLists.txt:307-310`, comment `CMakeLists.txt:47-54`
- [x] (suggestion) `MimeDataType` alias sits at `camp::map` namespace scope with a name that reads like a MIME type; a member alias of `MapItemMimeData` (e.g. `RetrieveDataType`) would be narrower (gemini) — `src/camp_map/map/map_item_mime_data.h:15-19`

Dropped: gemini's setAutoCompletion must-fix (settled: guarded only); gemini's restrict-major regex (same rule as marine_colormap_widgets) and Test-component-under-BUILD_TESTING (pre-existing); gemini's leftover rosgraph_msgs/Qt5 check (grep: none); codex's Qt 6 -> Qt 5 QSettings non-ASCII rollback (speculative, not this part's change). cppcheck's deallocuse at `test/test_map_model.cpp:115` is on an untouched line.

## Implementation
**Status**: complete
**When**: 2026-12-03 13:46 -05:00
**By**: Claude Code Agent (claude-opus-5-5)

**Branch**: feature/issue-248 at `590c25d`
**Addressed**: Local Review (Pre-Push) at `662dc27` (2026-12-03 13:43 -05:00)
**Commits**: 59b7bd1, 2c0212d, 590c25d

### Actions
- [x] (must-fix) Every Qt link line now uses the versioned `Qt${CAMP_QT_MAJOR}::X` (178 lines; `grep -c 'Qt::'` = 0); the comment by the Qt selection says why (rqt_helm_manager is in export_camp, ADR-0003). Code-only commit 59b7bd1 says it supersedes bbfdd15; the plan's "camp exports nothing" reasoning corrected in 2c0212d — `CMakeLists.txt:47-60`, `CMakeLists.txt:313-316`
- [x] (suggestion) `camp::map::MimeDataType` -> member alias `MapItemMimeData::RetrieveDataType`, used by the declaration, definition and test_map_model — `src/camp_map/map/map_item_mime_data.h:18-26`

### Checks
- Scratch copy on Rolling (core install sourced; marine_ais_msgs and marine_colormap(_widgets) built read-only into the scratch install): configure and generate with tests ON, "camp: Qt 6.10.2 (major 6, from qt_gui_cpp)", every versioned target resolved.
- Built `rqt_helm_manager` and `test_map_model` (-j 4); `test_map_model` offscreen: 7/7 passed.
- Exported targets file `CMakeFiles/Export/.../export_campExport.cmake`: rqt_helm_manager's INTERFACE_LINK_LIBRARIES ends `Qt6::Core;Qt6::Widgets` (no versionless Qt::).
- Not built here: the main executable and the other tests (generate resolved their targets); no Qt 5 build. Scratch removed.

## Local Review (Pre-Push)
**Status**: complete
**When**: 2026-12-03 13:51 -05:00
**By**: Claude Code Agent (claude-opus-5-5)
**Verdict**: approved
**Dispatch**: resumed (agent afa69c73f03c3d37b, resume 1 of 3)

**Branch**: feature/issue-248 at `c8c02d2`
**Base**: origin/rolling
**Depth**: Deep (reason: whole part C diff, 12 files, 500+ changed lines; fix-round re-review of 59b7bd1, 2c0212d, 590c25d)
**Must-fix**: 0 | **Suggestions**: 2
**Round**: 2 | **Ship**: recommended — no must-fix findings; remaining suggestions can be applied or tracked

Reviewers: static analysis (no stray `Qt::`, no `Qt${CAMP_QT_MAJOR}` before it is set, git diff --check clean), governance, plan drift, Claude adversarial (fresh; Qt5-substituted CMakeLists diffed against ff3acd5: component sets unchanged), cross-model gemini and codex (both completed, suggestions only). Round 1 must-fix (versionless Qt on the exported target) is resolved by 59b7bd1.

### Findings
- [ ] (suggestion) Docs say "Qt 5 on Jazzy, Qt 6 on Rolling", but the major comes from qt_gui_cpp and is Qt 6 on Lyrical too; "Qt 6 on Rolling and later" or "the major qt_gui_cpp uses" — `README.md:26`, `AGENTS.md:46`, `.agents/README.md:4`
- [ ] (suggestion) Plan rows 3 and 4 still describe `Qt::OpenGL`/`Qt::SvgWidgets` and a namespace-scope alias; rows now superseded by 59b7bd1 and 590c25d — `.agent/work-plans/issue-248/plan.md` (Approach rows 3-4)

Dropped or already settled: setAutoCompletion guard (settled). Codex adds that the alignment combo is never loaded from the pattern, so editing another field can write a stale alignment back to the mission; that bug predates this change and belongs to the owner's existing intent question, not to part C. Exported-target dependency discovery (`ament_export_dependencies`) predates this change. Restricting the major regex, Test under BUILD_TESTING, rosgraph_msgs leftovers: as round 1 (same rule as marine_colormap_widgets / pre-existing / none found).

## Checkpoint
**Status**: complete
**When**: 2026-12-03 13:52 -05:00
**By**: Claude Code Agent (claude-opus-5-5)
**Decided-by**: host (orchestrator: round-2 pre-push review approved, 0 must-fix; its two wording suggestions go to triage after publish)
**After**: publish
**Decision**: publish

The owner ran the Qt 6 build (at 5be3b87's predecessor 662dc27, before the versioned-link fix) of CCOMAutonomousMissionPlanner on Rolling over X forwarding and zoomed and panned the map: "Camp worked. All I did was zoom and pan the map for now, but it's a good first smoke test."

## Integrated Review
**Status**: complete
**When**: 2026-12-03 13:53 -05:00
**By**: Claude Code Agent (claude-opus-5-5)
**Reviews-read**: none

**PR**: #258 at `909ca38`
**Sources**: 1 (Local Review (Pre-Push) @ `c8c02d2`, covers `909ca38` via bookkeeping; no GitHub reviews or conversation comments; no CI registered on `rolling`)
**Cross-source confirmations**: 0
**CI**: none

### Findings
- [x] (suggestion, Local Review (Pre-Push) @ `c8c02d2`, covers `909ca38` via bookkeeping) Docs say "Qt 5 on Jazzy, Qt 6 on Rolling", but the major comes from `qt_gui_cpp` and is Qt 6 on Lyrical and later too; reword to "Qt 6 on Rolling and later" (or "the major `qt_gui_cpp` uses") — `README.md:26`, `AGENTS.md:46`, `.agents/README.md:4`
- [x] (suggestion, Local Review (Pre-Push) @ `c8c02d2`, covers `909ca38` via bookkeeping) Plan Approach rows 3-4 still describe linking `Qt::OpenGL`/`Qt::SvgWidgets` and a namespace-scope `retrieveData` alias, superseded by 59b7bd1 and 590c25d (member alias); update the rows so the plan the Jazzy backport reads matches what shipped — `.agent/work-plans/issue-248/plan.md`

### Notes
- Already in the PR body's "Open for the owner", not action items here: no Qt 6 version floor (host decision, owner may veto); the intent of `setAutoCompletion` (only guarded here); the pre-existing survey-pattern alignment combo box defect (never set from the pattern; not from this PR).

### False positives

## Checkpoint
**Status**: complete
**When**: 2026-12-03 13:54 -05:00
**By**: Claude Code Agent (claude-opus-5-5)
**Decided-by**: host (orchestrator: two small wording suggestions, both valid; fix before the merge question)
**After**: findings
**Decision**: address

## Implementation
**Status**: complete
**When**: 2026-12-03 13:54 -05:00
**By**: Claude Code Agent (claude-opus-5-5)
**Dispatch**: resumed (agent ab41b10ed59cb4db8, resume 1 of 3)

**PR**: #258 at `7e194c8`
**Addressed**: Integrated Review at `909ca38` (2026-12-03 13:53 -05:00)
**Commits**: 48068f8, 7e194c8

### Actions
- [x] Docs now say the Qt major is the one qt_gui_cpp uses (Qt 5 on Jazzy, Qt 6 on Lyrical, Rolling and later); code-only docs commit 48068f8, in AGENTS.md only that factual line changed — `README.md:26`, `AGENTS.md:46-47`, `.agents/README.md:3-4`
- [x] Plan Approach row 3 names `Qt${CAMP_QT_MAJOR}::OpenGL`/`SvgWidgets` (59b7bd1), row 4 the member alias `MapItemMimeData::RetrieveDataType` (590c25d); records commit 7e194c8 — `.agent/work-plans/issue-248/plan.md`

### Checks
- Text-only changes; no build (as directed). Commits ran every pre-commit hook.

## Local Review
**Status**: complete
**When**: 2026-12-03 13:56 -05:00
**By**: Claude Code Agent (claude-opus-5-5)
**Verdict**: approved

**PR**: #258 at `c04d4ec`
**Depth**: Deep (reason: cold read, cross-model only: codex, per handoff)
**Must-fix**: 0 | **Suggestions**: 2

### Findings
- [ ] (suggestion) Qt 6 follows network redirects by default (NoLessSafeRedirectPolicy) where Qt 5 did not; tile and capabilities requests set no policy, so a map server can now redirect camp to another host and the result is cached under the original key. Set an explicit redirect policy on both majors, or accept the Qt 6 default deliberately (follow-up) — `src/camp_map/util/cached_file_loader.cpp:79`
- [ ] (suggestion) Pre-existing: the installed export (ament_export_targets) has no ament_export_dependencies, so a fresh find_package(camp) consumer linking camp::rqt_helm_manager is not given Qt${CAMP_QT_MAJOR}/rqt_gui_cpp targets; the versioned-name comment's rationale depends on that. Follow-up, verify with an install-tree consumer — `CMakeLists.txt:333`

Codex finding on the setAutoCompletion guard / alignment combo (`src/camp/surveypatterndetails.cpp:28`) dropped: the pre-existing alignment defect is settled out of scope.

## Integrated Review
**Status**: complete
**When**: 2026-12-03 13:57 -05:00
**By**: Claude Code Agent (claude-opus-5-5)
**Dispatch**: resumed (agent a42964de9d6a71cf8, resume 1 of 3)
**Reviews-read**: none

**PR**: #258 at `3c0ac33`
**Sources**: 1 (Local Review @ `c04d4ec`, covers `3c0ac33` via bookkeeping; no GitHub reviews or conversation comments; no CI registered on `rolling`)
**Cross-source confirmations**: 0
**CI**: none

The Integrated Review at `909ca38` had two findings. Implementation `c04d4ec` fixed both (commits 48068f8 and 7e194c8), so they are closed.

### Findings
- [x] (suggestion, Local Review @ `c04d4ec`, covers `3c0ac33` via bookkeeping) The exported `rqt_helm_manager` (`install(TARGETS ... EXPORT export_camp)`, `ament_export_targets` at `CMakeLists.txt:333`) has an interface that names `Qt${CAMP_QT_MAJOR}::Core`/`Widgets`, `rqt_gui_cpp::rqt_gui_cpp`, `rclcpp::rclcpp`, `tf2_ros::tf2_ros` and `${marine_interfaces_TARGETS}`. There is no `ament_export_dependencies` anywhere, so a `find_package(camp)` consumer never finds those packages, and the imported targets are undefined. This PR's new comment at `CMakeLists.txt:56-58` assumes consumers resolve the versioned Qt names, which only works once camp exports these dependencies. Fix in this PR: add `ament_export_dependencies(Qt${CAMP_QT_MAJOR} rqt_gui_cpp rclcpp tf2_ros marine_interfaces)`, the packages the exported interface names, before `ament_package()`. — `CMakeLists.txt:333`

### Notes
- For the owner (host decision; the owner may veto it): on Qt 6, `QNetworkAccessManager` follows redirects by default (`NoLessSafeRedirectPolicy`: it follows them, but never from https to http). Qt 5 did not follow them, and `CachedFileLoader::load` sets no policy (`src/camp_map/util/cached_file_loader.cpp:79`). On Rolling, a tile or capabilities server can now redirect camp to another host. The body that comes back is cached under the original request's key. That is ordinary semantics for a followed redirect: the content answers the URL camp asked for, and the poisoned-cache check (#177) still applies. So I do not count it as a correctness bug in this diff. Keep the Qt 6 default; nothing is set on Qt 5 now.
- Already in the PR body's "Open for the owner": no Qt 6 version floor; what `setAutoCompletion` was meant to do; the older survey-pattern alignment combo box defect.

### False positives

## Checkpoint
**Status**: complete
**When**: 2026-12-03 13:57 -05:00
**By**: Claude Code Agent (claude-opus-5-5)
**Decided-by**: host (orchestrator: one small valid finding, exported dependencies, within reach in this PR)
**After**: findings
**Decision**: address

## Implementation
**Status**: complete
**When**: 2026-12-03 14:00 -05:00
**By**: Claude Code Agent (claude-opus-5-5)
**Dispatch**: resumed (agent ab41b10ed59cb4db8, resume 2 of 3)

**PR**: #258 at `cab17c5`
**Addressed**: Integrated Review at `3c0ac33` (2026-12-03 13:57 -05:00)
**Commits**: e7625e6, cab17c5

### Actions
- [x] `ament_export_dependencies(Qt${CAMP_QT_MAJOR}Core Qt${CAMP_QT_MAJOR}Widgets rqt_gui_cpp rclcpp tf2_ros marine_interfaces)` after `ament_export_targets`; code-only commit e7625e6. Qt is exported by its per-module packages, following marine_colormap_widgets (`Qt${MCW_QT_MAJOR}Widgets`), not the suggested bare `Qt${CAMP_QT_MAJOR}` — `CMakeLists.txt:334-344`

### Checks
- Scratch Rolling build (core install sourced; marine_ais_msgs, marine_colormap(_widgets) built read-only into scratch): camp tests OFF, full build -j 4 and install, "camp: Qt 6.10.2".
- Installed `export_campExport.cmake` INTERFACE_LINK_LIBRARIES names exactly marine_interfaces::*, rqt_gui_cpp::rqt_gui_cpp, rclcpp::rclcpp, tf2_ros::tf2_ros, Qt6::Core, Qt6::Widgets; the extras file exports "Qt6Core;Qt6Widgets;rqt_gui_cpp;rclcpp;tf2_ros;marine_interfaces".
- Scratch consumer (`find_package(camp)`, links `camp::rqt_helm_manager`) configures, builds and runs (rc 0). Control: with the exported list emptied in the installed extras file, the consumer's configure fails ("link interface of target camp::rqt_helm_manager contains ... but the target was not found").
- Scratch removed.

## Local Review
**Status**: complete
**When**: 2026-12-03 14:01 -05:00
**By**: Claude Code Agent (claude-opus-5-5)
**Verdict**: approved
**Dispatch**: resumed (agent afa69c73f03c3d37b, resume 2 of 3)

**PR**: #258 at `dc37e31`
**Depth**: Deep (reason: round 3 convergence check per handoff; scope 48068f8 and e7625e6)
**Must-fix**: 0 | **Suggestions**: 0

Cross-model: skipped (round-3 convergence check, per handoff). Checked: e7625e6's ament_export_dependencies list (Qt${CAMP_QT_MAJOR}Core, Qt${CAMP_QT_MAJOR}Widgets, rqt_gui_cpp, rclcpp, tf2_ros, marine_interfaces) matches package for package the INTERFACE_LINK_LIBRARIES of rqt_helm_manager in the installed export_campExport.cmake (marine_interfaces::*, rqt_gui_cpp::, rclcpp::, tf2_ros::, Qt6::Core, Qt6::Widgets), and rqt_helm_manager has no other link lines (CMakeLists.txt:306-316). Qt5Core/Qt5Widgets and Qt6Core/Qt6Widgets are each real per-module config packages, so the same list resolves on both majors; same form as marine_colormap_widgets (Qt${MCW_QT_MAJOR}Widgets). 48068f8 docs now say the major is qt_gui_cpp's: Qt 5 on Jazzy, Qt 6 on Lyrical, Rolling and later; accurate in all three files.

### Findings
- [ ] No issues found. LGTM.

## Integrated Review
**Status**: complete
**When**: 2026-12-03 14:01 -05:00
**By**: Claude Code Agent (claude-opus-5-5)
**Dispatch**: resumed (agent a42964de9d6a71cf8, resume 2 of 3)
**Reviews-read**: none

**PR**: #258 at `754f244`
**Sources**: 1 (Local Review @ `dc37e31`, covers `754f244` via bookkeeping; no GitHub reviews or conversation comments; no CI registered on `rolling`)
**Cross-source confirmations**: 0
**CI**: none

The Integrated Review at `3c0ac33` left one finding, the exported dependencies. Commit e7625e6 fixed it, and the Implementation `dc37e31` checked it with an install-tree consumer and a control run. That closes it. The Local Review at `dc37e31` is approved with 0 must-fix and 0 suggestions. Its "- [ ] No issues found. LGTM." line is not a finding, so it is not carried here.

### Findings

### Notes
- For the owner, already in the PR body's "Open for the owner": no Qt 6 version floor (a host decision; the owner may veto it); what `setAutoCompletion` was meant to do (the call is only guarded here); the older survey-pattern alignment combo box defect (not from this PR).
- For the owner: on Qt 6, `QNetworkAccessManager` follows redirects by default (`NoLessSafeRedirectPolicy`), where Qt 5 did not. `CachedFileLoader::load` sets no policy (`src/camp_map/util/cached_file_loader.cpp:79`). A tile or capabilities server can now redirect camp on Rolling, and the result is cached under the original key. This is ordinary semantics for a followed redirect, not a correctness bug in this diff; for now the Qt 6 default is kept.

### False positives

## Checkpoint
**Status**: complete
**When**: 2026-12-03 14:09 -05:00
**By**: Claude Code Agent (claude-opus-5-5)
**Decided-by**: owner
**After**: merge
**Decision**: merge

Owner answered "Merge (Recommended)" for camp#258 into rolling. camp has no CI on rolling; merged with --no-wait under the owner's port rule (2026-12-01). Host decisions listed for veto and not vetoed: no Qt 6 floor; setAutoCompletion guarded on Qt 5 only; Qt 6 default redirect policy kept.

## Checkpoint
**Status**: complete
**When**: 2026-12-03 15:45 -05:00
**By**: Claude Code Agent (claude-opus-5-5)
**Decided-by**: owner
**After**: plan
**Decision**: revise

Part C merged (#258, 127503f). The owner chose to start part D: asked which port items to start, he picked "camp part D: Rolling CI" ("add a `rolling` trigger and a Rolling job to camp's CI (same workflow on both branches, Rolling job skipped on jazzy). A CI change, so yours to approve; the drive brings the PR to you."). Revise the plan for part D only: the CI shape in the rolling-port workflow (Jazzy job plus Rolling job; Rolling job skipped on jazzy with `if: (github.base_ref || github.ref_name) != 'jazzy'`; both branches carry the same workflow file; geodesy from source where needed). camp's Rolling dependencies not released on Rolling (grid_map, marine_ais_msgs, marine_colormap, sound_play) must be handled in the Rolling job. Part E (operator test) stays a person's.

## Plan Authored
**Status**: complete
**When**: 2026-12-03 16:05 -05:00
**By**: Claude Code Agent (claude-sonnet-5-5)
**Plan**: `.agent/work-plans/issue-248/plan.md` at `3f4b3db`

Plan revised for part D only: one CI commit adding a `rolling` trigger and a Rolling job (skipped on jazzy), building grid_map, nav2_msgs/nav2_common (navigation2 main) and the marine repositories' rolling branches from source. Verified by CI on the PR; local dry run limited to the clone, colcon-closure and rosdep-check steps because Docker is not usable.

## Plan Review
**Status**: complete
**When**: 2026-12-03 15:49 -05:00
**By**: Claude Code Agent (claude-opus-5-5)
**Verdict**: needs-work

**Issue**: #248 — Port camp to ROS 2 Rolling and Qt 6
**Plan**: `.agent/work-plans/issue-248/plan.md` at `3f4b3db` (part D only; Plan Authored `aa20a2b`; go-ahead in Checkpoint `7fcf5d3`)
**Branch**: `feature/issue-248`

Owner decisions, settled (not reopened here): (1) part D goes ahead; (2) asked "What should camp's CI do on Rolling?", the owner answered "Build only nav2_msgs (Recommended)": the Rolling job clones navigation2 `main` but builds only `nav2_msgs` and `nav2_common`, an exception to his rule that no CI job builds Nav2 source. Unpinned branch clones follow the model repositories (host decision, open to the owner's veto). These settle the plan's two Open Questions.

### Evaluation

| Dimension | Verdict | Notes |
|---|---|---|
| Scope | Good | One file, `.github/workflows/ci.yml`, in its own commit; records separate. |
| Issue alignment | Good | Matches the checkpoint: `rolling` trigger, Rolling job, same file on both branches, the Rolling job skipped on jazzy. grid_map, marine_ais_msgs and marine_colormap come from source; sound_play is still commented out in `package.xml:56`, so nothing is needed for it. Serves: "Goal: the Rolling port, rolker/unh_marine_autonomy#415 (camp has no goals document). Design section: none." Accepted. |
| File targeting | Good | Only the workflow. The unh_marine_navigation clone is needed: camp declares and links `marine_nav_interfaces` and `marine_nav_tasks` (`package.xml:52-53`, `CMakeLists.txt:25-26,247-248,713-714,740`). |
| Consequences | Good | Cherry-pick to jazzy handed off; manifest pins checked. Renaming the job's check (`build-and-test` to `build-and-test (jazzy)`) breaks no required check: neither branch is protected, and the only ruleset (`require_pr`, default branch) requires no status checks. |
| Principle alignment | Needs work | The Verification section says the Jazzy job is skipped on the PR to `rolling`; it is not (finding 1). |
| ADR compliance | Good | ADR-0004/0005 (CI gate) and ADR-0013 are addressed. |
| ROS conventions | Good | rosdep over the `colcon list --packages-up-to camp` closure with no `-r`, and the test step selecting `camp`, both as in `rolker/marine_colormap`'s `rolling` CI. The skip condition `(github.base_ref \|\| github.ref_name) != 'jazzy'` is word for word the one in both models. Adding `git` to the dev-tools install matches unh_marine_autonomy's Rolling job. |

Closure checked independently. I made the six clones (four rolker repositories on `rolling`, grid_map on `rolling`, navigation2 on `main`) with camp symlinked, then ran `colcon list --packages-up-to camp`. It gives exactly the plan's 17 packages. The only Nav2 packages in it are `nav2_msgs` and `nav2_common`: `nav2_msgs` build-depends only on `nav2_common` within navigation2, and none of `marine_nav_{interfaces,tasks,utilities}`, `marine_autonomy`, `marine_interfaces` or `marine_tiled_raster_store` brings in another Nav2 package. The six Nav2 packages of unh_marine_navigation stay on disk, outside the closure, as in unh_marine_autonomy's Rolling job. `ROS_DISTRO=rolling rosdep check` over the closure: satisfied. This host is not a clean container, so that is weak evidence.

### Findings

1. **[Principle alignment, must-fix]** The Verification section says the Jazzy job is skipped on a PR to `rolling`. It is not. In both models (marine_colormap and unh_marine_autonomy on `rolling`) the `jazzy` job has no `if:` and runs on every trigger, and the plan's step 2 adds no `if:` to it either. So the PR to `rolling` will also run rolling's camp on Jazzy against the `jazzy` branches of the four sibling repositories. Step 5 ("shows nothing regressed only on a jazzy target") and the Verification bullet should say that this job runs on the PR. They should also say what a red Jazzy result there means: either a real Jazzy break in rolling's code (fix it) or rolling's camp needing sibling API that `jazzy` lacks (report it to the Jazzy machine, not hide it).
2. **[ROS conventions, suggestion]** Say whether the Rolling test step sources `install/setup.bash`. Camp's Jazzy job does; marine_colormap's and unh_marine_autonomy's Rolling jobs do not, on purpose, so that a missing workspace test_depend fails the job. "All sourcing `/opt/ros/rolling`" leaves this open.
3. **[Consequences, suggestion]** Write the owner's nav2 exception into the header comment: only `nav2_msgs` and `nav2_common` enter the build, and the closure keeps the rest of the clone out. Also add a guard against drift, for example printing the `colcon list` paths, as the model already does, and a note that a new Nav2 dependency would show up there. A later editor should not mistake the navigation2 clone for a breach of the no-Nav2-source rule.
4. **[Scope, suggestion]** "A fix goes in the same commit while unmerged" means amending and force-pushing. Say how: either amend and push with `--force-with-lease`, or fix-up commits and a squash merge, which the ruleset allows. Either way, the Jazzy machine still gets one commit to cherry-pick. Also note that `-DBUILD_TESTING=ON` builds grid_map's and nav2's own tests, which adds build time and gives third-party test code a way to break the job. The plan's expected first-run fixes should name this, or the flag could be limited to camp (marine_ais builds a separate step without it).

### Summary

The approach is sound and matches the models. The 17-package closure is confirmed, with exactly `nav2_msgs` and `nav2_common` from navigation2, as the owner decided. One must-fix: the plan wrongly expects the Jazzy job to be skipped on the PR to `rolling`. After that correction the plan is ready.

### Recommended Actions

- [ ] Correct step 5 and the Verification section: the Jazzy job runs on the PR to `rolling`; say how to read a failure there.
- [ ] (Suggestion) State whether the Rolling test step sources `install/setup.bash`, or leave it out as the models do.
- [ ] (Suggestion) Header comment: the owner's nav2_msgs/nav2_common exception and how the closure keeps the rest of navigation2 out.
- [ ] (Suggestion) Say how CI fixes stay in one commit, and whether BUILD_TESTING covers the third-party packages.

## Checkpoint
**Status**: complete
**When**: 2026-12-03 15:50 -05:00
**By**: Claude Code Agent (claude-opus-5-5)
**Decided-by**: host (orchestrator: one plan-text must-fix and three suggestions, all small)
**After**: plan
**Decision**: revise

The owner's answer on the Rolling job, asked "What should camp's CI do on Rolling?": "Build only nav2_msgs (Recommended)" — the Rolling job clones navigation2 main and builds only nav2_msgs and nav2_common.

## Plan Authored
**Status**: complete
**When**: 2026-12-03 16:20 -05:00
**By**: Claude Code Agent (claude-sonnet-5-5)
**Dispatch**: resumed (agent a5cb15cd61231873d, resume 1 of 3)
**Plan**: `.agent/work-plans/issue-248/plan.md` at `37e303f`

Plan 303f3df findings taken in: the Jazzy job runs on PRs to rolling and a red run there is read as a Jazzy break or missing sibling API; the Rolling test step does not source install/setup.bash; the nav2_msgs/nav2_common exception goes in the header comment with the echoed closure as drift guard; CI fixes are fix-up commits squash-merged into one; third-party tests are not built (two-step build, BUILD_TESTING=ON for camp only). The resolved navigation2 open question is dropped.

## Plan Review
**Status**: complete
**When**: 2026-12-03 15:52 -05:00
**By**: Claude Code Agent (claude-opus-5-5)
**Verdict**: needs-work
**Dispatch**: resumed (agent a17516c552b8dcbba, resume 1 of 3)

**Issue**: #248 — Port camp to ROS 2 Rolling and Qt 6
**Plan**: `.agent/work-plans/issue-248/plan.md` at `37e303f` (part D; Plan Authored `81ca7d9`); re-review of the diff since the Plan Review in `303f3df`
**Branch**: `feature/issue-248`

The owner's decisions still stand as settled: part D goes ahead, and "Build only nav2_msgs (Recommended)". The open question on navigation2 is now removed from the plan.

### Evaluation

| Dimension | Verdict | Notes |
|---|---|---|
| Scope | Needs work | The new step 6 squash-merges the PR (finding 1). |
| Issue alignment | Good | Unchanged. |
| File targeting | Good | Unchanged. |
| Consequences | Good | The PR body note now also mentions the Jazzy job. |
| Principle alignment | Needs work | The earlier must-fix is fixed. The squash merge breaks the rule that code and records stay in separate commits (finding 1). |
| ADR compliance | Good | Unchanged. |
| ROS conventions | Good | The test step sources only `/opt/ros/rolling`, as the models do. Third-party tests are no longer built. |

The earlier findings, checked against the revision:
- Must-fix 1 (the Jazzy job runs on the PR to `rolling`): **taken in**. Step 5 and the Verification section now say the Jazzy job runs on that PR and how to read a red run there.
- Suggestion 2 (whether the test step sources `install/setup.bash`): **taken in**. It does not, as in the models; the Jazzy job keeps sourcing it.
- Suggestion 3 (header comment for the nav2 exception, and a guard against drift): **taken in**. The step echoes the closure paths, and the header names the owner's exception.
- Suggestion 4 (one commit for CI fixes, and BUILD_TESTING): **taken in, but the way the fixes become one commit is wrong** (finding 1). BUILD_TESTING is handled by a two-step build.

### Findings

1. **[Principle alignment, must-fix]** Step 6 squash-merges the PR. That folds the `.agent/` record commits into the CI commit, which breaks the rule that code and records stay in separate commits, and deadpool's cherry-pick depends on that rule. Camp PRs are merged with a merge commit by `merge_pr.sh`. My earlier suggestion offered "a squash merge" as one option; that was wrong, and this entry withdraws it. The fix-up commits should be folded on the branch instead: `git rebase -i --autosquash` (run non-interactively with `GIT_SEQUENCE_EDITOR=:`) before publishing, or amend and push with `--force-with-lease` while the PR is unmerged. The PR is then merged as usual, with a merge commit, and the CI change is one commit on `rolling`.
2. **[ROS conventions, suggestion]** Build step 1 is `--packages-up-to camp` with BUILD_TESTING OFF, which builds camp too. Step 2 then reconfigures and rebuilds camp with BUILD_TESTING ON, so camp, the largest package here, is built twice. Add `--packages-skip camp` to step 1, so that it builds only the dependencies.

### Summary

The must-fix and all three suggestions from the last review are taken in. One new must-fix: the squash merge in step 6 would merge the records into the CI commit. Squash the fix-ups on the branch and merge with a merge commit. After that change the plan is ready.

### Recommended Actions

- [ ] Step 6: fold the fix-up commits on the branch (autosquash, or amend with `--force-with-lease`); keep the normal merge commit; no squash merge.
- [ ] (Suggestion) Build step 1: add `--packages-skip camp`.

## Checkpoint
**Status**: complete
**When**: 2026-12-03 15:51 -05:00
**By**: Claude Code Agent (claude-opus-5-5)
**Decided-by**: host (orchestrator: the remaining must-fix is a merge-procedure point and the suggestion a one-flag change; both become implement directions rather than a third plan round)
**After**: plan
**Decision**: proceed

Directions for implement: (1) CI fixes after the first commit are squashed on the branch (git rebase --autosquash, or amend + push --force-with-lease while unmerged), never by a squash merge; the PR is merged with a merge commit so the CI commit stays separate from the .agent/ records; plan.md is corrected to say so in the records commit. (2) Build step 1 (dependencies, BUILD_TESTING=OFF) adds --packages-skip camp so camp is built once.

## Implementation
**Status**: complete
**When**: 2026-12-03 15:53 -05:00
**By**: Claude Code Agent (claude-opus-5-5)
**Branch**: feature/issue-248 at `a6690d3`

- `a6690d3` (code, only `.github/workflows/ci.yml`): triggers on `rolling` and `jazzy`; job `build-and-test` renamed `jazzy` (steps unchanged, its test comment moved to the header); new job `rolling` (`ros:rolling-ros-core`, skipped on `jazzy`, `git` added to the dev-tools line) cloning the four siblings on `rolling`, `grid_map` `rolling` and `navigation2` `main`; rosdep over the echoed `colcon list --packages-up-to camp` closure without `-r`; build in two steps (dependencies with `--packages-skip camp` and BUILD_TESTING=OFF, then camp alone with ON); test without sourcing `install/setup.bash`; `test-result` under `if: always()`. Header comment covers the shared file, the skip, how to read a red Jazzy run on a PR to `rolling`, the source dependencies, and the owner's nav2_msgs/nav2_common exception with the echoed closure as drift guard.
- `cbc6098` (records): plan.md step 6 now folds fix-ups on the branch (autosquash, `--force-with-lease` while unmerged) and merges with a merge commit, never a squash merge; build step 1 has `--packages-skip camp` (checkpoint 9dc2f33 directions).
- Checked: YAML parse (jobs `jazzy`, `rolling`); actionlint 1.7.7 (scratch download) with shellcheck from the workspace .venv, clean; pre-commit on the file (check-yaml, yamllint, whitespace), passed; `git diff --check` clean. Dependency closure in a scratch clone of the six repositories: `colcon list --packages-up-to camp` gives exactly the plan's 17 packages, with only `nav2_msgs` and `nav2_common` from navigation2; with `--packages-skip camp`, 16.
- Not checked: rosdep install, build and test in the containers (no Docker here); CI on the PR is the real check, for both jobs.

## Local Review (Pre-Push)
**Status**: complete
**When**: 2026-12-03 15:59 -05:00
**By**: Claude Code Agent (claude-opus-5-5)
**Verdict**: approved

**Branch**: feature/issue-248 at `92e2f80`
**Base**: origin/rolling
**Depth**: Standard (reason: CI workflow (enforcement file) change, one code file; the rest is records)
**Must-fix**: 0 | **Suggestions**: 1
**Round**: 1 | **Ship**: recommended — no must-fix findings; remaining suggestions can be applied or tracked

Part D code is a6690d3 (.github/workflows/ci.yml). Checked: yamllint clean (actionlint 1.7.7 clean per implementation); jazzy job steps byte-identical apart from triggers, job-id rename and comment moves; the rename breaks no required check (no branch protection, ruleset require_pr has no status checks); the `if:` skips rolling for push/PR on jazzy only; all six clone branches exist (siblings rolling, grid_map rolling, navigation2 main); the adversarial pass rebuilt the 17-package closure (navigation2 contributes only nav2_common and nav2_msgs) and resolved all 63 rosdep keys for ubuntu:resolute/rolling, Qt 5 and Qt 6 keys included; qt6-base-dev brings the offscreen QPA plugin and every GUI test sets QT_QPA_PLATFORM=offscreen; the two-step build and the unsourced colcon test match the green marine_colormap rolling job. No container ran: CI on the PR is the real check. Cross-model: gemini and codex completed, suggestions only. Dropped: check-name rename (verified no required checks), nav2 closure enforcement (settled: echo only), dist-upgrade, test-result guard and persist-credentials (same as the green model workflows; hardening beyond scope).

### Findings
- [ ] (suggestion) rosdep installs the test_depends of all 16 dependency packages built with BUILD_TESTING=OFF; with no -r, an unresolvable third-party test-only key would fail the job (all resolve today; flagged by codex, gemini and Claude adversarial; deferrable) — `.github/workflows/ci.yml:210`

## Checkpoint
**Status**: complete
**When**: 2026-12-03 16:00 -05:00
**By**: Claude Code Agent (claude-opus-5-5)
**Decided-by**: host (orchestrator: pre-push review approved, 0 must-fix; CI on the PR is the real check of a workflow change)
**After**: publish
**Decision**: publish

## Integrated Review
**Status**: complete
**When**: 2026-12-03 16:50 -05:00
**By**: Claude Code Agent (claude-opus-5-5)
**Reviews-read**: none

**PR**: #262 at `c1fa78b`
**Sources**: 2 (Local Review (Pre-Push) @ `92e2f80` (covers c1fa78b via bookkeeping), CI rollup: run 47201954905, both attempts)
**Cross-source confirmations**: 0
**CI**: failures-noted

### Findings
- [x] (must-fix, CI rollup) Rolling job: `test_layer_draw_class` times out at 60 s on both attempts in `DiscoveredGridStaysUnderAnEarlierMarkerArray`. Cause is in camp's code, not the test: on Rolling, the buffer-aware rmw creates a hidden `<topic>/_buf_cpu` companion topic, of the same type, for each publisher and subscription. camp's graph discovery does not skip hidden names, so the Markers layer it spawns for `/demo/depth_contour` subscribes, which creates `/demo/depth_contour/_buf_cpu`; that topic is discovered and gets a layer of its own, and so on. The names tree grows without bound, and `NamesManager::processPendingUpdates` → `Name::set_types` → `MapItem::setStatus` → `Map::updateDisplay` → recursive `Map::index` keeps the main thread busy, so `drain()` never returns. Reproduced on this host (Rolling, Qt 6) with a scratch build pinned to one CPU (`taskset -c 0`): it hangs, the layer list reads `/demo/depth_contour/_buf_cpu/_buf_cpu/…`, and a main-thread backtrace shows that call chain. With 2 or more CPUs it passes, because the grid is found before the tree grows, which is why part C passed locally. This is not a GL problem: with GL disabled the test still passes on several CPUs, and EachLayerTypeHasItsClass takes 1.6 s on one CPU, as it does on CI. The same runaway affects the real app on Rolling. Fix: skip hidden topic and service names in discovery (any `/`-separated token starting with `_`, like rclpy's `topic_or_service_is_hidden`, which rviz_common's `isTopicOrServiceHidden` also mirrors), in `GraphThread::run` or `NamesManager`, and add a regression test that spawns no layer for a `<topic>/_buf_cpu` name. Jazzy has no `_buf_cpu` topics, so the fix also belongs on the jazzy backport list — `src/camp_map/ros/graph_thread.cpp`

### Notes
- (suggestion, Local Review (Pre-Push) @ `92e2f80`, deferred by owner's loop) rosdep installs the test_depends of the 16 dependency packages built with BUILD_TESTING=OFF; with no `-r`, an unresolvable third-party test-only key would fail the job (all resolve today). Kept as a note, not an action item — `.github/workflows/ci.yml:210`

### False positives

## Checkpoint
**Status**: complete
**When**: 2026-12-03 16:50 -05:00
**By**: Claude Code Agent (claude-opus-5-5)
**Decided-by**: host (orchestrator: the must-fix is what keeps this PR's Rolling job red; fix it here as its own code commit, separate from the CI commit, so deadpool can cherry-pick both)
**After**: findings
**Decision**: address

## Implementation
**Status**: complete
**When**: 2026-12-03 16:55 -05:00
**By**: Claude Code Agent (claude-opus-5-5)
**Dispatch**: resumed (agent a65b2fc810bca727f, resume 1 of 3)

**PR**: #262 at `e03dd8d`
**Addressed**: Integrated Review at `c1fa78b` (2026-12-03 16:50 -05:00)
**Commits**: e03dd8d

### Actions
- [x] (must-fix, CI rollup) Rolling's hidden `<topic>/_buf_cpu` companions spawned layers recursively and hung the main thread. `GraphThread::run` now drops topic and service names with any `/`-separated part starting with `_` (new `camp::ros::isHiddenName`, as rclpy/rviz_common). Regression tests `LayerDrawClass.HiddenNamesAreRecognised` and `LayerDrawClass.NoLayerForAHiddenName` (no layer for any hidden name after publishing `/demo/hidden_test/_buf_cpu` and `/demo/hidden_test`) — `src/camp_map/ros/graph_thread.cpp`, `src/camp_map/ros/graph_thread.h`, `test/test_layer_draw_class.cpp`

### Checks
- Scratch build of camp only (BUILD_TESTING=ON) on this host's Rolling against the hosted underlay, core and ui layers (read only); scratch removed afterwards.
- `taskset -c 0 test_layer_draw_class`: 11 tests passed in 1.4 s. With `isHiddenName` forced to return false (temporary, not committed), the same run hung until the 60 s timeout, so the hang reproduces here and the fix removes it.
- Full camp suite (`colcon test --packages-select camp`): 573 tests, 0 errors, 0 failures, 28 skipped.
- pre-commit on the three files passed. Jazzy not built here; the change is plain C++ with no new API. It belongs on the jazzy backport list with the CI commit.

## Local Review
**Status**: complete
**When**: 2026-12-03 16:59 -05:00
**By**: Claude Code Agent (claude-opus-5-5)
**Verdict**: changes-requested

**PR**: #262 at `7e54910`
**Depth**: Standard (reason: CI workflow (enforcement file) plus one code fix; scope e03dd8d since the Integrated Review at c1fa78b, with a6690d3)
**Must-fix**: 1 | **Suggestions**: 0

The hidden-name rule matches rclpy's `topic_or_service_is_hidden` exactly (`any(token for token in name.split('/') if token.startswith('_'))`, /opt/ros/rolling rclpy; empty tokens ignored, as `end > start` does) and the rule rviz_common's `isTopicOrServiceHidden` documents, which names both `<topic>/_buf_cpu` and `<action>/_action/feedback`. Services are filtered too; actions' `/_action/` topics and services are therefore hidden, and camp uses no rclcpp_action, so nothing it needs is lost. Node names are not filtered; they spawn no subscription, so no runaway (rqt/`ros2 node list` hide `_` nodes, a cosmetic difference only). Jazzy: plain C++ on the same `std::map` API, and origin/jazzy's graph_thread.cpp has the same loop, so the commit cherry-picks. Regression test: on Jazzy (no companions) NoLayerForAHiddenName fails by assertion without the fix, since it publishes `/demo/hidden_test/_buf_cpu` itself; on Rolling the original runaway shows as the test hanging to its 60 s timeout (the implementation confirmed this with isHiddenName forced false, `taskset -c 0`). cppcheck: only an unknownMacro configuration notice from ros_common.h, not this change. CI on 7e54910 (run 47211981176): both jobs pending at review time. Cross-model: Codex (the PR's one cold read) failed, usage limit until 18:25; no other agent per the host's rule.

### Findings
- [x] (must-fix) Three other discovery paths call `get_topic_names_and_types()` directly on a 1 s timer and match by type plus name substring, so on Rolling each also subscribes to the hidden `_buf_cpu` companion, whose subscription makes the next level: one more subscription per second, without bound, and duplicate messages. Apply `isHiddenName` there too (nav_source matches an exact name and is safe) — `src/camp/ais/ais_manager.cpp:22`, `src/camp/footprint/footprint_manager.cpp:20`, `src/camp/collision_monitor/collision_monitor_manager.cpp:45`

## Implementation
**Status**: complete
**When**: 2026-12-03 17:14 -05:00
**By**: Claude Code Agent (claude-opus-5-5)
**Dispatch**: resumed (agent a65b2fc810bca727f, resume 2 of 3)

**PR**: #262 at `ef0d287`
**Addressed**: Local Review at `7e54910` (2026-12-03 16:59 -05:00)
**Commits**: ef0d287 (the discovery commit e03dd8d with this fix folded in by `git rebase --autosquash origin/rolling`; record commits kept, rewritten SHAs; the host force-pushes with lease)

### Actions
- [x] (must-fix) AISManager, FootprintManager and CollisionMonitorManager now skip names for which `camp::ros::isHiddenName` is true, before any type or name match. A grep found one more `get_topic_names_and_types` call, `src/camp/nav_source.cpp:32`, which matches an exact configured name and is left unchanged. The only `get_service_names_and_types` call is GraphThread's, which was already filtered. New regression test `test_ais_manager_discovery` (`AISManagerDiscovery.HiddenTopicIsNotSubscribed`): it publishes AISContact on `/ais_discovery_test/_hidden` and on a visible topic, runs the scan slot, and checks that the visible topic is subscribed and the hidden one is not. The Footprint and CollisionMonitor managers have no test seam short of their Footprint/CollisionMonitor render classes and were not given tests — `src/camp/ais/ais_manager.cpp:22`, `src/camp/footprint/footprint_manager.cpp:20`, `src/camp/collision_monitor/collision_monitor_manager.cpp:45`

### Checks
- Scratch build of camp only on this host's Rolling against the hosted core and ui layers (read only); scratch removed.
- `taskset -c 0`: test_ais_manager_discovery 1/1 and test_layer_draw_class 11/11 passed. With the AISManager check disabled (temporary, not committed), the new test failed: count_subscribers on the hidden topic was 1, expected 0.
- Full camp suite under `taskset -c 0 colcon test`: 575 tests, 0 errors, 0 failures, 28 skipped.
- pre-commit on the changed files passed, cmake-lint included. After the rebase the tree is identical to the pre-rebase tree.

## Local Review
**Status**: complete
**When**: 2026-12-04 08:57 -05:00
**By**: Claude Code Agent (claude-opus-5-5)
**Dispatch**: resumed (agent aaf2097839bc35167, resume 1 of 3)
**Verdict**: approved

**PR**: #262 at `eff3b53`
**Depth**: Standard (reason: cold read, cross-model only: codex, per handoff; plus re-check of the Local Review must-fix at 7e54910, scope ef0d287)
**Must-fix**: 0 | **Suggestions**: 1

The earlier must-fix is fixed. AISManager, FootprintManager and CollisionMonitorManager now check `camp::ros::isHiddenName` first in their topic loops, before any type or name match. A grep of src/ for graph listing calls (topic, service and node listings, publisher counts) finds nothing else unfiltered. nav_source matches an exact configured name. grid_manager and sonar_live_cache_manager iterate NamesManager names, which come from the already-filtered GraphThread. The only service listing is GraphThread's. test_ais_manager_discovery publishes AISContact on a hidden and a visible topic and asserts that only the visible one is subscribed. The implementation checked that it fails with the check removed. CI run 47345944021 on eff3b53 passed both jobs. Rolling: test_layer_draw_class passed in 1.09 s, test_ais_manager_discovery in 0.57 s, 575 tests with 0 failures. Jazzy: both passed. Codex cold read completed with 3 suggestions. Kept: #2. Already recorded: #1 (rosdep test_depends, a Note in the Integrated Review at c1fa78b). Dropped: #3 (check-name rename; the pre-push review at 92e2f80 found no branch protection and no required status checks).

### Findings
- [ ] (suggestion, Codex) The AIS test treats the visible topic's subscription as proof that the scanning node has also discovered the hidden publisher. Discovery is asynchronous, so the hidden count could read 0 with the filter removed. Wait until `node->get_topic_names_and_types()` holds the hidden name before the final scans — `test/test_ais_manager_discovery.cpp:48`

## Integrated Review
**Status**: complete
**When**: 2026-12-04 08:59 -05:00
**By**: Claude Code Agent (claude-opus-5-5)
**Reviews-read**: none
**Dispatch**: resumed (agent a66a8e40b1a52ae76, resume 1 of 3)

**PR**: #262 at `65111b4`
**Sources**: 2 (Local Review @ `eff3b53` (covers 65111b4 via bookkeeping), CI rollup)
**Cross-source confirmations**: 0
**CI**: pending

CI note: both jobs are in progress on 65111b4. That commit changes only bookkeeping since eff3b53, where both jobs passed (rolling and jazzy). The Rolling hang from the previous Integrated Review (hidden `_buf_cpu` names) is fixed by the hidden-name filter in this PR; the green Rolling job on eff3b53 confirms it. The pre-push note about rosdep installing test-only keys now shows as stale only because CMakeLists.txt changed. It stays a note, as already recorded, and gets no checkbox.

### Findings
- [x] (should-fix, Local Review @ `eff3b53` / Codex) `HiddenTopicIsNotSubscribed` can pass without the filter. The visible topic being subscribed does not prove that the scanning node has discovered the hidden publisher: discovery of each topic is asynchronous and independent, so with the filter removed, `count_subscribers(hidden)` could still read 0 and the test would be green. Fix: before the final scans, poll `node->get_topic_names_and_types()` until it holds `hidden` (with the same bounded loop, and an `ASSERT` that it appeared). Only then scan and expect 0 subscribers on `hidden` — `test/test_ais_manager_discovery.cpp:48`

### False positives

## Checkpoint
**Status**: complete
**When**: 2026-12-04 08:58 -05:00
**By**: Claude Code Agent (claude-opus-5-5)
**Decided-by**: host (orchestrator: a test that can pass without the filter is a gap; fix it as its own test commit on top, no history rewrite, so no force-push is needed; deadpool cherry-picks it after the discovery commit)
**After**: findings
**Decision**: address

## Implementation
**Status**: complete
**When**: 2026-12-04 09:03 -05:00
**By**: Claude Code Agent (claude-opus-5-5)
**Dispatch**: resumed (agent a65b2fc810bca727f, resume 3 of 3)

**PR**: #262 at `a325fb4`
**Addressed**: Integrated Review at `65111b4` (2026-12-04 08:59 -05:00)
**Commits**: a325fb4 (a new commit on top of the pushed branch; no rebase)

### Actions
- [x] (should-fix) `HiddenTopicIsNotSubscribed` now waits (bounded, 200 × 25 ms) until the scanning node's `get_topic_names_and_types()` lists the hidden topic, and asserts that it does. Only then does it run the final scans and expect no subscriber on it — `test/test_ais_manager_discovery.cpp:48`

### Checks
- Scratch build of camp only on this host's Rolling against the hosted core and ui layers (read only); scratch removed.
- `taskset -c 0 test_ais_manager_discovery`: passes with the AISManager check. With the check disabled (temporary, restored with git checkout) it fails with "subscribed to hidden topic /ais_discovery_test/_hidden".
- Full camp suite under `taskset -c 0 colcon test`: 575 tests, 0 errors, 0 failures, 1 skipped.
- pre-commit on the test file passed.

## Local Review
**Status**: complete
**When**: 2026-12-04 09:19 -05:00
**By**: Claude Code Agent (claude-opus-5-5)
**Dispatch**: resumed (agent aaf2097839bc35167, resume 2 of 3)
**Verdict**: approved

**PR**: #262 at `dc1bfa4`
**Depth**: Standard (reason: round 3 convergence check per handoff; scope a325fb4 against the Codex-derived AIS test finding)
**Must-fix**: 0 | **Suggestions**: 0

a325fb4 resolves the finding. After the visible topic is subscribed, the test now waits up to 5 s until the scanning node's own `get_topic_names_and_types()` lists `/ais_discovery_test/_hidden`, and asserts that it does. Only then does it run the final scans, so a zero subscriber count now means the topic was skipped, not that it was never discovered. The implementation saw it fail with the AISManager check disabled. Cross-model: skipped (round-3 convergence check, per handoff). CI run 47350210476 on dc1bfa4 passed both jobs. Rolling: 68/68 ctest, test_ais_manager_discovery passed in 0.59 s, 575 tests, 0 failures, 28 skipped. Skipped count: the 28 tests CI skips on this head are the same set as run 47345944021's, and every one is a "no offscreen GL context" skip (RasterGlRenderer 14, GggsRender 11, SonarLiveEviction 2, GggsBandSelect 1). No test went missing (575 and 68 in both runs). The implementer's local "1 skipped" against 28 is GL availability on that run: the GL tests ran there. Which single test skipped is not known, because the scratch log was removed.

### Findings
- [ ] No issues found. LGTM.

## Integrated Review
**Status**: complete
**When**: 2026-12-04 09:20 -05:00
**By**: Claude Code Agent (claude-opus-5-5)
**Reviews-read**: none
**Dispatch**: resumed (agent a66a8e40b1a52ae76, resume 2 of 3)

**PR**: #262 at `1f70b57`
**Sources**: 2 (Local Review @ `1f70b57`, approved with no findings; CI rollup)
**Cross-source confirmations**: 0
**CI**: pending

The should-fix from the previous Integrated Review (da86acb) is fixed in a325fb4. Verified in the code: `test/test_ais_manager_discovery.cpp` now polls `get_topic_names_and_types()` until the scanning node sees the hidden topic, and asserts that it did, before running the final scans. A zero subscriber count therefore means the topic was skipped, not missed by discovery. CI run 47350210476 passed both jobs on dc1bfa4, which has the same code as this head. On 1f70b57, which changes only bookkeeping, both jobs were still running when this was written. Both CI heads skipped 28 tests, all of them GL tests, so no test was lost. The pre-push note about rosdep installing test-only keys stays a note. It appears as stale only because CMakeLists.txt changed, and it gets no checkbox. There are no open findings. The PR is ready for the merge decision once CI on the head settles.

### Findings

### False positives

## Checkpoint
**Status**: complete
**When**: 2026-12-04 09:22 -05:00
**By**: Claude Code Agent (claude-opus-5-5)
**Decided-by**: owner ("merge it", after asking what _buf_cpu is)
**After**: merge
**Decision**: merge
