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
