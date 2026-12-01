# Plan: Field import: camp (2026-10-23), layer stacking, path clearing, track clearing, grid visibility and range, bathymetry render, platform icon, hide-left-panel

## Issue

https://github.com/rolker/camp/issues/249

## Context

Thirteen field commits (`e9a4e38` to `2bdad83`, 2026-10-21 to 23, 50 files, +4338/-48) are on the field server only. GitHub's `jazzy` is still at the fork point `8d44eb8`; the feature branch has only record commits on it. `jazzy` is the default branch of rolker/camp (checked with `gh repo view`), so `Closes #249` closes the issue on merge. The owner decided: one pull request, reviewed as a whole; CI plus the diff review only, the application is not run (nothing of CAMP builds or runs on this machine: no Jazzy, CAMP not ported to Rolling/Qt 6). CI (`.github/workflows/ci.yml`, `ros:jazzy-ros-core`, builds CAMP, runs every gtest offscreen, about 12 minutes) is the build and test gate; `jazzy` has no branch protection, so the host checks CI before merging. Because nothing compiles here, every follow-up commit must be exact against Qt 5 and Jazzy APIs.

## Approach

1. **Bring the field branch in** — fetch `refs/remotes/gitcloud/jazzy` from the scratch bare clone (`/tmp/claude-1000/-home-roland-project11/42151452-c5e7-474d-8f77-e1082cca8d23/scratchpad/import/camp.git`) into a temporary ref, `git merge --no-ff 2bdad83` into the feature branch (conflict-free), delete the ref. No remote is added. Field hashes are kept; the pull request is merged with a merge commit.
2. **One whole-diff review**, shared files first at their end state (`grid_map.cpp/.h`, `platform.cpp`, `CMakeLists.txt`), then the themes in order, each against the checklist below. Findings: small defects get a follow-up commit (with a test where one fits); larger points become proposed issues (text only, for the owner).
3. **Follow-up commit A (CMake comment)**: in `CMakeLists.txt` the comment starting "pulls camp_map + marine_colormap transitively ..." (field line 1341, inside the `test_range_persist` explanation that begins around line 1338) now sits above `test_grid_layer_visibility`. Move the new four-target group (`test_grid_layer_visibility`, `test_layer_draw_class`, `test_grid_map_range`, `test_bathymetry_render`) so the `test_range_persist` comment block is directly above `test_range_persist` again, and give the new group its own short comment. CMake comments only; no behaviour change.
4. **Follow-up commit B (bench assertion)**: in `test/test_bathymetry_render.cpp`, test `TheDemoGridRendersWellInsideItsPublishInterval`, drop `EXPECT_LT(ms, 400);` (and the comment above it). The time is already recorded (`RecordProperty("render_ms_1000x1000", ...)` and a `std::printf` line), so nothing else changes; rename the test to `TheDemoGridRenderTimeIsRecorded` only if no other file refers to it. Keep `ASSERT_TRUE(renderBathymetry(...))` so the render still has to succeed.
5. **The owner's two decision points** are implemented as the field wrote them; the evidence below goes in the pull request under `## Decision summary` and each alternative is a small commit the owner can ask for (not made unasked).
6. **Pull request text** (host publishes): `Closes #249`, base `jazzy`, the field commit range `8d44eb8..2bdad83` (13 commits listed), level-2 `## Decision summary`, a plain statement that the application was not run and what that leaves unchecked (layer stacking on a display, bathymetry and icon look, `--hide-left-panel` end to end, hidden grids, `~/clear_tracks` on a running CAMP), CI as the gate, and that it does not claim to fix CAMP#215. Records ride in the pull request.
7. **After the merge** (a note for the Rolling port issue, own issue): this import adds five test targets with `Qt5::` names and `ament_target_dependencies` calls (`test_path_clear_monitor`, `test_grid_layer_visibility`, `test_layer_draw_class`, `test_grid_map_range`, plus `find_package(std_srvs)`; the inventory lists `CMakeLists.txt:662, 1350, 1381, 1409, 1435`), two tests that include `tf2_ros/*.h` (`test_grid_layer_visibility.cpp`, `test_layer_draw_class.cpp`), and the `QtConcurrent::run` lambda in `GridMap::startRenderLocked` (valid on Qt 6).

## Owner decision 1: grids subscribe only while shown

What the code does (end state, `grid_map.cpp`, `occupancy_grid.cpp`): `subscribe()` in the constructor and when the layer becomes visible; `unsubscribe()` (`subscription_.reset()`) when it becomes hidden; QoS is depth 1, `durability_best_available`. Layers hidden from the start (`RosLayers/default_visible=false`, or a saved `visible=false`) unsubscribe at the deferred `readSettings()`, and `test_grid_layer_visibility` checks the subscriber counts for shown, toggled and default-hidden layers.

Before the change a hidden layer already did no rendering (camp#208). GridMap still received every message and kept a copy in `last_msg_` (a full grid message copy per publish, under `mutex_`, on a ROS executor thread); OccupancyGrid received and dropped at the top of the callback.

What an operator loses:
- GridMap hidden then shown: the cache is no longer refreshed while hidden. On show, `itemChange` renders the old `last_msg_` at once, so the operator briefly sees the grid as it was when hidden (stale, not empty). It is replaced by the next message: a live publisher (the CUBE grid publishes about every 0.5 s per the bench test comment) in about one publish interval; a latched publisher (transient local) resends on the new subscription because of `durability_best_available`. A publisher that is neither latched nor periodic leaves the stale picture until it next publishes. Before the change the shown layer was current at once.
- OccupancyGrid hidden then shown: it never kept a copy, so there is no change from before: empty until the next publish (costmaps republish on their own timer, as the field comment says), now with the latched resend as a bonus when the publisher offers it.
- A stale picture with no marker on it is the one real cost; there is no "last updated" display on a layer.

What is gained: no receive, deserialise or copy of grids nobody sees; on a radio link, a hidden grid topic stops being delivered to the operator station (only if the middleware filters at the publisher side, which DDS does for a unicast reader but not for multicast, so bandwidth savings are not shown by anything in the diff, CPU savings are). The demo hides every GridMap topic but one, which is where it matters.

Alternative (small commit if asked): keep the subscription for the life of the layer: remove `subscribe()` / `unsubscribe()` from `itemChange` (keep the `visible_` mirror and the render-on-show path) and subscribe once in the constructor; update `test_grid_layer_visibility` (the two subscriber-count tests) and the `.agents/README.md` lines that describe it.

## Owner decision 2: `main()` refuses unknown `--` arguments

What the code does (`main.cpp`): after `rclcpp::remove_ros_arguments` (so `--ros-args ...` never reaches the loop), the first loop handles `--hide-left-panel`, and any other argument starting with `--` prints `unknown option ...` to stderr and returns 2, before `w.show()`. Empty arguments are still ignored (the launch file's false case). The second loop skips arguments starting with `--`.

Before: `--anything` was not `.json`, not a directory, so it went to `openBackground("--anything")` as a background chart file name; `camp_launch.py` already comments that a command-line chart is persisted by `openBackground()` and comes back on later starts. A mistyped option was therefore treated as a file name, not rejected. (What `openBackground` does when the file does not exist was not traced in this plan; the review should read `Project::openBackground`.)

Launch files that start camp with arguments (this repository, and read-only `~/project11/rolling/*/src`):
- `launch/camp_launch.py` (this repository, `ui/src/camp/launch/camp_launch.py` in the rolling checkout is its copy): workspace directory, plus `--hide-left-panel` or an empty string depending on the new `hide_left_panel` argument.
- `core/src/unh_marine_autonomy/marine_autonomy/launch/operator_ui_launch.py`: `camp` and `camp2` nodes, argument is the workspace directory only.
- `simulation/src/unh_marine_simulation/marine_simulation/marine_simulation/demo_support.py` (`camp_node`): workspace directory plus an optional project `.json` file. The `--hide-left-panel` flag is not in the rolling checkout of that demo (it is the gitcloud demo that passes it, per the inventory).
- `sim_operator_launch.py` and `gazebo_simulator_launch.py` declare a `background_chart` argument and pass it down to an included launch, but `operator_ui_launch.py` does not hand it to camp, and its default is a path (does not start with `--`).
So no launch file in the project passes any `--` argument to camp other than `--hide-left-panel`, and a chart or project path starting with `--` is the only thing the refusal could newly break (none found).

Alternative (small commit if asked): replace `return 2` by a stderr warning and `continue` (unknown options ignored, never opened as a background), keeping the second loop's skip of `--` arguments; or keep refusing. `cmake/check_hide_left_panel.cmake` pins source patterns in `main.cpp` and would need the matching change.

## Review checklist (read each shared file once at end state, then by theme)

Shared files first: `grid_map.cpp/.h` (pinned range, subscribe-while-shown, bathymetry, the `QtConcurrent` lambda), `platform.cpp/.h` (path clear, track clear, icon split), `CMakeLists.txt`.

1. **Layer stacking** (`map/layer.*`, `map/map.cpp` `placeInDrawClass`, one-liners in `map_tiles`, `raster_layer`, `gggs_tile_layer`, `sonar_live_cache_layer`, grids; `test_layer_draw_class`): every top-level layer type has the intended class (Background: tiles and charts; Raster: grids, live coverage, GGGS; Vector default); `setDrawClass` runs after the MapItem constructor placed it on top; row arithmetic in `placeInDrawClass` (`source_row = n-1-current`, `destination_row = n-above_index`, model reversed) against `beginMoveRows` rules and the "lift then `stackBefore`" step; a drag-reorder is never undone (placement only on insertion or class set); the `setParentItem(nullptr)` / re-add does not fire layer removal hooks (camp#90 `removeFromMap` paths) or lose settings; the model signals match (`beginMoveRows`/`endMoveRows`); the test covers topic discovery end to end.
2. **Grid layers** (`ros/layer.*`, `grid_map.*`, `occupancy_grid.*`, `bathymetry_render.*`, `docs/bathymetry_render_design.md`, tests `test_grid_map_range`, `test_grid_layer_visibility`, `test_bathymetry_render`):
   - range: `colourRange` Manual vs Auto; the flat-range adjustment still happens after the pin (a pinned lo==hi); `range_mode/range_min/range_max` keys the same as `SonarLiveCacheLayer`; `readSettings` resets to Auto when keys are missing; `writeSettings` now writes range and style keys for every GridMap, not only changed ones (side effect on existing settings).
   - visibility: `default_visible` applies only to top-level ROS layers with no saved `visible`; children follow the parent; `subscribe()`/`unsubscribe()` run only on the GUI thread; `unsubscribe()` with a callback in flight (the callback takes `mutex_` and the object lives); destructor still resets the subscription first; stale `last_msg_` on re-show (decision 1); `has_last_msg_` semantics unchanged.
   - the `QtConcurrent::run` lambda captures `this` (unchanged hazard: destructor sets `shutdown_` and waits for the future); every other captured value is a copy taken under `mutex_`; `style_` is read under the lock everywhere; `mutable QMutex` for `bathymetryStyle() const`.
   - bathymetry: the inlined S-44 allowance in the fast path (`sqrt(a² + (b·depth)²)`, `bathymetry_render.cpp` about lines 186 and 229) against `raster::allowedUncertainty` (`opacity_ramp.h:73`, same formula) and `qualityRatio` (line 32): same depth (`water_surface - elevation`), same sign handling, same Manual branch (`ramp.lo`), same non-finite and non-positive reference handling; look for a test that renders a cell through `renderBathymetry` and compares it with `qualityStyle`/`qualityRatio` (add one if missing); grid_map axis orientation (row i to pixel x = rows-1-i, column j to y) equal to the plain renderer; `updateGrid` deleting child `GridLayer`s that the last render did not produce (mode switch) on the GUI thread; context-menu actions capture `this` and are tied to the menu lifetime; the design document's constants (grey end, alpha floor, light direction, defaults) equal the code's.
3. **Platform** (`platform.*`, `path_clear_*`, `track_clear.*`, `platform_icon.*`, `nav_source.*`, `platform_manager.*`; tests `test_path_clear_policy`, `test_path_clear_monitor`, `test_track_clear`, `test_platform_icon`):
   - path clear: the cross-thread hand-off (`pathCallback` on the ROS thread builds only the geographic points and emits `pathUpdated(std::vector<QGeoCoordinate>)` over a queued connection; `qRegisterMetaType` for that one vector type in the constructor; `updatePath` projects the points with `geoToPixel` on the GUI thread before storing them, and `updatePath`/`clearPath` run on the GUI thread (since `000e35f`); `getGeoCoordinate` is still called on the ROS thread and reads the tf2 buffer (not a claimed fix for CAMP#215); `HelmManager::pilotingModeUpdated` queued (emitted on the ROS thread) while `RunningTasksView::tasksUpdated` is direct (GUI thread): check both claims in the emitters; policy times (5 s task-change grace, 30 s stale heartbeat, `max_path_age`) and the `QSettings` overrides with `sanitizeSeconds`; `PathClearMonitor` timer owned by the Platform; the `Platform` wiring has no test, so read it line by line.
   - track clear: `NavSource::clearTrack` keeps what the policy says (read `track_clear.cpp` against the test); GUI-thread only, matching where `location_history_` is written; `prepareGeometryChange()` before the change.
   - the service (`platform_manager.cpp`): `clearTracksCallback` on an executor thread captures `weak_service` from `clear_tracks_service_` (assigned after `create_service` returns on the GUI thread: a request that arrives before the assignment finds an empty weak pointer and gets no response); the queued lambda uses `this` as context object (dropped if destroyed) and the `rmw_request_id_t` shared_ptr by value; `send_response` guarded by try/catch; `m_platforms` is read only on the GUI thread; the service name `~/clear_tracks` against `.agents/README.md`; `std_srvs` in `package.xml` and `find_package`; the Settings > Clear tracks action lands in `PlatformManager::clearTracks`.
   - icon: `paintPlatformIcon(painter, hullPath(), plannedPath(), color)` splitting; `shape()` still covers hull and path for hit-testing and `boundingRect`; half-alpha fill and band do not change `shape()` (pen width, cosmetic pen); painter state saved and restored.
4. **Main and the left panel** (`main.cpp`, `mainwindow.*`, `mainwindow.ui`, `left_panel.h`, `cmake/check_hide_left_panel.cmake`, `launch/camp_launch.py`, `test_left_panel`): the argument loop order (options before `w.show()`; the second loop skips `--`); `return 2` happens after `QApplication` and `MainWindow` were built, with no `rclcpp::shutdown()` (the process exits at once, acceptable, say so); `hideLeftPanel()` before show collapses the splitter and nothing is saved; the launch file's `PythonExpression` yields an empty string for false, which `main` ignores; `check_hide_left_panel.cmake` is a source-pattern check (it can only catch edits to those patterns, not behaviour); `.agents/README.md` text for the option and the refusal.
5. **CMake last** (`CMakeLists.txt`, `package.xml`): every new source is in the right target (`platform_icon`, `path_clear_monitor`, `path_clear_policy`, `track_clear`, `bathymetry_render`); `std_srvs` in `find_package`, target dependencies and `package.xml`; each new test target's links against what the test includes (`Qt5::Test`, `Positioning`, GDAL for `camp_map_ros` tests, `tf2_ros`, `visualization_msgs`, `marine_nav_interfaces`); comment placement (follow-up A); the `check_hide_left_panel` test registered inside the `BUILD_TESTING` block; nothing here can be built locally, so read each target against its test's `#include`s.
6. **Documents against the code**: `.agents/README.md` (stacking, clear_tracks name and threading, planned-path rules, `--hide-left-panel`, settings keys) and `docs/bathymetry_render_design.md` (constants, defaults, keys, performance figure of 50 ms for 1000 x 1000 against the test) read against the code at the merged tip.

CAMP#215 (repeated segfaults, heap corruption suspected) stays open: the path-callback threading fix removes an unsynchronised write of `path_geopoints_` from the ROS thread and is a possible but unproven contribution; the pull request must not say it fixes #215, and notes that the GridMap worker's `this` capture is unchanged.

## Files to Change

| File | Change |
|------|--------|
| (merge of `2bdad83`) | the 50 field files, unchanged by this plan |
| `CMakeLists.txt` | follow-up A: move the `test_range_persist` comment back above it; own comment for the new test group |
| `test/test_bathymetry_render.cpp` | follow-up B: drop `EXPECT_LT(ms, 400)`, keep the recorded time |
| `.agent/work-plans/issue-249/` | plan, progress records |
| (other) | defects found in the review: small commits with tests where one fits |

## Prior Art

Nothing new is being built: the work is an import of fielded code. The path-clear policy mirrors the existing CAMP pattern of pure, injected-clock policy classes with gtests; the range keys reuse `SonarLiveCacheLayer`'s; the bathymetry ramp reuses `raster::allowedUncertainty`/`OpacityRamp`. Outside practice was not surveyed (import).

## Serves

None written down for this project (no goals document consulted); the issue is an import of already-fielded work, so the check that matters is the diff review.

## Design Picture

No change to the workspace design. CAMP's own notes arrive with the diff (`docs/bathymetry_render_design.md`, `.agents/README.md`).

## Principles Self-Check

| Principle | Consideration |
|---|---|
| Ask about what matters, and show how much | The two behaviour changes are the owner's, with evidence and a small alternative commit each. |
| Know whether it works | CI builds on Jazzy and runs every gtest; the application is not run (owner's decision) and the pull request says what that leaves unchecked. |
| Leave a trail | Records ride in the pull request; defects found become commits or proposed issues. |

## ADR Compliance

| ADR | Triggered | How addressed |
|---|---|---|
| ADR-0013 (progress timeline) | Yes | `## Plan Authored` entry on `progress.md`. |
| Others | No | Project-repo change. |

## Consequences

| If we change... | Also update... | Included in plan? |
|---|---|---|
| Decision 1 or 2 reversed | `.agents/README.md`, `test_grid_layer_visibility`, `check_hide_left_panel.cmake` | Yes, in the alternative commit |
| CMake test targets | Rolling/Qt 6 port list | Yes, note in step 7; port is its own issue |
| Any follow-up commit | exact against Qt 5.15 and Jazzy APIs (nothing compiles here); CI checks | Yes |

## Open Questions

- The owner's two decisions (above), asked at the publish checkpoint.
- Whether `Project::openBackground` of a nonexistent `--x` path only fails or also persists it (to be read in the review, for the decision 2 text).

## Estimated Scope

Single pull request (merge of 13 field commits plus 2 small follow-ups and any defect fixes).
