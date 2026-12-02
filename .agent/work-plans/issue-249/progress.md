---
issue: 249
---

# Issue #249 — Field import: camp (2026-10-23), layer stacking, path clearing, track clearing, grid visibility and range, bathymetry render, platform icon, hide-left-panel

## Issue Review
**Status**: complete
**When**: 2026-12-01 08:02 -05:00
**By**: Claude Code Agent (claude-sonnet-5-5)

**Issue**: #249

### Scope Assessment

**Well-scoped?** Yes, with one caveat. It is one pull request by the owner's decision: 13 commits, 50 files, +4338/-48, a fast-forward of `jazzy` (checked: worktree HEAD is `8d44eb8`, `git merge-base --is-ancestor 8d44eb8 gitcloud/jazzy` succeeds, `gitcloud/jazzy` is `2bdad83`). The test files are about 2100 of the added lines, `CMakeLists.txt` +188. The whole diff is only reviewable by theme, because `grid_map.cpp/.h` is touched by three themes (pinned range, visibility/subscription, bathymetry), `platform.cpp` by three (path clearing, track clearing, icon), and `CMakeLists.txt`, `.agents/README.md` and `launch/camp_launch.py` by most. Suggested organisation: read each shared file once at its end state, then the themes in this order: (1) layer stacking (`map.cpp`, `layer.*`, the raster/vector layer one-liners); (2) grid layers (`ros/layer.*`, `grid_map.*`, `occupancy_grid.*`: range, default_visible, subscribe-while-shown), then the bathymetry mode on top of it; (3) platform (`platform.*`, `path_clear_*`, `track_clear.*`, `platform_icon.*`, `nav_source.*`, `platform_manager.*`); (4) `main.cpp`, `mainwindow`, `left_panel.h`, the cmake check; (5) `CMakeLists.txt` last, against the tests.
**Right repo?** Yes. CAMP, general features; the issue records that the Rolling/Qt 6 port is a separate issue.
**Serves**: none written down for this project (no goals document consulted); the issue is an import of already-fielded work, so the check that matters is the diff review.
**Design picture?** No change to the workspace design. CAMP's own design notes: `docs/bathymetry_render_design.md` arrives with the diff; `.agents/README.md` is updated in the same commits.
**Dependencies**: CAMP Rolling/Qt 6 port follows this (own issue, not yet filed here); the import adds five test targets using Qt5 target names that the port must convert. Related open item CAMP#215 (see below).

### What CI does and does not check

CI exists: `.github/workflows/ci.yml`, triggered on push and pull_request to `jazzy`, job `build-and-test` on `ubuntu-24.04` in a `ros:jazzy-ros-core` container. It clones the four source-sibling repositories at `jazzy` (unh_marine_autonomy, marine_colormap, unh_marine_navigation, marine_ais), runs `rosdep install`, then `colcon build --packages-up-to camp --cmake-args -DBUILD_TESTING=ON`, then `colcon test --packages-select camp --return-code-on-test-failure`. The tests force `QT_QPA_PLATFORM=offscreen`, so they run headless. Recent runs take about 11 to 12 minutes (11m05s, 12m10s, 12m00s), and pass. So a Jazzy/Qt 5 build and all gtest targets, including the new ones and the `check_hide_left_panel` cmake source-pattern test, run on the pull request. It does not check: the real window (`MainWindow` is not constructed in any test, `--hide-left-panel` is checked by a source-pattern test plus a plain QMainWindow/QSplitter), the look of the bathymetry render, the platform icon or layer stacking on a real display or GL, or behaviour with a live ROS graph and the other nodes; nothing runs CAMP itself. `jazzy` is not branch-protected (the protection API returns 404), so a failing CI run would not block a merge by itself; the owner has to wait for green. Nothing of CAMP can be built or run on this machine (Ubuntu 26.04, Rolling only, CAMP needs Qt 5 on Jazzy and the checkout is not ported); this review is a read of the diff and CI configuration only. Only the first CI run on the pull request will say whether the thirteen commits build; the field commits were built on the field machine only as far as the issue records.

Which new tests need what: no display and no ROS graph: `test_path_clear_policy`, `test_track_clear`, `test_bathymetry_render` (QImage only), `test_grid_map_range` (links camp_map_ros, no Application found). Offscreen Qt application (headless, fine in CI): `test_platform_icon`, `test_left_panel`, `test_path_clear_monitor`. Offscreen Qt plus `rclcpp::init` and a node in-process (no other ROS nodes needed, but needs DDS to initialise): `test_layer_draw_class`, `test_grid_layer_visibility`. None needs a physical display or another running node. The 1000 x 1000 bench inside `test_bathymetry_render` asserts `EXPECT_LT(ms, 400)`, a wall-clock bound that can fail on a loaded CI runner.

What deadpool would add (Jazzy machine): a manual run of CAMP against a simulated platform (marine_simulation) to see the stacking of raster under vector, the bathymetry mode, the icon, clear_tracks (`ros2 service call /camp/clear_tracks std_srvs/srv/Trigger`), `--hide-left-panel` and a launch with `hide_left_panel:=true`, and grids not receiving while hidden. A soak with the heap-corruption tooling (valgrind or ASan build) for CAMP#215 is not provided by CI either.

### CAMP#215 (segfaults on the operator station, heap corruption suspected)

The import touches two of the candidate areas, both read at the field head:
- Planned-path callback: before, `pathCallback` (ROS thread) cleared and appended to `path_geopoints_`, which the GUI thread also reads, an unsynchronised write from a non-GUI thread. After, the ROS thread builds locals and emits `pathUpdated` (queued) and the GUI thread assigns them. This removes a genuine data race on a std::vector and so plausibly fixes one cause of the heap corruption; it does not close #215 by itself (the libc faults share one offset, so one path, which is not shown to be this one). The ROS thread still calls `getGeoCoordinate` and `geoToPixel` on the platform, which read platform state; that is unchanged. The new `qRegisterMetaType<std::vector<...>>` and queued signal are correct in form.
- GridMap `QtConcurrent`: the worker already captured `this` before; the lambda only changes the form (inputs copied under the lock, `this` kept). The destructor resets the subscription, sets `shutdown_` and waits for the pending future, so the hazard is unchanged, not worsened. The new `subscribe()`/`unsubscribe()` run on the GUI thread on visibility change; `unsubscribe()` does not wait for a callback already in flight, but the callback only takes `mutex_` and the object stays alive, so no new lifetime problem is visible. Not verified by running.
- New cross-thread code: `clearTracksCallback` runs on a ROS thread and sends the response from a lambda queued to the GUI thread with `this` as context object (dropped if destroyed) and a weak_ptr to the service; the `rmw_request_id_t` shared_ptr is captured by value. Looks sound; the interesting point is `send_response` after a shutdown (guarded by the weak_ptr and a try/catch).

### Principle Alignment

| Principle | Status | Notes |
|---|---|---|
| Ask about what matters, and show how much | OK | Two behaviour changes (grids not receiving while hidden; unknown `--` arguments refused with exit 2) are the owner's at the publish checkpoint, as the issue says. |
| Know whether it works | Action needed | CI builds CAMP on Jazzy and runs every gtest offscreen (about 12 minutes), but nothing runs the application and `jazzy` is not branch-protected: the visible behaviour (stacking, bathymetry render, icon, clear_tracks, `--hide-left-panel`, hidden grids) is checked only by the whole-diff read unless the owner has it run by hand on deadpool, and a merge is not blocked by a red run. |
| Leave a trail | OK | `.agent/work-plans/` records ride in the pull request, as decided. |

### ADR Applicability

| ADR | Triggered | Notes |
|---|---|---|
| ADR-0013 (progress timeline) | Yes | This entry; later entries on the same `progress.md`. |
| Others | No | Project-repo change; no workspace infrastructure touched. |

### Consequences

- Qt 6 port issue must list: five new test targets with `Qt5::` names and `ament_target_dependencies` calls, the `QtConcurrent::run` lambda.
- `CMakeLists.txt`: the new `test_grid_layer_visibility`, `test_layer_draw_class`, `test_grid_map_range`, `test_bathymetry_render` targets were inserted between the comment that begins "pulls camp_map + marine_colormap transitively ..." and the `test_range_persist` target it describes, so that comment now sits above an unrelated target.

### Recommendations

- Organise the single whole-diff review by theme in the order given under Scope Assessment, reading `grid_map.cpp`, `platform.cpp` and `CMakeLists.txt` once each at their end state, with `.agents/README.md` and `docs/bathymetry_render_design.md` checked against the code.
- Before merge, see the pull request's `build-and-test` run (`ros:jazzy-ros-core`, about 12 minutes) pass; branch protection is off on `jazzy`, so the merge will not enforce it.
- Tell the owner plainly that CI builds CAMP on Jazzy and runs every gtest offscreen, but nothing runs the application: if he wants the visible behaviour checked, a hand run on deadpool is needed (stacking, bathymetry mode, icon, `ros2 service call /camp/clear_tracks std_srvs/srv/Trigger`, `--hide-left-panel`, grids hidden then shown, an unknown `--` argument exiting with status 2).
- Treat the path-callback threading fix as a possible but unproven contribution to CAMP#215; do not close or relabel #215 on the strength of this import, and note in the pull request that the GridMap worker's `this` capture is unchanged.
- Move the "pulls camp_map + marine_colormap transitively ..." comment in `CMakeLists.txt` back above `test_range_persist` (or give the new test group its own comment) in a small follow-up commit.
- Relax or drop the `EXPECT_LT(ms, 400)` wall-clock assertion in the 1000 x 1000 bench of `test_bathymetry_render` (record the time instead), or confirm it passes with margin on the CI runner, so a slow runner cannot fail the pull request.

### Actions
- [ ] CI builds CAMP on Jazzy and runs every gtest offscreen (about 12 minutes), but nothing runs the application and `jazzy` is not branch-protected: the visible behaviour (stacking, bathymetry render, icon, clear_tracks, `--hide-left-panel`, hidden grids) is checked only by the whole-diff read unless the owner has it run by hand on deadpool, and a merge is not blocked by a red run.
- [ ] Organise the single whole-diff review by theme in the order given under Scope Assessment, reading `grid_map.cpp`, `platform.cpp` and `CMakeLists.txt` once each at their end state, with `.agents/README.md` and `docs/bathymetry_render_design.md` checked against the code.
- [ ] Before merge, see the pull request's `build-and-test` run (`ros:jazzy-ros-core`, about 12 minutes) pass; branch protection is off on `jazzy`, so the merge will not enforce it.
- [ ] Tell the owner plainly that CI builds CAMP on Jazzy and runs every gtest offscreen, but nothing runs the application: if he wants the visible behaviour checked, a hand run on deadpool is needed (stacking, bathymetry mode, icon, `ros2 service call /camp/clear_tracks std_srvs/srv/Trigger`, `--hide-left-panel`, grids hidden then shown, an unknown `--` argument exiting with status 2).
- [ ] Treat the path-callback threading fix as a possible but unproven contribution to CAMP#215; do not close or relabel #215 on the strength of this import, and note in the pull request that the GridMap worker's `this` capture is unchanged.
- [ ] Move the "pulls camp_map + marine_colormap transitively ..." comment in `CMakeLists.txt` back above `test_range_persist` (or give the new test group its own comment) in a small follow-up commit.
- [ ] Relax or drop the `EXPECT_LT(ms, 400)` wall-clock assertion in the 1000 x 1000 bench of `test_bathymetry_render` (record the time instead), or confirm it passes with margin on the CI runner, so a slow runner cannot fail the pull request.

## Checkpoint
**Status**: complete
**When**: 2026-12-01 08:26 -05:00
**By**: Claude Code Agent (claude-fable-5-2)
**Decided-by**: owner
**After**: issue-actions
**Decision**: proceed

Asked: "Accept the review and go on to the plan, and how should the visible behaviour that CI cannot check be handled?", with the offer of a hand check on the owner's Jazzy machine before the merge. Owner's answer: "Proceed; CI and the diff review only". So the import merges on CI passing and the whole-diff review, with no run of the application; the pull request says plainly that the application was not run and lists what that leaves unchecked (layer stacking on a display, the bathymetry and icon look, `--hide-left-panel` end to end, hidden grids, `~/clear_tracks` on a running CAMP). The review's other actions are carried into the plan.

## Plan Authored
**Status**: complete
**When**: 2026-12-01 09:10 -05:00
**By**: Claude Code Agent (claude-sonnet-5-5)
**Plan**: `.agent/work-plans/issue-249/plan.md` at `e3d9936`

Import by `git merge --no-ff 2bdad83`, one whole-diff review (shared files at end state, then themes, checklist in the plan), two small follow-ups (CMake comment, drop the 400 ms bench assertion), evidence for the owner's two decisions in the plan; CI is the only build and test gate, the application is not run, and the pull request must not claim to fix CAMP#215.

## Plan Review
**Status**: complete
**When**: 2026-12-01 08:31 -05:00
**By**: Claude Code Agent (claude-opus-5-5)
**Verdict**: needs-work

**Issue**: #249 — Field import: camp (2026-10-23), layer stacking, path clearing, track clearing, grid visibility and range, bathymetry render, platform icon, hide-left-panel
**Plan**: `.agent/work-plans/issue-249/plan.md` at `e3d9936`
**Branch**: `feature/issue-249`

Read against the field diff (`8d44eb8..2bdad83`, scratch clone) for `map.cpp`, `layer.cpp`, `grid_map.cpp`, `occupancy_grid.cpp`, `ros/layer.cpp`, `platform.cpp/.h`, `platform_manager.cpp/.h`, `main.cpp`, `roslink.cpp`, `mainwindow.cpp`, `test_bathymetry_render.cpp`, `CMakeLists.txt`, and the launch files under `~/project11/rolling/*/src` that start camp. Nothing was built or run.

### Evaluation

| Dimension | Verdict | Notes |
|---|---|---|
| Scope | Good | One merge, two small follow-ups, defects as small commits or proposed issues; matches the owner's decisions. |
| Issue alignment | Good | All seven themes, both owner decisions, the Qt 6 port note and CAMP#215 are covered. Serves: "None written down for this project (no goals document consulted)": `project_setting.sh doc project11 goals|design` confirms neither is set; not flagged. |
| File targeting | Needs work | `docs/camp_user_manual.md` is missing (finding 2). |
| Consequences | Needs work | Same: operator-visible features with no manual text. |
| Principle alignment | Needs work | "Ask about what matters": the decision-1 evidence misstates what a re-shown OccupancyGrid shows (finding 1). "Know whether it works": the plan says plainly that the application is not run. |
| ADR compliance | Good | ADR-0013 only. |
| ROS conventions | Good | `~/clear_tracks` is node-private, `std_srvs/Trigger`, and the response is deferred. QoS depth 1 with `durability_best_available` is described correctly. |

Checked and correct: the `placeInDrawClass` row arithmetic. Model row = n-1-render index, and the destination n-above_index is "just after `above`" in model order. When the layer sits below `above` (current < above_index), the final model row is n-above_index, render index above_index-1. Above it, the final row is n-above_index-1, render index above_index. Both agree with "lift then `stackBefore`". A move onto the current position is refused by `beginMoveRows` and returns early. The `--` launch evidence holds for this repository and the rolling checkouts. Follow-up A is CMake comments only. In follow-up B, `ms` is still used by `RecordProperty`, so dropping `EXPECT_LT` leaves no unused variable. The name `TheDemoGridRendersWellInsideItsPublishInterval` appears only in `test_bathymetry_render.cpp`. Both are safe to write without a compile. The CAMP#215 handling is honest: a possible but unproven contribution, with no claim to fix it.

### Findings

1. **[Principle alignment / owner decision 1]** (medium): The plan says "OccupancyGrid hidden then shown: it never kept a copy, so ... empty until the next publish". That is wrong. `OccupancyGrid::updateOccupancyGrid` keeps a child `QGraphicsPixmapItem` holding the last rendered image. The child hides and shows with its parent, so a re-shown costmap shows the picture from before it was hidden, stale and unmarked, until the next publish. It does so both before and after this change, because since camp#208 the hidden callback drops messages. GridMap is the same: its child `GridLayer` pixmaps reappear at once, and then `last_msg_` re-renders the same message. The behaviour delta the plan gives the owner is right (GridMap is now stale where it was current; OccupancyGrid has no change). Fix the OccupancyGrid wording to "stale pre-hide picture, as before", so the owner sees that a stale unmarked grid on re-show already existed for costmaps and is now extended to GridMaps.
2. **[Consequences / file targeting]** (medium): `docs/camp_user_manual.md` ("Map overlays: Grids / costmaps", and the Live sonar coverage text with its menu items) documents operator-facing behaviour of the kind this import adds. The import adds Settings > Clear tracks, the GridMap menu items ("Colour range follows the data", "Render as bathymetry ...", "Quality ramp ...", "Hill shading"), hidden grids that are not received and are stale on re-show, `RosLayers/default_visible` and `--hide-left-panel`. The field diff does not touch the manual, and the plan's item 6 checks only `.agents/README.md` and the design note. Add a docs-only follow-up commit to the manual, which is safe without a compile, or record why not.
3. **[Review checklist, main]** (low): Checklist item 4 says `return 2` comes "with no `rclcpp::shutdown()` (the process exits at once, acceptable, say so)". Both parts are wrong. `return` from `main` runs the destructors of `w` and `a`. `MainWindow` has already called `m_ui->rosLink->connectROS()`, which starts the node thread, and `~MainWindow` deletes `m_ui`, whose `ROSLink::~ROSLink` calls `rclcpp::shutdown()` and joins the thread. Restate the item as: teardown before `a.exec()`, with ROSLink shutting ROS down and the queued `rosConnected` never delivered. Check that this path is clean, and say so in the decision-2 text, without asserting that it is acceptable.
4. **[Review checklist, path clear / CAMP#215]** (low): `geoToPixel` (`geographicsitem.cpp:29`) calls `parentItem()->mapFromScene()` on the ROS thread. That can compute and cache the GUI-owned parent's scene transform, so it may write as well as read GUI-thread state, which is stronger than "read platform state". `getGeoCoordinate` uses only `transform_buffer_` (tf2 Buffer, thread-safe). Note it that way in the checklist. Moving `geoToPixel` into `updatePath` on the GUI thread and emitting only geopoints is a small change that is exact in Qt 5, and the review should consider it as a follow-up. It is pre-existing and not a fix for #215, and the pull request must not claim it is one.
5. **[Review checklist, `~/clear_tracks`]** (low): The race is confirmed, as a formal data race only. `clear_tracks_service_` is written on the GUI thread (`onNodeUpdated`, reached by the queued `nodeStarted`) just after `create_service` returns. `clearTracksCallback` copies it on an executor thread. A request that arrived before the assignment would get an empty weak pointer and no response. To reach it, a client has to discover the new service and send in the microseconds before the assignment, which in practice cannot happen. A second `nodeStarted` with a new node would also re-assign the pointer under a running callback. If the review wants it gone, rclcpp (Humble and later, so Jazzy) accepts a service callback of the form `(std::shared_ptr<rclcpp::Service<std_srvs::srv::Trigger>>, std::shared_ptr<rmw_request_id_t>, std::shared_ptr<Request>)`, which hands over the service handle and removes the read of the member. That change relies on overload resolution with nothing compiled locally, so CI must confirm it. Otherwise record it as accepted.
6. **[Owner decision 2 evidence]** (low): `operator_ui_launch.py` starts `camp` with `respawn=True, respawn_delay=5`. An unknown `--` argument there would turn into a restart loop every 5 s, not a single failed start. Say so in the decision text. The launch-file sweep covered this repository and `~/project11/rolling`, but the field machines run gitcloud's `jazzy` launch files (the gitcloud demo is where `--hide-left-panel` comes from). Check those too, or say that they were not checked.

### Summary

The plan is well aimed. The checklist targets the real hazards, the stacking arithmetic checks out, both follow-ups are safe without a compile, and CAMP#215 is handled honestly. Two points should be fixed in the plan before the review runs: the OccupancyGrid account in the decision-1 evidence, and the user manual left out of the consequences. Four smaller corrections or additions concern the checklist and the decision-2 text.

### Recommended Actions

- [ ] Correct the decision-1 OccupancyGrid text: on re-show it shows the stale pre-hide picture, as before, not an empty layer.
- [ ] Add `docs/camp_user_manual.md` to Files to Change and Consequences, as a docs-only follow-up, or record why not.
- [ ] Restate checklist item 4 on `return 2`: destructors run, and `ROSLink::~ROSLink` shuts ROS down.
- [ ] Note in checklist item 3 that `geoToPixel` calls `mapFromScene` on GUI-owned items from the ROS thread, and consider computing the local points in `updatePath`.
- [ ] Record the `~/clear_tracks` race as formal and practically unreachable; fix it with the service-handle callback form or accept it.
- [ ] In the decision-2 evidence, add `respawn=True` in `operator_ui_launch.py` and the status of gitcloud's launch files.

## Checkpoint
**Status**: complete
**When**: 2026-12-01 09:29 -05:00
**By**: Claude Code Agent (claude-fable-5-2)
**Decided-by**: owner
**After**: plan
**Decision**: proceed

The plan review's verdict was needs-work (2 medium, 4 low), all small plan edits. Asked: "Proceed to implementation with F1 to F6 as corrections (the user manual is updated in a docs-only commit; the `~/clear_tracks` race is recorded as accepted; F4 is considered in the review), or send the plan back for a rewrite first?" Owner's answer: "Proceed with the corrections (Recommended)". The six findings are quoted in the implement handoff: a re-shown OccupancyGrid shows its stale pre-hide picture, as before (not empty); `docs/camp_user_manual.md` is updated for the operator-facing additions; `return 2` from `main` tears down through `ROSLink`'s destructor; `geoToPixel` on the ROS thread may write GUI-owned state; the `~/clear_tracks` start-up race is formal only and accepted; an unknown `--` argument under `respawn=True` loops every 5 s, and the field server's launch files were not checked.

## Implementation
**Status**: complete
**When**: 2026-12-01 09:35 -05:00
**By**: Claude Code Agent (claude-opus-5-5)
**Branch**: feature/issue-249 at `8957921`

- `2e49aac` merge (`--no-ff`) of the field server's `jazzy`, the thirteen field commits `e9a4e38` to `2bdad83`, conflict-free; the temporary ref is deleted and no remote was added.
- `b64cf2f` CMake comments only: the [camp#142] comment is back above `test_range_persist`; `test_grid_layer_visibility` and `test_grid_map_range` get comments of their own.
- `13ff41c` `test_bathymetry_render`: `EXPECT_LT(ms, 400)` dropped, time still recorded; test renamed `TheDemoGridRenderTimeIsRecorded` (no other file named it).
- `4db69ef` new test `GreyAndFadedCellsMatchTheQualityMapping`: renders q = 1.5 and q = 3 cells through `renderBathymetry` and compares them with `compositePixel(qualityStyle(qualityRatio(...)))` (within 1/255). The existing tests covered only the in-spec branch and the worst case.
- `000e35f` path hand-off: `pathCallback` (ROS thread) emits geopoints only; `updatePath` (GUI thread) runs `geoToPixel`, which calls `parentItem()->mapFromScene()` and can cache the parent's scene transform. This is pre-existing behaviour and not a fix for CAMP#215.
- `8957921` `docs/camp_user_manual.md`: `hide_left_panel`/`--hide-left-panel` and the refusal of other `--` options; the filled icon; path clearing and its `Platform` keys; Settings > Clear tracks and `/camp/clear_tracks`; hidden grids are not received and show a stale, unmarked picture when shown again; GridMap menu entries; stacking; `RosLayers/default_visible`.

Nothing was built or run (no Jazzy here). CI is the only build and test check.

**Review findings (whole diff, by theme).**
- Shared files: `grid_map.*` has one `QtConcurrent::run` site and one `install_thread_alt_stack`, so `check_worker_alt_stacks` holds. Every captured value is copied under `mutex_`, and the `this` capture is unchanged. `platform.cpp` and `CMakeLists.txt` were read at their end state.
- Layer stacking: the classes match the plan, and `setDrawClass` runs after `MapItem` inserted the layer. The re-add is a plain `QGraphicsItem::setParentItem` inside `beginMoveRows`, so no `removeFromMap` hook runs and no settings are touched. An invalid chart, whose `RasterLayer` is constructed and discarded, is placed and then detached through `setMapItemParent`, which is fine.
- Grid layers: the flat-range adjustment still follows the pin in plain mode, and bathymetry mode guards `hi > lo` itself. The fast path matches `qualityRatio`/`qualityStyle` except for two nits that are not reachable in practice: an infinite allowance (an overflowed `b*depth`) counts as in spec where `qualityRatio` gives NaN, and an in-spec shaded cell forces alpha 255 instead of the palette alpha (marine_colormap palettes are opaque). `writeSettings` now writes the range and bathymetry keys for every GridMap at quit, so the shipped defaults become saved values. That is harmless today, but a later change to a default will not reach existing installs.
- Decision 1, stated as corrected: a re-shown OccupancyGrid is not empty. Its child pixmap item keeps the last rendered image, so it shows the picture from before it was hidden, stale and unmarked, until the next publish, both before and after this change. A re-shown GridMap does the same. What this import changes is that a hidden GridMap no longer receives, so its picture is now stale on re-show where it used to be current.
- Platform: `HelmManager::pilotingModeUpdated` is emitted from the heartbeat callback (ROS thread), so the queued connection is right. `RunningTasksView::tasksUpdated` is emitted from the GUI-thread update, so the direct connection is right. `clearTrack` calls `prepareGeometryChange` before the change, on the GUI thread, where `location_history_` is written. `shape()` still covers the hull and the path. The icon saves and restores the painter state, and its black band is clipped to the hull.
- `~/clear_tracks` start-up race: `clear_tracks_service_` is assigned on the GUI thread after `create_service` returns and read on an executor thread. This is a formal race only, ACCEPTED by the owner; nothing changed.
- Main: `return 2` comes after `MainWindow` (and `connectROS()`) and before `show()`. `check_hide_left_panel` pins only the `--hide-left-panel` wiring and `show()` order, not the refusal. Before this change an unknown `--x` reached `openBackground`, failed `RasterLayer::valid()`, was discarded and was not persisted, so it was ignored after a failed GDAL open.
- `return 2` teardown: `~MainWindow` deletes `m_ui`, then `QMainWindow` deletes the child `ROSLink`, whose destructor calls `rclcpp::shutdown()`, `quit()` and `wait()`. In the usual case the node is already in `executor.spin()`. `spin` returns and `shuttingDown` is posted. The queued `started`/`shuttingDown`/`quit` events are discarded when `ROSLink` and then `QApplication` are destroyed, so none is delivered to a destroyed object. The only `rclcpp::Node` reference is dropped with the discarded event, after shutdown, on the GUI thread. The managers never got the node because `rosConnected` was never delivered, and nothing used it after shutdown. One narrow window is not clean: if `NodeThread::start` is still constructing the node or the `TransformListener` when `shutdown()` runs, that construction races the shutdown and may throw on the node thread, which would end in `std::terminate` rather than exit 2. The same window exists for any close right after start; `return 2` is the path most likely to reach it. Whether that is acceptable is the owner's decision 2. Under `operator_ui_launch.py` (`respawn=True, respawn_delay=5`) an unknown `--` argument would restart camp every 5 s. The launch-file sweep covered this repository and the project's Rolling source trees, not the field server's launch files.
- CMake: every new source is in the right target, and `std_srvs` is in `find_package`, the executable's dependencies and `package.xml`. Each new test target links what its includes need, `AUTOMOC` is on for `test_path_clear_monitor.moc`, and `check_hide_left_panel` is inside `BUILD_TESTING`.
- Documents: the `.agents/README.md` statements on stacking, `~/clear_tracks` name and threading, path rules and keys, `--hide-left-panel` and `default_visible` match the code. The `docs/bathymetry_render_design.md` constants (grey_end 2, alpha_floor 0.25, azimuth 315, altitude 45, exaggeration 2, shade_min 0.6), the settings keys and the fallback match the code; its 50 ms figure is a recorded number, not asserted.

## Local Review (Pre-Push)
**Status**: complete
**When**: 2026-12-01 09:47 -05:00
**By**: Claude Code Agent (claude-opus-5-5)
**Verdict**: changes-requested

**Branch**: feature/issue-249 at `c54a460`
**Base**: origin/jazzy
**Depth**: Deep (reason: ~4,700 lines across 53 files; threading and lifetime changes in a GUI with an open crash issue, CAMP#215)
**Must-fix**: 4 | **Suggestions**: 6
**Round**: 1 | **Ship**: continue — round 1: 4 must-fix; first round always re-reviews after fixes

Specialists: lead read of the whole src diff; Claude adversarial (fresh subagent); cross-model: codex complete, gemini failed (headless mode auto-denied a Bash tool call, empty response). Static analysis: cppcheck has no Qt or compile configuration here, so its output was parse noise and was dropped; no compile_commands (CAMP cannot be built on this machine). Nothing built or run: the CI run after the push is the first compile of 13ff41c, 4db69ef and 000e35f.

Compile reading of the follow-ups found nothing. 000e35f: one signal, one slot, one queued connect, one emit; no other user of the dropped std::vector<QPointF> metatype; std::vector<QGeoCoordinate> is registered before the connect. 4db69ef: the functions it calls are declared in bathymetry_render.h and linked through camp_map_ros; allowedUncertainty is inline in opacity_ramp.h.
Threading: 000e35f takes the last GUI-state write out of pathCallback. The ROS thread now calls only getGeoCoordinate (the tf buffer and the node logger) and emits. The GridMap worker's `this` capture is unchanged in lifetime: the destructor still waits on process_future_. subscribe() and unsubscribe() run only on the GUI thread. The race between a callback already in flight and the destructor existed before the branch; this branch neither adds nor removes it. NavSource history and clearTrack are both on the GUI thread. One branch change could make #215 worse: must-fix 1.
Evidence for decision (2): the teardown reading holds. ~ROSLink runs rclcpp::shutdown() and then joins the node thread. If that thread is still inside the rclcpp::Node or TransformListener constructor, it throws on the invalid context inside a Qt slot, and the result is std::terminate. The #217 handler then writes a crash log, which could be counted as a #215 crash. Moving the check above `MainWindow w;` closes the window (suggestion 6).

### Findings
- [x] (must-fix) updateGrid deletes child GridLayers with a raw `delete`, outside the Map model (no beginRemoveRows). The Layers tree is left with indexes whose internalPointer is a freed MapItem, a use-after-free that can make #215 worse. It fires on every switch between plain and bathymetry, and whenever a message's layer set shrinks. Detach first with removeFromMap() or Map::setMapItemParent(layer, nullptr), then deleteLater. — `src/camp_map/ros/grids/grid_map.cpp:323`
- [x] (must-fix) renderBathymetry reads raw Eigen storage and ignores the circular-buffer start index, which GridMapRosConverter::fromMessage keeps. A grid whose publisher uses move() is drawn shifted, and the hill shade shows a false seam where the buffer wraps. Call grid_map.convertToDefaultStartIndex() before rendering, and add a test with a non-zero start index. Found by all three reviewers. — `src/camp_map/ros/grids/grid_map.cpp:245` / `bathymetry_render.cpp:195`
- [x] (must-fix) renderBathymetry does not check the QImage it allocates. Above about 23k x 23k cells, or when memory runs out, the image is null and scanLine() returns nullptr, so the worker thread segfaults. Add `if(image.isNull()) return false;`. — `src/camp_map/ros/grids/bathymetry_render.cpp:157`
- [x] (must-fix) With bathymetry on and no colour layer in the grid (or a message that lacks it), renderToData returns false and emits nothing. The previous picture stays on the map, frozen and unmarked, and the only sign is a throttled log line. Clear the composite or children and set the layer status. — `src/camp_map/ros/grids/grid_map.cpp:221`
- [x] (suggestion) readSettings applies the persisted range and bathymetry style but does not request a re-render. A latched grid that arrives before the deferred readSettings stays drawn plain with the auto range. Add `if(has_last_msg_) requestRenderLocked();`. — `src/camp_map/ros/grids/grid_map.cpp:496`
- [x] (suggestion) The policy adopts a path that no feedback has attributed yet from the next feedback that names any task, and both orderings can go wrong. A's last path adopted as B's stays up through a B that publishes no path. B's path adopted as A's is cleared 5 s after B's feedback, and a single-shot line would not come back. Add both orderings to the tests. — `src/camp/platform_manager/path_clear_policy.cpp:98` (deferred: both orderings are design questions for the policy, not tests to pin; proposed issue text in the Implementation entry)
- [x] (suggestion) PythonExpression evaluates the raw hide_left_panel value as Python source, so a quote in it breaks the launch. Use IfCondition or a fixed choice instead. Codex rated this must-fix; it is downgraded because the value comes from the operator's own command line. — `launch/camp_launch.py:36` (deferred: a launch file cannot be exercised here; proposed issue text in the Implementation entry)
- [x] (suggestion) A Manual quality ramp with lo = 0 passes readBathymetryStyle, but the renderer then treats every cell as worst case (grey at the alpha floor). Require lo > 0 for bathymetry. — `src/camp_map/ros/grids/bathymetry_render.cpp:243`
- [x] (suggestion) The quality-ramp dialog runs a nested exec() loop with a callback holding a raw `this`. Guard it with QPointer<GridMap>. The live coverage layer uses the same pattern. — `src/camp_map/ros/grids/grid_map.cpp:485`
- [x] (suggestion) Check for unknown `--` options before `MainWindow w;` is constructed, so that return 2 never tears down a node thread that is still starting (evidence for the owner's decision 2). — `src/camp/main.cpp:51`

## Implementation
**Status**: complete
**When**: 2026-12-01 09:52 -05:00
**By**: Claude Code Agent (claude-opus-5-5)

**Branch**: feature/issue-249 at `3712867`
**Addressed**: Local Review (Pre-Push) at `c54a460` (2026-12-01 09:47 -05:00)
**Commits**: `00e2bd2`, `7301050`, `050600c`, `97dd4fc`, `bf5e579`, `dee5579`, `dde7347`, `3712867`

Nothing was built or run (no Jazzy here, CAMP is not on Rolling or Qt 6). Each change was checked by reading the declarations it calls; the only check that ran is `check_hide_left_panel` (`cmake -P`, OK). CAMP#215 is not fixed by any of this: commit `00e2bd2` removes a use-after-free that this import would otherwise have added.

### Actions
- [x] (must-fix 1) Raw `delete` of child `GridLayer`s — `src/camp_map/ros/grids/grid_map.cpp` `updateGrid` (`00e2bd2`). Now `layer->removeFromMap()`, the call `MarkerNamespace::updateMarker` and `Markers::pruneEmptyNamespaces` already use for child layers: `map::Layer::removeFromMap()` (public, `map/layer.h`) runs `Map::setMapItemParent(this, nullptr)` (`beginRemoveRows`/`endRemoveRows`), removes the item from the scene and `deleteLater()`s it. The loop iterates the copy `childItems()` returns, so the synchronous detach is safe. `updateGrid` is the slot of an auto connection to `newGridData`, emitted on the QtConcurrent worker for an object living on the GUI thread, so it is queued and runs on the GUI thread. The defect was introduced by this import: `git show 8d44eb8:src/camp_map/ros/grids/grid_map.cpp` has no removal of any `GridLayer` at all.
- [x] (must-fix 2) Circular-buffer start index ignored — `grid_map.cpp` `renderToData`, `bathymetry_render.cpp` `renderBathymetry` (`7301050`). `renderToData` calls `grid_map.convertToDefaultStartIndex()` on its own local, non-const `grid_map::GridMap` (the worker's, shared with no other thread) before the composite; `renderBathymetry` (const input) renders an unwrapped copy (`GridMap(const GridMap&) = default`) when `!grid.isDefaultStartIndex()`. Both calls catch `std::out_of_range`, which `convertToDefaultStartIndex` throws when it cannot take the submap. Verified against `grid_map_core/include/grid_map_core/GridMap.hpp` and `src/GridMap.cpp` (Rolling 2.5.0; both functions date from grid_map 2016, `f98ccf4`, so Jazzy has them) and `getBufferIndexFromIndex` in `GridMapMath.cpp` (buffer = unwrapped + start, wrapped). The plain renderer already handles it (`GridMapIterator`, `getUnwrappedIndex`). New test `AMovedGridIsDrawnAsTheSameGridUnwrapped`: the same 5 x 3 cells stored from start index (2, 1) must render pixel for pixel as unwrapped, hill shade on; built from the existing `flatGrid`/`demoStyle` pattern, `setStartIndex(grid_map::Index(2, 1))`.
- [x] (must-fix 3) Null `QImage` — `bathymetry_render.cpp` (`050600c`). `if(image.isNull()) return false;` after the allocation (Qt 5 `QImage::isNull()`); the caller handles false through must-fix 4.
- [x] (must-fix 4) Stale picture on a failed bathymetry render — `grid_map.cpp`, `grid_map.h` (`97dd4fc`). `GridMapData` gains `std::string problem`. A missing colour layer, a bad start index or a `renderBathymetry` false now return true with no layers and `problem` set; `updateGrid` places nothing, removes every child `GridLayer` (must-fix 1's path) and sets the status through `MapItem::setStatus(const QString&)` (the form the constructor already uses). What the operator now sees: the grid's picture leaves the map, and the layer's row in the Layers tree reads `[grid_map_msgs/msg/GridMap] nothing drawn: no elevation layer for bathymetry`; the next good render restores `[grid_map_msgs/msg/GridMap]`. The other failure paths (not convertible, no layers, no transform) still keep the old picture, as they did before the import. User manual and `.agents/README.md` updated (the README entry also describes `00e2bd2` and `7301050`).
- [x] (suggestion) `readSettings` re-render — `grid_map.cpp` (`bf5e579`). `readSettings` ends under its own `QMutexLocker lock(&mutex_)`, which `requestRenderLocked()` requires; added `if(has_last_msg_ && visible_.load(std::memory_order_relaxed)) requestRenderLocked();` (the visibility test is `gridMapCallback`'s, so a hidden layer still renders nothing).
- [x] (suggestion) Unknown `--` options before `MainWindow w;` — `src/camp/main.cpp` (`3712867`). Validation moved above `MainWindow`; `--hide-left-panel` sets a bool applied with `w.hideLeftPanel()` before `w.show()`. `rclcpp::shutdown()` (no-argument form, as `roslink.cpp` calls it) before `return 2`. `check_hide_left_panel` read first and run: OK. `.agents/README.md` updated.
- [x] (suggestion) Manual quality ramp with lo = 0 — `bathymetry_render.cpp` `readBathymetryStyle` (`dee5579`): `(!manual || (hi > lo && lo > 0.0f))`, so such a stored ramp falls back whole. The dialog's lo spin box still allows 0 (`opacity_range_dialog.cpp`, range 0 to 1e6) and `setQualityRamp` applies it; not changed here.
- [x] (suggestion) Raw `this` in the quality-ramp dialog callback — `grid_map.cpp` `contextMenu` (`dde7347`). `QPointer<GridMap> self(this)`, `if(self) self->setQualityRamp(r)`; GridMap is a QObject (`MapItem : QGraphicsObject`), and the codebase already holds `QPointer<Waypoint>` etc. The live coverage layer's same pattern is untouched.
- [x] (suggestion) Path-clear attribution orderings — `src/camp/platform_manager/path_clear_policy.cpp` (deferred: the orderings are behaviour the review calls wrong, so a test would pin a defect or fail; it needs a policy decision). Proposed issue: "PathClearPolicy: an unattributed path is adopted by the next feedback naming any task. Path and TaskFeedback are separate topics, so (a) task A's last path arriving after A ends is adopted by the first feedback naming B; if B publishes no path, A's line stays up for all of B. (b) B's first path arriving while feedback still names A is adopted as A's; the first feedback naming B then defers a TaskChanged clear, and after task_change_grace (5 s) B's line is cleared; a single-shot survey line is never republished, so it does not come back. Decide how attribution should work (path carries its task id, or adopt only a task that became current after the path), then add both orderings to test_path_clear_policy."
- [x] (suggestion) `PythonExpression` on the raw `hide_left_panel` value — `launch/camp_launch.py:36` (deferred: a launch file cannot be exercised here). Proposed issue: "camp_launch.py builds a PythonExpression from the raw hide_left_panel launch argument, so a value containing a quote breaks the expression and the launch fails. Pass the flag through a condition instead (IfCondition on the argument, or a fixed choice of 'true'/'false'), and check the demo's and operator_ui_launch.py's use of it."

Suites: none run (no Jazzy); the full pass and CI are left to the host.

## Local Review (Pre-Push)
**Status**: complete
**When**: 2026-12-01 09:59 -05:00
**By**: Claude Code Agent (claude-opus-5-5)
**Verdict**: changes-requested

**Branch**: feature/issue-249 at `0a0ffc2`
**Base**: origin/jazzy
**Depth**: Deep (reason: whole-diff classification as round 1, ~4,900 lines across 53 files; threading and lifetime in a GUI with an open crash issue, CAMP#215)
**Must-fix**: 1 | **Suggestions**: 5
**Round**: 2 | **Ship**: recommended — round 2: 1 mechanical must-fix (prev 4), not rising; fix and ship rather than another full round

Specialists: lead compile reading of the eight fix commits; Claude adversarial (fresh subagent); cross-model: codex complete, gemini failed again (headless mode auto-denied a Bash tool call, empty response). Static analysis: not run usefully (no compile_commands; cppcheck has no Qt configuration here). Nothing built or run; CI after the push is the first compile.

Compile reading (Qt 5, Jazzy), by commit:
- `00e2bd2`: compiles. `map::Layer::removeFromMap()` is public (`map/layer.h:56`); `ros::Layer : public map::Layer` and `GridLayer : public ros::Layer`, so the call on `GridLayer*` resolves; the cast is the pre-existing `qgraphicsitem_cast<GridLayer*>` (GridLayer has its own `Type`). The body runs `onRemovedFromMap()` (no override under `ros/`), `Map::setMapItemParent(this, nullptr)` (beginRemoveRows/setParentItem(nullptr)/endRemoveRows), `scene()->removeItem`, `deleteLater()`. The loop iterates the QList copy `childItems()` returns; nothing after the loop touches a removed layer, and `gridLayer()` cannot find a detached one. `connect(this, &GridMap::newGridData, this, &GridMap::updateGrid)` is an auto connection emitted from the QtConcurrent worker, so queued to the GUI thread. No other raw delete or out-of-model removal of a MapItem in the import (`placeInDrawClass`'s re-parent is inside beginMoveRows/endMoveRows, reviewed in round 1).
- `7301050`: compiles. `isDefaultStartIndex() const`, `void convertToDefaultStartIndex()` (non-const, called on the worker's local) and `setStartIndex(const Index&)` are in GridMap.hpp at every tag 2.0.0 to 2.5.0 and on ANYbotics/grid_map `jazzy` (rosdistro's jazzy release branch); `GridMap(const GridMap&) = default`. The copy in `renderBathymetry` is taken only when `!isDefaultStartIndex()`. The new test calls only `flatGrid`/`demoStyle`/`renderBathymetry`/grid_map and Qt (`camp_map_ros`, `grid_map_ros`, Qt5::Gui linked); its layout `((i+2)%5, (j+1)%3)` matches `getBufferIndexFromIndex` and the quadrant copy in `convertToDefaultStartIndex`, so the pixel-for-pixel expectation with hill shade on follows. See the must-fix for the unvalidated input.
- `050600c`: compiles; `QImage::isNull()`.
- `97dd4fc`: compiles. `GridMapData` is `Q_DECLARE_METATYPE`d and `qRegisterMetaType`d in the constructor; a `std::string` member keeps it default-constructible and copyable. `MapItem::setStatus(const QString&)`; `const char* + QString` is fine (no `QT_NO_CAST_FROM_ASCII`). The status returns to `[grid_map_msgs/msg/GridMap]` on the next `updateGrid` with an empty `problem`; failures that return false (no conversion, no layers, no transform) leave it as it was.
- `bf5e579`: compiles; `mutex_` is taken after `Layer::readSettings()` returns, so a `setVisible` → `itemChange` cannot deadlock; `visible_` is the atomic mirror.
- `dee5579`: compiles; no test stores a Manual ramp.
- `dde7347`: compiles; `<QPointer>` included; `if(self)` / `self->` work on a const `QPointer` copy; `showOpacityRangeDialog` takes `std::function<void(const OpacityRamp&)>`.
- `3712867`: compiles. `rclcpp::init` always runs before the check (main.cpp order), so `rclcpp::shutdown()` acts on an initialised context (rclcpp `jazzy` `utilities.cpp`: `context->shutdown(reason)` then uninstalls signal handlers; returns bool). `QApplication` is constructed before the check and destroyed on `return 2`. `cmake -P cmake/check_hide_left_panel.cmake`: OK.
No eight-commit change breaks the five follow-ups or a field test: no test counts children or expects synchronous deletion; `test_grid_layer_visibility` never has a message, so the new readSettings render does not start. No new cross-thread access.

### Findings
- [x] (must-fix) The unwrap trusts the message: `fromMessage` copies `outer/inner_start_index` unchecked and never checks layer matrix sizes against `info` (its own TODO). `convertToDefaultStartIndex` never throws (`getIndexFromBufferIndex(start, size, start)` is always 0), so the `catch(std::out_of_range)` is dead; a start index outside [0, size) gives a negative Eigen block, and a layer smaller than `getSize()` reads out of range, on the worker thread, which is #215-shaped. Before 7301050 the bathymetry path checked sizes (`bathymetry_render.cpp:170`) before touching data. Before converting, check the start index is in [0, size) and every layer's rows/cols equal `getSize()`, else set `problem` (same guard before the copy in `renderBathymetry`); fix the comments and the unreachable "bad buffer start index" text. — `src/camp_map/ros/grids/grid_map.cpp:251` / `bathymetry_render.cpp:151`
- [x] (suggestion) In bathymetry mode a message with no layers (or that fails conversion) still returns false and leaves the last composite up with a clean status; route it through `problem` too. Pre-existing path, so a refinement. — `src/camp_map/ros/grids/grid_map.cpp:200` (deferred: not the 97dd4fc two-line pattern: both paths return before center/meters_per_pixel are set and are shared with the plain mode, so returning true would make updateGrid move the item to a default position and scale (MapItem::setWebMercatorPositionAndScale asserts a positive scale); needs updateGrid to skip placement when there is no geometry, a follow-up)
- [x] (suggestion) The palette index clamp is not NaN-safe: with `hi - lo` below ~7e-37 the float `scale` is inf and a cell at exactly `lo` gives `0 * inf = NaN`, then `static_cast<size_t>(NaN)` indexes `lut`. Practically unreachable for depths; `t = t > 0 ? (t < 255 ? t : 255) : 0` closes it. — `src/camp_map/ros/grids/bathymetry_render.cpp:231`
- [x] (suggestion) The in-place unwrap converts every layer of the message (one full matrix copy each) though only the colour and quality layers are read. — `src/camp_map/ros/grids/grid_map.cpp:253` (deferred: a per-message full copy of each extra layer on the worker thread; correct as is, left for a profiling-driven change)
- [x] (suggestion) The manual says the path clears after 30 s with nothing heard, but the stale timeout arms only after the first heartbeat (`heartbeat_seen_`); say so. — `docs/camp_user_manual.md:90`
- [x] (suggestion) The plan still describes the two-vector queued signal and ROS-thread projection; 000e35f ships geopoints only, projected on the GUI thread. Update the plan text. — `.agent/work-plans/issue-249/plan.md:62`

Excluded as settled with the owner: the `PythonExpression` launch argument, the path-clear attribution orderings, the `~/clear_tracks` start-up race, the dialog allowing lo = 0 (all raised again by codex). Noted, not a finding: a GridLayer removed within one event-loop turn of its creation can still run its deferred `readSettings()` while awaiting deleteLater (harmless).

## Implementation
**Status**: complete
**When**: 2026-12-01 10:04 -05:00
**By**: Claude Code Agent (claude-opus-5-5)

**Branch**: feature/issue-249 at `ca46c4e`
**Addressed**: Local Review (Pre-Push) at `0a0ffc2` (2026-12-01 09:59 -05:00)
**Commits**: 957f0a8, 217dea7, dc50d3a, ca46c4e

Nothing here was compiled or run (CAMP cannot be built on this machine); each change was read against the sources named below.

### Actions
- [x] (must-fix) unchecked start index / layer sizes before the unwrap — `957f0a8`. New `gridStorageIsConsistent(const grid_map::GridMap&)` (`bathymetry_render.h/.cpp`): `getSize()` and `getStartIndex()` (both `const Size&`/`const Index&` = `Eigen::Array2i`, int components) checked `start(i) >= 0 && start(i) < size(i)` for i = 0, 1 (also refuses an empty grid, where grid_map's `wrapIndexToRange` would take `% 0`); then for each name in `getLayers()` (`const std::vector<std::string>&`) the const `get(layer)` (`const Matrix&`, `Eigen::MatrixXf`) must have `rows() == size(0)` and `cols() == size(1)` (`Eigen::Index` vs `int`, both signed: no sign-compare). Called before the in-place `convertToDefaultStartIndex()` in `renderToData` (`grid_map.cpp`), which sets `grid_data.problem` ("bathymetry not rendered (start index or layer sizes do not match the grid)") and returns true, and before the copy in `renderBathymetry`, which returns false. Both dead `catch(std::out_of_range)` blocks and the "bad buffer start index" text removed; comments and `.agents/README.md` say what the guard does. Verified against `rolling/underlay/src/grid_map`: `GridMap.hpp` (accessor signatures, defaulted copy constructor), `GridMap.cpp` (`get`, `getLayers`, `setStartIndex` stores unchecked, `convertToDefaultStartIndex`, `resize(size_(0), size_(1))` layout), `GridMapMath.cpp` (`getIndexFromBufferIndex(start, size, start)` wraps to 0, so the throw is unreachable), `TypeDefs.hpp`, `GridMapRosConverter.cpp::fromMessage` (start index and matrices copied unchecked). Behaviour change to note: a quality layer of the wrong size used to be ignored (rendered as worst case); the grid is now refused as a whole, as the review asked (every layer). Test: the moved-grid test gains an out-of-range start index case (`setStartIndex(Index(5, 1))` on a 5x3 grid, accepted without assertion) expecting false and an untouched null image; the layer-size half of the guard has no test.
- [x] (suggestion) NaN-safe palette index clamp — `src/camp_map/ros/grids/bathymetry_render.cpp` `217dea7` (`t` is float, literals float, as before)
- [x] (suggestion) no layers / failed conversion in bathymetry mode left the old composite up — `src/camp_map/ros/grids/grid_map.cpp:195` (deferred: not the `97dd4fc` two-line pattern; both paths return before `center`/`meters_per_pixel` are set and are shared with the plain mode, so returning true would make `updateGrid` move the item to a default position and scale (`MapItem::setWebMercatorPositionAndScale` asserts a positive scale). Proposed issue: "GridMap: a message that cannot be converted or has no layers leaves the last picture up with a clean status; route it through GridMapData::problem, with updateGrid skipping placement when the message carried no geometry.")
- [x] (suggestion) the unwrap converts every layer — `src/camp_map/ros/grids/grid_map.cpp` (deferred: a per-message full copy of each extra layer on the worker thread; correct as is)
- [x] (suggestion) manual: the 30 s stale clear arms only after a first heartbeat — `docs/camp_user_manual.md:90` `dc50d3a` (checked against `path_clear_policy.cpp`: `heartbeat_seen_` set on heartbeat, tested before the stale check, never reset)
- [x] (suggestion) plan text for the path hand-off — `.agent/work-plans/issue-249/plan.md:62` `ca46c4e` (checked against `platform.cpp/.h` at the tip)

`main.cpp` untouched, so `check_hide_left_panel.cmake` was not re-run. No script changed, so no script suites ran. CAMP#215 is not claimed as fixed.

## Local Review (Pre-Push)
**Status**: complete
**When**: 2026-12-01 10:07 -05:00
**By**: Claude Code Agent (claude-opus-5-5)
**Verdict**: approved

**Branch**: feature/issue-249 at `183703b`
**Base**: origin/jazzy
**Depth**: Deep (reason: whole-diff classification as rounds 1 and 2, ~5,000 lines across 53 files; threading and lifetime in a GUI with an open crash issue, CAMP#215); scaled to the round-2 fix commits per handoff
**Must-fix**: 0 | **Suggestions**: 4
**Round**: 3 | **Ship**: recommended — no must-fix findings (prev 1); remaining suggestions can be tracked

Specialists: lead compile and logic reading of `957f0a8` and `217dea7` (scaled per handoff; no fresh Claude adversarial pass this round); cross-model: codex complete (whole diff), gemini failed a third time (headless mode auto-denied a Bash tool call, empty response). Static analysis: not run usefully (no compile_commands; cppcheck has no Qt configuration here). Nothing built or run; CI after the push is the first compile.

Compile reading (Qt 5, Jazzy):
- `957f0a8`: compiles. `gridStorageIsConsistent` is declared once in `bathymetry_render.h` inside `camp::ros::grids` (which includes `<grid_map_core/GridMap.hpp>` and `<string>`) and defined once, non-inline, in `bathymetry_render.cpp` in the same namespace; its callers are `renderBathymetry` (same TU) and `GridMap::renderToData` (`grid_map.cpp`, inside `camp::ros::grids`, includes `grid_map.h` -> `bathymetry_render.h`), so unqualified lookup resolves; the test does not call it directly. grid_map (`GridMap.hpp`, `TypeDefs.hpp`, rolling 2.5.0, long-standing API): `const Size& getSize() const`, `const Index& getStartIndex() const`, `const std::vector<std::string>& getLayers() const`, `const Matrix& get(const std::string&) const`; `Index`/`Size` = `Eigen::Array2i` (`operator()(int)` gives int), `Matrix` = `Eigen::MatrixXf`; `rows()`/`cols()` are `Eigen::Index` (signed) compared with int: no sign-compare. `renderBathymetry`'s call of `convertToDefaultStartIndex()` is on the non-const local copy. The `<stdexcept>` include left behind is harmless.
- `217dea7`: compiles; `t` float, float literals; NaN fails `t > 0.0f` and lands on 0, +inf on 255; `lut` is `std::array<Entry, 256>`, so `t + 0.5f` <= 255.5 indexes in range.
Logic: the guard refuses a start index outside [0, size) on either axis, an empty grid (size 0 on an axis, also a negative size from a bad geometry), and any layer whose matrix is not size(0) x size(1); `convertToDefaultStartIndex` converts every layer, so checking every layer is required, not stricter than needed. It accepts every valid grid: a moved grid with start in range, extra correctly sized layers, one row or one column (start 0 < 1). The colour-layer min/max loop before the guard iterates the matrix's own rows/cols, so it is safe on a malformed grid. The guard is in the bathymetry branch only; the plain path is not guarded (suggestion 1). The behaviour change is right for an operator: a mis-sized quality layer drawn as all worst case looks like real poor survey data, while a refused grid with "nothing drawn: ... do not match the grid" in the Layers tree says the message is bad. The test asserts what the code does: `exists("elevation")` holds, then `start(0) = 5 >= size(0) = 5` is refused before anything is read; `setStartIndex` only assigns (`GridMap.cpp:742`), no assert or throw in either build.

### Findings
- [ ] (suggestion) Malformed messages are still read out of range before or outside the guard, all pre-existing on origin/jazzy and not made worse by this branch: `GridMap::add` (called by `fromMessage`) only `assert`s a layer's size, so a Jazzy grid_map deb built without NDEBUG aborts the process there before the guard runs (unverified how the deb is built), and without asserts the plain renderer's `grid_map.at(layer, *iterator)` reads a mis-sized layer out of range; `multiArrayMessageCopyToMatrixEigen` maps `getRows*getCols` floats from `data` without checking `data.size()`. Proposed follow-up issue: validate the message itself in `renderToData` before `fromMessage` (layer count, each layout's dims against `info.length/resolution`, `data.size()` against rows*cols, start indices) for both modes, with a test of a mis-sized layer. — `src/camp_map/ros/grids/grid_map.cpp:196`
- [ ] (suggestion) Codex: after a hide/show, a render still running from the old subscription makes `occupancyGridCallback` drop the retained sample the new subscription delivers, so a one-shot latched grid updated while hidden can stay stale until its next publish. A consequence of the owner's subscribe-while-shown decision; keep the newest pending message and render it when the worker finishes, or track as a follow-up. — `src/camp_map/ros/grids/occupancy_grid.cpp:148`
- [ ] (suggestion) Codex: `clearTrackHistory` keeps the last fix so the icon stays, so the next fix draws one segment from the pre-clear position; a clear issued before a teleport or sim reset brings the jump line back. Field design; start a new track segment at the first post-clear fix, or note it in the manual. — `src/camp/nav_source.cpp:340`
- [ ] (suggestion) Codex: on the feedback that adopts an unattributed path, the `done` flag is not evaluated, so a path whose adopting feedback already marks its task done is not scheduled for a clear if no further feedback arrives. Add this ordering to the deferred path-clear attribution issue text. — `src/camp/platform_manager/path_clear_policy.cpp:98`

Excluded as settled with the owner or already deferred (raised again by codex): the `PythonExpression` launch argument, a message with no layers leaving the last picture up, the dialog allowing a Manual ramp lo = 0. Dropped: the shaded in-spec fast path forcing alpha 255 (recorded in the round-1 Implementation entry; marine_colormap palettes are opaque). Untracked cross-model files left in the records folder: `review-codex-findings.md`, `review-codex-prompt.md`, `review-gemini-findings.md`, `review-gemini-prompt.md`. CAMP#215 is not claimed as fixed.

## Checkpoint
**Status**: complete
**When**: 2026-12-01 10:11 -05:00
**By**: Claude Code Agent (claude-fable-5-2)
**Decided-by**: owner
**After**: publish
**Decision**: stop

Round 3 of the pre-push review approved the branch (0 must-fix). Asked: "Push it and open the pull request to `jazzy`?", stating that nothing of CAMP has ever been compiled on this machine. Owner's answer: "wait until I install docker and we come up with a local CI". So the branch stays local and unpushed (head at this entry's parent, `d477ce2`) until a local Jazzy build of CAMP exists; resume with `--resume`, build and run the tests first, then re-ask publish.

His two behaviour decisions, asked at the same checkpoint: grids subscribing only while shown: "Keep, track the stale case" (the latched grid that stays stale after a hide and show goes into the follow-up issue text); unknown `--` arguments refused with exit 2: "Keep exit 2".

Follow-up issue text still to draft for his approval: path-clear attribution orderings (including the `done` flag on the adopting feedback); `PythonExpression` on the raw `hide_left_panel` value; a message with no layers or a failed conversion leaving the last picture up; validating a GridMap message before `fromMessage` in both modes; the latched-grid stale case after a hide and show; `clearTrackHistory` drawing one segment from the pre-clear fix; the quality-ramp dialog allowing lo = 0.

## Checkpoint
**Status**: complete
**When**: 2026-12-02 09:48 -05:00
**By**: Claude Code Agent (claude-fable-5-2)
**Decided-by**: owner
**After**: publish
**Decision**: publish

The owner changed how import pull requests are checked (2026-12-02): the pull request is prepared and reviewed on this machine, which cannot build Jazzy, then built, tested and merged by an agent on his Jazzy machine (deadpool). That replaces the local container build the previous Checkpoint waited for. Asked: "push camp 249 and open its pull request to `jazzy` for deadpool to build?" Owner's answer: "yes, push camp 249 and open the pr".

State at the push: nothing on this branch has been compiled or run. After the push the branch belongs to the agent on deadpool (build, tests, fixes, merge); this machine does not push to it again. The four open suggestions of the round-3 Local Review and the follow-up issue list in the previous Checkpoint are still to be drafted for the owner's approval.

## Implementation
**Status**: complete
**When**: 2026-12-02 10:00 -05:00
**By**: Claude Code Agent (claude-opus-5-5)
**PR**: #250 at `8e9fe4d`

First build and test of the branch, on the Jazzy machine. It covers items 1, 2, 4 and 5 of the PR's "For the agent that builds and tests this" section, plus the no-window `main()` check. Item 3 (a run of the application) was not done; it waits for the owner.

- **Build**: passed first time, no fixes needed. `MAKEFLAGS=-j4 timeout -k 30 1800 ./build.sh --parallel-workers 1` took 4 min 11 s, exit 0. No extra `--cmake-args`: a second `--cmake-args` would replace the script's own, and ament turns `BUILD_TESTING` on by default. 146 compiler warnings in all. The one in a line this branch added is `test/test_platform_icon.cpp:138`, `-Wdangling-else` (gtest's `ASSERT_EQ` inside an unbraced `if`). It is harmless and was left as is. The others in changed files are unused-parameter and deprecation warnings in signatures that were already on jazzy.
- **Tests**: `QT_QPA_PLATFORM=offscreen ROS_DOMAIN_ID=87 timeout -k 30 1500 ./test.sh --packages-select camp --parallel-workers 1 --ctest-args -j 2` gave "100% tests passed, 0 tests failed out of 66" and "Summary: 558 tests, 0 errors, 0 failures, 1 skipped" in 26.5 s, exit 0. The skip is `GggsRenderTest.RealStoreRendersWhenProvided`, a test already on jazzy that skips when no real store is given. Re-run at `8e9fe4d` after a rebuild: same result.
- **The ten new targets all passed**: test_path_clear_policy, test_path_clear_monitor, test_platform_icon, test_track_clear, test_left_panel, check_hide_left_panel, test_grid_layer_visibility, test_layer_draw_class, test_grid_map_range, test_bathymetry_render.
- **1000 x 1000 bathymetry render time**: three runs of the bench alone took 161, 151 and 150 ms. Inside the suite it took 153 and 156 ms; on CI, 63 ms. Neither build sets `CMAKE_BUILD_TYPE`. `EXPECT_LT(ms, 400)` is no longer in the code: `13ff41c` dropped it, and the time is recorded, not asserted. The margin against the old bound would be about 2.5 times here; the render takes about 30% of the CUBE's 0.5 s publish interval.
- **Pre-commit** over `git diff --name-only origin/jazzy...HEAD`: trailing-whitespace and end-of-file-fixer rewrote 7 files. Each change is whitespace that was already on jazzy, none of it in lines this branch added, and `git diff -w` is empty. Committed as `8e9fe4d` ("hooks: ..."). check-xml, merge-conflict, mixed-line-ending, large-files, cmake-lint and no-commit-to-branch passed; check-yaml, yamllint and executables-have-shebangs had no files. A second run passes every hook. No pre-commit hook is installed in this clone, so commits here run none.
- **Unknown option**: `QT_QPA_PLATFORM=offscreen timeout -k 5 20 install/camp/lib/camp/CCOMAutonomousMissionPlanner --no-such-option` printed "unknown option --no-such-option (the only option is --hide-left-panel)" and exited with status 2, before any window was built.
- **CI**: `build-and-test` on `6a43d78` passed in 9 min 2 s (66/66 targets, 558 tests, 28 skipped, which agrees with the local result).

## Local Review
**Status**: complete
**When**: 2026-12-02 10:15 -05:00
**By**: Claude Code Agent (claude-opus-5-5)
**Verdict**: approved

**PR**: #250 at `67ac9c4`
**Depth**: Deep (reason: ~5,100 lines across 53 files; threading and lifetime in a GUI with an open crash issue, CAMP#215); scoped per handoff to what a machine that builds and runs CAMP can check, no cold whole-diff read
**Must-fix**: 0 | **Suggestions**: 2

Specialists: lead (build-machine checks below). No fresh Claude adversarial pass (scoped by the handoff). Gemini: skipped by the host: the cross-model cold read of the final diff follows at the pre-merge point. Codex: skipped by the host: the cross-model cold read of the final diff follows at the pre-merge point. Static analysis: the compiler's warnings from the first build (one in a new line, below). PR reviews and comments: none. CI on `67ac9c4` was pending when read (passed on `6a43d78`).

Hooks commit `8e9fe4d`: whitespace only. `git diff -w --ignore-blank-lines` is empty. The 7 files change by trailing spaces, blank lines at the end of a file, and a final newline in `nav_source.h`. Nothing else is touched.

Test suite at `67ac9c4`: `QT_QPA_PLATFORM=offscreen ROS_DOMAIN_ID=87 timeout -k 30 1500 ./test.sh --packages-select camp --parallel-workers 1 --ctest-args -j 2` gave "100% tests passed, 0 tests failed out of 66" and "Summary: 558 tests, 0 errors, 0 failures, 1 skipped".

Review-requested fixes, against what ran:
- Covered by repo tests: `7301050`, the renderBathymetry copy-unwrap (`AMovedGridIsDrawnAsTheSameGridUnwrapped`, pixel for pixel, hill shade on). The start-index half of `957f0a8` (same test, start (5,1)).
- Run by hand, not tested in the repo: `3712867`. Run offscreen, `--no-such-option`, `--hide-left-panel --bogus`, `--ros-args -r __node:=camp_review -- --bogus` and `chart.tif --x` each exit 2 in about 0.17 s with the one stderr line and no node output, so MainWindow and ROSLink are never built. `check_hide_left_panel` pins only the wiring.
- No repo test, exercised here by a bounded offscreen experiment (session scratchpad, a real GridMap on an adopted rclcpp node fed by a publisher, QAbstractItemModelTester in Fatal mode; 6/6 passed, three runs). `00e2bd2`: plain to bathymetry to plain and ten rapid toggles leave exactly the wanted children, the model stays valid, and ASan sees no use-after-free. `97dd4fc`: a message with no `elevation` layer removes the picture, sets the status "nothing drawn: no elevation layer for bathymetry", and the next good message restores both. `957f0a8` layer-size half: a 10x6 grid whose uncertainty layout is 6x5 is refused with the "do not match" status. `fromMessage` did not abort, because the Jazzy `libgrid_map_core.a` deb has no `__assert_fail` reference (built with NDEBUG). `7301050` in-place unwrap in `renderToData`: a moved grid with start (3,2) renders with a clean status (its pixels not compared). `bf5e579`: a message delivered before the deferred `readSettings` (a witness subscription confirms delivery) ends as the bathymetry composite. `dee5579`: a stored Manual ramp with lo 0 falls back to Standard, and lo 0.25 is kept. `217dea7`: with hi - lo = 1e-38 (scale inf), a cell at lo (NaN t) draws as palette entry 0 and a cell at hi as entry 255.
- Not reached and not exercised: `050600c` (a null QImage needs a grid over about 23k x 23k, several GB). `000e35f` (Platform needs the whole application. Its queued `std::vector<QGeoCoordinate>` is registered before the connect, the pattern the field build ran with `std::vector<QPointF>`). The `~/clear_tracks` service answered from the GUI thread (PlatformManager needs the application. `test_track_clear` covers only `clearTrackHistory`). These remain for the owner's run of the application.

Sanitizers: an ASan+UBSan build (`-O1 -g -fsanitize=address,undefined -fno-sanitize-recover=undefined`, Debug) of the 8 new GUI-side test targets plus the experiment, in a scratch build directory. Configure and build took about 3 min at `-j 4`. The first attempt reported a heap-buffer-overflow in `grid_map::GridMap::~GridMap`. That was a build artefact: Eigen turns `EIGEN_MALLOC_ALREADY_ALIGNED` off under `__SANITIZE_ADDRESS__`, so instrumented code freed with Eigen's handmade aligned free a block that the uninstrumented `libgrid_map_cv.so` had allocated with plain malloc. Rebuilt with `-DEIGEN_MALLOC_ALREADY_ALIGNED=1` to match the debs, all 8 targets (84 tests) and the experiment pass with 0 sanitizer reports. ThreadSanitizer was not attempted. Qt 5 and rclcpp are uninstrumented debs, so TSan cannot see QMutex or QtConcurrent happens-before edges, and every `mutex_`-guarded GridMap field would be reported. A useful TSan run needs an instrumented Qt, which is not cheap. The thread-safety claims (path callback emitting geopoints only, `clearTracksCallback` answering from the GUI thread, GridMap subscribe and unsubscribe on the GUI thread) stand on reading plus ASan-clean single-process runs.

Round-3 open suggestions, whether to fix in this PR:
- Validate a GridMap message before `fromMessage`, in both modes: no, follow-up. It is pre-existing on jazzy. The new evidence above (the deb's asserts are off, and bathymetry mode refuses a mis-sized layer) narrows the follow-up to the plain renderer and to `data.size()` against the layout.
- OccupancyGrid stale after a hide and show: no, follow-up (the owner's subscribe-while-shown decision, with the stale case tracked).
- `clearTrackHistory` draws one segment from the pre-clear fix: no, follow-up or a manual line. It is a field design choice.
- The `done` flag not evaluated on the adopting feedback: no, fold it into the deferred path-clear attribution issue.
- New warning `test/test_platform_icon.cpp:138` `-Wdangling-else`: yes, if a commit is being made anyway (suggestion 1). The fix is braces around a gtest assert in a line this PR adds, harmless at run time.

### Findings
- [ ] (suggestion) Brace the `if(beyond)` around `ASSERT_EQ` so the new test adds no `-Wdangling-else` warning. — `test/test_platform_icon.cpp:138`
- [ ] (suggestion) Most review-round fixes have no repo test: the GridMap end-to-end paths (`00e2bd2`, `97dd4fc`, the layer-size half of `957f0a8`, the `renderToData` unwrap, `bf5e579`) and the `dee5579`/`217dea7` edge cases. The six cases of the review experiment show a cheap form (extend the `test_grid_layer_visibility` harness with a publisher, an earth transform and spin_some; two unit cases in `test_bathymetry_render`). Add them here or in a follow-up issue. — `test/test_grid_layer_visibility.cpp:78` / `test/test_bathymetry_render.cpp:451`

## Integrated Review
**Status**: complete
**When**: 2026-12-02 10:18 -05:00
**By**: Claude Code Agent (claude-opus-5-5)
**Reviews-read**: none

**PR**: #250 at `67ac9c4`
**Sources**: 3 (Local Review @ `67ac9c4` (PR mode, Jazzy machine, approved, 2 suggestions); Local Review (Pre-Push) round 3 @ `183703b` (approved, 4 open suggestions; stale for the helper since `8e9fe4d` touched code files, ruled on below); CI rollup @ `67ac9c4`. No PR reviews, inline comments or conversation comments; no Copilot review requested.)
**Cross-source confirmations**: 0
**CI**: all-pass

fetch_pr_reviews.sh at `67ac9c4`: 0 reviews, 0 conversation comments, one check run, `build-and-test`, success. `review_progress.sh sources`: two open findings from the PR-mode Local Review (exact coverage), no candidates, and the round-3 pre-push entry dropped as stale with 4 open findings. That drop is a hunk of code moving under it (the whitespace-only hooks commit `8e9fe4d`), not a decision, so its four suggestions are ruled on here; the cited lines are unchanged at the head. The owner's decisions and the follow-up topic list in the two `## Checkpoint` entries are his and are not re-opened.

The two new suggestions (Local Review @ `67ac9c4`):
- Braces at `test/test_platform_icon.cpp:138`: valid, fix here. The unbraced `if(beyond) ASSERT_EQ(...)` is in a line this PR adds and is the only new compiler warning the branch brings; the fix is two braces.
- Repo tests for the review-round fixes: valid, fix here. The workspace principle "Test what breaks" asks that a fix come with a test that fails without it, and these fixes (each a failure that would matter if it came back: a use-after-free on toggle, a stale picture with a clean status, a mis-sized layer read out of range, a wrapped buffer drawn shifted, the persisted style not applied, a lo = 0 ramp, a NaN palette index) are in this PR. The PR-mode review ran all six cases as a bounded offscreen experiment (6/6, three runs, ASan clean), which shows the cheap form. Its source file at the session scratchpad path the host named (`exp/exp_grid_fixes.cpp`) was no longer there when this triage looked (the scratchpad directory was empty at 10:17; not removed by this triage), so the tests are written fresh from the description in the Local Review entry. A QSettings file the experiment left, `~/.config/camp_test/exp_grid_fixes_review.conf`, is still on disk. Not in scope: `050600c` (needs a grid of about 23k x 23k), `000e35f` and the `~/clear_tracks` service (need the whole application); they stay with the owner's run of the application.

### Findings
- [x] (suggestion, Local Review @ `67ac9c4`) Brace the `if(beyond)` body around `ASSERT_EQ` so the new test adds no `-Wdangling-else` warning; rebuild and confirm the warning is gone. — `test/test_platform_icon.cpp:138`
- [x] (suggestion, Local Review @ `67ac9c4`) Add repo tests for the review-round fixes that have none. In `test/test_bathymetry_render.cpp` (unit, after line 451): a grid with a correctly placed start index but a layer of the wrong size (e.g. 10x6 grid, uncertainty 6x5) is refused by `renderBathymetry` with a null image (layer-size half of `957f0a8`); a stored Manual quality ramp with lo 0 falls back to Standard while lo 0.25 is kept (`dee5579`); with hi - lo = 1e-38 a cell at lo draws as palette entry 0 and a cell at hi as entry 255 (`217dea7`). In `test/test_grid_layer_visibility.cpp` (extend the `Harness` at line 78 with a `grid_map_msgs` publisher, an earth transform in the buffer and bounded spin/drain waits): plain to bathymetry to plain and ten rapid toggles leave exactly the wanted child items and a valid model (`00e2bd2`); a message with no `elevation` layer removes the picture and sets the "nothing drawn: no elevation layer for bathymetry" status, and the next good message restores both (`97dd4fc`); a mis-sized layer gives the "do not match" status (`957f0a8` through `renderToData`); a moved grid (start (3,2)) renders with a clean status (`renderToData` unwrap); a message delivered before the deferred `readSettings` ends as the bathymetry composite (`bf5e579`). Each must fail with its fix reverted, and every wait must be bounded so a hang fails the test instead of the suite. — `test/test_bathymetry_render.cpp:451` / `test/test_grid_layer_visibility.cpp:78`
- [x] (suggestion, Local Review (Pre-Push) round 3 @ `183703b`) Malformed GridMap messages are read out of range before or outside the bathymetry guard (pre-existing on jazzy). — `src/camp_map/ros/grids/grid_map.cpp:196` (deferred: follow-up topic "validating a GridMap message before `fromMessage` in both modes", from the 2026-12-01 Checkpoint list; narrowed by the PR-mode review to the plain renderer and `data.size()` against the layout, since the Jazzy deb is built with NDEBUG and bathymetry mode now refuses a mis-sized layer)
- [x] (suggestion, Local Review (Pre-Push) round 3 @ `183703b`, codex) A render still running from the old subscription drops the retained sample after a hide and show, so a one-shot latched grid can stay stale. — `src/camp_map/ros/grids/occupancy_grid.cpp:148` (deferred: follow-up topic "the latched-grid stale case after a hide and show"; owner's decision 2026-12-01 "Keep, track the stale case")
- [x] (suggestion, Local Review (Pre-Push) round 3 @ `183703b`, codex) `clearTrackHistory` keeps the last fix, so the next fix draws one segment from the pre-clear position. — `src/camp/nav_source.cpp:340` (deferred: follow-up topic "`clearTrackHistory` drawing one segment from the pre-clear fix"; a field design choice)
- [x] (suggestion, Local Review (Pre-Push) round 3 @ `183703b`, codex) The `done` flag is not evaluated on the feedback that adopts an unattributed path. — `src/camp/platform_manager/path_clear_policy.cpp:98` (deferred: joins the follow-up topic "path-clear attribution orderings", which already names this case)

### False positives
- None.

## Checkpoint
**Status**: complete
**When**: 2026-12-02 10:18 -05:00
**By**: Claude Code Agent (claude-fable-5-2)
**Decided-by**: host (both open findings are classified fix-in-this-pull-request by triage; no scope change)
**After**: findings
**Decision**: address

Address N1 (braces at `test/test_platform_icon.cpp:138`, removes the one new `-Wdangling-else` warning) and N2 (repository tests for the review-round fixes that have none). The four older suggestions O1 to O4 stay deferred to the follow-up topics the owner listed on 2026-12-01; the three paths that need the whole application stay for his run of it.

Outside reviewers: Gemini and Codex were skipped in the post-build review (host: the cross-model cold read of the final diff follows before the merge question).

## Implementation
**Status**: complete
**When**: 2026-12-02 10:36 -05:00
**By**: Claude Code Agent (claude-opus-5-5)

**PR**: #250 at `b423a10`
**Addressed**: Integrated Review at `67ac9c4` (2026-12-02 10:18 -05:00)
**Commits**: `1113321`, `b423a10`

Fix pass on the Jazzy machine for the two findings the Integrated Review classified as fix in this pull request. New test code only. No production code changed, and no new test exposed a defect.

- **N1** (`1113321`): braces around the `if(beyond)` body. The rebuild recompiled `test_platform_icon.cpp` with no warnings, so the `-Wdangling-else` warning is gone. A second full `./build.sh` printed 0 warnings.
- **N2** (`b423a10`): 3 unit cases in `test_bathymetry_render.cpp` and 5 end-to-end cases, `GridMapMessages`, in `test_grid_layer_visibility.cpp`. They start from the review experiment (`/home/roland/agent_workspace/.agent/scratchpad/camp249/exp_grid_fixes.cpp`, kept). The harness gets an earth -> map transform. Publishing goes through a `Feed` that resends until the expected state is reached, at most 5 s, because a message sent before the middleware matches is lost. `spinAndDrain` and `waitFor` are bounded at 5 s, so a hang fails that test. The tests run offscreen. `main()` now points QSettings at a `QTemporaryDir`, so this binary leaves no file under `~/.config` (checked: `~/.config/camp_test/test_grid_layer_visibility.conf` kept its 10:13 mtime through the runs). The target links `Qt5::Test` for `QAbstractItemModelTester`, which was already found in `find_package`. Compared with the experiment, the 00e2bd2 case now watches the model itself: `rowsRemoved` under the grid, and a `QPersistentModelIndex` to a dropped child that must turn invalid. Child sets and the model tester alone did not fail with a raw `delete`. The moved-grid case now compares pixels against the same cells stored unwrapped, not just the status. The 217dea7 case checks entries 0 and 255 exactly.

Each new test with its fix reverted (revert locally, rebuild at -j 4, run, restore with `git checkout`; the scratch script was removed afterwards):
- `GridMapMessages.AModeSwitchDropsTheUnwantedChildrenThroughTheModel`, 00e2bd2 (`removeFromMap` -> `delete layer`): FAILS. 0 rows removed instead of 2, and the persistent index stays valid. No crash.
- `GridMapMessages.AFailedBathymetryRenderClearsThePictureAndSaysWhy`, 97dd4fc (the no-colour-layer branch back to `return false`): FAILS. The old picture stays up, and the 5 s wait times out.
- `BathymetryRender.ALayerOfTheWrongSizeIsRefused`, 957f0a8 layer-size half (the per-layer size loop removed from `gridStorageIsConsistent`): FAILS. The grid is rendered with the mis-sized layer dropped.
- `GridMapMessages.AMisSizedLayerOrAStartIndexOutsideTheGridIsRefused`, the same revert: FAILS. The mis-sized message is drawn. The start-index half of this case was not reverted separately; `BathymetryRender.AMovedGridIsDrawnAsTheSameGridUnwrapped` already covers it in `renderBathymetry`.
- `GridMapMessages.AMovedGridIsDrawnAsTheSameGridUnwrapped`, 7301050: with only `renderToData`'s in-place unwrap removed it PASSES, as it must. `renderBathymetry` then unwraps its own copy and the picture is identical, so the in-place step saves a copy and no output can show it. With both unwraps removed it FAILS: the pixels differ.
- `GridMapMessages.AMessageBeforeTheSettingsAreReadEndsAsTheComposite`, bf5e579 (the re-render in `readSettings` removed): FAILS. The plain picture of the early message stays.
- `BathymetrySettings.AStoredManualRampNeedsAPositiveLo`, dee5579 (back to `hi > lo`): FAILS. lo 0 is kept as Manual.
- `BathymetryRender.ARangeTooSmallForAFloatScaleStillMapsLoAndHiToTheEnds`, 217dea7 (the old clamp): PASSES in the normal build. On gcc x86-64 the undefined NaN -> `size_t` cast happens to give index 0, the same as the fix. Built with `-fsanitize=float-cast-overflow -fno-sanitize-recover`, the reverted code FAILS with "runtime error: -nan is outside the range of representable values of type 'long unsigned int'" at `bathymetry_render.cpp:247`, and the fixed code passes. The test sees the defect only in such a build (a scratch build of the test with that file's object sanitized, removed afterwards).

Tests at `b423a10`: `QT_QPA_PLATFORM=offscreen ROS_DOMAIN_ID=87 timeout -k 30 1500 ./test.sh --packages-select camp --parallel-workers 1 --ctest-args -j 2`, three runs, each "100% tests passed, 0 tests failed out of 66" and "Summary: 566 tests, 0 errors, 0 failures, 1 skipped". That is the baseline's 558 plus the 8 new tests; the skip is the same `GggsRenderTest.RealStoreRendersWhenProvided`. Flakiness: `test_grid_layer_visibility` alone 10/10 (GridMapMessages 1.8 to 2.1 s a run) and `test_bathymetry_render` 10/10, besides the three suite runs. Build: `MAKEFLAGS=-j4 timeout -k 30 1800 ./build.sh --parallel-workers 1`, exit 0.

Pre-commit: this clone has no hooks installed, so `pre-commit run --files` was run by hand with the workspace venv's `pre-commit` on each commit's files. Everything passed or was skipped, and nothing was rewritten.

Not in scope and not done: `050600c`, `000e35f` and the `~/clear_tracks` service (they need the whole application). O1 to O4 stay deferred.

### Actions
- [x] Brace the `if(beyond)` body around `ASSERT_EQ`; the `-Wdangling-else` warning is gone — `test/test_platform_icon.cpp:138`
- [x] Repository tests for the review-round fixes: 3 unit cases and 5 GridMap end-to-end cases; each fails with its fix reverted, except the `renderToData`-only unwrap (cannot be seen by output, by design) and 217dea7 in a non-sanitizer build (fails under float-cast-overflow) — `test/test_bathymetry_render.cpp:451` / `test/test_grid_layer_visibility.cpp:78`

## Local Review
**Status**: complete
**When**: 2026-12-02 10:37 -05:00
**By**: Claude Code Agent (claude-opus-5-5)
**Verdict**: approved
**Dispatch**: resumed (agent ae85412df81c66084, resume 1 of 3)

**PR**: #250 at `f9fbcfd`
**Depth**: Deep (reason: whole-diff classification as before, ~5,600 lines across 53 files; threading and lifetime in a GUI with an open crash issue, CAMP#215); scoped per handoff to the fix commits `1113321` and `b423a10`
**Must-fix**: 0 | **Suggestions**: 1

Specialists: lead read of `67ac9c4..f9fbcfd` and a suite run. Gemini: skipped by the host: test-only change; the cross-model cold read of the final diff follows before the merge question. Codex: skipped by the host: test-only change; the cross-model cold read of the final diff follows before the merge question. PR reviews and comments: none.

No production code changed. `git diff --name-only 67ac9c4..f9fbcfd` is `CMakeLists.txt` (a comment, plus `Qt5::Test` on `test_grid_layer_visibility` only), three files under `test/` and `progress.md`. Nothing under `src/`, `launch/`, `cmake/`, `docs/` or `package.xml` changed.

Tests at `f9fbcfd`: `QT_QPA_PLATFORM=offscreen ROS_DOMAIN_ID=87 timeout -k 30 1500 ./test.sh --packages-select camp --parallel-workers 1 --ctest-args -j 2` gave "100% tests passed, 0 tests failed out of 66" and "Summary: 566 tests, 0 errors, 0 failures, 1 skipped". All 8 new tests are OK. I compared `~/.config/camp_test` before and after the run. Neither `test_grid_layer_visibility.conf` (still 10:13) nor any new file changed; the files that were rewritten belong to tests already on jazzy.

The new tests, judged as tests:
- `1113321`: braces only. The `-Wdangling-else` warning is gone, as the fix pass reported from its rebuild.
- Waits: every one is bounded. `waitFor` and `Feed::send` stop at 5 s each and return false, which fails an `ASSERT`. The toggle settle loop stops at 500 ms. The early-message loop stops at 5 s or 10 resends after the witness. A hang fails its own test, not the suite. No window: the tests run offscreen, set in `main` and by the environment.
- Settings: `test_grid_layer_visibility` main points QSettings at a `QTemporaryDir` before any QSettings or Map is made. The new bathymetry settings case uses a temporary INI file. Neither leaves a file.
- Does each test fail without its fix? I accept the fix pass's revert results; I did not rerun them. The two exceptions hold:
  - The moved-grid case cannot see `renderToData`'s in-place unwrap alone. `renderBathymetry` unwraps its own copy whenever `!isDefaultStartIndex()`, so the picture is identical. The case does pin the visible behaviour of `7301050`: with both unwraps removed it fails on pixels. Its comment claims only "drawn unwrapped", so it states no more than it checks.
  - The `217dea7` case passes on the old clamp in a normal build. The reason recorded in the progress entry is not quite right, though the conclusion stands. I compiled the old clamp alone with gcc at -O0 and -O2: the cast gives 2^63, not 0. `lut[2^63]` then aliases `lut[0]`, because 2^63 × sizeof(Entry) wraps to 0 mod 2^64 for any even entry size. Only `-fsanitize=float-cast-overflow` sees the defect. The test's name and comment do not say this limit (suggestion).
- The `00e2bd2` case checks the model itself: `rowsRemoved` under the grid and a `QPersistentModelIndex` that must become invalid. It is stronger than the experiment's child-set check, which a raw `delete` would have passed.

### Findings
- [ ] (suggestion) The NaN palette-index test passes on the pre-fix clamp in a normal build. The old cast yields 2^63, and the address wraps to `lut[0]`. Only a `-fsanitize=float-cast-overflow` build catches a regression. Say so in the test comment, so a green run is not read as proof of the fix. — `test/test_bathymetry_render.cpp:401`

## Integrated Review
**Status**: complete
**When**: 2026-12-02 10:40 -05:00
**By**: Claude Code Agent (claude-opus-5-5)
**Dispatch**: resumed (agent ad4832cdad7f2b7fa, resume 1 of 3)
**Reviews-read**: none

**PR**: #250 at `f9fbcfd`
**Sources**: 2 (Local Review @ `f9fbcfd` (PR mode, Jazzy machine, approved, 1 suggestion); CI rollup @ `f9fbcfd`. No PR reviews, inline comments or conversation comments; no Copilot review requested.)
**Cross-source confirmations**: 0
**CI**: pending

fetch_pr_reviews.sh at `f9fbcfd`: 0 reviews, 0 conversation comments, one check run, `build-and-test`, still running (no conclusion). `review_progress.sh sources`: one open finding from the Local Review at `f9fbcfd` (exact coverage), no candidates; the round-3 pre-push entry (`183703b`) and the Local Review at `67ac9c4` are dropped as stale, because `b423a10` changed `CMakeLists.txt` and `test/`.

Closed since the previous Integrated Review (at `67ac9c4`), checked in the code at this head: N1, the braces, are at `test/test_platform_icon.cpp:138-141` (`1113321`). N2, the repository tests for the review-round fixes, are 3 unit cases in `test/test_bathymetry_render.cpp` and 5 `GridMapMessages` cases in `test/test_grid_layer_visibility.cpp` (`b423a10`), each with a recorded revert result in the fix pass's Implementation entry; the Local Review at `f9fbcfd` checked the bounded waits, the offscreen runs, the QSettings isolation and the two stated exceptions. The four older suggestions O1 to O4 now have filed follow-up issues, confirmed open with `gh issue view`: O1 and O2 are in rolker/camp#252, O3 is rolker/camp#253, O4 is in rolker/camp#251 (its body names the `done` flag on the adopting feedback). Not in scope, unchanged: `050600c`, `000e35f` and the `~/clear_tracks` service stay with the owner's run of the application.

The new suggestion is valid, fix here. The comment at `test/test_bathymetry_render.cpp:400-402` says a NaN cell "must draw as palette entry 0, not reach the size_t index cast", but a normal build of the old clamp also draws entry 0 (the cast gives 2^63 and `lut[2^63]` wraps to `lut[0]`), so this case catches a regression of `217dea7` only in a `-fsanitize=float-cast-overflow` build. Its other two cells (hi to 255, below lo to 0) are real checks in any build, so the test stays; only its comment must say the limit. The fix pass's recorded reason ("happens to give index 0") is corrected by the Local Review; the corrected wording belongs in the comment.

### Findings
- [x] (suggestion, Local Review @ `f9fbcfd`) Add one or two sentences to the test comment: in a normal build the old clamp also lands on entry 0 (the NaN cast gives 2^63 and the table offset wraps to `lut[0]`), so the lo-cell check catches a regression of `217dea7` only when built with `-fsanitize=float-cast-overflow`; a green normal run is not proof of the fix. Comment only, no code change. — `test/test_bathymetry_render.cpp:400`
- [x] (suggestion, Integrated Review @ `67ac9c4`, N1) Brace the `if(beyond)` body around `ASSERT_EQ`. — `test/test_platform_icon.cpp:138` (fixed in `1113321`)
- [x] (suggestion, Integrated Review @ `67ac9c4`, N2) Repository tests for the review-round fixes. — `test/test_bathymetry_render.cpp` / `test/test_grid_layer_visibility.cpp` (fixed in `b423a10`)
- [x] (suggestion, Local Review (Pre-Push) round 3 @ `183703b`, O1) Malformed GridMap messages read out of range before or outside the bathymetry guard. — `src/camp_map/ros/grids/grid_map.cpp:196` (deferred: rolker/camp#252)
- [x] (suggestion, Local Review (Pre-Push) round 3 @ `183703b`, O2) A latched grid can stay stale after a hide and show. — `src/camp_map/ros/grids/occupancy_grid.cpp:148` (deferred: rolker/camp#252)
- [x] (suggestion, Local Review (Pre-Push) round 3 @ `183703b`, O3) The first fix after a track clear draws a segment from the pre-clear position. — `src/camp/nav_source.cpp:340` (deferred: rolker/camp#253)
- [x] (suggestion, Local Review (Pre-Push) round 3 @ `183703b`, O4) The `done` flag is not evaluated on the feedback that adopts an unattributed path. — `src/camp/platform_manager/path_clear_policy.cpp:98` (deferred: rolker/camp#251)

### False positives
- None.

## Checkpoint
**Status**: complete
**When**: 2026-12-02 10:39 -05:00
**By**: Claude Code Agent (claude-fable-5-2)
**Decided-by**: host (the one open finding is a comment sentence, classified fix-in-this-pull-request by triage; no scope change)
**After**: findings
**Decision**: address

Address the comment at `test/test_bathymetry_render.cpp:400-402`: say that the NaN lo-cell check catches a regression of `217dea7` only in a `-fsanitize=float-cast-overflow` build, with the corrected reason (the cast gives 2^63 and the table offset wraps to entry 0). O1 to O4 are in rolker/camp#251, #252 and #253, confirmed open by triage.

Outside reviewers: Gemini and Codex skipped in the re-review (host: test-only change; the cross-model cold read of the final diff follows before the merge question).

## Implementation
**Status**: complete
**When**: 2026-12-02 10:40 -05:00
**By**: Claude Code Agent (claude-opus-5-5)
**Dispatch**: resumed (agent ade29ea90613531ea, resume 1 of 3)

**PR**: #250 at `e02f5b3`
**Addressed**: Integrated Review at `f9fbcfd` (2026-12-02 10:40 -05:00)
**Commits**: `e02f5b3`

This pass changed only a comment: no test logic and no production code. The comment on `BathymetryRender.ARangeTooSmallForAFloatScaleStillMapsLoAndHiToTheEnds` now states the test's limit. In a normal build the old clamp also draws the lo cell as entry 0: with gcc on x86-64 the NaN cast gives 2^63, and the table offset then wraps to entry 0. So the lo-cell check catches a return of the old clamp only in a `-fsanitize=float-cast-overflow` build. The hi and below-lo cells are checked in any build.

Correction to my earlier `## Implementation` entry (at `b423a10`): it said the NaN-to-`size_t` cast "happens to give index 0". That is wrong. The cast gives 2^63, and `lut[2^63]` wraps to `lut[0]`, as the Local Review at `f9fbcfd` found. The conclusion stands: the old clamp draws entry 0 in a normal build, and only the sanitizer build shows the defect.

Ran: `cmake --build ui_ws/build/camp --target test_bathymetry_render -j 4`, which rebuilt the one test file with no warnings. Then `QT_QPA_PLATFORM=offscreen timeout -k 10 120 ./test_bathymetry_render` once, which printed "[  PASSED  ] 20 tests." with exit 0. `pre-commit run --files test/test_bathymetry_render.cpp` passed. No full suite run was needed for a comment.

### Actions
- [x] State in the NaN palette-index test comment that the lo-cell check catches a regression of `217dea7` only under `-fsanitize=float-cast-overflow`, with the corrected reason (2^63 cast, offset wraps to entry 0) — `test/test_bathymetry_render.cpp:400`

## Local Review
**Status**: complete
**When**: 2026-12-02 10:41 -05:00
**By**: Claude Code Agent (claude-opus-5-5)
**Verdict**: approved
**Dispatch**: resumed (agent ae85412df81c66084, resume 2 of 3)

**PR**: #250 at `3ef8d5c`
**Depth**: Deep (reason: whole-diff classification as before, ~5,600 lines across 53 files; threading and lifetime in a GUI with an open crash issue, CAMP#215); scoped per handoff to the comment commit `e02f5b3`
**Must-fix**: 0 | **Suggestions**: 0

Specialists: lead read of `f9fbcfd..3ef8d5c`. Gemini: skipped by the host: comment-only change; the cross-model cold read of the final diff follows before the merge question. Codex: skipped by the host: comment-only change; the cross-model cold read of the final diff follows before the merge question.

Outside `.agent/`, the range changes 4 added comment lines in `test/test_bathymetry_render.cpp` (lines 403 to 406) and nothing else. No test logic and no production code changed.

The wording is correct against what I measured. With gcc on x86-64 the NaN cast gives 2^63, the table offset wraps to entry 0, and so the old clamp also draws the lo cell as entry 0. Only a `-fsanitize=float-cast-overflow` build catches a return of the old clamp at that cell. "The hi and below-lo cells are checked in any build" is accurate: those assertions run everywhere and claim nothing more. The fix pass's Implementation entry also corrects its earlier "index 0" wording.

Tests: none run in this review; none are needed for a comment-only change. The fix pass rebuilt `test_bathymetry_render` alone (no warnings) and ran it once offscreen: "[  PASSED  ] 20 tests.", exit 0.

### Findings
- [ ] No issues found. LGTM.

## Local Review
**Status**: complete
**When**: 2026-12-02 10:44 -05:00
**By**: Claude Code Agent (claude-opus-5-5)
**Verdict**: changes-requested

**PR**: #250 at `3ef8d5c`
**Depth**: Deep (reason: cold read, cross-model only: codex, per handoff; whole diff 5725+/66- over 53 files)
**Must-fix**: 2 | **Suggestions**: 0

Codex ran once (`cross_model_review.sh --pr 250 --agents codex --no-progress`), 81 s, EXIT=0. It was given the PR title, URL and the full PR diff: 51 files, 248 KB prompt, not truncated or split; the two `.agent/work-plans/` files were filtered out, and `--no-progress` kept the plan's Approach section out too, so it saw no plan, no review entries and no findings. Its answer was 1.4 KB: two specific findings with a failure scenario each, from source inspection (it ran no tests). Short for a diff this size, so this is a narrow read of two spots, not a deep read of the whole change. Claude, as lead, checked both against the code by reading it; no tests were run.

### Findings
- [x] (must-fix) Clear tracks can leave a drawn segment: `clearTrackHistory` keeps the whole latest-heading sample, location included. When that sample is older than the latest fix and also carries a location (a GeoPose sample, or a fix and an orientation stamped with the same time), two valid locations stay and `NavSource::shapes()` draws a line between them, against the header's "one point draws no line". Lead's judgment: real; no test covers that mixed case. — `src/camp/platform_manager/track_clear.cpp:25`
- [x] (must-fix) A Manual quality ramp with lo = 0 is accepted by the dialog (lo spin minimum 0, `opacity_range_dialog.cpp:61`) and by `setQualityRamp` (`normalizeManualRamp` only enforces hi > lo). The renderer divides by lo, so every cell renders grey at the floor alpha. The value is persisted, and on restart `readBathymetryStyle` rejects it (`bathymetry_render.cpp:366-367`, needs lo > 0) and silently falls back to the default ramp. Lead's judgment: real. — `src/camp_map/ros/grids/grid_map.cpp:433` (deferred: owner's follow-up rolker/camp#254 (the quality-ramp dialog allows lo = 0), filed before this review; code left as is)

## Implementation
**Status**: complete
**When**: 2026-12-02 10:47 -05:00
**By**: Claude Code Agent (claude-opus-5-5)
**Dispatch**: resumed (agent ade29ea90613531ea, resume 2 of 3)

**PR**: #250 at `110bf52`
**Addressed**: Local Review at `3ef8d5c` (2026-12-02 10:44 -05:00)
**Commits**: `110bf52`

F1 is fixed in production code, with a new test. F2 is deferred to the owner's follow-up issue and its code is unchanged.

**F1, track clear.** First I reproduced it with `TrackClear.AnOlderHeadingSampleWithALocationLeavesOnePointToDraw` in `test/test_track_clear.cpp`. The history has fixes with a heading at 1.0 and 2.0 and a position-only fix at 3.0. Before the fix, the clear left 2 located points, so `NavSource::shapes()` draws a line, and the heading sample at 2.0 kept its location. The test failed at both assertions (`test_track_clear` gave 7 passed, 1 failed).

The fix, in `src/camp/platform_manager/track_clear.cpp`: when the newest heading sample is not the newest located sample, it is kept at its own time with `location` and `pos` cleared. Exactly one located point survives, the newest fix, so `NavSource::location()` still gives the icon its position. `NavSource::heading()` still finds the newest heading at its own stamp. A second clear removes nothing.

I considered two other changes:
- Copy the heading onto the newest fix and keep a single sample. Rejected: it gives the heading a stamp it never had, and changes what `heading()` reports.
- Drop the older heading sample. Rejected: the icon loses its heading.

The header comment in `track_clear.h` now states the rule ("a heading sample older than the latest location is kept without its location, so exactly one located point remains"). The first fix after a clear still joins the kept point; that is rolker/camp#253, the owner's follow-up, and is unchanged.

With the fix, `test_track_clear` passes 8/8.

Build and tests at `110bf52`: `MAKEFLAGS=-j4 timeout -k 30 1800 ./build.sh --parallel-workers 1` exited 0, with no warning in `track_clear`. `QT_QPA_PLATFORM=offscreen ROS_DOMAIN_ID=87 timeout -k 30 1500 ./test.sh --packages-select camp --parallel-workers 1 --ctest-args -j 2` gave "100% tests passed, 0 tests failed out of 66" and "Summary: 567 tests, 0 errors, 0 failures, 1 skipped": the baseline's 566 plus the new test. `pre-commit run --files` passed on the three changed files.

**F2, Manual ramp lo = 0 in the dialog and `setQualityRamp`.** Not changed. The owner already filed it as rolker/camp#254 ("the quality-ramp dialog allows lo = 0"), and the host recorded it as deferred by that decision.

### Actions
- [x] Clear tracks keeps an older heading sample without its location, so one located point remains and no line is drawn; new test fails before, passes after — `src/camp/platform_manager/track_clear.cpp:25`
- [x] Manual quality ramp with lo = 0 accepted by the dialog and `setQualityRamp` — `src/camp_map/ros/grids/grid_map.cpp:433` (deferred: owner's follow-up rolker/camp#254, filed before this review; code left as is)

## Local Review
**Status**: complete
**When**: 2026-12-02 10:49 -05:00
**By**: Claude Code Agent (claude-opus-5-5)
**Verdict**: approved
**Dispatch**: resumed (agent ae85412df81c66084, resume 3 of 3)

**PR**: #250 at `0f1593f`
**Depth**: Deep (reason: whole-diff classification as before, ~5,750 lines across 53 files; threading and lifetime in a GUI with an open crash issue, CAMP#215); scoped per handoff to the track-clear fix `110bf52`
**Must-fix**: 0 | **Suggestions**: 0

Specialists:
- Lead read of `3ef8d5c..0f1593f` and of every consumer of the nav history, plus a suite run.
- Codex ran on the fix diff only: `cross_model_review.sh --branch 3ef8d5c --agents codex --no-progress`, EXIT=0. The prompt held exactly the three fix files (`track_clear.cpp`, `track_clear.h`, `test_track_clear.cpp`). Codex found no issues: the extra drawable location is removed, and the latest position, heading and timestamps the icon uses are kept.
- Gemini: skipped by the host: a second cross-model cold read of the final diff follows before the merge question.
- PR reviews and comments: none.

Outside `.agent/`, the range changes only `src/camp/platform_manager/track_clear.cpp` (+10 −2), `track_clear.h` (+4 −2) and `test/test_track_clear.cpp` (+27).

Checked by reading:
- **The kept sample's shape.** `clearTrackHistory` keeps the newest located sample whole. When the newest heading sample is a different entry, it is kept at its own stamp with `location = QGeoCoordinate()` (invalid) and `pos = QPointF()`. "Older than the latest location" is the same as `!=`: a newer heading sample that carried a location would itself be the latest location.
- **Equal stamps.** History is a `std::map` keyed by time, so a fix and a heading with one stamp are one entry. When `latest_heading == latest_location`, that entry is kept once and whole, as before.
- **Every consumer of `location_history_`** (all in `nav_source.cpp`):
  - `shapes()`, and through it `shape()`, `boundingRect()` and paint, uses a sample only when `location.isValid()`. The cleared sample adds no point, one located point survives, and one point draws no line.
  - `location()` returns the newest valid location, the kept fix. `Platform::hullPath()` takes `.location` from it and only `.heading` from `heading()`, so the icon's position and heading are unchanged. The label uses `location().pos`, the valid sample.
  - `updateProjectedPoints()` re-projects every sample's `pos`, including invalid ones. That already happened for heading-only samples before this change, and `pos` is ignored without a valid location.
  - `updateLocation()`'s trimming and thinning apply to the kept samples as before.
- **No other reader.** Nothing else reads the history: `grep` finds only `nav_source.cpp`. The `~/clear_tracks` service and the menu both reach `clearTrackHistory` through `NavSource::clearTrack`, so they share the fix.
- **Zoom-to-fit and bounds.** These go through `shape()`. A cleared sample cannot be taken for a position, because every reader tests `location.isValid()` (QGeoCoordinate's own validity, not a NaN test on `pos`).
- **rolker/camp#253 unchanged.** The kept located point is still the newest fix, so the first fix after a clear still joins it.
- **F2 stays deferred** to rolker/camp#254, as the host decided. Its code is unchanged.

Checked by running:
- Empty history, one fix, heading-only, neither, separate location and heading, a second clear, and the new GeoPose-like case are all `test_track_clear` cases, 8 of 8 OK in the suite.
- `QT_QPA_PLATFORM=offscreen ROS_DOMAIN_ID=87 timeout -k 30 1500 ./test.sh --packages-select camp --parallel-workers 1 --ctest-args -j 2` gave "100% tests passed, 0 tests failed out of 66" and "Summary: 567 tests, 0 errors, 0 failures, 1 skipped". No rerun was needed.
- The fix pass reported the new test failing before the fix; I did not rerun that.
- Not run: the application itself (a clear on a live platform). That stays with the owner's run.

### Findings
- [ ] No issues found. LGTM.

## Integrated Review
**Status**: complete
**When**: 2026-12-02 10:52 -05:00
**By**: Claude Code Agent (claude-opus-5-5)
**Dispatch**: resumed (agent ad4832cdad7f2b7fa, resume 2 of 3)
**Reviews-read**: none

**PR**: #250 at `0f1593f`
**Sources**: 4 (Local Review @ `0f1593f` (track-clear fix, approved, 0 findings; Codex on the fix diff found nothing); Local Review @ `3ef8d5c` (Codex cold read of the whole diff, changes-requested, 2 must-fix, both since closed in their fix entry); Local Review @ `3ef8d5c` (the comment fix, approved, 0 findings); CI rollup @ `0f1593f`. No PR reviews, inline comments or conversation comments; no Copilot review requested.)
**Cross-source confirmations**: 0
**CI**: pending

fetch_pr_reviews.sh at `0f1593f`: 0 reviews, 0 conversation comments, one check run, `build-and-test`, still running (no conclusion). `review_progress.sh sources`: no open finding covers the head; the entries at `183703b`, `67ac9c4` and `f9fbcfd` are dropped as stale (code changed since), and every finding in them was ruled on by an earlier Integrated Review or is closed below.

Closed since the previous Integrated Review (at `f9fbcfd`), checked in the code at this head:
- The NaN palette-index test comment now states its limit (`test/test_bathymetry_render.cpp:403-406`, `e02f5b3`), with the corrected reason (2^63 cast, offset wraps to entry 0).
- F1, clear tracks leaving two located points: fixed in `110bf52`. `clearTrackHistory` keeps an older heading sample with `location` and `pos` cleared, so exactly one located point remains (`src/camp/platform_manager/track_clear.cpp:25-34`); the new `TrackClear.AnOlderHeadingSampleWithALocationLeavesOnePointToDraw` failed before the fix and passes after; the suite gave 567 tests, 0 failures, 1 skipped. The Local Review at `0f1593f` read every consumer of the history and Codex re-read the fix with no finding.

F2, a Manual quality ramp with lo = 0 accepted: valid, and deferred to rolker/camp#254, not counted as open on this pull request. #254 (open, filed by the owner's session at 2026-12-02 10:04 -05:00, before the cold read) covers it as Codex stated it, all three parts: the dialog's lo spin box allows 0 and `setQualityRamp` applies it (accepted); "draws as all grey now" (every cell worst case); "silently dropped later", the stored ramp falling back whole on the next start (the saved value replaced by the default). It also names the fix directions (the same lower limit in the dialog, or refuse the value with a message), and says it was deferred from this import by the owner. So the cold read added a severity rating (must-fix), not a new failure. For the merge question: the operator-visible path is new in this pull request. The dialog and its lo minimum of 0 are already on jazzy (`opacity_range_dialog.cpp` is not in the diff), but `GridMap::setQualityRamp`, the bathymetry renderer that draws lo = 0 as all grey, and the `readBathymetryStyle` rejection that drops it on restart are all added here. Merging ships that known behaviour until #254 is done, which the owner should confirm as its own yes or no. The dialog is shared with the raster opacity ramp, so a lower limit there needs checking against that use too.

O1 to O4 stay deferred to rolker/camp#251, #252 and #253, as ruled at `f9fbcfd`. `050600c`, `000e35f`, the `~/clear_tracks` service and a live track clear stay with the owner's run of the application.

### Findings
- [x] (must-fix, Local Review @ `3ef8d5c`, codex, F1) Clear tracks could leave two located points and draw a segment when the latest heading sample also carried a location. — `src/camp/platform_manager/track_clear.cpp:25` (fixed in `110bf52`)
- [x] (must-fix, Local Review @ `3ef8d5c`, codex, F2) A Manual quality ramp with lo = 0 is accepted by the dialog and `setQualityRamp`, draws every cell grey, and is silently replaced by the default on restart. — `src/camp_map/ros/grids/grid_map.cpp:433`, `src/camp_map/raster/opacity_range_dialog.cpp:61` (deferred: rolker/camp#254, the owner's follow-up filed before the cold read, whose text covers all three parts; the owner confirms at the merge question)
- [x] (suggestion, Local Review @ `f9fbcfd`) State the NaN palette-index test's sanitizer-only limit in its comment. — `test/test_bathymetry_render.cpp:400` (fixed in `e02f5b3`)

### False positives
- None.

## Checkpoint
**Status**: complete
**When**: 2026-12-02 11:32 -05:00
**By**: Claude Code Agent (claude-fable-5-2)
**Decided-by**: owner
**After**: merge
**Decision**: merge

Asked first at the merge checkpoint with the decision summary: the owner chose "Hands-on first", and on the lo = 0 quality ramp (the cold read's F2) asked what the divide by lo means, then said to defer it so progress is not blocked: it stays with rolker/camp#254. The demo simulator ran with one boat (bluefin), navigation on, and CAMP from this branch's build; he tried it and said: "Camp works well enough for now". The demo stopped with exit 0 when CAMP closed, no processes left. Asked then: "Merge pull request 250 into jazzy?" Owner's answer: "Merge".

State shown to him: reviews done with nothing open; CI `build-and-test` passing on `0f1593f`; local suite 66 of 66, "567 tests, 0 errors, 0 failures, 1 skipped"; known and shipped: F2 (#254); follow-ups #251 to #253 open.

Outside reviewers: Codex ran as the cold read of the whole diff (2 findings: track clear, fixed in `110bf52`; lo = 0 ramp, deferred) and on the fix diff (none). Gemini did not run on this machine.
