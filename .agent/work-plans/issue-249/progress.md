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
