# Agent Guide: camp

CAMP — the **C**COM **A**utonomous **M**ission **P**lanner: a Qt (the major qt_gui_cpp uses: 5 on
Jazzy, 6 on Lyrical, Rolling and later) + ROS 2 (rclcpp) desktop GUI for planning and monitoring
autonomous marine-vehicle missions.

## Workflow

Standard worktree/PR workflow (this is a GitHub-origin repo). The default branch
is **`jazzy`**, not `main`.

CI (`.github/workflows/ci.yml`, colcon build + gtest suite) and pre-commit
(`.pre-commit-config.yaml`) are both configured — run the tests locally and
let pre-commit hooks run before pushing.

> When developed inside the `ros2_agent_workspace` (the usual case), the
> workspace's `.agent/scripts/` (field-mode detection, worktree helpers, etc.)
> apply from the workspace root — see that repo's `AGENTS.md`. They are not part
> of this standalone repo.

## Package Inventory

One ROS 2 / ament_cmake package (`camp`) that builds **one executable** and
**two shared libraries** from `CMakeLists.txt`:

| Target | Kind | Source | Role |
|--------|------|--------|------|
| `CCOMAutonomousMissionPlanner` | executable | `src/camp/` | The deployed product (mission planning + monitoring) |
| `camp_map` | shared lib | `src/camp_map/{map,map_view,raster,map_tiles,wmts,tools,background,catalog,util,vector}/` | Web-Mercator scene + layer-tree framework (ROS-free) |
| `camp_map_ros` | shared lib | `src/camp_map/ros/` | ROS overlay framework (topic discovery, grids, markers, geometry) built on `camp_map` |
| `camp_crash` | shared lib | `src/camp_crash/` | Crash diagnostics (#217): fatal-signal / `std::terminate` backtraces + per-thread alternate signal stacks. ROS-free, Qt-free — see the pitfall below |

`CCOMAutonomousMissionPlanner` links the shared libs. The strategy (ADR-0002) was
that the deployed `camp` **adopts** the shared map framework rather than one app
replacing the other. That migration (#59) is now complete: the `camp2` sandbox
executable — once a dev/test harness for the framework in isolation — has been
**retired**, and its map framework lives in `src/camp_map/` as the `camp_map` /
`camp_map_ros` libraries that `CCOMAutonomousMissionPlanner` consumes. The
`QAbstractItemModelTester` check the sandbox once ran at runtime now lives in CI
as the `test_map_model` gtest.

## Repository Layout

```
src/camp/        deployed app (CCOMAutonomousMissionPlanner): mission model,
                 overlays, ROS link, details/manager widgets
src/camp_map/    the shared map framework (camp_map / camp_map_ros libraries)
src/camp_crash/  crash diagnostics (camp_crash library) — no ROS, no Qt
docs/decisions/  ADRs — read these before touching the scene/layer/depth model
test/            gtest suites (run via colcon test)
workspace/       sample data, incl. the 13283 KAP test charts
.agents/         this guide
```

## Architecture Overview

**Two models, one scene (ADR-0002):**

- **Scene coordinates are global Web-Mercator (EPSG:3857)**, owned by
  `camp::map::Map`, independent of any loaded chart. Overlays position via
  `web_mercator::geoToMap()` through the single `GeoGraphicsItem::geoToPixel(point)`
  shim (the old per-chart-pixel-space scene is gone).
- **Mission model** — `AutonomousVehicleProject` (a `QAbstractItemModel`) holds
  the editable mission tree (waypoints, tracklines, survey/search patterns,
  areas). Shown in the Mission tab.
- **Layer model** — `camp::map::Map` (a second `QAbstractItemModel`) holds the
  display layer tree (charts, OSM/WMTS tiles, ROS grids/markers, AIS, collision
  zones). Shown in the Layers tab with per-layer visibility checkboxes.

**Charts are layers, not a foundation (ADR-0003):** a loaded chart is a stacked,
Map-owned `camp::raster::RasterLayer` (GDAL-warped to EPSG:3857) plus a
`DepthRaster` depth provider. They persist as **app state in QSettings**
(`backgrounds/files`), independent of any mission file — not as mission-tree
nodes. (`BackgroundRaster` was the old single-foundation chart object; it has
been retired.)

**Browse vs. compose for GGGS stores (ADR-0005):** a GGGS tile *store* is
**browsed** through the generic catalog browser (`src/camp_map/catalog/` — a
ROS-free `CatalogModel`/`CatalogSource`/`CatalogBrowser` seam, shown as the
"Stores" tab beside the Layers tab), not mounted into the Layers tree. Selecting
a tile-set spawns an independent **flat top-level `GggsTileLayer`** the operator
composes in the Layers tree (visibility/opacity/draw-order are free). Selected
layers persist under `QSettings GggsTileLayers/dirs` (the dirs to recreate;
per-layer visibility/opacity persist via the layer's own settings).
**Two orthogonal persistence records** (ADR-0005 §5): the *browsed store root(s)*
also persist, under the generic `QSettings CatalogBrowser/seeds` key
(`sourceId<TAB>root` entries), so the Stores tab repopulates its **browse tree**
on launch (`CatalogBrowser::restoreSeeds()`, run after `addSource`, skip-missing
on a vanished root; a "Remove from browser" context action de-persists a
mis-picked root). This seed persistence rebuilds the tree **only** — it spawns no
layers and does not resurrect the retired nested store node; it is independent of
the `GggsTileLayers/dirs` flat-layer (display) persistence above. This
**replaced** camp#90's nested `GggsStoreLayer` (store folders straight into the
tree, persisted as store *roots*), which is retired. `GggsStoreSource` is the
first and only `CatalogSource`; the seam is reusable for future layer-manager
items (cf. topic discovery #44/#68/#69). The retired store node also carried a
`QFileSystemWatcher` (camp#102 live tile pickup); a flat layer instead exposes a
**manual "Rescan" context-menu action** (right-click → Rescan re-enumerates the
tile-set directory for newly-landed tiles). Live auto-pickup (a per-layer
watcher) is a follow-up.

**Two vector-file entry points, and they are not interchangeable (camp#22):**
a file like a GeoJSON, shapefile, GeoPackage or KML can be brought in two ways,
and picking the wrong one is the easy mistake because the names look alike.
`VectorDataset` (`src/camp/vector/`, File > Open Geometry) imports it as
**editable mission-tree nodes** — Group/Point/LineString/Polygon `MissionItem`s
the operator can move, rename and send to the robot — persisted in the mission
project file. `camp::vector::VectorLayer` (`src/camp_map/vector/`, File > Open
Vector Layer) **displays** it read-only as an ordinary Layers-tab layer with
attribute-driven styling (colour-by-field through `marine_colormap`,
size-by-field on point markers) and **hover-to-inspect** — an in-scene label that
appears the instant the cursor reaches a feature, matching CAMP's house
convention (`Platform` and `AISContact` show their label on hover,
`GeoGraphicsMissionItem` brightens on hover; nothing in CAMP inspects on click).
The mechanism is `GeoGraphicsItem`'s, replicated rather than inherited: a child
`QGraphicsSimpleTextItem` with the same flag/font/brush/pen, filled in
`hoverEnterEvent()` and emptied in `hoverLeaveEvent()`, because `camp_map` cannot
depend on `GeoGraphicsItem` in the `camp` executable. A Qt tooltip was tried first
and rejected in the 2026-09-15 GUI test — it waits out Qt's delay, and nothing
else in CAMP does. It is not a persistent panel. A `VectorFeatureItem` **and every child it puts in
the scene** accept **no mouse button at all**
(`setAcceptedMouseButtons(Qt::NoButton)` on the item AND on the hover label), so
every press over a feature falls through to the view — which is what keeps the pan
gesture and ProjectView's add-* placement clicks working over a vector layer, and
what makes camp#225 fixed by construction. The label is why this is stated for the
SUBTREE: it is drawn on top of the feature under the cursor and kept Qt's default
(which accepts the left button) until it was given the same call. Do not give the
item — or any child of it — a mouse handler without re-reading ADR-0016 D5.

The layer persists as **app state** under `QSettings vectorLayers/files` like the
chart list (ADR-0003 §4), not in the mission file. Both read the file through
`camp::vector::parseVectorLayers` (`src/camp_map/vector/vector_parse.cpp`),
which lives in **camp_map** so both the library layer and the executable's
importer can call it — a library cannot call into the executable that links it
(the libcamp_crash rule below).

**`ProjectView` cursors (camp#22 / ADR-0016 D16):** each add-\* mode sets
`Qt::CrossCursor` **on the view**; pan mode sets `Qt::ArrowCursor` **on the
viewport**, after `setDragMode(ScrollHandDrag)` and again after
`QGraphicsView::mouseReleaseEvent()` returns from a **left-button** release (the
only button `ScrollHandDrag` pans with) — Qt installs its own
`Qt::OpenHandCursor` at both points, and the open hand has no visible hotspot, so
anything aimed at with it (a hover label, a mission item) is aimed at blind. The
closed hand during an actual drag is left alone. The view-vs-viewport split is
load-bearing: leaving pan mode calls `setDragMode(NoDrag)`, and Qt unsets the
viewport's own cursor there, which is what lets the add-\* modes' view cursor
propagate again.

The design decisions and the persisted schema are
[`docs/decisions/0016-read-only-vector-file-layer.md`](../docs/decisions/0016-read-only-vector-file-layer.md).
Four of them bite when editing this code: **`persistVectorLayers()` is the single
writer** of `vectorLayers/files` (the layer never writes it); **removal is
observed through `Layer::onRemovedFromMap()`, never the Map model's
`rowsAboutToBeRemoved`**, because `Map::setMapItemParent()` implements a
drag-REORDER as remove+insert and the model signal cannot tell the two apart; and
**feature-item construction is capped** (`VectorLayer::kMaxFeatureItems`) because
it runs on the GUI thread, with the shortfall reported in the Layers-tab status
(including when the capped features were all unplaceable, so the layer shows
nothing); and **the unavailable-at-startup list is purged by canonical-equivalent
identity** (`camp::vector::withoutVectorLayerFile()`), never by exact string — an
entry whose path did not resolve when it was written keeps its RAW spelling (a
dangling symlink), so once the target appears the path in hand is the resolved
one and an exact-match removal would write the entry back on every launch.

**Live coverage opacity mode (camp#239, ADR-0017):** `SonarLiveCacheLayer` can colour
by one band (depth) and set each cell's opacity from another (`uncertainty`). Opacity is
computed in the shared fragment shader from a second R32F texture, **never baked into
the LUT** (ADR-0008); the CPU reference is `raster/opacity_ramp.h`, which the shader
mirrors and `test_opacity_ramp` / `test_raster_gl_renderer` pin. Default ramp = IHO S-44
Order 1a (`a=0.5`, `b=0.013`) per cell depth, transparent at 3x. Persisted under
`MapItem/live:<namespace>`: `opacity_mode` (default off), `opacity_band`,
`opacity_ramp_kind`, `opacity_a`, `opacity_b`, `opacity_multiple`, `opacity_lo`,
`opacity_hi`. Pitfall: `SonarLiveCacheLayer::Entry` is brace-initialised positionally, so
new members must be declared after the existing ones, and every place that frees
`texture` must also free `alpha_texture`.

**Overlays** (mission items, AIS contacts, collision zones, platform/ship-track,
nav_source) parent to the Map's persistent scene-origin anchor (`Map::rootItem()`,
via `AutonomousVehicleProject::originAnchor()`) or to a dedicated Map `Layer`, so
they render with or without a chart loaded (OSM/WMTS-only operation).

**ROS link:** `ROSLink` spins an rclcpp node on a `QThread` (`camp_ros::NodeThread`)
and re-emits node lifecycle as Qt signals. Manager objects (AIS, collision,
platform) derive from `camp_ros::ROSWidget`/`ROSObject` (= `ROSClient<QWidget|QObject>`)
to get `node_`/`transform_buffer_` + an `onNodeUpdated()` hook.

## Key Files to Read First

- `docs/decisions/0002-*.md`, `docs/decisions/0003-*.md` — the scene/layer/depth
  architecture. **Read before changing anything in the map system.**
- `docs/decisions/0016-*.md` — the read-only vector-file layer family (the first
  non-raster layer) and its persisted schema.
- `src/camp/autonomousvehicleproject.{h,cpp}` — the mission model + chart
  load/persistence/depth.
- `src/camp_map/map/map.{h,cpp}` + `map/layer.{h,cpp}` — the layer model,
  including the draw-class stacking (`DrawClass`, `Map::placeInDrawClass`).
- `src/camp/geographicsitem.{h,cpp}` — `geoToPixel` / `metresPerPixel` (the
  scene shim every overlay uses).
- `src/camp/roslink.{cpp,h}` + `src/camp/ros/ros_client.h` — ROS node lifecycle.

## Build & Test

```bash
# From the layer workspace directory (e.g., layers/main/ui_ws/)
colcon build --symlink-install --packages-select camp
# Testing requires setup.bash sourced in the same shell
colcon test --packages-select camp && colcon test-result --verbose
```

The gtest suites live in `test/` (incl. `test_map_model` — `QAbstractItemModelTester`
coverage of the Map model's insert/remove/reorder paths).

## Cross-Layer Dependencies

- Depends on `marine_interfaces`, `marine_ais_msgs`, `nav2_msgs`, `grid_map_msgs`
  for the overlay subscriptions.
- `camp_map` is ROS-free by design — the ROS node is attached to the Map's
  `ToolsManager` by the app layer, not the map core. Keep it that way.

## Common Pitfalls

- **`--hide-left-panel` is the executable's only option, and it is not
  remembered.** It collapses `mainSplitter`'s first pane (the whole left column:
  logo, ROS link, platforms, mission and layer trees) for that run, through
  `camp::collapseFirstPane()` (`src/camp/left_panel.h`), applied in `main()`
  before `show()`; `camp_launch.py` exposes it as `hide_left_panel:=true` and
  the `marine_simulation` demo passes it. It stays unremembered only because
  CAMP persists no splitter state (`QMainWindow::saveState()` covers toolbars
  and docks, not splitters). Persisting `mainSplitter` would make the option
  stick on the next start; `check_hide_left_panel` fails on any
  `mainSplitter->saveState()`/`sizes()` read in `mainwindow.cpp`, and
  `test_left_panel` pins that `saveState()` is byte-identical across a collapse.
  An unknown `--option` is refused with exit 2, not opened as a background; the
  check runs before `MainWindow` is constructed, so the refusal never starts (and
  then tears down) `ROSLink`'s node thread.

- **Map view restore and resize (camp#90, camp#242):** `MainWindow` restores
  `MainWindow/mapScale` and `MainWindow/mapCenter` on a `QTimer::singleShot(0)`
  after `restoreGeometry()`, at the window's pre-maximize size. `ProjectView`
  therefore sets `QGraphicsView::AnchorViewCenter` as its resize anchor
  (`camp::keepCenterOnResize()` in `src/camp/view_resize_anchor.h`), so the later
  window-manager maximize, an edge drag or a dock panel appearing keeps the
  centre; with Qt's default `NoAnchor` the top-left point stays fixed and the
  restored centre moved by half the size change (~1.7 km observed). Don't remove
  it; `test_view_resize_anchor` and `check_project_view_resize_anchor` guard it.
- **A platform's planned path is cleared by CAMP, not by its publisher.**
  `<ns>/received_global_plan` is only ever replaced, so `Platform` asks a
  `PathClearMonitor` (`src/camp/platform_manager/path_clear_monitor.{h,cpp}`,
  GUI thread) wrapping the pure `camp::PathClearPolicy` (`path_clear_policy.h`,
  rules documented there, pinned by `test_path_clear_policy` /
  `test_path_clear_monitor`). Inputs are signals CAMP already had, no new
  subscriptions: `HelmManager::pilotingModeUpdated` (the heartbeat's
  `piloting_mode`, emitted on the ROS thread, so connect it queued) and
  `RunningTasksView::tasksUpdated` (`marine/status/mission_tasks`). It clears
  on autonomous -> standby/manual, at once on navigation end (empty current
  task or task list), after a grace on a task change with no new path, and on
  a 30 s heartbeat silence. Tunables, seconds, QSettings group `Platform`:
  `pathTaskChangeGraceSeconds` (5), `pathStaleHeartbeatSeconds` (30, 0 = off),
  `pathMaxAgeSeconds` (0 = off; keep it off by default, a single survey line
  is published once and stays valid for its whole run). Never clear a path on
  a heartbeat that merely repeats the mode, and never re-arm the grace on
  repeated feedback (feedback streams many times a second).
- **Platform tracks are cleared on request only: `~/clear_tracks`.** Each
  `NavSource` keeps two hours of track (`Platform` calls
  `setHistoryDuration(7200)`). `PlatformManager` offers `std_srvs/Trigger`
  `~/clear_tracks` — `/camp/clear_tracks` as `camp_launch.py` and the
  `marine_simulation` demo start CAMP (node `camp`, root namespace) — and the
  **Settings > Clear tracks** menu action does the same. Both clear every
  platform's nav sources through the pure `camp::clearTrackHistory`
  (`src/camp/platform_manager/track_clear.{h,cpp}`, pinned by
  `test_track_clear`), which keeps the latest valid location and the latest
  heading so the platform's icon stays drawn. The response message counts what
  went (`cleared N track points from S nav sources on P platforms`, also
  logged). The service callback runs on the executor thread and defers its
  response: the clear is queued to the GUI thread, which sends the response,
  so the executor never blocks on the GUI. Nothing clears tracks
  automatically (a position jump does not); the sim demo calls the service on
  its whole-demo reset.
- **QSettings store name:** the deployed app must call
  `setOrganizationName("UNH-CCOMJHC")` / `setApplicationName("CCOMAutonomousMissionPlanner")`
  in `main.cpp` — otherwise it persists to "Unknown Organization" and splits its
  state across stores. These names must stay stable across releases so the
  persisted chart list / layer settings survive upgrades.
- **Where to find a crash backtrace (#217):** CAMP installs its own handlers for
  fatal signals (`SIGSEGV`/`SIGABRT`/`SIGBUS`/`SIGFPE`/`SIGILL`) and for
  `std::terminate` (uncaught exception, and the "pure virtual method called"
  case). Each writes a backtrace to **stderr** — so it lands in the `ros2 launch`
  session log right next to the `process has died [pid N, exit code -11]` line —
  **and** to a file at **`<base ROS log dir>/camp_crash_<pid>.log`**, i.e.
  `~/.ros/log/camp_crash_<pid>.log` by default. Note this is the *base* log
  directory, **not** the per-run `~/.ros/log/<timestamp>/` subdirectory: files
  land flat and accumulate across runs, and the **`<pid>` is how you correlate a
  crash file to the launch log's "process has died [pid N]" line**. The symbol
  names are **mangled** — pipe the file through `c++filt` to read it.
  **One class is only partly covered:** a *stack-overflow* SIGSEGV needs a
  per-thread alternate signal stack (`sigaltstack(2)` is per-thread and is not
  inherited across `pthread_create` or `QThread`). CAMP installs one on every
  thread its own sources start: the main thread, the ROS node thread (where
  `MultiThreadedExecutor::spin()` also runs one worker inline),
  `camp::ros::GraphThread`, and each `QtConcurrent` worker entry point — the
  GDAL/raster/tile work. It does **not** on rclcpp's *spawned* executor workers
  or the `tf2_ros::TransformListener` thread, which offer no entry hook to hang
  one on. So an unbounded recursion inside a subscription callback **may** die
  silently with no file and no stderr, depending on which worker picks the
  callback up. Every other crash class on all of those threads *is* reported: the
  handlers are process-wide.
- **`libcamp_crash` is ROS-free and Qt-free on purpose (#217):** the handler is
  its own shared library rather than part of the executable *only* so that the
  worker threads in `camp_map` / `camp_map_ros` can call
  `camp_crash::install_thread_alt_stack()` — code in a library cannot call into
  the executable that links it. Because `camp_map` links it, anything
  `libcamp_crash` depends on becomes a `camp_map` dependency, and `camp_map` is
  ROS-free by design (ADR-0002). So the one piece of #217 that needs rclcpp —
  resolving the ROS logging directory — lives in `src/camp/crash_log_path.cpp`,
  in the executable. Three CTest guards hold this together, and none of them is
  optional decoration: `check_crash_lib_deps` (the .so's `DT_NEEDED` list),
  `check_worker_alt_stacks` (every `QtConcurrent::run()` / `::run()` entry point
  calls `install_thread_alt_stack()`), and `check_camp_exports`
  (`ENABLE_EXPORTS`, without which every backtrace degrades to bare addresses).
  **If you add a `QtConcurrent::run()` call, its worker's first statement is
  `camp_crash::install_thread_alt_stack();`** — the guard will tell you, but the
  cost of finding out in the field is a crash that is never reported. Each
  thread's 64 KB stack is released at thread exit (`sigaltstack(SS_DISABLE)`
  *first*, then free — never the other way round), which matters because
  `QThreadPool` expires an idle worker after 30 s and builds a new one for the
  next task.
- **Crash reports, cores, and apport (#217):** **No crash report is filed**,
  ever: CAMP is a colcon-built (unpackaged) binary, and
  apport's `likely_packaged()` branch discards the report for those. A **core
  file** is a separate question — apport still runs its core-dump callback, so a
  core is written whenever the crashing process's core ulimit is non-zero.
  Measured on the dev workstation `deadpool` (2026-08-26): `ulimit -c` is
  `unlimited` and cores land in `/var/lib/apport/coredump/`. **Check `ulimit -c`
  on the host you are on** — it has not been measured on the operator station —
  but note that even where a core exists it needs matching debug symbols and a
  gdb session, while the launch log still shows only `process has died [pid N,
  exit code -11]`. Which is why these handlers exist.
- **Shutdown ordering:** `executor.spin()` only returns once `rclcpp::shutdown()`
  is called. Anything that `quit()`/`wait()`s the spin `QThread` (e.g.
  `~ROSLink`) must call `rclcpp::shutdown()` first or it deadlocks on
  window-close. Wire `NodeThread::shuttingDown → QApplication::quit` so Ctrl-C
  exits cleanly too.
- **Double-parented overlays:** items like `AISContact` carry both a QObject
  parent (their manager) and a QGraphicsItem parent (a Map `Layer`). This is the
  standard Qt pattern — each base destructor deregisters from the other — but be
  aware their manager's `std::map<…,*>` can hold dangling pointers after the
  graphics tree is torn down; don't dereference those maps in manager destructors.
- **Non-removable layers:** system overlay containers whose owner keeps a raw
  pointer (AIS, Collision Monitor) call `Layer::setRemovable(false)` so the
  Layers-tab Remove action can't delete them out from under the owner.
- **No back-compat for old project files:** ADR-0003 dropped the old on-disk
  `BackgroundRaster` chart format; legacy `.json` chart nodes are ignored on load.
  Likewise ADR-0005 reset GGGS store persistence: the old `GggsStores/roots` key
  is ignored and cleared once on startup (not migrated) — stores re-added through
  the Stores tab persist as flat `GggsTileLayers/dirs`.
- **CI + pre-commit are configured** — GitHub Actions runs the colcon build +
  gtest suite on PRs; pre-commit hooks guard formatting/config hygiene.
- **There is no "datum service", and #288 is not one.** Vertical-datum
  resolution lives in the ROS-free `marine_vertical_datum` library in `core_ws`
  (`datum_config.hpp` → `resolve_datum()` returning a `DatumResult` with
  `chart_datum_z`; `vdatum_query.hpp` → `make_vdatum_query()`). uma-ADR-0010 **D6**
  specifies it as a *library*, not a service, and names CAMP as an intended
  consumer ("CAMP (display-time chart-datum readouts, operator-side)"); the issue
  that did propose a service, `mru_transform#7`, is closed and D6 records it as
  subsumed. `ros2_agent_workspace#288` is about *where the grids live on disk*
  (`world/`), not who resolves a datum. Older comments and the issue-180 work-plan
  files say "until the datum service (#288)" — that shorthand is wrong on both
  counts and has twice led agents to propose building a `chart_datum_service`.
  When CAMP needs chart datum, it **links the library** (camp#181).

## Instructions for Use

Read this guide and the relevant ADRs before modifying the scene, layer, depth,
or ROS-link subsystems. Verify any documentation claim against the source before
relying on it.

### Discovered ROS layers (field 2026-10-21)

- **ROS layers CAMP discovers start visible unless `RosLayers/default_visible` is false** (`camp_map/ros/layer.cpp`): the managers make a layer of every GridMap/OccupancyGrid/marker topic and every `coverage_catalog`, and `map::Layer::readSettings` reads `visible`/`opacity` under `MapItem/<itemID>` (`CAMP/Layers/` + the topic for a grid; QSettings collapses the doubled slash to `CAMP\Layers\<path>` in the INI). A seeded settings file (the marine_simulation demo) sets the default false and names the one layer to show. A hidden `GridMap`/`OccupancyGrid` holds no subscription (`subscribe()`/`unsubscribe()` on `ItemVisibleHasChanged`); `GridMap` also honours `range_mode`/`range_min`/`range_max` (the live layer's keys) so a seeded colour scale does not drift with each message's extents. `test_grid_layer_visibility` (offscreen, a real rclcpp node adopted by `ros::Node`; its harness must stop the `GraphThread` the wrapper does not own) and `test_grid_map_range` pin it.
- **A `GridMap` layer can render as bathymetry** (`camp_map/ros/grids/bathymetry_render.h`, `render_mode=bathymetry` in its `MapItem` group; context menu "Render as bathymetry"): ONE composite from the message's `elevation` and `uncertainty` layers instead of one image per layer, colour over the pinned range, quality as a grey-out then an alpha fade against the survey standard (`q = uncertainty / sqrt(a^2 + (b*depth)^2)`, `depth = water_surface - elevation`; the same `OpacityRamp` + dialog as the live layer, its "transparent" point is where the fade ends), hill shade under it. Pure functions, pinned by `test_bathymetry_render` (50 ms for 1e6 cells unoptimised). The per-layer child `GridLayer`s a mode switch no longer produces are removed on the next render (`Layer::removeFromMap()`, through the Map model, never a raw `delete`, which would leave Layers-tree rows pointing at freed items), or the old pixmaps would stay under the composite. A message the composite cannot be made from (no colour layer, a start index or layer matrix size that does not match the grid size, which `fromMessage` does not check, an image that cannot be allocated) is not silently dropped: `renderToData` returns no layers with `GridMapData::problem` set, so `updateGrid` removes the old picture and puts the reason in the layer status. A moved grid (non-default circular-buffer start index, which `GridMapRosConverter::fromMessage` keeps) is unwrapped before the composite reads the raw storage. Design: `docs/bathymetry_render_design.md`.
- **Top-level layers stack by draw class, not by discovery order** (field 2026-10-23; `map/layer.h` `DrawClass`, `Map::placeInDrawClass()` in `map/map.cpp`): `Background < Raster < Vector`. A new top-level layer goes to the TOP of its own class — newest on top within a class, never over a higher class — so a GridMap discovered after a MarkerArray no longer buries it (the Ocean Discovery Day depth contour under the CUBE grid). Classes: `MapTiles` and `RasterLayer` (charts, Background Manager > Open raster) are Background; `GridMap`, `OccupancyGrid`, `SonarLiveCacheLayer` (live coverage) and `GggsTileLayer` are Raster; everything else — `Markers`, `Polygon`, `VectorLayer`, the plain AIS / Collision Monitor / Boat Footprint layers, and any non-Layer child — is Vector, the default. A new raster-like layer type must call `setDrawClass(map::DrawClass::Raster)` (or Background) in its constructor: the `MapItem` constructor has already inserted the layer on top by then, and a virtual cannot be asked from a base constructor, so the setter re-places it as a model row move (`beginMoveRows`, so `rowsAboutToBeRemoved` owners do not see a removal). Placement runs only on insertion; a Layers-tab drag goes through `Map::setMapItemParent()` with an explicit row and is never undone — a later insertion moves only the new layer. After a drag has mixed the classes, a new layer goes directly under the lowest higher-class layer that sits above every lower-class one, else under the lowest higher-class layer anywhere (so a basemap overlay dragged to the top does not lift new rasters over the vectors). This orders siblings inside the `LayerList` (all z 0) only: platforms and their nav-source tracks (z 6), mission items (z 3) and the measuring tool (z 10) parent to the Map root (`originAnchor()`), outside the `LayerList` (z 0), and stay above every layer as before; AIS contacts and collision zones live inside their Vector layers. `test_layer_draw_class` pins it, including the demo end to end through topic discovery.
