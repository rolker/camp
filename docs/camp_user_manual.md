# CAMP User Manual *(draft)*

> ⚠️ **Draft — corrections welcome.** This is a first draft from the 2026 field
> setup; some details (menus, buttons, commands) may be wrong, incomplete, or out
> of date. If you hit something incorrect, unclear, or missing, **open an issue** in
> `camp` (label `documentation`) describing what you saw. Operator corrections are
> how this becomes trustworthy.

A guide for **operators** running CAMP: how to start it, connect to a boat, read the
display, plan a survey, and send/control missions.

> **What CAMP is.** CAMP is the **CCOM Autonomous Mission Planner** (the deployed
> `CCOMAutonomousMissionPlanner` binary). It is the **map and mission-planning
> interface** at the operator station — you lay out survey lines on a chart, send
> them to the boat, watch the boat's position and status, and issue overrides.
>
> **What CAMP is not.** CAMP is not a camera/sonar viewer and not the autonomy
> stack itself. The **camera/segmentation imagery** and the diagnostic
> **annunciators** are *separate windows* at the operator station — they are
> covered in the boat's operator manual (*The operator station displays*), not
> here. For *how the autonomy stack works*, see the **marine-autonomy framework
> guide** (`unh_marine_autonomy`, `docs/how_the_stack_works.md`).

---

## 1. Starting & connecting

Start CAMP from the operator station:

```
ros2 launch camp camp_launch.py
```

- CAMP starts with its **OpenStreetMap backdrop**; no chart is loaded for you.
  Open one with *Open Background* from the map context menu. Charts are app
  state — CAMP remembers what you opened and restores it next start, and
  removing a chart layer makes that stick too.
- CAMP also remembers the map zoom and centre and restores them next start. The
  map keeps its centre when the window is resized (maximized, dragged larger or
  smaller, or a side panel shown or hidden).
- To start with the **left panel closed** (the logo, ROS link, platform tabs and the
  mission and layer trees), add `hide_left_panel:=true` to the launch command
  (the executable's option is `--hide-left-panel`). The map then takes the whole
  window. This applies to that run only: drag the panel's edge to open it again,
  and the next start opens it as usual.
- `--hide-left-panel` is the executable's only option. If CAMP is started with any
  other argument beginning with `--` (a typo, say), it prints `unknown option` and
  exits at once, without opening a window.
- CAMP is typically started as part of the operator launcher (see the boat's
  operator manual, *Starting the stack*), so you don't usually run it by hand.

### Connecting to the boat ("why isn't the boat showing up?")

The boat **advertises itself** to the operator station. When CAMP hears a platform
on the `/marine/platforms` topic, it **automatically creates a tab for that boat**
(and draws it on the map). You don't connect manually.

So if **the boat doesn't appear**, nothing is reaching CAMP on `/marine/platforms`.
Check, in order:

1. The **comms link** to the boat is up (see the boat's operator manual, *Comms & range*).
2. The **boat's stack is actually running** (it publishes the platform).

When the link and boat are healthy, the boat's tab appears on its own.

---

## 2. Reading the display

CAMP is a **chart (map) view** with overlays, plus a **per-boat tab** on the side
for that boat's status and controls.

![The CAMP window during a survey: the platform tab (left) with the mission tree and
item details; the heartbeat/status panel is **yellow here — the color change flags a
transient heartbeat/comms warning** to the operator. On the chart (right): the
planned survey-pattern tracklines, the **pier as a charted obstacle** (magenta on the
navigation costmap), a **camera-derived obstacle** marked between the pier and the
survey area, depth soundings, and the distance/cross-track readout.](images/camp_window_2026-06-02.png)

### The map

- The center/right is the **chart view** — the nautical chart (13283) with the boat
  drawn on it. The boat shows as a ship outline / track with its **speed over ground
  (SOG)**, and its currently followed path is drawn as it runs a mission.
- The boat's outline is filled with its colour at half strength, with a black band
  just inside the coloured edge, so it stands out on any chart or grid.
- CAMP **removes the drawn path** once it no longer applies: when the boat leaves
  autonomous mode (standby, manual), when the mission's navigation ends, when the
  navigation task finishes or changes and no new path arrives within 5 s, or when
  nothing (no heartbeat, no path) has been heard from the boat for 30 s. That 30 s
  check starts only once CAMP has heard a heartbeat from the boat: a path from a
  boat that has never sent one is not cleared by it. The times
  can be changed in CAMP's settings file (group `Platform`:
  `pathTaskChangeGraceSeconds`, `pathStaleHeartbeatSeconds`, and
  `pathMaxAgeSeconds`, off by default).
- **Tracks** are kept for two hours. **Settings > Clear tracks** wipes every boat's
  track at once; each boat keeps its latest position and heading, so it stays on
  the map. Nothing clears tracks automatically. The same is available as a ROS
  service, for a script or a demo reset:
  `ros2 service call /camp/clear_tracks std_srvs/srv/Trigger` (the reply says how
  many track points were removed).

### The boat's tab (status)

Each boat gets a tab containing:

- **Heartbeat panel** — the boat sends a **heartbeat**; this panel shows
  **"Last HB"** and **latency**, and is colored **green / yellow / red** by how long
  since the last heartbeat. Green = healthy link and the command is being applied;
  yellow/red warn of a growing gap (a comms hiccup) — the screenshot above catches
  the panel in its **yellow** warning state. (Thresholds are adjustable via the
  panel's config button.)
- **Mission status** — key/value fields from the boat's mission manager (what task
  it's on, etc.).
- The **Standby / Autonomous** control buttons (see [§5](#5-sending--controlling-missions)).

### Map overlays (optional, via the toolbar managers)

- **Grids / costmaps** — the *Grid Manager* auto-discovers occupancy-grid / grid-map
  topics and draws them (e.g. the navigation costmap). Note: a costmap may read empty
  until a second subscriber attaches — a known lazy-publish quirk, not a CAMP fault.
  - **A hidden grid is not received.** Unchecking a grid layer stops CAMP receiving
    that topic. When you check it again it first shows the picture it had when you
    hid it, **out of date and with nothing on the map saying so**, until the
    publisher sends again: at once for a grid that is published once and kept
    (latched), at the next update for a live one. A publisher that does neither
    leaves the old picture up until it next publishes.
  - Right-click a **grid map** layer for its *Colormap* and these entries:
    - *Colour range follows the data* — checked when the colours stretch over each
      message's own lowest-to-highest values. A settings file can pin a fixed range
      instead (so the colours keep their meaning as new depths come in); the entry
      is then unchecked, and choosing it releases the pin.
    - *Render as bathymetry (quality as grey, hill shade)* — draws one picture from
      the grid's `elevation` and `uncertainty` instead of one per layer: colour by
      depth, and the uncertainty judged against the survey standard. A cell to
      standard is full colour; up to twice the allowed uncertainty it fades to grey,
      and beyond that it fades toward a quarter opacity. A cell with no uncertainty
      is drawn grey at a quarter opacity; a cell with no depth is not drawn. A grid
      with no `elevation` layer cannot be drawn this way: its picture is taken off the
      map and the layer's status in the layer list reads *nothing drawn: no elevation
      layer for bathymetry* until a message that has one arrives, or until you
      uncheck *Render as bathymetry*.
    - *Quality ramp (survey standard)…* — the standard (by default IHO S-44 Order
      1a), or manual thresholds in metres, as for live coverage; its "transparent"
      point is where the fade ends.
    - *Hill shading* — shades slopes facing away from the light (on by default), so
      the surface reads as a surface.
    The last two are greyed out unless *Render as bathymetry* is checked. The choices
    are remembered per layer across restarts.
- **Stacking.** Layers are stacked by kind, whatever order they are found in: base
  maps and charts at the bottom, data grids (grids, live coverage) above them, and
  markers, polygons and AIS on top; within a kind the newest is on top. An order you
  set by dragging in the layer list is kept.
- **Which discovered layers start shown.** Layers CAMP discovers start shown. A
  settings file can set `RosLayers/default_visible` to `false` so they start
  hidden, except those it names (the simulation demo shows a single grid this
  way). Once you show or hide a layer, CAMP remembers that for the layer.
- **Collision Monitor** — draws the boat's reflex/collision-zone (slowdown / stop)
  polygons on the map. *(These are now published by the CA safety gate
  (`unh_marine_navigation#64`) that replaced the nav2 Collision Monitor; the overlay
  and topic name are unchanged.)*
- **Markers** and **AIS** — generic marker overlays and AIS contacts.
- **Live sonar coverage** — right-click a *Live Coverage* layer for its colormap, band
  and range controls. *Show uncertainty as opacity* (off by default) keeps the depth
  colour but fades each cell by how uncertain it is, so freshly pinged cells appear
  faintly and firm up as repeat passes lower the uncertainty. *Opacity range…* chooses
  the thresholds: by default a cell is fully opaque at the IHO S-44 Order 1a allowed
  uncertainty for its depth and fully transparent at three times that (adjustable, or
  pin manual values in metres). The uncertainty is the CUBE 95 % (1.96 sigma) figure.
  The standard ramp needs the *depth* band as the colour band (it reads each cell's depth
  from it); with another colour band use manual thresholds. The layer's status line says
  when the mode cannot apply or when some tiles lack an uncertainty band.
  The choice is remembered per layer across restarts. The menu entry is greyed out
  (with the reason) until a tile with an `uncertainty` band has arrived and the
  colour band is not the uncertainty band itself.

> **Not in CAMP:** camera/sonar/segmentation imagery and the annunciators — those
> are separate operator-station windows, covered in the boat's operator manual.

---

## 3. Planning a survey

Add mission items to the map using the **Add tools** (toolbar / menu actions), then
adjust their parameters. You can also **right-click the map** or **right-click the
mission tree** to add items.

Available item types include **Waypoint**, **Trackline**, **Survey Pattern**,
**Survey Area**, **Search Pattern**, and **Orbit**.

### Laying out survey lines (Survey Pattern)

Choose **Survey Pattern**, then click on the map to place it. A Survey Pattern has
these parameters (in its detail panel):

- **Line length**
- **Total Width**
- **Line spacing**
- **First line heading**
- **Alignment** — start / center / finish
- **Start Point** / **Opposite Point**

This generates the parallel survey lines (tracklines) for the area.

### Per-item parameters

Select any item to edit, in the details panel / top fields:

- **Speed (Knots)** and **Throttle (%)**
- **Priority**
- Task data

> The full mission JSON format (item types and their fields — SurveyPattern,
> TrackLine, Waypoint, etc.) is documented in the repository
> [README](../README.md#json-base-format-for-sending-missions-to-a-robot-and-saving-a-project-to-file).

---

## 4. Sending a mission

1. Select the mission item (or group) you want to run.
2. Click **Execute** (in the item's detail panel).

**Execute sends the plan as a `replace_task`** — this is the working path for
sending *and* for modifying the plan mid-run (it replaces the current task with what
you executed).

Other mission actions (right-click the mission tree → **Mission** submenu, or the
control buttons):

| Action | What it does |
|--------|--------------|
| **Execute** | Send the selected plan (replaces the running task). The normal "go" button. |
| **Append** / **Prepend** | Add the plan after / before the current task. |
| **Clear** | Clear all tasks. |
| **Restart** | Restart the current mission. |
| **Next** | Advance to the next mission item. |
| **Cancel Override** | Cancel an active Hover/Goto/Idle override and resume the mission. |

> **Heads-up — the "Update" menu item is a no-op right now.** CAMP has a Mission →
> **Update** action that sends `update_task`, but the boat does not currently handle
> it end-to-end (deferred to the behavior-tree redesign). **To change a running
> plan, use Execute** (which sends `replace_task`). Don't rely on Update.

> **Mid-line re-send caveat:** re-sending a *different* line while the boat is
> partway along one may not take effect immediately (the boat latches the path it's
> following). If a switch doesn't take, **Clear** and re-send. This is boat-side
> behavior, documented in the framework guide.

---

## 5. Controlling the boat (overrides)

### Standby / Autonomous (the boat's tab)

- **Standby** — request standby. This hands the boat to **manual (RC)** control
  **immediately** (the instant-handoff safety path). Expect the boat to drift after
  Standby — that's normal, it's no longer holding position.
- **Autonomous** — put the boat back under autonomous control.

The active mode's button highlights (green for the active autonomous/standby mode,
blue when the boat is in manual).

### Hover / Goto / Idle (right-click the map)

Right-click a point on the chart for the override menu:

- **Hover Here** — go to that point and hold position (autonomous).
- **Goto Here** — drive to that point (autonomous).
- **Idle in place** — stop and idle where it is.

Use **Cancel Override** (above) to drop the override and resume the planned mission.

> A re-commanded hover currently reuses the *original* hover spot in some cases
> (a known boat-side latch); if you need a new hover point, cancel and re-issue.

---

## See also

- **The boat's operator manual** — the boat side: bring-up, readiness, driving,
  shutdown, and the operator-station displays (cameras, annunciators). For BizzyBoat:
  `unh_echoboats_project11`, `docs/bizzyboat_operator_manual.md`.
- **Marine-autonomy framework guide** (`unh_marine_autonomy`,
  `docs/how_the_stack_works.md`) — how the autonomy stack works; the place to build
  understanding when behavior is surprising.
- [CAMP software architecture](architecture_design.md).
