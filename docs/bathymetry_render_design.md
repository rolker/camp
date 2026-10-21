# Design note: the bathymetry render mode of a ROS GridMap layer

Companion to [uncertainty_opacity_design.md](uncertainty_opacity_design.md) and
[ADR-0017](decisions/0017-uncertainty-driven-opacity.md), which gave the live tile layer a
depth colormap with uncertainty-driven opacity. This note records the second answer to the
same question, applied to the plain `GridMap` layer CAMP makes of any `grid_map_msgs/GridMap`
topic: the one the marine_simulation demo shows for its single fused CUBE grid. It follows the
owner's direction recorded on the exploration issue (camp git-bug `2b2e44d`): a deliberately
chosen depth colormap with static bounds, a grey-out from quality steep enough that "needs more
data" reads at a glance, an alpha fade past that, and hill shading under the winner.

## What the mode draws

`render_mode=bathymetry` on a `GridMap` item (`camp_map/ros/grids/bathymetry_render.h`) makes
ONE composite image from two layers of the same message instead of one image per layer:

- **Colour** from the colour layer (`elevation` by default) through the item's palette over
  its pinned range (`range_mode=manual`, `range_min`, `range_max`). The range is meant to be
  fixed: colours keep their meaning for the whole session (the owner's "static bounds").
- **Quality** from the quality layer (`uncertainty`, CUBE's 95 % figure in metres), judged
  against a survey standard with the same `OpacityRamp` and dialog the live layer uses.
  The quality ratio is `q = uncertainty / allowed(depth)` with `allowed(d) = sqrt(a^2 +
  (b d)^2)` (IHO S-44; the demo's scorer applies the identical test per cell) and `depth =
  water_surface - elevation`; a Manual ramp measures against its opaque bound instead.
- **Hill shading** from the colour layer's slope, multiplied under the colour.

### The steep ramp

| q                     | saturation                    | alpha                          |
|-----------------------|-------------------------------|--------------------------------|
| q <= 1 (to standard)  | 1 (the palette colour)        | 1                              |
| 1 < q <= grey_end (2) | falls linearly to 0 (grey)    | 1                              |
| grey_end < q < fade   | 0                             | falls linearly to alpha_floor  |
| q >= fade             | 0                             | alpha_floor (0.25)             |

`fade` is the ramp's own "transparent" point: `multiple` x allowed for a Standard ramp (the
demo seeds 4), `hi / lo` for a Manual one. So the one ramp serves both this mode and the live
layer, and the dialog's "transparent at" field is where the fade ends here. A NaN uncertainty
is the worst case (grey at the floor): the cell has a depth but nothing says how good it is. A
NaN elevation is not drawn.

Grey-out desaturates toward the colour's own Rec. 601 luma, so lightness is kept: a grey cell
still reads as a *surface* over the OSM base map, where a faded one reads as *absent*. That is
the point of doing both: a first ping over new ground is faint and grey, repeat passes firm
up and colour in, and the band between "one pass" and "to standard" is where the grey ramp is
steepest, so an operator sees where to go next without reading a legend.

### Hill shading

Surface normals from central differences at the message resolution, with a vertical
exaggeration (`hillshade_exaggeration`, default 2: a metre or two of relief over hundreds of
metres is invisible at 1), a fixed light (`hillshade_azimuth` 315 degrees clockwise from
north, `hillshade_altitude` 45 degrees), Lambertian intensity. The multiplier is 1 for a level
cell, so an in-spec flat cell is exactly the palette colour and the colour keeps its meaning;
slopes facing the light are clipped at 1 (no brightening), slopes facing away darken down to
`shade_min` (0.6). A NaN neighbour, or the grid edge, is replaced by the cell itself, so the
edge of the mapped area is not drawn with a dark rim.

Shading carries no quality information. It makes the surface read as a surface, which the
owner asked to see under the chosen quality encoding; it is one switch (`hillshade`) so the
comparison in `2b2e44d` can still be made on the same grid.

## Why these channels

Colour keeps the job it already has (depth, a sequential colormap). Quality takes two
channels that both read as "less there": saturation first, because it keeps lightness and so
keeps the shape of the surface legible, then opacity, which the live layer already uses and
which is the conventional channel for "how sure we are". The reference framework is the same
as the companion note's, Colin Ware, *Information Visualization: Perception for Design*: one
variable per perceptual channel, luminance kept for the ordered quantity. As there, this is
design reasoning, not a perception experiment run in CAMP.

## Settings

All under the item's `MapItem/<itemID>` group (the demo seeds them from its profile):
`render_mode` (`plain` | `bathymetry`), `colour_layer`, `quality_layer`, `water_surface`,
`quality_ramp_kind` (`standard` | `manual`), `quality_a`, `quality_b`, `quality_multiple`,
`quality_lo`, `quality_hi`, `grey_end`, `alpha_floor`, `hillshade`, `hillshade_azimuth`,
`hillshade_altitude`, `hillshade_exaggeration`, `shade_min`. A doubtful ramp (a garbled or
missing number) falls back to the shipped standard as a whole, as the live layer's does.

## Cost

The composite is built in the existing `QtConcurrent` worker from the Eigen matrices
directly, through a 256-entry palette LUT, writing ARGB32 scanlines: 50 ms for a 1000 x 1000
grid in this (unoptimised, no `CMAKE_BUILD_TYPE`) build, against the demo's 0.5 s publish
interval. `test_bathymetry_render` pins the mapping, the shade, the pixel composition, the
renderer's orientation and NaN handling, the timing bench and the settings round trip.
