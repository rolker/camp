#ifndef CAMP_ROS_GRIDS_BATHYMETRY_RENDER_H
#define CAMP_ROS_GRIDS_BATHYMETRY_RENDER_H

#include "../../raster/opacity_ramp.h"
#include <marine_colormap/palette.hpp>
#include <grid_map_core/GridMap.hpp>
#include <QImage>
#include <cstdint>
#include <string>

class QSettings;

namespace camp
{
namespace ros
{
namespace grids
{

/// [camp 2b2e44d / 68ceafd] The "bathymetry" render mode of a ROS GridMap layer: ONE
/// composite image from two layers of the same message. Colour comes from the colour
/// layer (the CUBE grid's `elevation`) through the palette over a FIXED range; the
/// quality layer (`uncertainty`, CUBE's 95 % figure in metres) drives a grey-out and
/// then an alpha fade, judged against a survey standard; a hill shade from the colour
/// layer's slope sits under the colour. Everything here is pure (no ROS node, no GL),
/// so test_bathymetry_render pins the mapping; GridMap snapshots a BathymetryStyle
/// under its mutex and hands it to the render worker by value.
///
/// Quality ratio q (qualityRatio): with a Standard ramp q = u / allowed(depth), where
/// allowed(d) = sqrt(a^2 + (b d)^2) (IHO S-44) and depth = water_surface - elevation,
/// so q <= 1 is "to standard", the same test the coverage scorer applies per cell;
/// with a Manual ramp q = u / lo. The ramp's own "transparent" point (Standard:
/// `multiple` x allowed; Manual: hi) is where the alpha fade ENDS, so the one
/// OpacityRamp (and its dialog) the live tile layer uses serves here unchanged.
///
/// Mapping (qualityStyle), the "steep ramp" the owner asked for in 2b2e44d:
///   q <= 1                 full saturation, alpha 1          (in spec)
///   1 < q <= grey_end      saturation falls linearly to 0, alpha 1   (grey = "needs more data")
///   grey_end < q <= fade   grey, alpha falls linearly to alpha_floor
///   q > fade               grey at alpha_floor
/// where fade = the ramp's transparent multiple (Standard) or hi / lo (Manual). A NaN
/// uncertainty is the worst case (grey at alpha_floor): the cell has a depth but nothing
/// says how good it is. A NaN elevation is not drawn.
struct BathymetryStyle
{
  bool enabled = false;                       ///< render_mode = bathymetry
  std::string colour_layer = "elevation";
  std::string quality_layer = "uncertainty";
  /// Height of the water surface in the grid's vertical datum (metres, positive up):
  /// depth = water_surface - elevation. The demo's grid is ellipsoid height in a level
  /// ENU frame at WGS84 altitude 0, where the Portsmouth surface sits near -29.4 m
  /// (the live tile layer's range convention, see the demo profile).
  float water_surface = 0.0f;
  raster::OpacityRamp ramp;                   ///< the survey standard (or manual bounds)
  float grey_end = 2.0f;                      ///< q where the colour has gone fully grey
  float alpha_floor = 0.25f;                  ///< alpha at and beyond the fade end
  bool hillshade = true;
  float hillshade_azimuth = 315.0f;           ///< light from, degrees clockwise from north
  float hillshade_altitude = 45.0f;           ///< light elevation, degrees above the horizon
  float hillshade_exaggeration = 2.0f;        ///< vertical exaggeration of the slope
  float shade_min = 0.6f;                     ///< darkest multiplier on a slope facing away
};

/// Saturation factor and alpha for one cell.
struct QualityStyle
{
  float saturation = 1.0f;   ///< 1 = the palette colour, 0 = its own luma (grey)
  float alpha = 1.0f;
};

/// q (see above); NaN when the uncertainty or the depth is not finite, or the ramp's
/// reference is not positive.
float qualityRatio(float uncertainty, float depth, const raster::OpacityRamp& ramp);

/// The q at which the alpha fade ends for this ramp (Standard: multiple; Manual: hi/lo),
/// never below grey_end + a hair so the fade segment keeps a positive length.
float fadeEnd(const raster::OpacityRamp& ramp, float grey_end);

/// The mapping of q to saturation and alpha. A NaN q is the worst case.
QualityStyle qualityStyle(float q, const BathymetryStyle& style);

/// Lambertian shade multiplier in [shade_min, 1] for a surface with slope dz/dx (east)
/// and dz/dy (north), metres per metre, lit from `azimuth` degrees clockwise from north at
/// `altitude` degrees: 1 for a flat cell (so an in-spec flat cell is exactly the palette
/// colour), 1 for any slope facing the light (brightening is clipped, the colour keeps
/// its meaning), down to shade_min for a slope facing straight away.
float hillshadeMultiplier(float dzdx, float dzdy, const BathymetryStyle& style);

/// Compose one pixel: the palette colour desaturated toward its own Rec. 601 luma by
/// `saturation`, multiplied by `shade`, with `alpha`; ARGB32 as QImage stores it.
std::uint32_t compositePixel(const marine_colormap::Rgba& colour, float shade,
                             const QualityStyle& quality);

/// True when `grid`'s storage agrees with its geometry: the circular-buffer start index
/// is within [0, size) on both axes and every layer's matrix is size(0) x size(1).
/// GridMapRosConverter::fromMessage checks neither (it copies the message's start index
/// and matrices as they come), and GridMap::convertToDefaultStartIndex() trusts both: a
/// start index outside the grid gives a negative Eigen block, a smaller matrix is read
/// out of range. Check this before unwrapping or reading a grid built from a message.
bool gridStorageIsConsistent(const grid_map::GridMap& grid);

/// Render the composite of `grid` into `image` (Format_ARGB32, sized to the grid, the
/// same pixel orientation the plain renderer uses: x = size.x - 1 - row, y = column).
/// `lo`/`hi` are the colour range the palette is stretched over (lo < hi). A grid
/// whose circular buffer does not start at (0, 0) (one moved with GridMap::move())
/// is rendered from an unwrapped copy, so the caller may unwrap it first to save
/// the copy. Returns false when the colour layer is missing or the grid fails
/// gridStorageIsConsistent (image untouched), or the image cannot be allocated
/// (image null); a missing quality layer renders every cell as worst case.
bool renderBathymetry(const grid_map::GridMap& grid, const BathymetryStyle& style,
                      const marine_colormap::Palette& palette, double lo, double hi,
                      QImage& image);

/// Settings I/O for the style, on the OPEN group of a QSettings (the caller has done
/// beginGroup("MapItem") / beginGroup(itemID)). A doubtful stored ramp or number falls
/// back to the default as a whole rather than half-applying, as the live layer does.
BathymetryStyle readBathymetryStyle(QSettings& settings);
void writeBathymetryStyle(QSettings& settings, const BathymetryStyle& style);

}  // namespace grids
}  // namespace ros
}  // namespace camp

#endif
