#include "bathymetry_render.h"
#include <QSettings>
#include <QString>
#include <algorithm>
#include <array>
#include <cmath>
#include <stdexcept>

namespace camp
{
namespace ros
{
namespace grids
{

namespace
{

constexpr float kPi = 3.14159265358979323846f;

float clamp01(float v)
{
  return std::clamp(v, 0.0f, 1.0f);
}

}  // namespace

float qualityRatio(float uncertainty, float depth, const raster::OpacityRamp& ramp)
{
  if(!std::isfinite(uncertainty) || !std::isfinite(depth))
    return std::nanf("");
  const float reference = ramp.kind == raster::OpacityRamp::Kind::Standard
    ? raster::allowedUncertainty(ramp, depth) : ramp.lo;
  if(!(reference > 0.0f) || !std::isfinite(reference))
    return std::nanf("");
  return std::max(0.0f, uncertainty) / reference;
}

float fadeEnd(const raster::OpacityRamp& ramp, float grey_end)
{
  float end = ramp.kind == raster::OpacityRamp::Kind::Standard
    ? ramp.multiple : (ramp.lo > 0.0f ? ramp.hi / ramp.lo : ramp.multiple);
  if(!std::isfinite(end))
    end = grey_end;
  // The fade must have a positive length, or the mapping below divides by zero.
  const float least = grey_end + 1e-3f;
  return end > least ? end : least;
}

QualityStyle qualityStyle(float q, const BathymetryStyle& style)
{
  QualityStyle out;
  const float floor = clamp01(style.alpha_floor);
  if(!std::isfinite(q))
  {
    out.saturation = 0.0f;
    out.alpha = floor;
    return out;
  }
  const float grey_end = std::max(style.grey_end, 1.0f + 1e-3f);
  const float fade = fadeEnd(style.ramp, grey_end);
  if(q <= 1.0f)
    return out;
  if(q <= grey_end)
  {
    out.saturation = 1.0f - (q - 1.0f) / (grey_end - 1.0f);
    return out;
  }
  out.saturation = 0.0f;
  if(q >= fade)
  {
    out.alpha = floor;
    return out;
  }
  out.alpha = 1.0f - (1.0f - floor) * (q - grey_end) / (fade - grey_end);
  return out;
}

namespace
{

/// The light direction and the shade formula's constants, computed once per render
/// (hillshadeMultiplier recomputes them per call; a 1e6-cell composite cannot).
struct ShadeLight
{
  float lx, ly, lz, flat, k, shade_min, gain;
  explicit ShadeLight(const BathymetryStyle& style)
  {
    shade_min = clamp01(style.shade_min);
    k = style.hillshade_exaggeration;
    const float az = style.hillshade_azimuth * kPi / 180.0f;
    const float alt = style.hillshade_altitude * kPi / 180.0f;
    lx = std::sin(az) * std::cos(alt);
    ly = std::cos(az) * std::cos(alt);
    lz = std::sin(alt);
    flat = std::max(lz, 1e-3f);
    gain = (1.0f - shade_min) / flat;
  }
  float multiplier(float dzdx, float dzdy) const
  {
    const float nx = -k * dzdx;
    const float ny = -k * dzdy;
    const float dot = nx * lx + ny * ly + lz;
    const float n_len = std::sqrt(nx * nx + ny * ny + 1.0f);
    const float intensity = dot > 0.0f ? dot / n_len : 0.0f;
    const float m = 1.0f + gain * (intensity - flat);
    return m < shade_min ? shade_min : (m > 1.0f ? 1.0f : m);
  }
};

inline std::uint32_t quantize(float v)
{
  v = v < 0.0f ? 0.0f : (v > 1.0f ? 1.0f : v);
  return static_cast<std::uint32_t>(v * 255.0f + 0.5f);
}

}  // namespace

float hillshadeMultiplier(float dzdx, float dzdy, const BathymetryStyle& style)
{
  if(!std::isfinite(dzdx) || !std::isfinite(dzdy))
    return 1.0f;
  return ShadeLight(style).multiplier(dzdx, dzdy);
}

std::uint32_t compositePixel(const marine_colormap::Rgba& colour, float shade,
                             const QualityStyle& quality)
{
  const float s = clamp01(quality.saturation);
  const float luma = 0.299f * colour.r + 0.587f * colour.g + 0.114f * colour.b;
  auto channel = [&](float c) -> std::uint32_t {
    const float desaturated = luma + s * (c - luma);
    const float v = clamp01(desaturated * clamp01(shade));
    return static_cast<std::uint32_t>(v * 255.0f + 0.5f);
  };
  const std::uint32_t a =
    static_cast<std::uint32_t>(clamp01(quality.alpha * colour.a) * 255.0f + 0.5f);
  return (a << 24) | (channel(colour.r) << 16) | (channel(colour.g) << 8) | channel(colour.b);
}

bool gridStorageIsConsistent(const grid_map::GridMap& grid)
{
  const grid_map::Size& size = grid.getSize();
  const grid_map::Index& start = grid.getStartIndex();
  // Also rejects an empty grid (no start index is within a size of 0).
  if(start(0) < 0 || start(1) < 0 || start(0) >= size(0) || start(1) >= size(1))
    return false;
  for(const std::string& layer : grid.getLayers())
  {
    const grid_map::Matrix& m = grid.get(layer);
    if(m.rows() != size(0) || m.cols() != size(1))
      return false;
  }
  return true;
}

bool renderBathymetry(const grid_map::GridMap& grid, const BathymetryStyle& style,
                      const marine_colormap::Palette& palette, double lo, double hi,
                      QImage& image)
{
  if(!grid.exists(style.colour_layer))
    return false;
  // A message's start index and matrix sizes are not checked by fromMessage; the
  // unwrap and the loops below trust both.
  if(!gridStorageIsConsistent(grid))
    return false;
  // The loops below read the Eigen storage directly, which is in unwrapped order
  // only at the default start index. A grid moved with GridMap::move() (and kept so
  // by GridMapRosConverter::fromMessage) is a circular buffer: render an unwrapped
  // copy, or the picture is shifted and the hill shade shows a seam at the wrap.
  if(!grid.isDefaultStartIndex())
  {
    grid_map::GridMap unwrapped(grid);
    unwrapped.convertToDefaultStartIndex();
    return renderBathymetry(unwrapped, style, palette, lo, hi, image);
  }
  const grid_map::Matrix& z = grid.get(style.colour_layer);
  const bool have_quality = grid.exists(style.quality_layer);
  const grid_map::Matrix* u = have_quality ? &grid.get(style.quality_layer) : nullptr;
  const auto size = grid.getSize();
  const int rows = size.x();
  const int cols = size.y();
  if(rows <= 0 || cols <= 0 || z.rows() != rows || z.cols() != cols)
    return false;
  if(u && (u->rows() != rows || u->cols() != cols))
    u = nullptr;
  if(image.width() != rows || image.height() != cols || image.format() != QImage::Format_ARGB32)
    image = QImage(rows, cols, QImage::Format_ARGB32);
  // A grid too large for one QImage (or memory running out) gives a null image, whose
  // scanLine() is nullptr: give up rather than write through it.
  if(image.isNull())
    return false;
  image.fill(Qt::transparent);

  // The palette sampled once into 256 entries, each with its luma: Palette::sample per
  // cell is the cost the plain renderer pays through QColor; a 1e6-cell grid every
  // 0.5 s cannot. The in-spec pixel of each entry is also precomposed.
  struct Entry { float r, g, b, a, luma; std::uint32_t argb; };
  std::array<Entry, 256> lut;
  for(std::size_t i = 0; i < lut.size(); ++i)
  {
    const marine_colormap::Rgba c =
      palette.sample(static_cast<float>(i) / static_cast<float>(lut.size() - 1));
    lut[i] = Entry{c.r, c.g, c.b, c.a, 0.299f * c.r + 0.587f * c.g + 0.114f * c.b,
                   compositePixel(c, 1.0f, QualityStyle{})};
  }
  if(!(hi > lo))
    hi = lo + 1.0;
  const float scale = static_cast<float>(255.0 / (hi - lo));
  const float lo_f = static_cast<float>(lo);
  const float res = static_cast<float>(grid.getResolution());
  const float inv_two_res = 1.0f / (2.0f * (res > 0.0f ? res : 1.0f));
  const ShadeLight light(style);
  const bool shading = style.hillshade;
  const float floor_alpha = clamp01(style.alpha_floor);
  const float grey_end = std::max(style.grey_end, 1.0f + 1e-3f);
  const float fade = fadeEnd(style.ramp, grey_end);
  const float inv_grey = 1.0f / (grey_end - 1.0f);
  const float inv_fade = 1.0f / (fade - grey_end);
  const bool standard = style.ramp.kind == raster::OpacityRamp::Kind::Standard;
  const float a2 = style.ramp.a * style.ramp.a;
  const float b = style.ramp.b;
  const float manual_lo = style.ramp.lo;

  // grid_map: index(0) runs along the map's x axis with x DECREASING as the row grows,
  // index(1) along y with y decreasing as the column grows. The plain renderer puts
  // row i at pixel x = rows - 1 - i and column j at pixel y = j; the same here, and the
  // slope is taken in map east/north so the light has a geographic meaning. Eigen
  // matrices are column-major: column j is contiguous over i.
  const float* zd = z.data();
  const float* ud = u ? u->data() : nullptr;
  for(int j = 0; j < cols; ++j)
  {
    std::uint32_t* line = reinterpret_cast<std::uint32_t*>(image.scanLine(j));
    const float* col = zd + static_cast<std::ptrdiff_t>(j) * rows;
    const float* west = j + 1 < cols ? col + rows : nullptr;   // column j + 1: south
    const float* east = j > 0 ? col - rows : nullptr;          // column j - 1: north
    for(int i = 0; i < rows; ++i)
    {
      const float elevation = col[i];
      if(!std::isfinite(elevation))
        continue;
      float t = (elevation - lo_f) * scale;
      // Written so a NaN t (0 * inf when hi - lo is tiny enough that scale is inf)
      // fails the first test and lands on 0, never in the size_t cast below.
      t = t > 0.0f ? (t < 255.0f ? t : 255.0f) : 0.0f;
      const Entry& e = lut[static_cast<std::size_t>(t + 0.5f)];

      float shade = 1.0f;
      if(shading)
      {
        // Central differences; a NaN neighbour (or the edge) is replaced by the cell
        // itself so the edge of the mapped area is not drawn as a dark rim.
        // row i + 1 is one cell WEST (x decreasing), column j + 1 one cell SOUTH.
        float xe = i > 0 ? col[i - 1] : elevation;             // east
        float xw = i + 1 < rows ? col[i + 1] : elevation;      // west
        float yn = east ? east[i] : elevation;                 // north (column j - 1)
        float ys = west ? west[i] : elevation;                 // south (column j + 1)
        if(!std::isfinite(xe)) xe = elevation;
        if(!std::isfinite(xw)) xw = elevation;
        if(!std::isfinite(yn)) yn = elevation;
        if(!std::isfinite(ys)) ys = elevation;
        shade = light.multiplier((xe - xw) * inv_two_res, (yn - ys) * inv_two_res);
      }

      // Quality: q = u / allowed, then the steep ramp (qualityStyle, inlined).
      float saturation = 0.0f;
      float alpha = floor_alpha;
      if(ud)
      {
        const float uq = ud[static_cast<std::ptrdiff_t>(j) * rows + i];
        float reference;
        if(standard)
        {
          const float depth = style.water_surface - elevation;
          const float bd = b * depth;
          reference = std::sqrt(a2 + bd * bd);
        }
        else
          reference = manual_lo;
        if(std::isfinite(uq) && reference > 0.0f)
        {
          const float q = (uq < 0.0f ? 0.0f : uq) / reference;
          if(q <= 1.0f)
          {
            line[rows - 1 - i] = shade >= 1.0f ? e.argb :
              (0xFF000000u | (quantize(e.r * shade) << 16) | (quantize(e.g * shade) << 8) |
               quantize(e.b * shade));
            continue;
          }
          if(q <= grey_end)
          {
            saturation = 1.0f - (q - 1.0f) * inv_grey;
            alpha = 1.0f;
          }
          else if(q < fade)
            alpha = 1.0f - (1.0f - floor_alpha) * (q - grey_end) * inv_fade;
        }
      }
      const float r = (e.luma + saturation * (e.r - e.luma)) * shade;
      const float g = (e.luma + saturation * (e.g - e.luma)) * shade;
      const float bl = (e.luma + saturation * (e.b - e.luma)) * shade;
      line[rows - 1 - i] = (quantize(alpha * e.a) << 24) | (quantize(r) << 16) |
                           (quantize(g) << 8) | quantize(bl);
    }
  }
  return true;
}

BathymetryStyle readBathymetryStyle(QSettings& settings)
{
  BathymetryStyle style;
  style.enabled = settings.value("render_mode", "plain").toString().toLower() == "bathymetry";
  const QString colour = settings.value("colour_layer").toString();
  if(!colour.isEmpty())
    style.colour_layer = colour.toStdString();
  const QString quality = settings.value("quality_layer").toString();
  if(!quality.isEmpty())
    style.quality_layer = quality.toStdString();

  // Every stored number must convert cleanly and be finite; toFloat() yields 0 for a
  // garbled string, which a range check alone would accept. Anything doubtful keeps
  // the default for that field; the ramp falls back as a whole, as the live layer does.
  auto number = [&settings](const char* key, float fallback) {
    if(!settings.contains(key))
      return fallback;
    bool converted = false;
    const float v = settings.value(key).toFloat(&converted);
    return (converted && std::isfinite(v)) ? v : fallback;
  };
  style.water_surface = number("water_surface", style.water_surface);
  style.grey_end = std::max(number("grey_end", style.grey_end), 1.0f + 1e-3f);
  style.alpha_floor = clamp01(number("alpha_floor", style.alpha_floor));
  style.hillshade = settings.value("hillshade", style.hillshade).toBool();
  style.hillshade_azimuth = number("hillshade_azimuth", style.hillshade_azimuth);
  style.hillshade_altitude =
    std::clamp(number("hillshade_altitude", style.hillshade_altitude), 1.0f, 90.0f);
  style.hillshade_exaggeration = number("hillshade_exaggeration", style.hillshade_exaggeration);
  if(!(style.hillshade_exaggeration > 0.0f))
    style.hillshade_exaggeration = BathymetryStyle().hillshade_exaggeration;
  style.shade_min = clamp01(number("shade_min", style.shade_min));

  raster::OpacityRamp ramp;
  {
    bool ok = true;
    auto strict = [&settings, &ok](const char* key, float fallback) {
      if(!settings.contains(key))
        return fallback;
      bool converted = false;
      const float v = settings.value(key).toFloat(&converted);
      if(!converted || !std::isfinite(v))
        ok = false;
      return v;
    };
    const bool manual =
      settings.value("quality_ramp_kind", "standard").toString().toLower() == "manual";
    const float a = strict("quality_a", ramp.a);
    const float b = strict("quality_b", ramp.b);
    const float mult = strict("quality_multiple", ramp.multiple);
    const float lo = strict("quality_lo", ramp.lo);
    const float hi = strict("quality_hi", ramp.hi);
    if(manual && !(settings.contains("quality_lo") && settings.contains("quality_hi")))
      ok = false;
    // A Manual ramp's lo is the reference q divides by: lo = 0 would make every cell
    // worst case, so it must be positive.
    const bool sane = ok && a >= 0.0f && b >= 0.0f && mult >= 1.0f && lo >= 0.0f &&
                      hi >= 0.0f && (!manual || (hi > lo && lo > 0.0f)) &&
                      (manual || a > 0.0f || b > 0.0f);
    if(sane)
    {
      ramp.a = a;
      ramp.b = b;
      ramp.multiple = mult;
      ramp.lo = lo;
      ramp.hi = hi;
      ramp.kind = manual ? raster::OpacityRamp::Kind::Manual
                         : raster::OpacityRamp::Kind::Standard;
    }
  }
  style.ramp = ramp;
  return style;
}

void writeBathymetryStyle(QSettings& settings, const BathymetryStyle& style)
{
  settings.setValue("render_mode", style.enabled ? "bathymetry" : "plain");
  settings.setValue("colour_layer", QString::fromStdString(style.colour_layer));
  settings.setValue("quality_layer", QString::fromStdString(style.quality_layer));
  settings.setValue("water_surface", style.water_surface);
  settings.setValue("quality_ramp_kind",
                    style.ramp.kind == raster::OpacityRamp::Kind::Manual ? "manual" : "standard");
  settings.setValue("quality_a", style.ramp.a);
  settings.setValue("quality_b", style.ramp.b);
  settings.setValue("quality_multiple", style.ramp.multiple);
  settings.setValue("quality_lo", style.ramp.lo);
  settings.setValue("quality_hi", style.ramp.hi);
  settings.setValue("grey_end", style.grey_end);
  settings.setValue("alpha_floor", style.alpha_floor);
  settings.setValue("hillshade", style.hillshade);
  settings.setValue("hillshade_azimuth", style.hillshade_azimuth);
  settings.setValue("hillshade_altitude", style.hillshade_altitude);
  settings.setValue("hillshade_exaggeration", style.hillshade_exaggeration);
  settings.setValue("shade_min", style.shade_min);
}

}  // namespace grids
}  // namespace ros
}  // namespace camp
