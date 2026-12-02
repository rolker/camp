// The bathymetry composite of a ROS GridMap layer (camp 2b2e44d / 68ceafd): depth colour
// over a fixed range, quality (CUBE uncertainty against a survey standard) as grey-out
// then alpha, a hill shade under it. Pure functions in bathymetry_render.h: no ROS node,
// no GL, QImage only, so this runs rather than skips.
#include <gtest/gtest.h>
#include <chrono>
#include <cmath>
#include <random>
#include <QSettings>
#include <QTemporaryDir>
#include <grid_map_core/GridMap.hpp>
#include <marine_colormap/palette.hpp>
#include <marine_colormap/color.hpp>
#include "ros/grids/bathymetry_render.h"

using camp::raster::OpacityRamp;
using camp::ros::grids::BathymetryStyle;
using camp::ros::grids::QualityStyle;
using camp::ros::grids::compositePixel;
using camp::ros::grids::fadeEnd;
using camp::ros::grids::hillshadeMultiplier;
using camp::ros::grids::qualityRatio;
using camp::ros::grids::qualityStyle;
using camp::ros::grids::readBathymetryStyle;
using camp::ros::grids::renderBathymetry;
using camp::ros::grids::writeBathymetryStyle;

namespace
{

BathymetryStyle demoStyle()
{
  BathymetryStyle s;
  s.enabled = true;
  s.water_surface = -29.4f;
  s.ramp.kind = OpacityRamp::Kind::Standard;
  s.ramp.a = 0.5f;
  s.ramp.b = 0.013f;
  s.ramp.multiple = 4.0f;
  s.grey_end = 2.0f;
  s.alpha_floor = 0.25f;
  return s;
}

std::uint32_t alphaOf(std::uint32_t argb) { return argb >> 24; }
std::uint32_t redOf(std::uint32_t argb) { return (argb >> 16) & 0xff; }
std::uint32_t greenOf(std::uint32_t argb) { return (argb >> 8) & 0xff; }
std::uint32_t blueOf(std::uint32_t argb) { return argb & 0xff; }

grid_map::GridMap flatGrid(int rows, int cols, float elevation, float uncertainty)
{
  grid_map::GridMap grid({"elevation", "uncertainty"});
  grid.setFrameId("demo_survey");
  grid.setGeometry(grid_map::Length(rows * 2.0, cols * 2.0), 2.0, grid_map::Position(0.0, 0.0));
  grid.get("elevation").setConstant(elevation);
  grid.get("uncertainty").setConstant(uncertainty);
  return grid;
}

}  // namespace

// -- quality ratio and mapping ------------------------------------------------------

TEST(BathymetryQuality, RatioIsUncertaintyOverTheStandardsAllowance)
{
  const BathymetryStyle s = demoStyle();
  // at zero depth the allowance is a = 0.5 m
  EXPECT_FLOAT_EQ(qualityRatio(0.5f, 0.0f, s.ramp), 1.0f);
  EXPECT_FLOAT_EQ(qualityRatio(0.25f, 0.0f, s.ramp), 0.5f);
  // at 100 m the allowance is sqrt(0.25 + 1.69) = 1.3928 m, the scorer's own test
  EXPECT_NEAR(qualityRatio(1.3928f, 100.0f, s.ramp), 1.0f, 1e-3f);
  // a Manual ramp measures against its opaque bound
  OpacityRamp manual;
  manual.kind = OpacityRamp::Kind::Manual;
  manual.lo = 2.0f;
  manual.hi = 6.0f;
  EXPECT_FLOAT_EQ(qualityRatio(3.0f, 50.0f, manual), 1.5f);
  // nothing known about the cell, or no depth: NaN (the worst case downstream)
  EXPECT_TRUE(std::isnan(qualityRatio(std::nanf(""), 10.0f, s.ramp)));
  EXPECT_TRUE(std::isnan(qualityRatio(0.3f, std::nanf(""), s.ramp)));
}

TEST(BathymetryQuality, TheFadeEndsAtTheRampsOwnTransparentPoint)
{
  const BathymetryStyle s = demoStyle();
  EXPECT_FLOAT_EQ(fadeEnd(s.ramp, 2.0f), 4.0f);
  OpacityRamp manual;
  manual.kind = OpacityRamp::Kind::Manual;
  manual.lo = 1.0f;
  manual.hi = 3.0f;
  EXPECT_FLOAT_EQ(fadeEnd(manual, 2.0f), 3.0f);
  // a ramp that would end the fade before the grey-out is done keeps a positive fade
  OpacityRamp tight = s.ramp;
  tight.multiple = 1.5f;
  EXPECT_GT(fadeEnd(tight, 2.0f), 2.0f);
}

TEST(BathymetryQuality, TheSteepRampInSpecGreyThenFade)
{
  const BathymetryStyle s = demoStyle();
  QualityStyle q = qualityStyle(0.5f, s);
  EXPECT_FLOAT_EQ(q.saturation, 1.0f);
  EXPECT_FLOAT_EQ(q.alpha, 1.0f);
  q = qualityStyle(1.0f, s);                 // exactly to standard: still full colour
  EXPECT_FLOAT_EQ(q.saturation, 1.0f);
  EXPECT_FLOAT_EQ(q.alpha, 1.0f);
  q = qualityStyle(1.5f, s);                 // half way to grey, still opaque
  EXPECT_FLOAT_EQ(q.saturation, 0.5f);
  EXPECT_FLOAT_EQ(q.alpha, 1.0f);
  q = qualityStyle(2.0f, s);                 // grey_end: fully grey, still opaque
  EXPECT_FLOAT_EQ(q.saturation, 0.0f);
  EXPECT_FLOAT_EQ(q.alpha, 1.0f);
  q = qualityStyle(3.0f, s);                 // half way through the fade to 0.25
  EXPECT_FLOAT_EQ(q.saturation, 0.0f);
  EXPECT_FLOAT_EQ(q.alpha, 0.625f);
  q = qualityStyle(4.0f, s);                 // the ramp's transparent point: the floor
  EXPECT_FLOAT_EQ(q.alpha, 0.25f);
  q = qualityStyle(40.0f, s);                // and no further
  EXPECT_FLOAT_EQ(q.saturation, 0.0f);
  EXPECT_FLOAT_EQ(q.alpha, 0.25f);
  q = qualityStyle(std::nanf(""), s);        // unknown quality is the worst case
  EXPECT_FLOAT_EQ(q.saturation, 0.0f);
  EXPECT_FLOAT_EQ(q.alpha, 0.25f);
}

// -- hill shade ---------------------------------------------------------------------

TEST(BathymetryShade, FlatIsOneAndSlopesLightAndDark)
{
  const BathymetryStyle s = demoStyle();
  EXPECT_FLOAT_EQ(hillshadeMultiplier(0.0f, 0.0f, s), 1.0f);
  // Light from the north-west (azimuth 315). A surface rising to the east and falling
  // to the north faces north-west, into the light: no darker than flat (clipped at 1).
  const float facing = hillshadeMultiplier(0.2f, -0.2f, s);
  EXPECT_FLOAT_EQ(facing, 1.0f);
  // The opposite slope faces away: darker, but never below shade_min.
  const float away = hillshadeMultiplier(-0.2f, 0.2f, s);
  EXPECT_LT(away, 1.0f);
  EXPECT_GE(away, s.shade_min);
  // a steeper slope away is darker still, down to the floor
  const float steep = hillshadeMultiplier(-5.0f, 5.0f, s);
  EXPECT_LE(steep, away);
  EXPECT_FLOAT_EQ(steep, s.shade_min);
  // exaggeration makes the same gentle slope darker
  BathymetryStyle flatter = s;
  flatter.hillshade_exaggeration = 0.5f;
  EXPECT_GT(hillshadeMultiplier(-0.2f, 0.2f, flatter), away);
  // a NaN slope (should not happen: the renderer substitutes the cell) is flat
  EXPECT_FLOAT_EQ(hillshadeMultiplier(std::nanf(""), 0.0f, s), 1.0f);
}

// -- pixel composition --------------------------------------------------------------

TEST(BathymetryPixel, InSpecFlatIsThePaletteColour)
{
  const marine_colormap::Rgba red{1.0f, 0.0f, 0.0f, 1.0f};
  EXPECT_EQ(compositePixel(red, 1.0f, QualityStyle{}), 0xFFFF0000u);
}

TEST(BathymetryPixel, GreyOutKeepsTheLumaAndFadeTheAlpha)
{
  const marine_colormap::Rgba red{1.0f, 0.0f, 0.0f, 1.0f};
  QualityStyle grey;
  grey.saturation = 0.0f;
  const std::uint32_t p = compositePixel(red, 1.0f, grey);
  // Rec. 601 luma of pure red is 0.299 -> 76 on every channel
  EXPECT_EQ(redOf(p), 76u);
  EXPECT_EQ(greenOf(p), 76u);
  EXPECT_EQ(blueOf(p), 76u);
  EXPECT_EQ(alphaOf(p), 255u);
  QualityStyle faded;
  faded.saturation = 0.0f;
  faded.alpha = 0.25f;
  EXPECT_EQ(alphaOf(compositePixel(red, 1.0f, faded)), 64u);
  // half saturation is half way from the luma back to the colour
  QualityStyle half;
  half.saturation = 0.5f;
  const std::uint32_t h = compositePixel(red, 1.0f, half);
  EXPECT_EQ(redOf(h), 166u);     // 0.299 + 0.5 * 0.701 = 0.6495
  EXPECT_EQ(greenOf(h), 38u);    // 0.299 * 0.5
}

TEST(BathymetryPixel, TheShadeMultipliesTheColour)
{
  const marine_colormap::Rgba red{1.0f, 0.0f, 0.0f, 1.0f};
  const std::uint32_t p = compositePixel(red, 0.5f, QualityStyle{});
  EXPECT_EQ(redOf(p), 128u);
  EXPECT_EQ(alphaOf(p), 255u);
}

// -- the renderer -------------------------------------------------------------------

TEST(BathymetryRender, InSpecFlatCellsAreThePaletteColourAtTheirDepth)
{
  const marine_colormap::Palette* viridis = marine_colormap::find_palette("viridis");
  ASSERT_NE(viridis, nullptr);
  const BathymetryStyle s = demoStyle();
  // -44 is exactly half way up a -59 to -29 range (an exact float: no rounding
  // ambiguity between the test and the renderer's LUT index), 15 m of water, tight CUBE
  grid_map::GridMap grid = flatGrid(4, 3, -44.0f, 0.1f);
  QImage image;
  ASSERT_TRUE(renderBathymetry(grid, s, *viridis, -59.0, -29.0, image));
  EXPECT_EQ(image.width(), 4);
  EXPECT_EQ(image.height(), 3);
  // t = 0.5 through the 256-entry LUT: entry lround(127.5) = 128
  const marine_colormap::Rgba expected = viridis->sample(128.0f / 255.0f);
  const std::uint32_t want = compositePixel(expected, 1.0f, QualityStyle{});
  for(int y = 0; y < image.height(); ++y)
    for(int x = 0; x < image.width(); ++x)
      EXPECT_EQ(image.pixel(x, y), want) << x << "," << y;
}

TEST(BathymetryRender, NaNElevationIsNotDrawnAndNaNUncertaintyIsWorstCase)
{
  const marine_colormap::Palette* viridis = marine_colormap::find_palette("viridis");
  ASSERT_NE(viridis, nullptr);
  const BathymetryStyle s = demoStyle();
  grid_map::GridMap grid = flatGrid(4, 4, -44.4f, 0.1f);
  grid.get("elevation")(1, 2) = std::nanf("");
  grid.get("uncertainty")(2, 1) = std::nanf("");
  QImage image;
  ASSERT_TRUE(renderBathymetry(grid, s, *viridis, -59.4, -29.4, image));
  // row i -> pixel x = rows - 1 - i; column j -> pixel y = j
  EXPECT_EQ(alphaOf(image.pixel(4 - 1 - 1, 2)), 0u);
  const std::uint32_t worst = image.pixel(4 - 1 - 2, 1);
  EXPECT_EQ(alphaOf(worst), 64u);
  EXPECT_EQ(redOf(worst), greenOf(worst));
  EXPECT_EQ(greenOf(worst), blueOf(worst));
  // every other cell is untouched by its NaN neighbours (flat substitution: no dark rim)
  const std::uint32_t good = image.pixel(0, 0);
  EXPECT_EQ(image.pixel(3, 3), good);
  EXPECT_EQ(image.pixel(4 - 1 - 1, 1), good);    // next to the hole
}

TEST(BathymetryRender, OrientationMatchesThePlainRenderer)
{
  const marine_colormap::Palette* viridis = marine_colormap::find_palette("viridis");
  ASSERT_NE(viridis, nullptr);
  BathymetryStyle s = demoStyle();
  s.hillshade = false;
  grid_map::GridMap grid = flatGrid(5, 3, -59.4f, 0.1f);
  grid.get("elevation")(0, 2) = -29.4f;           // the shallow end, row 0 column 2
  QImage image;
  ASSERT_TRUE(renderBathymetry(grid, s, *viridis, -59.4, -29.4, image));
  const std::uint32_t shallow = compositePixel(viridis->sample(1.0f), 1.0f, QualityStyle{});
  const std::uint32_t deep = compositePixel(viridis->sample(0.0f), 1.0f, QualityStyle{});
  EXPECT_EQ(image.pixel(5 - 1 - 0, 2), shallow);
  EXPECT_EQ(image.pixel(0, 0), deep);
}

TEST(BathymetryRender, AMovedGridIsDrawnAsTheSameGridUnwrapped)
{
  // GridMapRosConverter::fromMessage keeps a moved grid's circular-buffer start
  // index. The composite must be exactly that of the same cells stored unwrapped.
  const marine_colormap::Palette* viridis = marine_colormap::find_palette("viridis");
  ASSERT_NE(viridis, nullptr);
  const BathymetryStyle s = demoStyle();   // hill shade on: a wrap would show a seam
  grid_map::GridMap unwrapped = flatGrid(5, 3, -44.4f, 0.1f);
  grid_map::Matrix& z = unwrapped.get("elevation");
  grid_map::Matrix& u = unwrapped.get("uncertainty");
  for(int i = 0; i < 5; ++i)
    for(int j = 0; j < 3; ++j)
    {
      z(i, j) = -59.4f + 2.0f * static_cast<float>(i * 3 + j);   // every cell differs
      u(i, j) = 0.1f + 0.2f * static_cast<float>(i);
    }
  // The same cells in a buffer that starts at (2, 1): unwrapped (i, j) is stored at
  // ((i + 2) % 5, (j + 1) % 3), as grid_map's getBufferIndexFromIndex has it.
  grid_map::GridMap moved = flatGrid(5, 3, 0.0f, 0.0f);
  for(int i = 0; i < 5; ++i)
    for(int j = 0; j < 3; ++j)
    {
      moved.get("elevation")((i + 2) % 5, (j + 1) % 3) = z(i, j);
      moved.get("uncertainty")((i + 2) % 5, (j + 1) % 3) = u(i, j);
    }
  moved.setStartIndex(grid_map::Index(2, 1));
  ASSERT_FALSE(moved.isDefaultStartIndex());
  QImage want;
  ASSERT_TRUE(renderBathymetry(unwrapped, s, *viridis, -59.4, -29.4, want));
  QImage got;
  ASSERT_TRUE(renderBathymetry(moved, s, *viridis, -59.4, -29.4, got));
  ASSERT_EQ(got.size(), want.size());
  for(int y = 0; y < want.height(); ++y)
    for(int x = 0; x < want.width(); ++x)
      EXPECT_EQ(got.pixel(x, y), want.pixel(x, y)) << x << "," << y;

  // fromMessage copies a message's start index unchecked: one outside the grid is
  // refused (image untouched), not unwrapped through a negative Eigen block.
  grid_map::GridMap bad_start(moved);
  bad_start.setStartIndex(grid_map::Index(5, 1));
  QImage untouched;
  EXPECT_FALSE(renderBathymetry(bad_start, s, *viridis, -59.4, -29.4, untouched));
  EXPECT_TRUE(untouched.isNull());
}

TEST(BathymetryRender, GreyAndFadedCellsMatchTheQualityMapping)
{
  // renderBathymetry inlines the S-44 allowance and the steep ramp for speed; a grey
  // cell and a faded cell must come out as qualityRatio + qualityStyle + compositePixel
  // say. One step of 255 is allowed per channel for float evaluation order.
  const marine_colormap::Palette* viridis = marine_colormap::find_palette("viridis");
  ASSERT_NE(viridis, nullptr);
  BathymetryStyle s = demoStyle();
  s.hillshade = false;
  // -44 is half way up a -59 to -29 range: LUT entry 128, as in the in-spec test
  const float elevation = -44.0f;
  const float depth = s.water_surface - elevation;
  const float allowed = camp::raster::allowedUncertainty(s.ramp, depth);
  const marine_colormap::Rgba colour = viridis->sample(128.0f / 255.0f);
  // q = 1.5: half way to grey, opaque; q = 3: grey, half way through the fade
  for(const float multiple : {1.5f, 3.0f})
  {
    const float u = multiple * allowed;
    QImage image;
    ASSERT_TRUE(renderBathymetry(flatGrid(4, 3, elevation, u), s, *viridis, -59.0, -29.0, image));
    const std::uint32_t want =
      compositePixel(colour, 1.0f, qualityStyle(qualityRatio(u, depth, s.ramp), s));
    for(int y = 0; y < image.height(); ++y)
      for(int x = 0; x < image.width(); ++x)
      {
        const std::uint32_t got = image.pixel(x, y);
        EXPECT_NEAR(static_cast<double>(alphaOf(got)), static_cast<double>(alphaOf(want)), 1.0)
          << "q " << multiple << " at " << x << "," << y;
        EXPECT_NEAR(static_cast<double>(redOf(got)), static_cast<double>(redOf(want)), 1.0)
          << "q " << multiple << " at " << x << "," << y;
        EXPECT_NEAR(static_cast<double>(greenOf(got)), static_cast<double>(greenOf(want)), 1.0)
          << "q " << multiple << " at " << x << "," << y;
        EXPECT_NEAR(static_cast<double>(blueOf(got)), static_cast<double>(blueOf(want)), 1.0)
          << "q " << multiple << " at " << x << "," << y;
      }
  }
}

TEST(BathymetryRender, ASlopeFacingTheLightIsBrighterThanOneFacingAway)
{
  const marine_colormap::Palette* grayscale = marine_colormap::find_palette("grayscale");
  ASSERT_NE(grayscale, nullptr);
  const BathymetryStyle s = demoStyle();
  // Elevation rising to the east (row index DEcreasing) and falling to the north:
  // the surface faces north-west, into the azimuth-315 light. Mid-range everywhere.
  grid_map::GridMap grid = flatGrid(9, 9, -44.4f, 0.1f);
  grid_map::Matrix& z = grid.get("elevation");
  for(int i = 0; i < 9; ++i)
    for(int j = 0; j < 9; ++j)
      z(i, j) = -44.4f + 0.3f * static_cast<float>(4 - i) + 0.3f * static_cast<float>(j - 4);
  QImage facing;
  ASSERT_TRUE(renderBathymetry(grid, s, *grayscale, -59.4, -29.4, facing));
  for(int i = 0; i < 9; ++i)
    for(int j = 0; j < 9; ++j)
      z(i, j) = -44.4f - 0.3f * static_cast<float>(4 - i) - 0.3f * static_cast<float>(j - 4);
  QImage away;
  ASSERT_TRUE(renderBathymetry(grid, s, *grayscale, -59.4, -29.4, away));
  // the centre cell has the same elevation (and colour) in both; only the shade differs
  EXPECT_GT(redOf(facing.pixel(4, 4)), redOf(away.pixel(4, 4)));
  // a flat grid is uniform
  QImage flat;
  ASSERT_TRUE(renderBathymetry(flatGrid(9, 9, -44.4f, 0.1f), s, *grayscale, -59.4, -29.4, flat));
  for(int y = 0; y < 9; ++y)
    for(int x = 0; x < 9; ++x)
      EXPECT_EQ(flat.pixel(x, y), flat.pixel(0, 0));
}

TEST(BathymetryRender, MissingLayers)
{
  const marine_colormap::Palette* viridis = marine_colormap::find_palette("viridis");
  ASSERT_NE(viridis, nullptr);
  const BathymetryStyle s = demoStyle();
  grid_map::GridMap no_colour({"uncertainty"});
  no_colour.setGeometry(grid_map::Length(4.0, 4.0), 2.0);
  QImage image;
  EXPECT_FALSE(renderBathymetry(no_colour, s, *viridis, -59.4, -29.4, image));
  grid_map::GridMap no_quality({"elevation"});
  no_quality.setGeometry(grid_map::Length(4.0, 4.0), 2.0);
  no_quality.get("elevation").setConstant(-44.4f);
  ASSERT_TRUE(renderBathymetry(no_quality, s, *viridis, -59.4, -29.4, image));
  EXPECT_EQ(alphaOf(image.pixel(0, 0)), 64u);   // drawn, but as the worst case
}

TEST(BathymetryRender, ALayerOfTheWrongSizeIsRefused)
{
  // fromMessage copies a message's matrices unchecked, so a layer need not match the
  // grid's size. The renderer reads every layer as size(0) x size(1): one that is not
  // is refused (image untouched), not read out of range or quietly dropped.
  const marine_colormap::Palette* viridis = marine_colormap::find_palette("viridis");
  ASSERT_NE(viridis, nullptr);
  const BathymetryStyle s = demoStyle();
  grid_map::GridMap grid = flatGrid(10, 6, -44.4f, 0.1f);
  ASSERT_TRUE(grid.isDefaultStartIndex());   // the start index is fine; only the size is not
  QImage good;
  ASSERT_TRUE(renderBathymetry(grid, s, *viridis, -59.4, -29.4, good));
  grid.get("uncertainty") = grid_map::Matrix::Constant(6, 5, 0.1f);
  EXPECT_FALSE(camp::ros::grids::gridStorageIsConsistent(grid));
  QImage untouched;
  EXPECT_FALSE(renderBathymetry(grid, s, *viridis, -59.4, -29.4, untouched));
  EXPECT_TRUE(untouched.isNull());
}

TEST(BathymetryRender, ARangeTooSmallForAFloatScaleStillMapsLoAndHiToTheEnds)
{
  // hi - lo = 1e-38: 255 / (hi - lo) overflows the float scale to inf, so a cell at
  // exactly lo gives t = 0 * inf = NaN. It must draw as palette entry 0, not reach the
  // size_t index cast; a cell at hi (t = inf) draws as entry 255.
  // Limit: in a normal build the old clamp also draws the lo cell as entry 0. With gcc
  // on x86-64 the NaN cast gives 2^63, and the table offset then wraps to entry 0. So
  // the lo-cell check catches a return of the old clamp only in a build with
  // -fsanitize=float-cast-overflow; the hi and below-lo cells are checked in any build.
  const marine_colormap::Palette* viridis = marine_colormap::find_palette("viridis");
  ASSERT_NE(viridis, nullptr);
  BathymetryStyle s = demoStyle();
  s.hillshade = false;
  s.water_surface = 10.0f;   // 10 m of water: 0.1 m uncertainty is in spec, full colour
  grid_map::GridMap grid = flatGrid(3, 1, 0.0f, 0.1f);
  grid.get("elevation")(0, 0) = 0.0f;      // exactly lo
  grid.get("elevation")(1, 0) = 1e-38f;    // exactly hi
  grid.get("elevation")(2, 0) = -1.0f;     // below lo
  QImage image;
  ASSERT_TRUE(renderBathymetry(grid, s, *viridis, 0.0, 1e-38, image));
  const std::uint32_t first = compositePixel(viridis->sample(0.0f), 1.0f, QualityStyle{});
  const std::uint32_t last = compositePixel(viridis->sample(1.0f), 1.0f, QualityStyle{});
  ASSERT_NE(first, last);
  // row i -> pixel x = rows - 1 - i
  EXPECT_EQ(image.pixel(3 - 1 - 0, 0), first);
  EXPECT_EQ(image.pixel(3 - 1 - 1, 0), last);
  EXPECT_EQ(image.pixel(3 - 1 - 2, 0), first);
}

TEST(BathymetryRender, TheDemoGridRenderTimeIsRecorded)
{
  const marine_colormap::Palette* viridis = marine_colormap::find_palette("viridis");
  ASSERT_NE(viridis, nullptr);
  const BathymetryStyle s = demoStyle();
  grid_map::GridMap grid = flatGrid(1000, 1000, -44.4f, 0.3f);
  std::mt19937 rng(7);
  std::uniform_real_distribution<float> dz(-2.0f, 2.0f);
  std::uniform_real_distribution<float> du(0.05f, 3.0f);
  grid_map::Matrix& z = grid.get("elevation");
  grid_map::Matrix& u = grid.get("uncertainty");
  for(int i = 0; i < 1000; ++i)
    for(int j = 0; j < 1000; ++j)
    {
      z(i, j) = -44.4f + dz(rng);
      u(i, j) = du(rng);
    }
  QImage image;
  const auto start = std::chrono::steady_clock::now();
  ASSERT_TRUE(renderBathymetry(grid, s, *viridis, -59.4, -29.4, image));
  const auto ms = std::chrono::duration_cast<std::chrono::milliseconds>(
    std::chrono::steady_clock::now() - start).count();
  RecordProperty("render_ms_1000x1000", static_cast<int>(ms));
  std::printf("[ bench    ] bathymetry composite of 1000 x 1000 cells: %lld ms\n",
              static_cast<long long>(ms));
  // Recorded, not asserted: the CUBE publishes every 0.5 s, but a wall-clock bound
  // fails on a loaded CI runner for reasons that have nothing to do with the code.
}

// -- settings -----------------------------------------------------------------------

TEST(BathymetrySettings, RoundTripThroughQSettings)
{
  QTemporaryDir dir;
  ASSERT_TRUE(dir.isValid());
  const QString path = dir.path() + "/camp.ini";
  BathymetryStyle style = demoStyle();
  style.colour_layer = "depth";
  style.quality_layer = "tpu";
  style.hillshade_azimuth = 300.0f;
  style.hillshade_altitude = 30.0f;
  style.hillshade_exaggeration = 3.0f;
  style.shade_min = 0.5f;
  style.alpha_floor = 0.1f;
  style.grey_end = 1.5f;
  {
    QSettings settings(path, QSettings::IniFormat);
    settings.beginGroup("MapItem");
    settings.beginGroup("CAMP/Layers/demo/mbes/grid");
    writeBathymetryStyle(settings, style);
  }
  QSettings settings(path, QSettings::IniFormat);
  settings.beginGroup("MapItem");
  settings.beginGroup("CAMP/Layers/demo/mbes/grid");
  const BathymetryStyle back = readBathymetryStyle(settings);
  EXPECT_TRUE(back.enabled);
  EXPECT_EQ(back.colour_layer, "depth");
  EXPECT_EQ(back.quality_layer, "tpu");
  EXPECT_FLOAT_EQ(back.water_surface, -29.4f);
  EXPECT_EQ(back.ramp.kind, OpacityRamp::Kind::Standard);
  EXPECT_FLOAT_EQ(back.ramp.a, 0.5f);
  EXPECT_FLOAT_EQ(back.ramp.b, 0.013f);
  EXPECT_FLOAT_EQ(back.ramp.multiple, 4.0f);
  EXPECT_FLOAT_EQ(back.grey_end, 1.5f);
  EXPECT_FLOAT_EQ(back.alpha_floor, 0.1f);
  EXPECT_TRUE(back.hillshade);
  EXPECT_FLOAT_EQ(back.hillshade_azimuth, 300.0f);
  EXPECT_FLOAT_EQ(back.hillshade_altitude, 30.0f);
  EXPECT_FLOAT_EQ(back.hillshade_exaggeration, 3.0f);
  EXPECT_FLOAT_EQ(back.shade_min, 0.5f);
}

TEST(BathymetrySettings, AbsentIsPlainAndADoubtfulRampFallsBackWhole)
{
  QTemporaryDir dir;
  ASSERT_TRUE(dir.isValid());
  const QString path = dir.path() + "/camp.ini";
  {
    QSettings settings(path, QSettings::IniFormat);
    settings.beginGroup("MapItem");
    settings.beginGroup("x");
    const BathymetryStyle nothing = readBathymetryStyle(settings);
    EXPECT_FALSE(nothing.enabled);
    EXPECT_EQ(nothing.colour_layer, "elevation");
    EXPECT_EQ(nothing.ramp.kind, OpacityRamp::Kind::Standard);
    EXPECT_FLOAT_EQ(nothing.ramp.a, camp::raster::kDefaultStandard.a);
    // the demo profile's seeding, as the INI holds it
    settings.setValue("render_mode", "bathymetry");
    settings.setValue("quality_ramp_kind", "standard");
    settings.setValue("quality_a", "0.5");
    settings.setValue("quality_b", "garbled");      // one bad number: the whole ramp stays default
    settings.setValue("quality_multiple", "4");
    settings.setValue("hillshade_exaggeration", "-1");   // nonsense: default kept
    settings.setValue("alpha_floor", "7");               // clamped
  }
  QSettings settings(path, QSettings::IniFormat);
  settings.beginGroup("MapItem");
  settings.beginGroup("x");
  const BathymetryStyle s = readBathymetryStyle(settings);
  EXPECT_TRUE(s.enabled);
  EXPECT_FLOAT_EQ(s.ramp.multiple, camp::raster::kDefaultTransparentMultiple);
  EXPECT_FLOAT_EQ(s.ramp.b, camp::raster::kDefaultStandard.b);
  EXPECT_FLOAT_EQ(s.hillshade_exaggeration, BathymetryStyle().hillshade_exaggeration);
  EXPECT_FLOAT_EQ(s.alpha_floor, 1.0f);
}

TEST(BathymetrySettings, AStoredManualRampNeedsAPositiveLo)
{
  // A Manual ramp's lo is the reference the quality ratio divides by: lo = 0 would
  // make every cell worst case, so a stored one falls back to the Standard default.
  QTemporaryDir dir;
  ASSERT_TRUE(dir.isValid());
  QSettings settings(dir.path() + "/camp.ini", QSettings::IniFormat);
  settings.beginGroup("MapItem");
  settings.beginGroup("x");
  settings.setValue("render_mode", "bathymetry");
  settings.setValue("quality_ramp_kind", "manual");
  settings.setValue("quality_lo", 0.0);
  settings.setValue("quality_hi", 1.0);
  const BathymetryStyle zero = readBathymetryStyle(settings);
  EXPECT_EQ(zero.ramp.kind, OpacityRamp::Kind::Standard);
  EXPECT_FLOAT_EQ(zero.ramp.a, camp::raster::kDefaultStandard.a);
  settings.setValue("quality_lo", 0.25);
  const BathymetryStyle kept = readBathymetryStyle(settings);
  EXPECT_EQ(kept.ramp.kind, OpacityRamp::Kind::Manual);
  EXPECT_FLOAT_EQ(kept.ramp.lo, 0.25f);
  EXPECT_FLOAT_EQ(kept.ramp.hi, 1.0f);
}
