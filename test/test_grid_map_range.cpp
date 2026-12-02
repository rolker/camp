// The colour range a ROS GridMap layer stretches its palette over: the message's own
// extents by default (the historical behaviour), or a pinned [lo, hi] when the layer's
// settings carry range_mode=manual with range_min/range_max (the keys the live
// coverage layer already persists, camp#142). The demo seeds the pinned range for its
// one fused bathymetry grid so the colours do not shift as new extremes are mapped.
// colourRange() is pure (no GL, no ROS node), so this runs rather than skips.
#include <gtest/gtest.h>
#include <marine_colormap/transfer.hpp>
#include "ros/grids/grid_map.h"

using camp::ros::grids::colourRange;
using marine_colormap::RangeMode;

TEST(GridMapRange, AutoFollowsTheData)
{
  const auto range = colourRange(-46.0, -30.0, RangeMode::Auto, 0.0f, 1.0f);
  EXPECT_DOUBLE_EQ(range.first, -46.0);
  EXPECT_DOUBLE_EQ(range.second, -30.0);
}

TEST(GridMapRange, ManualPinsTheScaleWhateverTheData)
{
  const auto range = colourRange(-46.0, -30.0, RangeMode::Manual, -59.4f, -29.4f);
  EXPECT_FLOAT_EQ(static_cast<float>(range.first), -59.4f);
  EXPECT_FLOAT_EQ(static_cast<float>(range.second), -29.4f);
  // the data lying entirely outside the pinned range changes nothing
  const auto outside = colourRange(5.0, 7.0, RangeMode::Manual, -59.4f, -29.4f);
  EXPECT_FLOAT_EQ(static_cast<float>(outside.first), -59.4f);
  EXPECT_FLOAT_EQ(static_cast<float>(outside.second), -29.4f);
}

TEST(GridMapRange, TheModelOrdersAManualRangeBeforeItIsUsed)
{
  marine_colormap::RangeModel model;
  model.set_manual(-29.4f, -59.4f);   // inverted by the operator
  const auto range = colourRange(0.0, 1.0, model.mode(), model.lo(), model.hi());
  EXPECT_LT(range.first, range.second);
  model.reset();
  const auto back = colourRange(2.0, 3.0, model.mode(), model.lo(), model.hi());
  EXPECT_DOUBLE_EQ(back.first, 2.0);
  EXPECT_DOUBLE_EQ(back.second, 3.0);
}
