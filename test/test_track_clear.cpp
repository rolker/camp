// camp::clearTrackHistory clears the track CAMP draws behind a platform (the
// NavSource location history, kept for two hours) on the clear_tracks service
// or the Settings > Clear tracks menu action. The platform must stay on the
// map: its icon is drawn at the latest valid location and heading, so those
// survive the clear and nothing else does.

#include <gtest/gtest.h>

#include <cmath>
#include <limits>

#include "platform_manager/track_clear.h"

using camp::clearTrackHistory;
using camp::describe;
using camp::LocationHistory;
using camp::TrackClearCount;

namespace
{

LocationPositionHeadingTime fix(double time, double lat, double lon,
                                float heading = std::nanf(""))
{
  LocationPositionHeadingTime sample;
  sample.time = time;
  sample.location = QGeoCoordinate(lat, lon);
  sample.pos = QPointF(lon, lat);
  sample.heading = heading;
  return sample;
}

LocationPositionHeadingTime headingOnly(double time, float heading)
{
  LocationPositionHeadingTime sample;
  sample.time = time;
  sample.heading = heading;
  return sample;
}

}  // namespace

TEST(TrackClear, EmptyHistoryRemovesNothing)
{
  LocationHistory history;
  EXPECT_EQ(0u, clearTrackHistory(history));
  EXPECT_TRUE(history.empty());
}

TEST(TrackClear, KeepsOnlyTheLatestFix)
{
  LocationHistory history;
  for (int i = 0; i < 10; ++i)
    history[i] = fix(i, 43.0 + i * 1e-4, -70.7, 90.0f);
  EXPECT_EQ(9u, clearTrackHistory(history));
  ASSERT_EQ(1u, history.size());
  EXPECT_DOUBLE_EQ(9.0, history.begin()->first);
  EXPECT_DOUBLE_EQ(43.0009, history.begin()->second.location.latitude());
  EXPECT_FLOAT_EQ(90.0f, history.begin()->second.heading);
}

TEST(TrackClear, KeepsTheLatestLocationAndTheLatestHeadingWhenSeparate)
{
  // position and orientation on separate topics: a source's latest heading
  // sample often has no location, and its latest location no heading
  LocationHistory history;
  history[1.0] = fix(1.0, 43.0, -70.7);
  history[1.5] = headingOnly(1.5, 10.0f);
  history[2.0] = fix(2.0, 43.1, -70.7);
  history[2.5] = headingOnly(2.5, 20.0f);
  history[3.0] = fix(3.0, 43.2, -70.7);
  history[3.5] = headingOnly(3.5, 30.0f);
  EXPECT_EQ(4u, clearTrackHistory(history));
  ASSERT_EQ(2u, history.size());
  ASSERT_EQ(1u, history.count(3.0));
  ASSERT_EQ(1u, history.count(3.5));
  EXPECT_DOUBLE_EQ(43.2, history[3.0].location.latitude());
  EXPECT_FLOAT_EQ(30.0f, history[3.5].heading);
}

TEST(TrackClear, AnOlderHeadingSampleWithALocationLeavesOnePointToDraw)
{
  // A GeoPose sample (or a fix and an orientation with one stamp) carries both a
  // location and a heading. When it is the latest heading but an older location
  // than the latest fix, keeping it whole would leave two located points, and
  // NavSource::shapes() draws a line between them. Its heading must survive; its
  // location must not.
  LocationHistory history;
  history[1.0] = fix(1.0, 43.0, -70.7, 10.0f);
  history[2.0] = fix(2.0, 43.1, -70.7, 20.0f);
  history[3.0] = fix(3.0, 43.2, -70.7);   // position only, no heading
  EXPECT_EQ(1u, clearTrackHistory(history));
  std::size_t located = 0;
  for (const auto& sample : history)
    located += sample.second.location.isValid() ? 1 : 0;
  EXPECT_EQ(1u, located) << "more than one located point: a line is drawn";
  // NavSource::location() and heading(): the newest sample with each
  ASSERT_EQ(1u, history.count(3.0));
  EXPECT_DOUBLE_EQ(43.2, history[3.0].location.latitude());
  ASSERT_EQ(1u, history.count(2.0));
  EXPECT_FLOAT_EQ(20.0f, history[2.0].heading);
  EXPECT_FALSE(history[2.0].location.isValid());
  // a second clear changes nothing
  EXPECT_EQ(0u, clearTrackHistory(history));
  EXPECT_EQ(2u, history.size());
}

TEST(TrackClear, AHistoryWithNoValidLocationKeepsItsHeading)
{
  LocationHistory history;
  history[1.0] = headingOnly(1.0, 10.0f);
  history[2.0] = headingOnly(2.0, 20.0f);
  EXPECT_EQ(1u, clearTrackHistory(history));
  ASSERT_EQ(1u, history.size());
  EXPECT_FLOAT_EQ(20.0f, history.begin()->second.heading);
}

TEST(TrackClear, ASampleWithNeitherIsDropped)
{
  LocationHistory history;
  history[1.0] = LocationPositionHeadingTime();
  history[2.0] = LocationPositionHeadingTime();
  EXPECT_EQ(2u, clearTrackHistory(history));
  EXPECT_TRUE(history.empty());
}

TEST(TrackClear, ClearingTwiceRemovesNothingTheSecondTime)
{
  LocationHistory history;
  for (int i = 0; i < 5; ++i)
    history[i] = fix(i, 43.0, -70.7 + i * 1e-4, 45.0f);
  EXPECT_EQ(4u, clearTrackHistory(history));
  EXPECT_EQ(0u, clearTrackHistory(history));
  EXPECT_EQ(1u, history.size());
}

TEST(TrackClear, CountsSumAndDescribe)
{
  TrackClearCount total;
  EXPECT_EQ("cleared 0 track points from 0 nav sources on 0 platforms",
            describe(total));
  total += TrackClearCount{1, 1, 1};
  EXPECT_EQ("cleared 1 track point from 1 nav source on 1 platform",
            describe(total));
  total += TrackClearCount{1, 2, 411};
  EXPECT_EQ(2u, total.platforms);
  EXPECT_EQ(3u, total.sources);
  EXPECT_EQ(412u, total.points);
  EXPECT_EQ("cleared 412 track points from 3 nav sources on 2 platforms",
            describe(total));
}
