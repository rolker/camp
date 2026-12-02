#ifndef CAMP_TRACK_CLEAR_H
#define CAMP_TRACK_CLEAR_H

#include <cstddef>
#include <map>
#include <string>

#include "locationposition.h"

namespace camp
{

/// A nav source's history: samples keyed by their time (seconds).
using LocationHistory = std::map<double, LocationPositionHeadingTime>;

/// Clear the drawn track (NavSource's location history) without losing where
/// the platform is: the latest sample with a valid location and the latest
/// sample with a heading are kept (they may be the same one), so the
/// platform's icon stays on the map until the next fix. A heading sample older
/// than the latest location is kept without its location, so exactly one
/// located point remains, and one point draws no line. Returns the number of
/// samples removed.
std::size_t clearTrackHistory(LocationHistory& history);

/// What a "clear tracks" request removed, summed over the platforms.
struct TrackClearCount
{
  std::size_t platforms = 0;
  std::size_t sources = 0;
  std::size_t points = 0;

  TrackClearCount& operator+=(const TrackClearCount& other);
};

/// Human-readable summary, e.g. "cleared 412 track points from 4 nav sources
/// on 4 platforms" (the clear_tracks service's response message).
std::string describe(const TrackClearCount& count);

}  // namespace camp

#endif  // CAMP_TRACK_CLEAR_H
