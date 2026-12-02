#include "platform_manager/track_clear.h"

#include <cmath>
#include <sstream>

namespace camp
{

std::size_t clearTrackHistory(LocationHistory& history)
{
  const std::size_t before = history.size();
  auto latest_location = history.end();
  auto latest_heading = history.end();
  for (auto it = history.begin(); it != history.end(); ++it)
  {
    if (it->second.location.isValid())
      latest_location = it;
    if (!std::isnan(it->second.heading))
      latest_heading = it;
  }

  LocationHistory kept;
  if (latest_location != history.end())
    kept.insert(*latest_location);
  if (latest_heading != history.end() && latest_heading != latest_location)
  {
    // Kept for its heading only. A sample that has both (a GeoPose, or a fix and
    // an orientation with one stamp) but is older than the latest location would
    // otherwise leave a second located point, and two points draw a line.
    LocationPositionHeadingTime heading_only = latest_heading->second;
    heading_only.location = QGeoCoordinate();
    heading_only.pos = QPointF();
    kept.emplace(latest_heading->first, heading_only);
  }
  history.swap(kept);
  return before - history.size();
}

TrackClearCount& TrackClearCount::operator+=(const TrackClearCount& other)
{
  platforms += other.platforms;
  sources += other.sources;
  points += other.points;
  return *this;
}

namespace
{

std::string plural(std::size_t n, const char* word)
{
  std::ostringstream out;
  out << n << ' ' << word << (n == 1 ? "" : "s");
  return out.str();
}

}  // namespace

std::string describe(const TrackClearCount& count)
{
  return "cleared " + plural(count.points, "track point") + " from " +
         plural(count.sources, "nav source") + " on " +
         plural(count.platforms, "platform");
}

}  // namespace camp
