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
  if (latest_heading != history.end())
    kept.insert(*latest_heading);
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
