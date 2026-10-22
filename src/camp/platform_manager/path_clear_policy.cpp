#include "platform_manager/path_clear_policy.h"

#include <algorithm>
#include <cctype>
#include <cmath>

namespace camp
{

const char* toString(PathClearReason reason)
{
  switch (reason)
  {
    case PathClearReason::None:
      return "none";
    case PathClearReason::LeftAutonomous:
      return "piloting mode left autonomous";
    case PathClearReason::NavigationEnded:
      return "navigation ended";
    case PathClearReason::TaskChanged:
      return "navigation task finished or changed";
    case PathClearReason::HeartbeatStale:
      return "platform stale (no heartbeat)";
    case PathClearReason::PathAge:
      return "path older than the maximum age";
  }
  return "unknown";
}

double sanitizeSeconds(double value, bool parsed_ok, double fallback)
{
  if (!parsed_ok || !std::isfinite(value) || value < 0.0)
    return fallback;
  return value;
}

PathClearPolicy::PathClearPolicy(PathClearSettings settings)
  : settings_(settings)
{
}

bool PathClearPolicy::isAutonomousMode(const std::string& mode)
{
  std::string m;
  for (char c : mode)
    if (!std::isspace(static_cast<unsigned char>(c)))
      m.push_back(static_cast<char>(std::tolower(static_cast<unsigned char>(c))));
  return m == "autonomous" || m == "auto" || m == "autonomy" || m == "survey";
}

void PathClearPolicy::onPath(double now, bool has_poses)
{
  pending_ = false;
  pending_reason_ = PathClearReason::None;
  has_path_ = has_poses;
  path_time_ = now;
  path_task_ = has_poses ? current_task_ : std::string();
  unattributed_ = has_poses;
}

PathClearReason PathClearPolicy::onPilotingMode(double now,
                                                const std::string& mode)
{
  heartbeat_seen_ = true;
  heartbeat_time_ = now;
  if (mode.empty())
    return PathClearReason::None;  // no information, not a transition
  const bool was_autonomous = isAutonomousMode(last_mode_);
  last_mode_ = mode;
  if (has_path_ && was_autonomous && !isAutonomousMode(mode))
    return clear(PathClearReason::LeftAutonomous);
  return PathClearReason::None;
}

PathClearReason PathClearPolicy::onTaskFeedback(
    double now, const std::string& current_task,
    const std::vector<PathTaskState>& tasks)
{
  const std::string previous = current_task_;
  current_task_ = current_task;
  if (!has_path_)
    return PathClearReason::None;

  const bool ended = current_task.empty() || tasks.empty();
  if (ended)
  {
    // A path that arrived with no mission running, followed by no mission:
    // the task rule knows nothing about it.
    if (path_task_.empty() && previous.empty())
      return PathClearReason::None;
    if (unattributed_)
    {
      return defer(now, PathClearReason::NavigationEnded);
    }
    return clear(PathClearReason::NavigationEnded);
  }

  if (unattributed_)
  {
    // First feedback naming a task since the path arrived: adopt it.
    path_task_ = current_task;
    unattributed_ = false;
    pending_ = false;
    pending_reason_ = PathClearReason::None;
    return PathClearReason::None;
  }

  if (path_task_ == current_task)
  {
    const bool done = std::any_of(
        tasks.begin(), tasks.end(), [&](const PathTaskState& t) {
          return t.id == current_task && t.done;
        });
    if (done)
    {
      return defer(now, PathClearReason::TaskChanged);
    }
    // Back on (or still on) the path's task and not done: keep it.
    pending_ = false;
    pending_reason_ = PathClearReason::None;
    return PathClearReason::None;
  }

  // Another task is current. Its path normally follows shortly and replaces
  // this one; if it does not, clear after the grace period.
  return defer(now, PathClearReason::TaskChanged);
}

PathClearReason PathClearPolicy::poll(double now)
{
  if (!has_path_)
    return PathClearReason::None;
  if (pending_ && now >= pending_deadline_)
    return clear(pending_reason_);
  if (settings_.heartbeat_stale_timeout > 0.0 && heartbeat_seen_)
  {
    // A path is as good a sign of life as a heartbeat.
    const double last_heard = std::max(heartbeat_time_, path_time_);
    if (now - last_heard > settings_.heartbeat_stale_timeout)
      return clear(PathClearReason::HeartbeatStale);
  }
  if (settings_.max_path_age > 0.0 && now - path_time_ > settings_.max_path_age)
    return clear(PathClearReason::PathAge);
  return PathClearReason::None;
}

PathClearReason PathClearPolicy::defer(double now, PathClearReason reason)
{
  if (!(settings_.task_change_grace > 0.0))
    return clear(reason);
  // Keep the earliest deadline: feedback repeats many times a second while a
  // task runs, and re-arming on each one would postpone the clear forever.
  if (pending_)
    return PathClearReason::None;
  pending_ = true;
  pending_reason_ = reason;
  pending_deadline_ = now + settings_.task_change_grace;
  return PathClearReason::None;
}

PathClearReason PathClearPolicy::clear(PathClearReason reason)
{
  has_path_ = false;
  unattributed_ = false;
  path_task_.clear();
  pending_ = false;
  pending_reason_ = PathClearReason::None;
  return reason;
}

}  // namespace camp
