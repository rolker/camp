#ifndef CAMP_PATH_CLEAR_POLICY_H
#define CAMP_PATH_CLEAR_POLICY_H

#include <string>
#include <vector>

namespace camp
{

/// Why a drawn planned path was cleared. None means "keep it".
enum class PathClearReason
{
  None,
  /// The piloting mode went from autonomous to a known non-autonomous mode
  /// (standby, manual, ...): nothing is following the path any more.
  LeftAutonomous,
  /// The mission's navigation ended: the current navigation task went empty
  /// or the task list was cleared.
  NavigationEnded,
  /// The navigation task the path belonged to finished or was replaced, and
  /// no new path arrived within the grace period.
  TaskChanged,
  /// No heartbeat (and no path) from the platform for the stale timeout.
  HeartbeatStale,
  /// The path itself is older than the optional maximum age.
  PathAge,
};

const char* toString(PathClearReason reason);

/// Timeouts, all in seconds. For the two backstops a value <= 0 disables the
/// rule.
struct PathClearSettings
{
  /// After the path's navigation task finishes or changes, how long to keep
  /// the old path waiting for the next task's path to replace it. Avoids a
  /// blank between a task change and its new path. 0 clears at once.
  double task_change_grace = 5.0;
  /// Clear when neither a heartbeat nor a path has arrived for this long.
  /// Deliberately much longer than the helm panel's red threshold (5 s) so an
  /// ordinary radio dropout does not blank the line. Only applies once a
  /// heartbeat has been seen.
  double heartbeat_stale_timeout = 30.0;
  /// Clear a path older than this regardless of anything else. Off by
  /// default: a single long survey line is published once and stays valid for
  /// its whole run, so any default age would blank a valid line.
  double max_path_age = 0.0;
};

/// Return value if it is a finite number >= 0, otherwise fallback. Used to
/// sanitize settings read from QSettings (which field operators edit by hand).
double sanitizeSeconds(double value, bool parsed_ok, double fallback);

/// The id and done flag of one task from a TaskFeedback.
struct PathTaskState
{
  std::string id;
  bool done = false;
};

/// Decides when the planned path CAMP draws for a platform
/// (`<ns>/received_global_plan`) no longer applies. Pure: no Qt, no ROS, time
/// is passed in (monotonic seconds) so every rule is unit-testable.
///
/// The caller feeds it every path, heartbeat piloting mode and task feedback,
/// calls poll() periodically, and clears the drawn path whenever any call
/// returns a reason other than None. A returned reason also resets the
/// policy's own "path is drawn" state, so it is reported once.
///
/// Rules:
///  1. Mode: clear on a transition from an autonomous piloting mode to a known
///     non-autonomous one. An empty mode (heartbeat without the key) is "no
///     information" and changes nothing. Repeated identical heartbeats never
///     clear. No transition is inferred from the first mode seen.
///  2. Tasks: a path belongs to the current navigation task. When feedback
///     says navigation ended (empty current task or empty task list) the path
///     is cleared at once; when the owning task is marked done or another task
///     becomes current, the clear is deferred by task_change_grace and
///     cancelled by any new path. A path that no feedback naming a current
///     task has followed yet is ambiguous (the old task's last path, or the
///     next task's first: the path and the feedback are separate topics), so
///     it gets the benefit of the doubt: the next feedback naming a task
///     adopts it, and a navigation end only clears it after the grace period.
///     A path that arrived with no mission running is left to rules 1 and 3.
///  3. Backstops (poll): heartbeat staleness and the optional max path age.
class PathClearPolicy
{
public:
  explicit PathClearPolicy(PathClearSettings settings = PathClearSettings());

  /// A path message arrived. has_poses false (an empty Path) clears the
  /// drawing by itself; the policy just forgets the path.
  void onPath(double now, bool has_poses);

  /// A heartbeat arrived carrying this piloting_mode ("" if it had none).
  PathClearReason onPilotingMode(double now, const std::string& mode);

  /// A TaskFeedback arrived.
  PathClearReason onTaskFeedback(double now, const std::string& current_task,
                                 const std::vector<PathTaskState>& tasks);

  /// Time-based rules: deferred task clears and the backstops.
  PathClearReason poll(double now);

  bool hasPath() const { return has_path_; }
  bool clearPending() const { return pending_; }
  const PathClearSettings& settings() const { return settings_; }

  /// Piloting modes that mean "the autonomy is driving", matching the set
  /// rqt_boat_state groups as autonomy.
  static bool isAutonomousMode(const std::string& mode);

private:
  PathClearReason clear(PathClearReason reason);
  PathClearReason defer(double now, PathClearReason reason);

  PathClearSettings settings_;

  bool has_path_ = false;
  double path_time_ = 0.0;
  /// Navigation task current when the path arrived ("" = none known).
  std::string path_task_;
  /// The path has not yet been seen by a feedback naming a current task, so
  /// which task it belongs to is not known yet (see rule 2).
  bool unattributed_ = false;

  std::string last_mode_;  // last non-empty piloting mode
  bool heartbeat_seen_ = false;
  double heartbeat_time_ = 0.0;

  std::string current_task_;  // from the last task feedback

  bool pending_ = false;
  double pending_deadline_ = 0.0;
  PathClearReason pending_reason_ = PathClearReason::None;
};

}  // namespace camp

#endif  // CAMP_PATH_CLEAR_POLICY_H
