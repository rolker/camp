// camp::PathClearPolicy decides when the planned path CAMP draws for a
// platform (<ns>/received_global_plan) stops applying.
//
// The publisher only ever replaces that path, never clears it, so before this
// policy the last transit line stayed on the map forever: after a mission
// ended, after the boat went to manual partway through a transit, and after a
// sim teleport/reset. These tests pin the rules, and just as much the cases
// that must NOT clear a valid line (repeated heartbeats, the gap between a
// task change and its new path, a path that races its own task feedback).

#include <gtest/gtest.h>

#include <cmath>
#include <limits>
#include <string>
#include <vector>

#include "platform_manager/path_clear_policy.h"

using camp::PathClearPolicy;
using camp::PathClearReason;
using camp::PathClearSettings;
using camp::PathTaskState;

namespace
{

std::vector<PathTaskState> tasks(std::initializer_list<PathTaskState> list)
{
  return std::vector<PathTaskState>(list);
}

const std::vector<PathTaskState> kTransitA = {{"transit_a", false}};
const std::vector<PathTaskState> kTransitAB = {{"transit_a", false},
                                               {"transit_b", false}};

PathClearSettings backstopsOff()
{
  PathClearSettings s;
  s.heartbeat_stale_timeout = 0.0;
  s.max_path_age = 0.0;
  return s;
}

}  // namespace

// ---- Rule 1: piloting mode -------------------------------------------------

TEST(PathClearPolicyMode, AutonomousToManualClears)
{
  PathClearPolicy policy(backstopsOff());
  EXPECT_EQ(PathClearReason::None, policy.onPilotingMode(0.0, "autonomous"));
  policy.onPath(1.0, true);
  EXPECT_EQ(PathClearReason::LeftAutonomous,
            policy.onPilotingMode(2.0, "manual"));
  EXPECT_FALSE(policy.hasPath());
}

TEST(PathClearPolicyMode, AutonomousToStandbyClears)
{
  PathClearPolicy policy(backstopsOff());
  policy.onPilotingMode(0.0, "autonomous");
  policy.onPath(1.0, true);
  EXPECT_EQ(PathClearReason::LeftAutonomous,
            policy.onPilotingMode(2.0, "standby"));
}

TEST(PathClearPolicyMode, RepeatedIdenticalHeartbeatsNeverClear)
{
  PathClearPolicy policy(backstopsOff());
  policy.onPilotingMode(0.0, "autonomous");
  policy.onPath(0.5, true);
  for (int i = 1; i <= 100; ++i)
    EXPECT_EQ(PathClearReason::None,
              policy.onPilotingMode(i * 0.1, "autonomous"));
  EXPECT_TRUE(policy.hasPath());
}

TEST(PathClearPolicyMode, RepeatedNonAutonomousHeartbeatsClearOnlyOnce)
{
  PathClearPolicy policy(backstopsOff());
  policy.onPilotingMode(0.0, "autonomous");
  policy.onPath(0.5, true);
  EXPECT_EQ(PathClearReason::LeftAutonomous,
            policy.onPilotingMode(1.0, "standby"));
  EXPECT_EQ(PathClearReason::None, policy.onPilotingMode(2.0, "standby"));
  EXPECT_EQ(PathClearReason::None, policy.onPilotingMode(3.0, "standby"));
}

TEST(PathClearPolicyMode, PathWhileStandbyIsKeptUntilATransition)
{
  // The mission can run (and the controller plan) while the helm is in
  // standby; the operator may want to see the plan before engaging. Only a
  // transition AWAY from autonomous clears.
  PathClearPolicy policy(backstopsOff());
  policy.onPilotingMode(0.0, "standby");
  policy.onPath(1.0, true);
  EXPECT_EQ(PathClearReason::None, policy.onPilotingMode(2.0, "standby"));
  EXPECT_TRUE(policy.hasPath());
  EXPECT_EQ(PathClearReason::None, policy.onPilotingMode(3.0, "autonomous"));
  EXPECT_EQ(PathClearReason::LeftAutonomous,
            policy.onPilotingMode(4.0, "standby"));
}

TEST(PathClearPolicyMode, EmptyModeIsNoInformation)
{
  // A heartbeat without the piloting_mode key must neither clear nor erase
  // the remembered mode.
  PathClearPolicy policy(backstopsOff());
  policy.onPilotingMode(0.0, "autonomous");
  policy.onPath(1.0, true);
  EXPECT_EQ(PathClearReason::None, policy.onPilotingMode(2.0, ""));
  EXPECT_TRUE(policy.hasPath());
  EXPECT_EQ(PathClearReason::LeftAutonomous,
            policy.onPilotingMode(3.0, "manual"));
}

TEST(PathClearPolicyMode, FirstModeSeenIsNotATransition)
{
  PathClearPolicy policy(backstopsOff());
  policy.onPath(0.0, true);
  EXPECT_EQ(PathClearReason::None, policy.onPilotingMode(1.0, "manual"));
  EXPECT_TRUE(policy.hasPath());
}

TEST(PathClearPolicyMode, AutonomyAliasesCount)
{
  EXPECT_TRUE(PathClearPolicy::isAutonomousMode("autonomous"));
  EXPECT_TRUE(PathClearPolicy::isAutonomousMode(" Autonomous "));
  EXPECT_TRUE(PathClearPolicy::isAutonomousMode("survey"));
  EXPECT_FALSE(PathClearPolicy::isAutonomousMode("standby"));
  EXPECT_FALSE(PathClearPolicy::isAutonomousMode("manual"));
  EXPECT_FALSE(PathClearPolicy::isAutonomousMode(""));
}

TEST(PathClearPolicyMode, NoPathNoClear)
{
  PathClearPolicy policy(backstopsOff());
  policy.onPilotingMode(0.0, "autonomous");
  EXPECT_EQ(PathClearReason::None, policy.onPilotingMode(1.0, "manual"));
}

// ---- Rule 2: mission tasks -------------------------------------------------

TEST(PathClearPolicyTasks, EmptyCurrentTaskClearsAtOnce)
{
  // navigatorDone publishes current_navigation_task == "" with the final
  // task list: the mission is over.
  PathClearPolicy policy(backstopsOff());
  policy.onTaskFeedback(0.0, "transit_a", kTransitA);
  policy.onPath(0.5, true);
  policy.onTaskFeedback(1.0, "transit_a", kTransitA);
  EXPECT_EQ(PathClearReason::NavigationEnded,
            policy.onTaskFeedback(2.0, "", tasks({{"transit_a", true}})));
  EXPECT_FALSE(policy.hasPath());
}

TEST(PathClearPolicyTasks, EmptyTaskListClearsAtOnce)
{
  PathClearPolicy policy(backstopsOff());
  policy.onTaskFeedback(0.0, "transit_a", kTransitA);
  policy.onPath(0.5, true);
  policy.onTaskFeedback(1.0, "transit_a", kTransitA);
  EXPECT_EQ(PathClearReason::NavigationEnded,
            policy.onTaskFeedback(2.0, "transit_a", {}));
}

TEST(PathClearPolicyTasks, RepeatedFeedbackForTheRunningTaskKeepsThePath)
{
  PathClearPolicy policy(backstopsOff());
  policy.onTaskFeedback(0.0, "transit_a", kTransitA);
  policy.onPath(0.5, true);
  for (int i = 1; i <= 200; ++i)
  {
    EXPECT_EQ(PathClearReason::None,
              policy.onTaskFeedback(i * 0.1, "transit_a", kTransitA));
    EXPECT_EQ(PathClearReason::None, policy.poll(i * 0.1));
  }
  EXPECT_TRUE(policy.hasPath());
}

TEST(PathClearPolicyTasks, NewTaskThenNewPathDoesNotBlank)
{
  // The normal task change: feedback names the next task, its path follows
  // within the grace period and replaces the old one. No blank in between.
  PathClearPolicy policy(backstopsOff());
  policy.onTaskFeedback(0.0, "transit_a", kTransitAB);
  policy.onPath(0.5, true);
  policy.onTaskFeedback(1.0, "transit_a", kTransitAB);

  EXPECT_EQ(PathClearReason::None,
            policy.onTaskFeedback(10.0, "transit_b",
                                  tasks({{"transit_a", true},
                                         {"transit_b", false}})));
  EXPECT_TRUE(policy.hasPath());
  EXPECT_TRUE(policy.clearPending());
  EXPECT_EQ(PathClearReason::None, policy.poll(11.0));

  policy.onPath(12.0, true);  // transit_b's path
  EXPECT_FALSE(policy.clearPending());
  EXPECT_EQ(PathClearReason::None, policy.poll(100.0));
  EXPECT_EQ(PathClearReason::None,
            policy.onTaskFeedback(100.0, "transit_b",
                                  tasks({{"transit_a", true},
                                         {"transit_b", false}})));
  EXPECT_TRUE(policy.hasPath());
}

TEST(PathClearPolicyTasks, NewTaskWithoutAPathClearsAfterGrace)
{
  // e.g. the next task is a hover that never publishes a path.
  PathClearSettings s = backstopsOff();
  s.task_change_grace = 5.0;
  PathClearPolicy policy(s);
  policy.onTaskFeedback(0.0, "transit_a", kTransitAB);
  policy.onPath(0.5, true);
  policy.onTaskFeedback(1.0, "transit_a", kTransitAB);
  policy.onTaskFeedback(10.0, "hover_b", kTransitAB);
  EXPECT_EQ(PathClearReason::None, policy.poll(14.9));
  EXPECT_EQ(PathClearReason::TaskChanged, policy.poll(15.0));
  EXPECT_FALSE(policy.hasPath());
}

TEST(PathClearPolicyTasks, RepeatedFeedbackDoesNotPostponeTheDeferredClear)
{
  PathClearSettings s = backstopsOff();
  s.task_change_grace = 5.0;
  PathClearPolicy policy(s);
  policy.onTaskFeedback(0.0, "transit_a", kTransitAB);
  policy.onPath(0.5, true);
  policy.onTaskFeedback(1.0, "transit_a", kTransitAB);
  for (int i = 0; i < 50; ++i)
    policy.onTaskFeedback(10.0 + i * 0.1, "hover_b", kTransitAB);
  EXPECT_EQ(PathClearReason::TaskChanged, policy.poll(15.0));
}

TEST(PathClearPolicyTasks, OwningTaskMarkedDoneDefersTheClear)
{
  PathClearSettings s = backstopsOff();
  s.task_change_grace = 5.0;
  PathClearPolicy policy(s);
  policy.onTaskFeedback(0.0, "transit_a", kTransitA);
  policy.onPath(0.5, true);
  policy.onTaskFeedback(1.0, "transit_a", kTransitA);
  EXPECT_EQ(PathClearReason::None,
            policy.onTaskFeedback(2.0, "transit_a", tasks({{"transit_a", true}})));
  EXPECT_TRUE(policy.clearPending());
  EXPECT_EQ(PathClearReason::TaskChanged, policy.poll(7.0));
}

TEST(PathClearPolicyTasks, ZeroGraceClearsAtOnceOnTaskChange)
{
  PathClearSettings s = backstopsOff();
  s.task_change_grace = 0.0;
  PathClearPolicy policy(s);
  policy.onTaskFeedback(0.0, "transit_a", kTransitAB);
  policy.onPath(0.5, true);
  policy.onTaskFeedback(1.0, "transit_a", kTransitAB);
  EXPECT_EQ(PathClearReason::TaskChanged,
            policy.onTaskFeedback(2.0, "transit_b", kTransitAB));
}

TEST(PathClearPolicyTasks, PathRacingAheadOfItsFeedbackIsAdopted)
{
  // The path and the task feedback are separate topics: transit_b's path can
  // land before the feedback that names transit_b. It must not be cleared as
  // transit_a's leftover.
  PathClearSettings s = backstopsOff();
  s.task_change_grace = 5.0;
  PathClearPolicy policy(s);
  policy.onTaskFeedback(0.0, "transit_a", kTransitAB);
  policy.onPath(0.5, true);
  policy.onTaskFeedback(1.0, "transit_a", kTransitAB);
  policy.onPath(9.9, true);  // transit_b's path, early
  EXPECT_EQ(PathClearReason::None,
            policy.onTaskFeedback(10.0, "transit_b", kTransitAB));
  EXPECT_FALSE(policy.clearPending());
  EXPECT_EQ(PathClearReason::None, policy.poll(60.0));
  EXPECT_TRUE(policy.hasPath());
}

TEST(PathClearPolicyTasks, PathRacingAheadOfAReplacedGoalSurvivesTheOldDone)
{
  // replace_task: the old goal's one-shot "done" (current == "") can arrive
  // after the new goal's first path. Defer instead of clearing; the next
  // feedback naming a task adopts the path.
  PathClearSettings s = backstopsOff();
  s.task_change_grace = 5.0;
  PathClearPolicy policy(s);
  policy.onTaskFeedback(0.0, "transit_a", kTransitA);
  policy.onPath(0.5, true);
  policy.onTaskFeedback(1.0, "transit_a", kTransitA);
  policy.onPath(9.9, true);  // new goal's path
  EXPECT_EQ(PathClearReason::None,
            policy.onTaskFeedback(10.0, "", tasks({{"transit_a", true}})));
  EXPECT_TRUE(policy.clearPending());
  EXPECT_EQ(PathClearReason::None,
            policy.onTaskFeedback(10.5, "transit_c", tasks({{"transit_c", false}})));
  EXPECT_FALSE(policy.clearPending());
  EXPECT_EQ(PathClearReason::None, policy.poll(60.0));
  EXPECT_TRUE(policy.hasPath());
}

TEST(PathClearPolicyTasks, AmbiguousPathAtMissionEndClearsAfterGrace)
{
  // The same race when nothing follows: the mission really ended.
  PathClearSettings s = backstopsOff();
  s.task_change_grace = 5.0;
  PathClearPolicy policy(s);
  policy.onTaskFeedback(0.0, "transit_a", kTransitA);
  policy.onPath(0.5, true);
  policy.onTaskFeedback(1.0, "transit_a", kTransitA);
  policy.onPath(9.9, true);
  policy.onTaskFeedback(10.0, "", tasks({{"transit_a", true}}));
  EXPECT_EQ(PathClearReason::NavigationEnded, policy.poll(15.0));
}

TEST(PathClearPolicyTasks, PathWithNoMissionIsLeftAlone)
{
  // A path from a goal sent outside the mission manager: the task rule knows
  // nothing about it.
  PathClearPolicy policy(backstopsOff());
  policy.onPath(0.0, true);
  EXPECT_EQ(PathClearReason::None, policy.onTaskFeedback(1.0, "", {}));
  EXPECT_EQ(PathClearReason::None, policy.poll(100.0));
  EXPECT_TRUE(policy.hasPath());
}

TEST(PathClearPolicyTasks, FirstFeedbackAfterPathAdoptsIt)
{
  // CAMP started mid-mission: the path arrived before any feedback.
  PathClearPolicy policy(backstopsOff());
  policy.onPath(0.0, true);
  EXPECT_EQ(PathClearReason::None,
            policy.onTaskFeedback(1.0, "transit_a", kTransitA));
  EXPECT_EQ(PathClearReason::NavigationEnded,
            policy.onTaskFeedback(2.0, "", kTransitA));
}

TEST(PathClearPolicyTasks, EmptyPathMessageForgetsThePath)
{
  PathClearPolicy policy(backstopsOff());
  policy.onPilotingMode(0.0, "autonomous");
  policy.onPath(0.5, true);
  policy.onPath(1.0, false);
  EXPECT_FALSE(policy.hasPath());
  EXPECT_EQ(PathClearReason::None, policy.onPilotingMode(2.0, "manual"));
}

TEST(PathClearPolicyTasks, NewPathCancelsAPendingClear)
{
  PathClearSettings s = backstopsOff();
  s.task_change_grace = 5.0;
  PathClearPolicy policy(s);
  policy.onTaskFeedback(0.0, "transit_a", kTransitAB);
  policy.onPath(0.5, true);
  policy.onTaskFeedback(1.0, "transit_a", kTransitAB);
  policy.onTaskFeedback(2.0, "transit_b", kTransitAB);
  ASSERT_TRUE(policy.clearPending());
  policy.onPath(3.0, true);
  EXPECT_FALSE(policy.clearPending());
  EXPECT_EQ(PathClearReason::None, policy.poll(10.0));
}

// ---- Rule 3: backstops -----------------------------------------------------

TEST(PathClearPolicyBackstop, StaleHeartbeatClearsAfterTimeout)
{
  PathClearSettings s;
  s.heartbeat_stale_timeout = 30.0;
  PathClearPolicy policy(s);
  policy.onPilotingMode(0.0, "autonomous");
  policy.onPath(1.0, true);
  EXPECT_EQ(PathClearReason::None, policy.poll(30.9));
  EXPECT_EQ(PathClearReason::HeartbeatStale, policy.poll(31.1));
}

TEST(PathClearPolicyBackstop, ShortDropoutKeepsThePath)
{
  // An ordinary radio dropout (helm panel goes red at 5 s) must not blank it.
  PathClearPolicy policy;  // defaults
  policy.onPilotingMode(0.0, "autonomous");
  policy.onPath(0.0, true);
  EXPECT_EQ(PathClearReason::None, policy.poll(15.0));
  policy.onPilotingMode(15.0, "autonomous");
  EXPECT_EQ(PathClearReason::None, policy.poll(40.0));
  EXPECT_TRUE(policy.hasPath());
}

TEST(PathClearPolicyBackstop, NoHeartbeatEverMeansNoStaleRule)
{
  PathClearPolicy policy;  // defaults
  policy.onPath(0.0, true);
  EXPECT_EQ(PathClearReason::None, policy.poll(1000.0));
}

TEST(PathClearPolicyBackstop, LongValidLineSurvivesByDefault)
{
  // A single survey line published once and followed for an hour, with the
  // heartbeat alive: nothing in the defaults may clear it.
  PathClearPolicy policy;  // defaults
  policy.onTaskFeedback(0.0, "line_1", tasks({{"line_1", false}}));
  policy.onPilotingMode(0.0, "autonomous");
  policy.onPath(0.5, true);
  for (int t = 1; t <= 3600; ++t)
  {
    ASSERT_EQ(PathClearReason::None, policy.onPilotingMode(t, "autonomous"));
    ASSERT_EQ(PathClearReason::None,
              policy.onTaskFeedback(t, "line_1", tasks({{"line_1", false}})));
    ASSERT_EQ(PathClearReason::None, policy.poll(t));
  }
  EXPECT_TRUE(policy.hasPath());
}

TEST(PathClearPolicyBackstop, MaxPathAgeWhenEnabled)
{
  PathClearSettings s = backstopsOff();
  s.max_path_age = 60.0;
  PathClearPolicy policy(s);
  policy.onPath(0.0, true);
  EXPECT_EQ(PathClearReason::None, policy.poll(59.0));
  EXPECT_EQ(PathClearReason::PathAge, policy.poll(61.0));
}

TEST(PathClearPolicySettings, SanitizeSeconds)
{
  EXPECT_DOUBLE_EQ(12.0, camp::sanitizeSeconds(12.0, true, 5.0));
  EXPECT_DOUBLE_EQ(0.0, camp::sanitizeSeconds(0.0, true, 5.0));
  EXPECT_DOUBLE_EQ(5.0, camp::sanitizeSeconds(12.0, false, 5.0));
  EXPECT_DOUBLE_EQ(5.0, camp::sanitizeSeconds(-1.0, true, 5.0));
  EXPECT_DOUBLE_EQ(
      5.0, camp::sanitizeSeconds(std::numeric_limits<double>::quiet_NaN(), true, 5.0));
  EXPECT_DOUBLE_EQ(
      5.0, camp::sanitizeSeconds(std::numeric_limits<double>::infinity(), true, 5.0));
}

TEST(PathClearPolicySettings, DefaultsAreConservative)
{
  PathClearSettings s;
  EXPECT_DOUBLE_EQ(5.0, s.task_change_grace);
  EXPECT_DOUBLE_EQ(30.0, s.heartbeat_stale_timeout);
  EXPECT_DOUBLE_EQ(0.0, s.max_path_age) << "path age must default to off";
}
