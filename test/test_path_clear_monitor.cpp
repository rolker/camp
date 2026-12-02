// PathClearMonitor: the GUI-thread adapter Platform uses to clear its drawn
// planned path. Pins the Qt side: TaskInformation conversion, one clearPath()
// signal per clear, the poll timer actually running, and a heartbeat mode
// emitted from another thread reaching the monitor through a queued
// connection (the way HelmManager::pilotingModeUpdated does).

#include <gtest/gtest.h>

#include <QCoreApplication>
#include <QObject>
#include <QSettings>
#include <QSignalSpy>
#include <QTemporaryDir>
#include <thread>

#include "platform_manager/path_clear_monitor.h"

namespace
{

using TaskInformation = marine_nav_interfaces::msg::TaskInformation;

TaskInformation task(const std::string& id, bool done)
{
  TaskInformation t;
  t.id = id;
  t.done = done;
  return t;
}

camp::PathClearSettings backstopsOff()
{
  camp::PathClearSettings s;
  s.heartbeat_stale_timeout = 0.0;
  s.max_path_age = 0.0;
  return s;
}

/// Emits a piloting mode the way HelmManager does: from a non-GUI thread.
class ModeSource : public QObject
{
  Q_OBJECT
signals:
  void pilotingModeUpdated(QString mode);
};

}  // namespace

TEST(PathClearMonitor, ModeTransitionEmitsOneClear)
{
  double now = 0.0;
  PathClearMonitor monitor(backstopsOff(), nullptr, [&]() { return now; });
  QSignalSpy spy(&monitor, &PathClearMonitor::clearPath);

  monitor.pilotingModeUpdated("autonomous");
  now = 1.0;
  monitor.pathReceived(true);
  now = 2.0;
  monitor.pilotingModeUpdated("autonomous");
  EXPECT_EQ(0, spy.count());
  monitor.pilotingModeUpdated("manual");
  ASSERT_EQ(1, spy.count());
  EXPECT_EQ(QString("piloting mode left autonomous"), spy.at(0).at(0).toString());
  monitor.pilotingModeUpdated("manual");
  EXPECT_EQ(1, spy.count());
}

TEST(PathClearMonitor, TaskFeedbackIsConvertedAndDrivesClears)
{
  double now = 0.0;
  camp::PathClearSettings s = backstopsOff();
  s.task_change_grace = 5.0;
  PathClearMonitor monitor(s, nullptr, [&]() { return now; });
  QSignalSpy spy(&monitor, &PathClearMonitor::clearPath);

  monitor.tasksUpdated("transit_a", {task("transit_a", false)});
  now = 0.5;
  monitor.pathReceived(true);
  now = 1.0;
  monitor.tasksUpdated("transit_a", {task("transit_a", false)});
  EXPECT_FALSE(monitor.policy().clearPending());

  // The done flag must survive the conversion: it defers the clear.
  now = 2.0;
  monitor.tasksUpdated("transit_a", {task("transit_a", true)});
  EXPECT_TRUE(monitor.policy().clearPending());
  EXPECT_EQ(0, spy.count());

  now = 7.0;
  monitor.poll();
  ASSERT_EQ(1, spy.count());
  EXPECT_FALSE(monitor.policy().hasPath());
}

TEST(PathClearMonitor, NavigationEndClearsImmediately)
{
  double now = 0.0;
  PathClearMonitor monitor(backstopsOff(), nullptr, [&]() { return now; });
  QSignalSpy spy(&monitor, &PathClearMonitor::clearPath);
  monitor.tasksUpdated("transit_a", {task("transit_a", false)});
  monitor.pathReceived(true);
  monitor.tasksUpdated("transit_a", {task("transit_a", false)});
  monitor.tasksUpdated("", {task("transit_a", true)});
  ASSERT_EQ(1, spy.count());
  EXPECT_EQ(QString("navigation ended"), spy.at(0).at(0).toString());
}

TEST(PathClearMonitor, PollTimerRunsWithTheRealClock)
{
  // Default clock + the real timer: a short grace must expire on its own.
  camp::PathClearSettings s = backstopsOff();
  s.task_change_grace = 0.05;
  PathClearMonitor monitor(s);
  QSignalSpy spy(&monitor, &PathClearMonitor::clearPath);
  monitor.tasksUpdated("transit_a", {task("transit_a", false)});
  monitor.pathReceived(true);
  monitor.tasksUpdated("transit_a", {task("transit_a", false)});
  monitor.tasksUpdated("hover_b", {task("hover_b", false)});
  EXPECT_TRUE(spy.wait(3 * PathClearMonitor::pollIntervalMs()));
  EXPECT_EQ(1, spy.count());
}

TEST(PathClearMonitor, QueuedModeFromAnotherThread)
{
  double now = 0.0;
  PathClearMonitor monitor(backstopsOff(), nullptr, [&]() { return now; });
  ModeSource source;
  QObject::connect(&source, &ModeSource::pilotingModeUpdated, &monitor,
                   &PathClearMonitor::pilotingModeUpdated, Qt::QueuedConnection);
  QSignalSpy spy(&monitor, &PathClearMonitor::clearPath);

  monitor.pilotingModeUpdated("autonomous");
  monitor.pathReceived(true);
  std::thread ros_thread([&]() { emit source.pilotingModeUpdated("standby"); });
  ros_thread.join();
  EXPECT_EQ(0, spy.count()) << "must not be delivered on the emitting thread";
  EXPECT_TRUE(spy.wait(1000));
  EXPECT_EQ(1, spy.count());
}

TEST(PathClearMonitor, SettingsFromQSettings)
{
  {
    QSettings settings;
    settings.clear();
  }
  camp::PathClearSettings defaults;
  camp::PathClearSettings read = PathClearMonitor::settingsFromQSettings();
  EXPECT_DOUBLE_EQ(defaults.task_change_grace, read.task_change_grace);
  EXPECT_DOUBLE_EQ(defaults.heartbeat_stale_timeout, read.heartbeat_stale_timeout);
  EXPECT_DOUBLE_EQ(defaults.max_path_age, read.max_path_age);

  {
    QSettings settings;
    settings.setValue("Platform/pathTaskChangeGraceSeconds", 2.5);
    settings.setValue("Platform/pathStaleHeartbeatSeconds", 0);
    settings.setValue("Platform/pathMaxAgeSeconds", "not a number");
  }
  read = PathClearMonitor::settingsFromQSettings();
  EXPECT_DOUBLE_EQ(2.5, read.task_change_grace);
  EXPECT_DOUBLE_EQ(0.0, read.heartbeat_stale_timeout);
  EXPECT_DOUBLE_EQ(defaults.max_path_age, read.max_path_age);
}

int main(int argc, char** argv)
{
  QCoreApplication app(argc, argv);
  // A test-only store in a throwaway directory: never the operator's CAMP
  // settings.
  QTemporaryDir settings_dir;
  if (!settings_dir.isValid())
    return 1;
  QSettings::setPath(QSettings::NativeFormat, QSettings::UserScope,
                     settings_dir.path());
  QCoreApplication::setOrganizationName("camp_test");
  QCoreApplication::setApplicationName("test_path_clear_monitor");
  ::testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}

#include "test_path_clear_monitor.moc"
