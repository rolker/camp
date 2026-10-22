#include "platform_manager/path_clear_monitor.h"

#include <QSettings>
#include <QTimer>

PathClearMonitor::PathClearMonitor(camp::PathClearSettings settings,
                                   QObject* parent, Clock clock)
  : QObject(parent), policy_(settings), clock_(std::move(clock)),
    timer_(new QTimer(this))
{
  elapsed_.start();
  if (!clock_)
    clock_ = [this]() { return elapsed_.nsecsElapsed() * 1e-9; };
  connect(timer_, &QTimer::timeout, this, &PathClearMonitor::poll);
  timer_->start(pollIntervalMs());
}

camp::PathClearSettings PathClearMonitor::settingsFromQSettings()
{
  camp::PathClearSettings settings;
  QSettings qsettings;
  const auto read = [&](const char* key, double fallback) {
    const QVariant value = qsettings.value(QString("Platform/") + key);
    if (!value.isValid())
      return fallback;
    bool ok = false;
    const double seconds = value.toDouble(&ok);
    return camp::sanitizeSeconds(seconds, ok, fallback);
  };
  settings.task_change_grace =
      read("pathTaskChangeGraceSeconds", settings.task_change_grace);
  settings.heartbeat_stale_timeout =
      read("pathStaleHeartbeatSeconds", settings.heartbeat_stale_timeout);
  settings.max_path_age = read("pathMaxAgeSeconds", settings.max_path_age);
  return settings;
}

void PathClearMonitor::pathReceived(bool has_poses)
{
  policy_.onPath(clock_(), has_poses);
}

void PathClearMonitor::pilotingModeUpdated(QString piloting_mode)
{
  act(policy_.onPilotingMode(clock_(), piloting_mode.toStdString()));
}

void PathClearMonitor::tasksUpdated(
    QString current_task,
    std::vector<marine_nav_interfaces::msg::TaskInformation> tasks)
{
  std::vector<camp::PathTaskState> states;
  states.reserve(tasks.size());
  for (const auto& task : tasks)
    states.push_back(camp::PathTaskState{task.id, task.done});
  act(policy_.onTaskFeedback(clock_(), current_task.toStdString(), states));
}

void PathClearMonitor::poll()
{
  act(policy_.poll(clock_()));
}

void PathClearMonitor::act(camp::PathClearReason reason)
{
  if (reason != camp::PathClearReason::None)
    emit clearPath(QString::fromUtf8(camp::toString(reason)));
}
