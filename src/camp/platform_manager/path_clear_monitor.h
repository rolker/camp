#ifndef CAMP_PATH_CLEAR_MONITOR_H
#define CAMP_PATH_CLEAR_MONITOR_H

#include <QElapsedTimer>
#include <QObject>
#include <QString>
#include <functional>
#include <vector>

#include "marine_nav_interfaces/msg/task_information.hpp"
#include "platform_manager/path_clear_policy.h"

class QTimer;

/// GUI-thread adapter between a Platform's inputs and camp::PathClearPolicy.
///
/// Every slot must be invoked on the GUI thread: connect the ROS-thread
/// emitters (HelmManager::pilotingModeUpdated) with Qt::QueuedConnection, as
/// Platform does for its own path. A timer polls the policy's time-based rules
/// every pollIntervalMs(). clearPath() is emitted (once per clear) when the
/// drawn path no longer applies.
class PathClearMonitor : public QObject
{
  Q_OBJECT

public:
  /// Monotonic seconds. Defaults to a QElapsedTimer; tests inject their own.
  using Clock = std::function<double()>;

  explicit PathClearMonitor(camp::PathClearSettings settings,
                            QObject* parent = nullptr, Clock clock = Clock());

  /// Settings from QSettings group "Platform" (all seconds; an unset or
  /// invalid value falls back to the default):
  ///   pathTaskChangeGraceSeconds  (default 5, 0 = clear at once)
  ///   pathStaleHeartbeatSeconds   (default 30, 0 = off)
  ///   pathMaxAgeSeconds           (default 0 = off)
  static camp::PathClearSettings settingsFromQSettings();

  const camp::PathClearPolicy& policy() const { return policy_; }
  static constexpr int pollIntervalMs() { return 500; }

signals:
  /// The drawn path should be removed; reason is human-readable.
  void clearPath(QString reason);

public slots:
  void pathReceived(bool has_poses);
  void pilotingModeUpdated(QString piloting_mode);
  void tasksUpdated(QString current_task,
                    std::vector<marine_nav_interfaces::msg::TaskInformation> tasks);
  void poll();

private:
  void act(camp::PathClearReason reason);

  camp::PathClearPolicy policy_;
  Clock clock_;
  QElapsedTimer elapsed_;
  QTimer* timer_;
};

#endif  // CAMP_PATH_CLEAR_MONITOR_H
