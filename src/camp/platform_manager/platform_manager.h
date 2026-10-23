#ifndef CAMP_PLATFORM_MANAGER_H
#define CAMP_PLATFORM_MANAGER_H

#include "ros/ros_widget.h"
#include <QGeoCoordinate>
#include "marine_interfaces/msg/platform_list.hpp"
#include "std_srvs/srv/trigger.hpp"
#include "platform_manager/track_clear.h"

Q_DECLARE_METATYPE(marine_interfaces::msg::Platform);

namespace Ui
{
  class PlatformManager;
}

class Platform;
class QGraphicsItem;

class PlatformManager: public camp_ros::ROSWidget
{
  Q_OBJECT
public:
  explicit PlatformManager(QWidget *parent=0);
  ~PlatformManager();

  void onNodeUpdated() override;

  // [#59 PR6] Persistent scene-origin anchor (AVP::originAnchor()) that platform
  // overlays parent to, so they render independent of any loaded chart.
  void setAnchor(QGraphicsItem* anchor) { m_anchor = anchor; }

  /// Clear the drawn track of every platform (Platform::clearTracks) and log
  /// what was removed. GUI thread only; the ~/clear_tracks service and the
  /// Settings > Clear tracks menu action both end up here.
  camp::TrackClearCount clearTracks();

signals:
  void currentPlatform(Platform* platform);
  void currentPlatformPosition(QGeoCoordinate position);

public slots:
  void updateBackground();
  void platformPosition(Platform * platform, QGeoCoordinate position);
  
private slots:
  void updatePlatform(marine_interfaces::msg::Platform platform);
  void on_tabWidget_currentChanged(int index);

private:
  void platformListCallback(const marine_interfaces::msg::PlatformList &message);
  /// ~/clear_tracks (std_srvs/Trigger), on the executor thread: the clear runs
  /// on the GUI thread and the response is sent from there (deferred), so the
  /// executor never waits on the GUI.
  void clearTracksCallback(std::shared_ptr<rmw_request_id_t> request_header,
                           std::shared_ptr<std_srvs::srv::Trigger::Request> request);

  Ui::PlatformManager* m_ui;
  rclcpp::Subscription<marine_interfaces::msg::PlatformList>::SharedPtr platform_list_subscription_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr clear_tracks_service_;

  std::map<std::string, Platform*> m_platforms;

  QGraphicsItem* m_anchor = nullptr;
};

#endif
