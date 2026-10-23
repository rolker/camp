#ifndef PLATFORM_H
#define PLATFORM_H

#include "ros/ros_widget.h"
#include "ship_track.h"
#include "marine_interfaces/msg/platform_list.hpp"
#include "nav_msgs/msg/path.hpp"
#include "platform_manager/track_clear.h"

namespace Ui
{
  class Platform;
}

class NavSource;
class MissionManager;
class HelmManager;
class RunningTasksOverlay;
class PathClearMonitor;

class Platform : public camp_ros::ROSWidget, public ShipTrack
{
  Q_OBJECT
public:
  explicit Platform(QWidget* parent = nullptr, QGraphicsItem *parentItem = nullptr);
  ~Platform();

  int type() const override {return PlatformType;}

  QRectF boundingRect() const override;
  void paint(QPainter *painter, const QStyleOptionGraphicsItem *option, QWidget *widget) override;
  QPainterPath shape() const override;

  void update(const marine_interfaces::msg::Platform &platform);

  MissionManager* missionManager() const;
  HelmManager* helmManager() const;

  void onNodeUpdated() override;

  /// Clear the drawn track of every nav source (NavSource::clearTrack).
  /// GUI thread only.
  camp::TrackClearCount clearTracks();

signals:
  void platformPosition(Platform* platform, QGeoCoordinate position);
  void pathUpdated(std::vector<QGeoCoordinate> path_geopoints,
                   std::vector<QPointF> path_local_points);


public slots:
  void updateProjectedPoints();
  void aboutToUpdateNav();
  void updateSog(double sog);
  void updatePosition(QGeoCoordinate position);
  void updatePath(std::vector<QGeoCoordinate> path_geopoints,
                  std::vector<QPointF> path_local_points);
  /// Remove the drawn planned path (it no longer applies); see
  /// PathClearMonitor for when.
  void clearPath(QString reason);

protected:
  void hoverEnterEvent(QGraphicsSceneHoverEvent * event) override;
  void hoverLeaveEvent(QGraphicsSceneHoverEvent * event) override;

private:
  /// The hull (ship outline, or the triangle when zoomed out): a closed path,
  /// filled and outlined by paint().
  QPainterPath hullPath() const;
  /// The planned path (received_global_plan) as a polyline, drawn as a line.
  QPainterPath plannedPath() const;
  void updateLabel();
  void setColor(QColor color);
  void subscribeToPathTopic();
  /// Create the running-tasks overlay once both the ROS node and the scene are
  /// available, then (re)bind it to the node. Idempotent — safe to call from
  /// any hook (onNodeUpdated, periodic update()) so a scene that attaches after
  /// the node still gets an overlay.
  void ensureRunningTasksOverlay();
  void pathCallback(const nav_msgs::msg::Path::SharedPtr msg);


  Ui::Platform* m_ui;


  std::map<std::string, NavSource*> m_nav_sources;

  QList<qreal> m_sog_history;
  qreal m_sog;
  qreal m_sog_avg;

  float m_width = 0.0;
  float m_length = 0.0;
  float m_reference_x = 0.0;
  float m_reference_y = 0.0;

  QColor m_color = QColor(0,0,255,255);

  rclcpp::Subscription<nav_msgs::msg::Path>::SharedPtr path_subscription_;
  std::string path_topic_;
  nav_msgs::msg::Path path_;
  std::vector<QGeoCoordinate> path_geopoints_;
  std::vector<QPointF> path_local_points_;

  RunningTasksOverlay* running_tasks_overlay_ = nullptr;

  /// Decides when the drawn path stops applying (piloting mode, mission
  /// tasks, staleness). GUI thread only.
  PathClearMonitor* path_clear_monitor_ = nullptr;

};

#endif // PLATFORM_H
