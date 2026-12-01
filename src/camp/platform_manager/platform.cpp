#include "platform.h"
#include "ui_platform.h"
#include <QPainter>
#include "nav_source.h"
#include "ros/ros_context.h"
#include "running_tasks/running_tasks_overlay.h"
#include "running_tasks/running_tasks_view.h"
#include "helm_manager/helm_manager.h"
#include "platform_manager/path_clear_monitor.h"
#include "platform_manager/platform_icon.h"

#include <QDebug>

Platform::Platform(QWidget* parent, QGraphicsItem *parentItem):
  camp_ros::ROSWidget(parent),
  ShipTrack(parentItem),
  m_ui(new Ui::Platform)
{
  m_ui->setupUi(this);
  // The splitter holds only the two panes worth resizing: the helm panel and
  // the running-task tree. The tree takes all the spare height so the helm
  // panel stays at its natural, compact size. The mission command buttons sit
  // below the splitter in the parent layout (platform.ui) rather than inside
  // it -- a button row has nothing to reveal by growing, and a handle above it
  // could only shrink or collapse the buttons out of reach.
  m_ui->splitter->setStretchFactor(0, 0);  // helmManager
  m_ui->splitter->setStretchFactor(1, 1);  // runningTasksView
  setAcceptHoverEvents(true);
  setZValue(6.0);
  // Queued across threads: register the argument type explicitly rather than
  // rely on moc's automatic container registration.
  qRegisterMetaType<std::vector<QGeoCoordinate>>();
  connect(this, &Platform::pathUpdated, this, &Platform::updatePath, Qt::QueuedConnection);

  // The planned path (received_global_plan) is only replaced, never cleared,
  // by its publisher, so CAMP decides when it stops applying. The heartbeat's
  // piloting mode is emitted on the ROS thread (queue it here); the task
  // feedback is already on the GUI thread.
  path_clear_monitor_ = new PathClearMonitor(PathClearMonitor::settingsFromQSettings(), this);
  connect(m_ui->helmManager, &HelmManager::pilotingModeUpdated, path_clear_monitor_, &PathClearMonitor::pilotingModeUpdated, Qt::QueuedConnection);
  connect(m_ui->runningTasksView, &RunningTasksView::tasksUpdated, path_clear_monitor_, &PathClearMonitor::tasksUpdated);
  connect(path_clear_monitor_, &PathClearMonitor::clearPath, this, &Platform::clearPath);
}

Platform::~Platform()
{

}

QRectF Platform::boundingRect() const
{
  return (shape().boundingRect()).marginsAdded(QMargins(3,3,3,3));
}

void Platform::paint(QPainter* painter, const QStyleOptionGraphicsItem* option, QWidget* widget)
{
  camp::paintPlatformIcon(painter, hullPath(), plannedPath(), m_color);
}

QPainterPath Platform::shape() const
{
  // Hit-testing and boundingRect cover both the hull and the planned path.
  QPainterPath ret = hullPath();
  ret.addPath(plannedPath());
  return ret;
}

QPainterPath Platform::hullPath() const
{
  QPainterPath ret;
  if(!m_nav_sources.empty())
  {
    // [#59 PR6] Draw unconditionally — the platform is anchored to the persistent
    // scene root (Web-Mercator scene), so no BackgroundRaster is required.
    bool forceTriangle = false;
    if (m_length == 0 || m_width == 0)
      forceTriangle = true;
    float max_size = std::max(m_length, m_width);

    LocationPositionHeadingTime location, heading;
    for(const auto& ns: m_nav_sources)
    {
      auto possible_location = ns.second->location();
      if(possible_location.location.isValid() && possible_location.time > location.time)
        location = possible_location;
      auto possible_heading = ns.second->heading();
      if(!isnan(possible_heading.heading) && possible_heading.time > heading.time)
        heading = possible_heading;
    }

    // [#59 PR6] Icon scale is chart-independent (view zoom + cos-latitude at the
    // vessel's location), computed after the location is known.
    qreal pixel_size = metresPerPixel(location.location);
    if(pixel_size > max_size/10.0 || forceTriangle)
      drawTriangle(ret, location.location, heading.heading, pixel_size);
    else
    {
      double half_width = m_width/2.0;
      double half_length = m_length/2.0;
      drawShipOutline(ret, location.location, heading.heading, half_length - m_reference_x, half_width - m_reference_y, half_width + m_reference_y, half_length + m_reference_x);
    }
  }
  return ret;
}

QPainterPath Platform::plannedPath() const
{
  QPainterPath path;
  if(!path_local_points_.empty())
  {
    path.moveTo(path_local_points_.front());
    for(auto p: path_local_points_)
      path.lineTo(p);
  }
  return path;
}

void Platform::update(const marine_interfaces::msg::Platform& platform)
{
  if(objectName().toStdString() != platform.name)
  {
    setObjectName(platform.name.c_str());
  }
  std::string platformNamespace = platform.name;
  if(!platform.platform_namespace.empty())
    platformNamespace = platform.platform_namespace;
  m_ui->helmManager->updateRobotNamespace(platformNamespace.c_str());
  m_ui->missionManager->updateRobotNamespace(platformNamespace.c_str());
  m_ui->runningTasksView->updateRobotNamespace(platformNamespace.c_str());

  path_topic_ = "/" + platformNamespace + "/received_global_plan";
  subscribeToPathTopic();

  // Fallback: if the scene wasn't attached when the node first arrived, create
  // the overlay now that the platform is (very likely) in the scene.
  ensureRunningTasksOverlay();

  m_width = platform.width;
  m_length = platform.length;
  m_reference_x = platform.reference_x;
  m_reference_y = platform.reference_y;

  if (platform.color.a > 0.0)
  {
    QColor color;
    color.setRedF(platform.color.r);
    color.setGreenF(platform.color.g);
    color.setBlueF(platform.color.b);
    color.setAlphaF(platform.color.a);
    setColor(color);
  }

  for(auto ns: platform.nav_sources)
    if(m_nav_sources.find(ns.name) == m_nav_sources.end())
    {
      if(platformNamespace.empty())
        platformNamespace = "/";
      if(platformNamespace[0] != '/')
        platformNamespace = "/" + platformNamespace;
      if(platformNamespace.back() != '/')
        platformNamespace = platformNamespace + "/";
      if(!ns.position_topic.empty() && ns.position_topic[0] != '/')
        ns.position_topic = platformNamespace + ns.position_topic;
      if(!ns.orientation_topic.empty() && ns.orientation_topic[0] != '/')
        ns.orientation_topic = platformNamespace + ns.orientation_topic;
      if(!ns.velocity_topic.empty() && ns.velocity_topic[0] != '/')
        ns.velocity_topic = platformNamespace + ns.velocity_topic;
      m_nav_sources[ns.name] = new NavSource(ns, this, this);
      m_nav_sources[ns.name]->setHistoryDuration(7200);
      connect(m_nav_sources[ns.name], &NavSource::beforeNavUpdate, this, &Platform::aboutToUpdateNav);
      connect(m_nav_sources[ns.name], &NavSource::positionUpdate, this, &Platform::updatePosition);
      if(m_nav_sources.size() == 1)
        connect(m_nav_sources[ns.name], &NavSource::sog, this, &Platform::updateSog);
      m_nav_sources[ns.name]->setColor(m_color);
      m_nav_sources[ns.name]->nodeStarted(node_, transform_buffer_);
    }

}

void Platform::updateProjectedPoints()
{
  prepareGeometryChange();
  setPos(0,0);
  for(auto ns: m_nav_sources)
    ns.second->updateProjectedPoints();
}

camp::TrackClearCount Platform::clearTracks()
{
  camp::TrackClearCount count;
  count.platforms = 1;
  prepareGeometryChange();
  for(auto ns: m_nav_sources)
  {
    count.sources++;
    count.points += ns.second->clearTrack();
  }
  GeoGraphicsItem::update();
  return count;
}

void Platform::hoverEnterEvent(QGraphicsSceneHoverEvent* event)
{
  updateLabel();
  setShowLabelFlag(true);
}

void Platform::hoverLeaveEvent(QGraphicsSceneHoverEvent* event)
{
  setShowLabelFlag(false);
}

void Platform::updateLabel()
{
  setLabel(objectName());
  if(!m_nav_sources.empty())
  {
    setLabelPosition(m_nav_sources.begin()->second->location().pos);
  }
}

void Platform::aboutToUpdateNav()
{
  prepareGeometryChange();
}

void Platform::updateSog(double sog)
{
  // 1852m per NM
  // m/s to knots: * 1.94384
  m_sog = sog*1.9438;
  m_sog_history.append(m_sog);
  if(m_sog_history.length() > 200)
      m_sog_history.pop_front();
  qreal sog_sum = 0;
  for(auto s: m_sog_history)
      sog_sum += s;
  m_sog_avg = sog_sum/m_sog_history.length();
  QString sogLabel = "SOG: " + QString::number(m_sog,'f',1) + " Kts (" + QString::number(sog,'f',1) + " m/s), avg: " + QString::number(m_sog_avg,'f',1) + " Kts (" + QString::number(m_sog_avg/1.9438,'f',1) + " m/s) (200 samples)";
  m_ui->sogLineEdit->setText(sogLabel);
}

MissionManager* Platform::missionManager() const
{
  return m_ui->missionManager;
}

HelmManager* Platform::helmManager() const
{
  return m_ui->helmManager;
}

void Platform::updatePosition(QGeoCoordinate position)
{
  emit platformPosition(this, position);
  }

void Platform::setColor(QColor color)
{
  m_color = color;
  QColor dim;
  dim.setRedF(color.redF()*.8);
  dim.setGreenF(color.greenF()*.8);
  dim.setBlueF(color.blueF()*.8);
  dim.setAlphaF(color.alphaF()*.8);
  for(auto nav: m_nav_sources)
    nav.second->setColor(dim);
}

void Platform::onNodeUpdated()
{
  for(auto ns: m_nav_sources)
    ns.second->nodeStarted(node_, transform_buffer_);
  m_ui->helmManager->setNode(node_);
  m_ui->missionManager->nodeStarted(node_, transform_buffer_);
  m_ui->runningTasksView->setNode(node_);
  subscribeToPathTopic();

  // Create the overlay if possible; otherwise rebind the existing one to the
  // (possibly changed) node.
  if (running_tasks_overlay_)
    running_tasks_overlay_->nodeStarted(node_, transform_buffer_);
  else
    ensureRunningTasksOverlay();
}

void Platform::ensureRunningTasksOverlay()
{
  // Platform is a GeoGraphicsItem so scene() gives us the shared QGraphicsScene
  // directly. The scene may not be attached yet on the first node update, so
  // this is also called from the periodic update(): the overlay is created on
  // whichever call first sees both node_ and scene() non-null.
  if (running_tasks_overlay_ || !node_ || !scene())
    return;
  running_tasks_overlay_ = new RunningTasksOverlay(
      scene(), m_ui->runningTasksView, this);
  running_tasks_overlay_->nodeStarted(node_, transform_buffer_);
}

void Platform::subscribeToPathTopic()
{
  if(!path_topic_.empty() && node_ && !path_subscription_)
  {
    // Dedicated callback group: the planned path churns under the avoider, so
    // keep it off the shared overlay thread.
    rclcpp::SubscriptionOptions sub_options;
    if (auto ctx = camp_ros::RosContext::instance())
      sub_options.callback_group = ctx->nextDedicatedGroup();
    path_subscription_ = node_->create_subscription<nav_msgs::msg::Path>(path_topic_, 10, std::bind(&Platform::pathCallback, this, std::placeholders::_1), sub_options);
  }
}

void Platform::pathCallback(const nav_msgs::msg::Path::SharedPtr msg)
{
  // ROS thread: build the geographic points (tf2 buffer only) and hand them to
  // the GUI thread, which owns path_geopoints_ / path_local_points_ (clearPath()
  // runs there too) and projects them: geoToPixel() maps through the parent
  // item (mapFromScene), GUI-owned state that must not be touched from here.
  std::vector<QGeoCoordinate> path_geopoints;
  path_geopoints.reserve(msg->poses.size());
  for(const auto& p: msg->poses)
    path_geopoints.push_back(getGeoCoordinate(p.pose, p.header));
  emit pathUpdated(path_geopoints);
}

void Platform::updatePath(std::vector<QGeoCoordinate> path_geopoints)
{
  // [#59 PR6] Chart-independent projection (Web-Mercator scene; anchored item).
  std::vector<QPointF> path_local_points;
  path_local_points.reserve(path_geopoints.size());
  for(const auto& g: path_geopoints)
    path_local_points.push_back(geoToPixel(g));
  prepareGeometryChange();
  path_geopoints_ = std::move(path_geopoints);
  path_local_points_ = std::move(path_local_points);
  path_clear_monitor_->pathReceived(!path_local_points_.empty());
  GeoGraphicsItem::update();
}

void Platform::clearPath(QString reason)
{
  if(path_local_points_.empty() && path_geopoints_.empty())
    return;
  prepareGeometryChange();
  path_geopoints_.clear();
  path_local_points_.clear();
  GeoGraphicsItem::update();
  if(node_)
    RCLCPP_INFO_STREAM(node_->get_logger(), objectName().toStdString() << ": cleared planned path: " << reason.toStdString());
}
