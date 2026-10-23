#include "platform_manager.h"
#include "ui_platform_manager.h"
#include "platform.h"
#include "ros/ros_context.h"

PlatformManager::PlatformManager(QWidget* parent):
  camp_ros::ROSWidget(parent),
  m_ui(new Ui::PlatformManager)
{
  m_ui->setupUi(this);
  
}


PlatformManager::~PlatformManager()
{
  delete m_ui;
}

void PlatformManager::onNodeUpdated()
{
  rclcpp::SubscriptionOptions sub_options;
  if (auto ctx = camp_ros::RosContext::instance())
    sub_options.callback_group = ctx->nextDedicatedGroup();
  platform_list_subscription_ = node_->create_subscription<marine_interfaces::msg::PlatformList>("/marine/platforms", 5, std::bind(&PlatformManager::platformListCallback, this, std::placeholders::_1), sub_options);

  // Node-private: /camp/clear_tracks as camp_launch.py and the sim demo start
  // CAMP (node name camp, root namespace).
  clear_tracks_service_ = node_->create_service<std_srvs::srv::Trigger>(
      "~/clear_tracks",
      std::bind(&PlatformManager::clearTracksCallback, this, std::placeholders::_1, std::placeholders::_2),
      rclcpp::ServicesQoS(), sub_options.callback_group);
  RCLCPP_INFO_STREAM(node_->get_logger(), "clear tracks service: " << clear_tracks_service_->get_service_name());
}

void PlatformManager::clearTracksCallback(std::shared_ptr<rmw_request_id_t> request_header, std::shared_ptr<std_srvs::srv::Trigger::Request>)
{
  std::weak_ptr<rclcpp::Service<std_srvs::srv::Trigger>> weak_service = clear_tracks_service_;
  QMetaObject::invokeMethod(this, [this, weak_service, request_header]()
  {
    auto count = clearTracks();
    auto service = weak_service.lock();
    if(!service)
      return;
    std_srvs::srv::Trigger::Response response;
    response.success = true;
    response.message = camp::describe(count);
    try
    {
      service->send_response(*request_header, response);
    }
    catch(const std::exception& e)
    {
      if(node_)
        RCLCPP_WARN_STREAM(node_->get_logger(), "clear_tracks: response not sent: " << e.what());
    }
  }, Qt::QueuedConnection);
}

camp::TrackClearCount PlatformManager::clearTracks()
{
  camp::TrackClearCount total;
  for(auto p: m_platforms)
    total += p.second->clearTracks();
  if(node_)
    RCLCPP_INFO_STREAM(node_->get_logger(), "clear tracks: " << camp::describe(total));
  return total;
}

void PlatformManager::platformListCallback(const marine_interfaces::msg::PlatformList &message)
{
  for(const auto& platform: message.platforms)
  {
    QMetaObject::invokeMethod(this, "updatePlatform", Qt::QueuedConnection, Q_ARG(marine_interfaces::msg::Platform, platform));
  }
}

void PlatformManager::updatePlatform(marine_interfaces::msg::Platform platform)
{
  if(m_platforms.find(platform.name) == m_platforms.end())
  {
    m_platforms[platform.name] = new Platform(this, m_anchor);
    m_platforms[platform.name]->nodeStarted(node_, transform_buffer_);
    m_ui->tabWidget->addTab(m_platforms[platform.name], platform.name.c_str());
  }
  m_platforms[platform.name]->update(platform);
}

void PlatformManager::updateBackground()
{
  // [#59 ADR-0003] Platforms are parented to the persistent scene anchor at
  // creation and stay there. Positions are absolute Web-Mercator; refresh them
  // when a chart loads.
  for(auto p: m_platforms)
    p.second->updateProjectedPoints();
}

void PlatformManager::on_tabWidget_currentChanged(int index)
{
  if(index == -1)
    emit currentPlatform(nullptr);
  else
    emit currentPlatform(qobject_cast<Platform*>(m_ui->tabWidget->currentWidget()));
}

void PlatformManager::platformPosition(Platform * platform, QGeoCoordinate position)
{
  if(m_ui->tabWidget->currentWidget() == platform)
    emit currentPlatformPosition(position);
}
  