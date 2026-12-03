#ifndef CAMP_ROS_NODE_THREAD_H
#define CAMP_ROS_NODE_THREAD_H

#include <QObject>

#include "ros_common.h"

namespace camp
{

namespace ros
{

class NodeThread: public QObject
{
  Q_OBJECT
public:
  NodeThread();

public slots:
  // Starts the ROS node.
  void start();

signals:
  void started(rclcpp::Node::SharedPtr node, tf2_ros::Buffer::SharedPtr);
  void shuttingDown();

private:
  rclcpp::Node::SharedPtr node_;
  // buffer_ before transform_listener_: members are destroyed in reverse,
  // so the listener and its spin thread stop before the buffer goes.
  std::shared_ptr<tf2_ros::Buffer> buffer_;
  std::unique_ptr<tf2_ros::TransformListener> transform_listener_;
};

} // namespace ros

} // namespace camp

#endif
