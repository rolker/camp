#ifndef CAMP_ROS_COMMON_H
#define CAMP_ROS_COMMON_H

#include <QMetaType>
#include <rclcpp/rclcpp.hpp>
#include <tf2_ros/transform_listener.hpp>
#include <tf2_ros/buffer.hpp>

Q_DECLARE_METATYPE(rclcpp::Node::SharedPtr)
Q_DECLARE_METATYPE(tf2_ros::Buffer::SharedPtr)

#endif