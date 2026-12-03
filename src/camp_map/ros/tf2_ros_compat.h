#ifndef CAMP_ROS_TF2_ROS_COMPAT_H
#define CAMP_ROS_TF2_ROS_COMPAT_H

// Constructors of tf2_ros classes that differ between Jazzy and Rolling.
//
// From geometry2 0.45.0 (Rolling), CreateTimerROS, TransformListener and
// MessageFilter take the node as rclcpp::node_interfaces::NodeInterfaces,
// built from a node reference, and declare the nested type
// RequiredInterfaces; Jazzy's take node interface pointers and declare no
// such type. No single call compiles on both, and no version macro tells
// them apart on every supported Jazzy (tf2_ros/version.h is there only from
// 0.36.22), so the nested type is what is tested
// (rolker/unh_marine_autonomy#415 cause 14, as in mru_transform).

#include <memory>
#include <type_traits>

#include <rclcpp/node.hpp>
#include <tf2_ros/create_timer_ros.hpp>
#include <tf2_ros/transform_listener.hpp>

namespace tf2_ros_compat
{

/// True when T has Rolling's NodeInterfaces constructor.
template<class T, class = void>
struct TakesNodeInterfaces : std::false_type {};

template<class T>
struct TakesNodeInterfaces<T, std::void_t<typename T::RequiredInterfaces>>
  : std::true_type {};

/// The timer interface a tf2_ros::Buffer needs before waitForTransform or a
/// MessageFilter, built on `node`'s base and timers interfaces. TimerT is a
/// template parameter so both branches are dependent and the one not taken
/// is never resolved.
template<class TimerT = tf2_ros::CreateTimerROS>
std::shared_ptr<TimerT> makeCreateTimerROS(const rclcpp::Node::SharedPtr & node)
{
  if constexpr (TakesNodeInterfaces<TimerT>::value)
  {
    return std::make_shared<TimerT>(*node);
  }
  else
  {
    return std::make_shared<TimerT>(
      node->get_node_base_interface(),
      node->get_node_timers_interface());
  }
}

/// A TransformListener that subscribes from `node` itself.
///
/// Rolling's takes the node as NodeInterfaces, built from a node reference;
/// Jazzy's takes a pointer-like node. The shared_ptr does not compile on
/// Rolling, and node.get() is worse: it compiles there and is wrong, because
/// the pointer converts to the bool spin_thread of the simplified
/// constructor, so the listener makes a hidden node of its own.
/// spin_thread is passed explicitly on both (true keeps the listener's own
/// callback group and executor thread, tf2_ros's default).
template<class ListenerT = tf2_ros::TransformListener>
std::unique_ptr<ListenerT> makeTransformListener(
  tf2::BufferCore & buffer, const rclcpp::Node::SharedPtr & node, bool spin_thread)
{
  if constexpr (TakesNodeInterfaces<ListenerT>::value)
  {
    return std::make_unique<ListenerT>(buffer, *node, spin_thread);
  }
  else
  {
    return std::make_unique<ListenerT>(buffer, node, spin_thread);
  }
}

} // namespace tf2_ros_compat

#endif
