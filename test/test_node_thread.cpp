// Tests for camp_ros::NodeThread (src/camp/ros/node_thread.cpp), the thread
// that owns camp's ROS node, its tf2 buffer and its TransformListener.
//
// A separate executable from test_topic_bridge: NodeThread::start() spins its
// own executor until rclcpp shuts down, so the only way to stop it is
// rclcpp::shutdown(), which would end every later test in a shared binary.

#include <chrono>
#include <future>
#include <memory>
#include <string>
#include <thread>
#include <vector>

#include <unistd.h>

#include <gtest/gtest.h>

#include <QObject>

#include <rclcpp/rclcpp.hpp>

#include "ros/node_thread.h"

using namespace std::chrono_literals;

namespace
{
// NodeThread names its node "camp", as does a running CAMP in the same ROS
// domain, whose /tf subscription would let a hidden-node regression pass.
// main() remaps the node name to this unique one before rclcpp::init.
std::string expected_node_name;
}  // namespace

// rolker/unh_marine_autonomy#415 cause 14: camp's listener must subscribe to
// /tf from camp's node. On Rolling, passing the raw node pointer to the
// TransformListener compiles silently and makes the listener create a hidden
// node of its own, whose /tf subscription this test would not find on the
// NodeThread node.
TEST(NodeThreadTest, transformListenerSubscribesFromCampsNode)
{
  camp_ros::NodeThread node_thread;

  // The functor overload without a context object connects directly, so this
  // runs on the ROS thread inside start(), before it spins.
  std::promise<rclcpp::Node::SharedPtr> started;
  auto started_future = started.get_future();
  QObject::connect(&node_thread, &camp_ros::NodeThread::started,
    [&started](rclcpp::Node::SharedPtr node, tf2_ros::Buffer::SharedPtr)
    {
      started.set_value(node);
    });
  bool shut_down = false;
  QObject::connect(&node_thread, &camp_ros::NodeThread::shuttingDown,
    [&shut_down]() { shut_down = true; });

  std::thread ros_thread([&node_thread]() { node_thread.start(); });

  // Whatever the assertions below do, stop the executor and join the thread.
  struct Stop
  {
    std::thread & thread;
    ~Stop()
    {
      rclcpp::shutdown();
      if (thread.joinable()) thread.join();
    }
  } stop{ros_thread};

  ASSERT_EQ(started_future.wait_for(10s), std::future_status::ready)
    << "NodeThread::start() never emitted started()";
  const auto node = started_future.get();
  ASSERT_NE(node, nullptr);
  ASSERT_EQ(node->get_name(), expected_node_name)
    << "the __node remap did not apply, so another process's node could match";

  const std::string name = node->get_name();
  const std::string ns = node->get_namespace();
  std::string seen;
  bool found = false;
  // The graph is eventually consistent: poll it with a time limit.
  const auto deadline = std::chrono::steady_clock::now() + 10s;
  while (!found && std::chrono::steady_clock::now() < deadline)
  {
    seen.clear();
    for (const auto & info : node->get_subscriptions_info_by_topic("/tf"))
    {
      seen += " " + info.node_namespace() + "/" + info.node_name();
      if (info.node_name() == name && info.node_namespace() == ns) found = true;
    }
    if (!found) std::this_thread::sleep_for(50ms);
  }
  EXPECT_TRUE(found) << "no /tf subscription on " << (ns == "/" ? "" : ns) << "/" << name
                     << "; subscribers seen:" << seen;

  rclcpp::shutdown();
  ros_thread.join();
  EXPECT_TRUE(shut_down) << "start() returned without emitting shuttingDown()";
}

int main(int argc, char ** argv)
{
  ::testing::InitGoogleTest(&argc, argv);
  expected_node_name = "camp_node_thread_test_" + std::to_string(getpid());
  const std::string remap = "__node:=" + expected_node_name;
  std::vector<const char *> ros_argv(argv, argv + argc);
  for (const char * arg : {"--ros-args", "-r", remap.c_str()}) ros_argv.push_back(arg);
  rclcpp::init(static_cast<int>(ros_argv.size()), ros_argv.data());
  int rc = RUN_ALL_TESTS();
  // A no-op when the test already shut rclcpp down.
  rclcpp::shutdown();
  return rc;
}
