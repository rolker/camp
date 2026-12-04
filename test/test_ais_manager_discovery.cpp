// AISManager lists topics itself on a timer and subscribes to every topic of
// type marine_ais_msgs/msg/AISContact. On Rolling the buffer-aware middleware
// adds a hidden `<topic>/_buf_cpu` companion, of the same type, for each
// publisher and subscription; subscribing to it made the next level, one more
// subscription per scan without end (rolker/camp#262). Hidden names (any
// `/`-separated part starting with `_`) must be skipped. FootprintManager and
// CollisionMonitorManager scan the same way, with the same check.
#include <gtest/gtest.h>

#include <chrono>
#include <thread>

#include <QApplication>
#include <QMetaObject>

#include <rclcpp/rclcpp.hpp>
#include <marine_ais_msgs/msg/ais_contact.hpp>

#include "ais/ais_manager.h"

namespace
{
void scan(AISManager& manager)
{
  // scanForSources is a private slot; the 1 s timer is too slow for a test.
  ASSERT_TRUE(QMetaObject::invokeMethod(&manager, "scanForSources", Qt::DirectConnection));
}
}  // namespace

TEST(AISManagerDiscovery, HiddenTopicIsNotSubscribed)
{
  auto node = rclcpp::Node::make_shared("camp_ais_manager_discovery_test");
  auto publisher_node = rclcpp::Node::make_shared("camp_ais_manager_discovery_publisher");
  const std::string hidden = "/ais_discovery_test/_hidden";
  const std::string visible = "/ais_discovery_test/contacts";
  auto hidden_pub = publisher_node->create_publisher<marine_ais_msgs::msg::AISContact>(hidden, 10);
  auto visible_pub = publisher_node->create_publisher<marine_ais_msgs::msg::AISContact>(visible, 10);

  AISManager manager;
  manager.nodeStarted(node, nullptr);

  // The visible topic is the control: once it is subscribed, the scan has seen
  // the graph with both topics in it.
  bool subscribed = false;
  for(int i = 0; i < 200 && !subscribed; ++i)
  {
    scan(manager);
    subscribed = node->count_subscribers(visible) > 0;
    if(!subscribed)
      std::this_thread::sleep_for(std::chrono::milliseconds(25));
  }
  ASSERT_TRUE(subscribed) << "AISContact topic not discovered";

  // Discovery of each topic is independent, so the visible one being subscribed
  // does not show that the scanning node sees the hidden one. Wait until it does,
  // so that zero subscribers below means skipped, not unseen.
  bool hidden_seen = false;
  for(int i = 0; i < 200 && !hidden_seen; ++i)
  {
    hidden_seen = node->get_topic_names_and_types().count(hidden) > 0;
    if(!hidden_seen)
      std::this_thread::sleep_for(std::chrono::milliseconds(25));
  }
  ASSERT_TRUE(hidden_seen) << "hidden topic " << hidden << " not discovered by the scanning node";

  // A few more scans, as the timer would run them, all with the hidden topic listed.
  for(int i = 0; i < 10; ++i)
  {
    scan(manager);
    std::this_thread::sleep_for(std::chrono::milliseconds(25));
  }
  EXPECT_EQ(node->count_subscribers(hidden), 0u) << "subscribed to hidden topic " << hidden;
  EXPECT_EQ(node->count_subscribers(visible), 1u);
}

int main(int argc, char** argv)
{
  qputenv("QT_QPA_PLATFORM", "offscreen");
  rclcpp::init(argc, argv);
  QApplication app(argc, argv);
  ::testing::InitGoogleTest(&argc, argv);
  const int rc = RUN_ALL_TESTS();
  rclcpp::shutdown();
  return rc;
}
