// A discovered ROS grid layer: (1) starts as RosLayers/default_visible says when nothing
// is saved about it, its own saved `visible` key winning either way; (2) holds its ROS
// subscription only while shown. The marine_simulation demo seeds a settings file with
// default_visible=false and one GridMap topic visible, so exactly one grid shows and the
// hidden ones (the CUBE's tiles, the scorer's coverage_grid) cost nothing. Offscreen Qt,
// a real rclcpp node adopted by camp::ros::Node (no thread of its own), no GL.
#include <gtest/gtest.h>
#include <chrono>
#include <thread>
#include <QApplication>
#include <QCoreApplication>
#include <QSettings>
#include <rclcpp/rclcpp.hpp>
#include <tf2_ros/buffer.h>
#include "map/map.h"
#include "map/layer_list.h"
#include "ros/node.h"
#include "ros/graph_thread.h"
#include "ros/grids/grid_map.h"
#include "ros/grids/occupancy_grid.h"

using camp::map::Map;
using camp::ros::grids::GridMap;
using camp::ros::grids::OccupancyGrid;

namespace
{

void drain()
{
  for(int i = 0; i < 5; ++i)
    QCoreApplication::processEvents(QEventLoop::AllEvents, 50);
}

// count_subscribers answers from the graph cache; give the middleware a moment.
size_t subscribers(const rclcpp::Node::SharedPtr& node, const std::string& topic, size_t want)
{
  size_t n = node->count_subscribers(topic);
  for(int i = 0; i < 40 && n != want; ++i)
  {
    std::this_thread::sleep_for(std::chrono::milliseconds(25));
    drain();
    n = node->count_subscribers(topic);
  }
  return n;
}

struct Harness
{
  rclcpp::Node::SharedPtr node;
  std::shared_ptr<tf2_ros::Buffer> buffer;
  Map map;
  camp::ros::Node* ros = nullptr;

  Harness()
  {
    static int counter = 0;
    node = rclcpp::Node::make_shared("camp_grid_visibility_test_" + std::to_string(counter++));
    buffer = std::make_shared<tf2_ros::Buffer>(node->get_clock());
    ros = new camp::ros::Node(map.toolsManager(), node, buffer);
    drain();   // the adopted node is published to the item on the event loop
  }

  ~Harness()
  {
    // An adopted node's wrapper does not stop the graph thread it started (the app
    // shuts rclcpp down instead); stop it here so the Map can delete the wrapper.
    if(ros && ros->graphThread())
    {
      ros->graphThread()->requestInterruption();
      ros->graphThread()->wait();
    }
  }
};

}  // namespace

TEST(GridLayerVisibility, ShownByDefaultAndSubscribed)
{
  QSettings().clear();
  Harness h;
  auto* grid = new GridMap(h.map.topLevelLayers(), h.ros, "/visible_by_default");
  drain();   // deferred itemConstructed() -> readSettings()
  EXPECT_TRUE(grid->isVisible());
  EXPECT_EQ(subscribers(h.node, "/visible_by_default", 1), 1u);
}

TEST(GridLayerVisibility, HiddenDropsTheSubscriptionAndShownTakesItBack)
{
  QSettings().clear();
  Harness h;
  auto* grid = new GridMap(h.map.topLevelLayers(), h.ros, "/toggled");
  drain();
  ASSERT_EQ(subscribers(h.node, "/toggled", 1), 1u);
  grid->setVisible(false);
  drain();
  EXPECT_EQ(subscribers(h.node, "/toggled", 0), 0u);
  grid->setVisible(true);
  drain();
  EXPECT_EQ(subscribers(h.node, "/toggled", 1), 1u);
}

TEST(GridLayerVisibility, DefaultHiddenUnlessTheSettingsNameTheLayer)
{
  QSettings().clear();
  QSettings().setValue(camp::ros::Layer::defaultVisibleKey(), false);
  // exactly how a seeded settings file names the one layer that shows: MapItem/<itemID>,
  // itemID being CAMP/Layers/ + the topic (QSettings collapses the doubled slash)
  QSettings().setValue("MapItem/CAMP/Layers//shown/visible", true);
  Harness h;
  auto* hidden = new GridMap(h.map.topLevelLayers(), h.ros, "/hidden");
  auto* shown = new GridMap(h.map.topLevelLayers(), h.ros, "/shown");
  auto* costmap = new OccupancyGrid(h.map.topLevelLayers(), h.ros, "/costmap");
  drain();
  EXPECT_FALSE(hidden->isVisible());
  EXPECT_TRUE(shown->isVisible());
  EXPECT_FALSE(costmap->isVisible());
  EXPECT_EQ(subscribers(h.node, "/hidden", 0), 0u);
  EXPECT_EQ(subscribers(h.node, "/shown", 1), 1u);
  EXPECT_EQ(subscribers(h.node, "/costmap", 0), 0u);
  // a saved `visible=false` on a layer wins over a true default as well
  QSettings().setValue(camp::ros::Layer::defaultVisibleKey(), true);
  QSettings().setValue("MapItem/CAMP/Layers//saved_off/visible", false);
  auto* saved_off = new GridMap(h.map.topLevelLayers(), h.ros, "/saved_off");
  drain();
  EXPECT_FALSE(saved_off->isVisible());
}

int main(int argc, char** argv)
{
  qputenv("QT_QPA_PLATFORM", "offscreen");
  rclcpp::init(argc, argv);
  QApplication app(argc, argv);
  // Map's ctor writes seeds into QSettings; a test org/app keeps that out of real settings.
  QCoreApplication::setOrganizationName("camp_test");
  QCoreApplication::setApplicationName("test_grid_layer_visibility");
  ::testing::InitGoogleTest(&argc, argv);
  const int rc = RUN_ALL_TESTS();
  rclcpp::shutdown();
  return rc;
}
