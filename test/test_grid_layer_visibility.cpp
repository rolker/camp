// A discovered ROS grid layer: (1) starts as RosLayers/default_visible says when nothing
// is saved about it, its own saved `visible` key winning either way; (2) holds its ROS
// subscription only while shown. The marine_simulation demo seeds a settings file with
// default_visible=false and one GridMap topic visible, so exactly one grid shows and the
// hidden ones (the CUBE's tiles, the scorer's coverage_grid) cost nothing. Offscreen Qt,
// a real rclcpp node adopted by camp::ros::Node (no thread of its own), no GL.
//
// The GridMapMessages cases feed a GridMap real grid_map_msgs messages through a
// publisher on the same node and check what reaches the map and the Layers tree: the
// mode switch, a bathymetry render that fails, a malformed or moved grid, and a message
// that arrives before the persisted style is read (camp#249). Every wait is bounded.
#include <gtest/gtest.h>
#include <chrono>
#include <functional>
#include <set>
#include <thread>
#include <QAbstractItemModelTester>
#include <QApplication>
#include <QCoreApplication>
#include <QGraphicsPixmapItem>
#include <QPersistentModelIndex>
#include <QSettings>
#include <QTemporaryDir>
#include <grid_map_ros/grid_map_ros.hpp>
#include <rclcpp/rclcpp.hpp>
#include <tf2_ros/buffer.hpp>
#include "map/map.h"
#include "map/layer_list.h"
#include "ros/node.h"
#include "ros/graph_thread.h"
#include "ros/grids/grid_layer.h"
#include "ros/grids/grid_map.h"
#include "ros/grids/occupancy_grid.h"

using camp::map::Map;
using camp::ros::grids::GridLayer;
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
    // A GridMap places a message through earth -> its frame: a static transform to a
    // "map" frame (roughly the ECEF position of coastal New Hampshire) is enough.
    geometry_msgs::msg::TransformStamped t;
    t.header.frame_id = "earth";
    t.child_frame_id = "map";
    t.transform.translation.x = 1525000.0;
    t.transform.translation.y = -4465000.0;
    t.transform.translation.z = 4323000.0;
    t.transform.rotation.w = 1.0;
    buffer->setTransform(t, "test", true);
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

// Nothing spins the adopted node in a test: serve its callbacks here, then run the Qt
// events (the queued render results) and the deferred deletes.
void spinAndDrain(const rclcpp::Node::SharedPtr& node)
{
  for(int i = 0; i < 5; ++i)
  {
    rclcpp::spin_some(node);
    QCoreApplication::processEvents(QEventLoop::AllEvents, 20);
    QCoreApplication::sendPostedEvents(nullptr, QEvent::DeferredDelete);
  }
}

// Spin and drain until `pred` holds or `ms` pass; false on timeout, so a hang fails the
// test that waits, not the suite.
bool waitFor(const rclcpp::Node::SharedPtr& node, const std::function<bool()>& pred,
             int ms = 5000)
{
  const auto end = std::chrono::steady_clock::now() + std::chrono::milliseconds(ms);
  while(std::chrono::steady_clock::now() < end)
  {
    spinAndDrain(node);
    if(pred())
      return true;
    std::this_thread::sleep_for(std::chrono::milliseconds(10));
  }
  spinAndDrain(node);
  return pred();
}

std::set<std::string> children(GridMap* grid)
{
  std::set<std::string> names;
  for(auto item: grid->childItems())
    if(auto layer = qgraphicsitem_cast<GridLayer*>(item))
      names.insert(layer->objectName().toStdString());
  return names;
}

const std::set<std::string> kPlain{"elevation", "uncertainty"};
const std::set<std::string> kBathymetry{"bathymetry"};

// The picture a child GridLayer shows (null when there is no such child).
QImage picture(GridMap* grid, const std::string& name)
{
  for(auto item: grid->childItems())
  {
    auto layer = qgraphicsitem_cast<GridLayer*>(item);
    if(!layer || layer->objectName().toStdString() != name)
      continue;
    for(auto child: layer->childItems())
      if(auto pixmap = qgraphicsitem_cast<QGraphicsPixmapItem*>(child))
        return pixmap->pixmap().toImage();
  }
  return QImage();
}

// The model index of `item` in the Layers tree (Map::index(MapItem*) is private).
QModelIndex indexOf(const Map& map, const camp::map::MapItem* item,
                    const QModelIndex& parent = QModelIndex())
{
  for(int r = 0; r < map.rowCount(parent); ++r)
  {
    const QModelIndex i = map.index(r, 0, parent);
    if(i.internalPointer() == item)
      return i;
    const QModelIndex found = indexOf(map, item, i);
    if(found.isValid())
      return found;
  }
  return QModelIndex();
}

QModelIndex childIndex(const Map& map, GridMap* grid, const std::string& name)
{
  for(auto item: grid->childItems())
    if(auto layer = qgraphicsitem_cast<GridLayer*>(item))
      if(layer->objectName().toStdString() == name)
        return indexOf(map, layer);
  return QModelIndex();
}

// A 10 x 6 grid in frame "map"; elevation differs in every cell (so a shifted picture
// shows), uncertainty is a flat 0.1 m.
grid_map::GridMap makeGrid(const std::vector<std::string>& layers)
{
  grid_map::GridMap g(layers);
  g.setFrameId("map");
  g.setGeometry(grid_map::Length(10.0, 6.0), 1.0);
  for(const auto& l: layers)
    for(int i = 0; i < g.getSize()(0); ++i)
      for(int j = 0; j < g.getSize()(1); ++j)
        g.get(l)(i, j) = (l == "uncertainty") ? 0.1f : -20.0f - static_cast<float>(i + 3 * j);
  return g;
}

grid_map_msgs::msg::GridMap makeMsg(const std::vector<std::string>& layers)
{
  return *grid_map::GridMapRosConverter::toMessage(makeGrid(layers));
}

const QString kClean = "[grid_map_msgs/msg/GridMap]";

struct Feed
{
  rclcpp::Node::SharedPtr node;
  rclcpp::Publisher<grid_map_msgs::msg::GridMap>::SharedPtr pub;

  Feed(const rclcpp::Node::SharedPtr& n, const std::string& topic): node(n)
  {
    pub = node->create_publisher<grid_map_msgs::msg::GridMap>(topic, rclcpp::QoS(1));
  }

  // Publish `msg` until `until` holds (a message sent before the middleware has matched
  // the subscription is lost; resending the same message changes nothing), bounded.
  bool send(const grid_map_msgs::msg::GridMap& msg, const std::function<bool()>& until,
            int ms = 5000)
  {
    const auto end = std::chrono::steady_clock::now() + std::chrono::milliseconds(ms);
    while(std::chrono::steady_clock::now() < end)
    {
      if(pub->get_subscription_count() > 0)
        pub->publish(msg);
      if(waitFor(node, until, 250))
        return true;
    }
    return until();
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

// camp#249 00e2bd2: a mode switch drops the child layers the new mode does not make
// through the Map model (removeFromMap), so the Layers tree loses their rows before the
// items are freed. A raw delete left the rows behind, pointing at freed items.
TEST(GridMapMessages, AModeSwitchDropsTheUnwantedChildrenThroughTheModel)
{
  QSettings().clear();
  Harness h;
  QAbstractItemModelTester tester(&h.map, QAbstractItemModelTester::FailureReportingMode::Fatal);
  auto* grid = new GridMap(h.map.topLevelLayers(), h.ros, "/grid_fixes_mode");
  Feed feed(h.node, "/grid_fixes_mode");
  ASSERT_TRUE(feed.send(makeMsg({"elevation", "uncertainty"}),
                        [&]{ return children(grid) == kPlain; }));
  int removed = 0;
  QObject context;   // declared after `removed`: disconnects before it goes
  QObject::connect(&h.map, &QAbstractItemModel::rowsRemoved, &context,
                   [&](const QModelIndex& parent, int first, int last)
                   {
                     if(parent.internalPointer() == static_cast<camp::map::MapItem*>(grid))
                       removed += last - first + 1;
                   });
  QPersistentModelIndex elevation(childIndex(h.map, grid, "elevation"));
  ASSERT_TRUE(elevation.isValid());

  grid->setBathymetryMode(true);
  ASSERT_TRUE(waitFor(h.node, [&]{ return children(grid) == kBathymetry; }))
    << "children: " << children(grid).size();
  EXPECT_EQ(grid->status(), kClean);
  EXPECT_EQ(removed, 2);                  // elevation and uncertainty, as model rows
  EXPECT_FALSE(elevation.isValid());      // and no index into the tree still names one
  EXPECT_EQ(h.map.rowCount(indexOf(h.map, grid)), 1);

  QPersistentModelIndex composite(childIndex(h.map, grid, "bathymetry"));
  ASSERT_TRUE(composite.isValid());
  grid->setBathymetryMode(false);
  ASSERT_TRUE(waitFor(h.node, [&]{ return children(grid) == kPlain; }));
  EXPECT_EQ(removed, 3);
  EXPECT_FALSE(composite.isValid());

  // Ten quick toggles, ending plain: still exactly the plain children, one row each.
  for(int k = 0; k < 10; ++k)
    grid->setBathymetryMode(k % 2 == 0);
  // The renders they start finish on a worker; let every result land (bounded).
  const auto settle = std::chrono::steady_clock::now() + std::chrono::milliseconds(500);
  while(std::chrono::steady_clock::now() < settle)
    spinAndDrain(h.node);
  ASSERT_TRUE(waitFor(h.node, [&]{ return children(grid) == kPlain &&
                                          !grid->bathymetryStyle().enabled; }));
  EXPECT_EQ(h.map.rowCount(indexOf(h.map, grid)), 2);
}

// camp#249 97dd4fc: a message the composite cannot be made from takes the last picture
// off the map and says why in the status; the next good message restores both.
TEST(GridMapMessages, AFailedBathymetryRenderClearsThePictureAndSaysWhy)
{
  QSettings().clear();
  Harness h;
  auto* grid = new GridMap(h.map.topLevelLayers(), h.ros, "/grid_fixes_fail");
  spinAndDrain(h.node);   // the deferred readSettings()
  grid->setBathymetryMode(true);
  Feed feed(h.node, "/grid_fixes_fail");
  ASSERT_TRUE(feed.send(makeMsg({"elevation", "uncertainty"}),
                        [&]{ return children(grid) == kBathymetry; }));
  ASSERT_TRUE(feed.send(makeMsg({"depth", "uncertainty"}),
                        [&]{ return children(grid).empty(); }))
    << "the picture of the last good message is still up";
  EXPECT_EQ(grid->status().toStdString(),
            "[grid_map_msgs/msg/GridMap] nothing drawn: no elevation layer for bathymetry");
  ASSERT_TRUE(feed.send(makeMsg({"elevation", "uncertainty"}),
                        [&]{ return children(grid) == kBathymetry; }));
  EXPECT_EQ(grid->status(), kClean);
}

// camp#249 957f0a8: fromMessage copies a message's layer matrices and start index
// unchecked. In bathymetry mode a layer whose size does not match the grid, or a start
// index outside it, is refused with a status before any cell is read.
TEST(GridMapMessages, AMisSizedLayerOrAStartIndexOutsideTheGridIsRefused)
{
  QSettings().clear();
  Harness h;
  auto* grid = new GridMap(h.map.topLevelLayers(), h.ros, "/grid_fixes_size");
  spinAndDrain(h.node);   // the deferred readSettings()
  grid->setBathymetryMode(true);
  Feed feed(h.node, "/grid_fixes_size");
  ASSERT_TRUE(feed.send(makeMsg({"elevation", "uncertainty"}),
                        [&]{ return children(grid) == kBathymetry; }));
  const std::string refused = "[grid_map_msgs/msg/GridMap] nothing drawn: bathymetry not "
                              "rendered (start index or layer sizes do not match the grid)";

  // uncertainty as a 6 x 5 matrix (30 cells) in a 10 x 6 grid
  auto bad_size = makeMsg({"elevation", "uncertainty"});
  ASSERT_EQ(bad_size.layers[1], "uncertainty");
  auto& u = bad_size.data[1];
  ASSERT_EQ(u.layout.dim.size(), 2u);
  u.layout.dim[0].size = 5;  u.layout.dim[0].stride = 30;   // column_index: cols
  u.layout.dim[1].size = 6;  u.layout.dim[1].stride = 6;    // row_index: rows
  u.data.resize(30);
  ASSERT_TRUE(feed.send(bad_size, [&]{ return children(grid).empty(); }))
    << "a mis-sized layer was drawn";
  EXPECT_EQ(grid->status().toStdString(), refused);

  ASSERT_TRUE(feed.send(makeMsg({"elevation", "uncertainty"}),
                        [&]{ return children(grid) == kBathymetry; }));
  auto bad_start = makeMsg({"elevation", "uncertainty"});
  bad_start.outer_start_index = 10;   // the grid has 10 rows: 0 to 9
  ASSERT_TRUE(feed.send(bad_start, [&]{ return children(grid).empty(); }));
  EXPECT_EQ(grid->status().toStdString(), refused);
}

// camp#249 7301050: a moved grid (a circular buffer not starting at (0, 0), as
// GridMap::move() leaves it and fromMessage keeps it) is drawn unwrapped: the same
// picture as the same cells stored from (0, 0), with a clean status.
TEST(GridMapMessages, AMovedGridIsDrawnAsTheSameGridUnwrapped)
{
  QSettings().clear();
  Harness h;
  auto* plain = new GridMap(h.map.topLevelLayers(), h.ros, "/grid_fixes_unwrapped");
  auto* moved = new GridMap(h.map.topLevelLayers(), h.ros, "/grid_fixes_moved");
  spinAndDrain(h.node);   // the deferred readSettings()
  plain->setBathymetryMode(true);
  moved->setBathymetryMode(true);

  const grid_map::GridMap cells = makeGrid({"elevation", "uncertainty"});
  // The same cells in a buffer that starts at (3, 2): unwrapped (i, j) is stored at
  // ((i + 3) % 10, (j + 2) % 6), as grid_map's getBufferIndexFromIndex has it.
  grid_map::GridMap buffer = makeGrid({"elevation", "uncertainty"});
  for(const auto& l: cells.getLayers())
    for(int i = 0; i < 10; ++i)
      for(int j = 0; j < 6; ++j)
        buffer.get(l)((i + 3) % 10, (j + 2) % 6) = cells.get(l)(i, j);
  buffer.setStartIndex(grid_map::Index(3, 2));
  ASSERT_FALSE(buffer.isDefaultStartIndex());
  const auto moved_msg = *grid_map::GridMapRosConverter::toMessage(buffer);
  ASSERT_EQ(moved_msg.outer_start_index, 3);
  ASSERT_EQ(moved_msg.inner_start_index, 2);

  Feed plain_feed(h.node, "/grid_fixes_unwrapped");
  Feed moved_feed(h.node, "/grid_fixes_moved");
  ASSERT_TRUE(plain_feed.send(*grid_map::GridMapRosConverter::toMessage(cells),
                              [&]{ return children(plain) == kBathymetry; }));
  ASSERT_TRUE(moved_feed.send(moved_msg, [&]{ return children(moved) == kBathymetry; }));
  EXPECT_EQ(moved->status(), kClean);
  const QImage want = picture(plain, "bathymetry");
  const QImage got = picture(moved, "bathymetry");
  ASSERT_FALSE(want.isNull());
  ASSERT_EQ(got.size(), want.size());
  ASSERT_EQ(got.format(), want.format());
  int differ = 0;
  for(int y = 0; y < want.height(); ++y)
    for(int x = 0; x < want.width(); ++x)
      differ += got.pixel(x, y) != want.pixel(x, y);
  EXPECT_EQ(differ, 0) << "pixels that differ from the unwrapped grid's picture";
}

// camp#249 bf5e579: a latched grid can arrive before the deferred readSettings() has
// applied the persisted style. It is first drawn with the defaults (plain); once the
// settings are read it must be drawn again with them, as the bathymetry composite.
TEST(GridMapMessages, AMessageBeforeTheSettingsAreReadEndsAsTheComposite)
{
  QSettings().clear();
  // itemID is CAMP/Layers/ + the topic (QSettings collapses the doubled slash)
  QSettings().setValue("MapItem/CAMP/Layers//grid_fixes_early/render_mode", "bathymetry");
  Harness h;
  auto* grid = new GridMap(h.map.topLevelLayers(), h.ros, "/grid_fixes_early");
  // A witness on the same node and topic tells when the publisher has delivered.
  int witnessed = 0;
  auto witness = h.node->create_subscription<grid_map_msgs::msg::GridMap>(
    "/grid_fixes_early", rclcpp::QoS(1),
    [&witnessed](const grid_map_msgs::msg::GridMap&) { ++witnessed; });
  auto pub = h.node->create_publisher<grid_map_msgs::msg::GridMap>("/grid_fixes_early",
                                                                   rclcpp::QoS(1));
  const auto msg = makeMsg({"elevation", "uncertainty"});
  // Deliver WITHOUT running Qt events, so readSettings() (a zero timer) has not run:
  // spin the node only, resending until the witness has seen it and a little after.
  auto end = std::chrono::steady_clock::now() + std::chrono::seconds(5);
  while(pub->get_subscription_count() < 2 && std::chrono::steady_clock::now() < end)
    std::this_thread::sleep_for(std::chrono::milliseconds(10));
  ASSERT_EQ(pub->get_subscription_count(), 2u);
  end = std::chrono::steady_clock::now() + std::chrono::seconds(5);
  int extra = 0;
  while(std::chrono::steady_clock::now() < end && extra < 10)
  {
    pub->publish(msg);
    for(int i = 0; i < 5; ++i)
    {
      rclcpp::spin_some(h.node);
      std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
    if(witnessed > 0)
      ++extra;
  }
  ASSERT_GT(witnessed, 0) << "the message was never delivered";
  ASSERT_FALSE(grid->bathymetryStyle().enabled) << "readSettings ran too early for this test";
  // Now let readSettings() run: the last picture must be the composite, not plain.
  EXPECT_TRUE(waitFor(h.node, [&]{ return grid->bathymetryStyle().enabled &&
                                          children(grid) == kBathymetry; }))
    << "children: " << children(grid).size()
    << (children(grid) == kPlain ? " (the plain picture of the early message)" : "");
}

int main(int argc, char** argv)
{
  qputenv("QT_QPA_PLATFORM", "offscreen");
  rclcpp::init(argc, argv);
  QApplication app(argc, argv);
  // Map's ctor writes seeds into QSettings; a test org/app keeps that out of real settings,
  // and a temporary directory keeps the file off the disk once the run is over.
  QCoreApplication::setOrganizationName("camp_test");
  QCoreApplication::setApplicationName("test_grid_layer_visibility");
  QTemporaryDir settings_dir;
  if(!settings_dir.isValid())
    return 1;
  QSettings::setPath(QSettings::NativeFormat, QSettings::UserScope, settings_dir.path());
  ::testing::InitGoogleTest(&argc, argv);
  const int rc = RUN_ALL_TESTS();
  rclcpp::shutdown();
  return rc;
}
