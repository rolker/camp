// (field 2026-10-23) Top-level layers stack by draw class — background < raster <
// vector — whatever order they are created in, newest on top within a class
// (camp::map::DrawClass, Map::placeInDrawClass). The bug it pins: at the Ocean
// Discovery Day demo the depth contour (a MarkerArray) was discovered before the
// CUBE's GridMap had data, so the grid was created later, stacked on top, and hid
// the contour as the survey covered it. A drag-reorder in the Layers tab is the
// operator's and is never undone by a later insertion.
//
// Two halves: ROS-free layers with a chosen class (the rule itself, and the model
// protocol across the move), and the real layer types the app creates, including
// a GridMap / OccupancyGrid / Markers / Polygon on a real rclcpp node adopted by
// camp::ros::Node (offscreen Qt, no GL), as in test_grid_layer_visibility.
#include <gtest/gtest.h>

#include <atomic>
#include <chrono>
#include <thread>

#include <QAbstractItemModelTester>
#include <QApplication>
#include <QCoreApplication>
#include <QGraphicsScene>
#include <QSettings>
#include <QTemporaryDir>

#include <rclcpp/rclcpp.hpp>
#include <tf2_ros/buffer.hpp>
#include <grid_map_msgs/msg/grid_map.hpp>
#include <visualization_msgs/msg/marker_array.hpp>

#include "map/map.h"
#include "map/layer.h"
#include "map/layer_list.h"
#include "map_tiles/map_tiles.h"
#include "raster/gggs_tile_layer.h"
#include "raster/raster_layer.h"
#include "ros/node.h"
#include "ros/graph_thread.h"
#include "ros/grids/grid_map.h"
#include "ros/grids/occupancy_grid.h"
#include "ros/markers/markers.h"
#include "ros/geometry/polygon.h"

using camp::map::DrawClass;
using camp::map::Layer;
using camp::map::Map;
using camp::map::MapItem;

namespace
{

// A plain layer of a chosen class, as a subclass would set it in its constructor.
class ClassedLayer: public Layer
{
public:
  ClassedLayer(MapItem* parent, const QString& name, DrawClass draw_class):
    Layer(parent, name)
  {
    setDrawClass(draw_class);
  }
};

Layer* background(Map& map, const QString& name)
{
  return new ClassedLayer(map.topLevelLayers(), name, DrawClass::Background);
}
Layer* raster(Map& map, const QString& name)
{
  return new ClassedLayer(map.topLevelLayers(), name, DrawClass::Raster);
}
Layer* vector(Map& map, const QString& name)
{
  return new ClassedLayer(map.topLevelLayers(), name, DrawClass::Vector);
}

// Counts Qt warnings while in scope: QAbstractItemModelTester in Warning mode
// reports each model-protocol violation through qWarning (as in test_map_model).
class WarningTrap
{
public:
  WarningTrap() { count() = 0; previous_ = qInstallMessageHandler(&WarningTrap::handler); }
  ~WarningTrap() { qInstallMessageHandler(previous_); }
  int messages() const { return count().load(); }

private:
  static std::atomic<int>& count()
  {
    static std::atomic<int> c{0};
    return c;
  }
  static void handler(QtMsgType type, const QMessageLogContext& ctx, const QString& msg)
  {
    if(type == QtWarningMsg || type == QtCriticalMsg || type == QtFatalMsg)
      count().fetch_add(1);
    if(previous_)
      previous_(type, ctx, msg);
  }
  static QtMessageHandler previous_;
};
QtMessageHandler WarningTrap::previous_ = nullptr;

QModelIndex layerListIndex(Map& map)
{
  const int n = map.rowCount(QModelIndex());
  for(int i = 0; i < n; ++i)
  {
    auto idx = map.index(i, 0, QModelIndex());
    if(reinterpret_cast<MapItem*>(idx.internalPointer()) == map.topLevelLayers())
      return idx;
  }
  return QModelIndex();
}

// The Layers tab, top to bottom, as the model shows it.
QStringList displayOrder(Map& map)
{
  QStringList out;
  auto parent = layerListIndex(map);
  const int n = map.rowCount(parent);
  for(int i = 0; i < n; ++i)
    out << map.index(i, 0, parent).data(Qt::EditRole).toString();
  return out;
}

// The layers in the order the SCENE paints them, top first — what is actually
// seen on the map, independent of the model's bookkeeping.
QStringList paintOrder(Map& map)
{
  QStringList out;
  for(auto* item: map.scene()->items(Qt::DescendingOrder))
  {
    auto* map_item = dynamic_cast<MapItem*>(item);
    if(map_item && map_item->parentMapItem() == map.topLevelLayers())
      out << map_item->objectName();
  }
  return out;
}

// Both views of the stacking, restricted to the named layers (the Map also seeds
// an OpenStreetMap basemap, checked separately).
QStringList only(const QStringList& order, const QStringList& names)
{
  QStringList out;
  for(const auto& name: order)
    if(names.contains(name))
      out << name;
  return out;
}

bool dropLayerAt(Map& map, const QString& name, int row)
{
  auto parent = layerListIndex(map);
  QModelIndex src;
  for(int i = 0; i < map.rowCount(parent); ++i)
    if(map.index(i, 0, parent).data(Qt::EditRole).toString() == name)
      src = map.index(i, 0, parent);
  if(!src.isValid())
    return false;
  auto* mime = map.mimeData({src});
  const bool ok = map.dropMimeData(mime, Qt::MoveAction, row, 0, parent);
  delete mime;
  return ok;
}

void drain()
{
  for(int i = 0; i < 5; ++i)
    QCoreApplication::processEvents(QEventLoop::AllEvents, 50);
}

#define EXPECT_STACK(map, names, expected)                                     \
  do                                                                           \
  {                                                                            \
    EXPECT_EQ(only(displayOrder(map), names), expected)                        \
        << "Layers tab: " << displayOrder(map).join(",").toStdString();        \
    EXPECT_EQ(only(paintOrder(map), names), expected)                          \
        << "scene: " << paintOrder(map).join(",").toStdString();               \
  } while(0)

} // namespace

// The demo's case: the contour is created first, the grid later. The grid must
// land under it, not on top.
TEST(LayerDrawClass, VectorCreatedBeforeRasterStaysAbove)
{
  QSettings().clear();
  Map map;
  vector(map, "contour");
  raster(map, "grid");
  EXPECT_STACK(map, (QStringList{"contour", "grid"}), (QStringList{"contour", "grid"}));
}

TEST(LayerDrawClass, VectorCreatedAfterRasterStaysAbove)
{
  QSettings().clear();
  Map map;
  raster(map, "grid");
  vector(map, "contour");
  EXPECT_STACK(map, (QStringList{"contour", "grid"}), (QStringList{"contour", "grid"}));
}

// Interleaved creation: each class keeps today's newest-on-top order.
TEST(LayerDrawClass, SameClassIsNewestOnTop)
{
  QSettings().clear();
  Map map;
  const QStringList names{"r1", "v1", "r2", "v2", "r3"};
  raster(map, "r1");
  vector(map, "v1");
  raster(map, "r2");
  vector(map, "v2");
  raster(map, "r3");
  EXPECT_STACK(map, names, (QStringList{"v2", "v1", "r3", "r2", "r1"}));
}

// Backgrounds stay under everything, including one added after the overlays,
// and the seeded OpenStreetMap basemap stays the bottom row.
TEST(LayerDrawClass, BackgroundStaysAtTheBottom)
{
  QSettings().clear();
  Map map;
  ASSERT_EQ(displayOrder(map).last(), "openstreetmap") << "the Map seeds an OSM basemap";
  vector(map, "contour");
  raster(map, "grid");
  background(map, "chart");
  EXPECT_STACK(map, (QStringList{"contour", "grid", "chart", "openstreetmap"}),
               (QStringList{"contour", "grid", "chart", "openstreetmap"}));
}

// A drag in the Layers tab is the operator's: later insertions move only the new
// layer, so the hand-made order survives.
TEST(LayerDrawClass, ManualMoveIsRespected)
{
  QSettings().clear();
  Map map;
  WarningTrap trap;
  QAbstractItemModelTester tester(&map, QAbstractItemModelTester::FailureReportingMode::Warning);
  vector(map, "contour");
  raster(map, "grid");
  ASSERT_EQ(displayOrder(map).mid(0, 2), (QStringList{"contour", "grid"}));

  ASSERT_TRUE(dropLayerAt(map, "grid", 0));   // the operator lifts the grid over the contour
  const QStringList names{"grid", "contour", "track", "grid2"};
  EXPECT_STACK(map, names, (QStringList{"grid", "contour"}));

  vector(map, "track");   // a new vector goes on top, the grid stays over the contour
  EXPECT_STACK(map, names, (QStringList{"track", "grid", "contour"}));

  raster(map, "grid2");   // a new raster goes under the lowest vector, nothing else moves
  EXPECT_STACK(map, names, (QStringList{"track", "grid", "contour", "grid2"}));
  EXPECT_EQ(displayOrder(map).last(), "openstreetmap");
  EXPECT_EQ(trap.messages(), 0) << "model-protocol warning during placement";
}

// Orders a drag has mixed: a vector hidden under the basemap must not pull new
// rasters under the basemap with it, and a basemap overlay (seamarks, radar)
// lifted to the top must not lift new rasters over the vectors.
TEST(LayerDrawClass, MixedManualOrdersStillPlaceSensibly)
{
  {
    QSettings().clear();
    Map map;
    vector(map, "buried");
    vector(map, "contour");
    const int bottom = map.rowCount(layerListIndex(map));
    ASSERT_TRUE(dropLayerAt(map, "buried", bottom));   // under the basemap
    ASSERT_EQ(displayOrder(map).last(), "buried");
    raster(map, "grid");
    EXPECT_STACK(map, (QStringList{"contour", "grid", "openstreetmap", "buried"}),
                 (QStringList{"contour", "grid", "openstreetmap", "buried"}));
  }
  {
    QSettings().clear();
    Map map;
    vector(map, "contour");
    ASSERT_TRUE(dropLayerAt(map, "openstreetmap", 0));   // basemap overlay to the top
    raster(map, "grid");
    EXPECT_STACK(map, (QStringList{"openstreetmap", "contour", "grid"}),
                 (QStringList{"openstreetmap", "contour", "grid"}));
  }
}

// Changing a layer's class re-places it, and every placement is a clean row move.
TEST(LayerDrawClass, PlacementKeepsTheModelValid)
{
  QSettings().clear();
  Map map;
  WarningTrap trap;
  QAbstractItemModelTester tester(&map, QAbstractItemModelTester::FailureReportingMode::Warning);
  for(int i = 0; i < 3; ++i)
  {
    vector(map, QString("v%1").arg(i));
    raster(map, QString("r%1").arg(i));
    background(map, QString("b%1").arg(i));
  }
  EXPECT_STACK(map, (QStringList{"v2", "v1", "v0", "r2", "r1", "r0", "b2", "b1", "b0", "openstreetmap"}),
               (QStringList{"v2", "v1", "v0", "r2", "r1", "r0", "b2", "b1", "b0", "openstreetmap"}));
  EXPECT_EQ(trap.messages(), 0) << "model-protocol warning during placement";
}

// ---- the real layer types ----

namespace
{
struct Harness
{
  rclcpp::Node::SharedPtr node;
  std::shared_ptr<tf2_ros::Buffer> buffer;
  Map map;
  camp::ros::Node* ros = nullptr;

  Harness()
  {
    static int counter = 0;
    node = rclcpp::Node::make_shared("camp_layer_draw_class_test_" + std::to_string(counter++));
    buffer = std::make_shared<tf2_ros::Buffer>(node->get_clock());
    ros = new camp::ros::Node(map.toolsManager(), node, buffer);
    drain();
  }

  ~Harness()
  {
    // The adopted node's wrapper does not stop its graph thread; stop it here.
    if(ros && ros->graphThread())
    {
      ros->graphThread()->requestInterruption();
      ros->graphThread()->wait();
    }
  }
};
}  // namespace

TEST(LayerDrawClass, EachLayerTypeHasItsClass)
{
  QSettings().clear();
  Harness h;
  auto* layers = h.map.topLevelLayers();
  QTemporaryDir tiles_dir;
  ASSERT_TRUE(tiles_dir.isValid());

  EXPECT_EQ((new Layer(layers, "AIS"))->drawClass(), DrawClass::Vector);
  EXPECT_EQ((new camp::map_tiles::MapTiles(layers, "late_tiles"))->drawClass(), DrawClass::Background);
  EXPECT_EQ((new camp::raster::RasterLayer(layers, "/nonexistent/chart.tif"))->drawClass(),
            DrawClass::Background);
  EXPECT_EQ((new camp::raster::GggsTileLayer(layers, tiles_dir.path()))->drawClass(), DrawClass::Raster);
  EXPECT_EQ((new camp::ros::grids::GridMap(layers, h.ros, "/grid"))->drawClass(), DrawClass::Raster);
  EXPECT_EQ((new camp::ros::grids::OccupancyGrid(layers, h.ros, "/costmap"))->drawClass(),
            DrawClass::Raster);
  EXPECT_EQ((new camp::ros::markers::Markers(layers, h.ros, "/markers", "visualization_msgs/msg/MarkerArray"))
                ->drawClass(),
            DrawClass::Vector);
  EXPECT_EQ((new camp::ros::geometry::Polygon(layers, h.ros, "/polygon"))->drawClass(), DrawClass::Vector);
  drain();
}

// The demo, end to end through topic discovery: the contour's MarkerArray is
// published (and its layer discovered) before the CUBE's GridMap; a basemap added
// afterwards goes under both. The grid must not cover the contour.
TEST(LayerDrawClass, DiscoveredGridStaysUnderAnEarlierMarkerArray)
{
  QSettings().clear();
  Harness h;
  const auto has_layer = [&h](const QString& name)
  {
    for(int i = 0; i < 200; ++i)
    {
      if(displayOrder(h.map).contains(name))
        return true;
      std::this_thread::sleep_for(std::chrono::milliseconds(25));
      drain();
    }
    return false;
  };
  auto contour = h.node->create_publisher<visualization_msgs::msg::MarkerArray>("/demo/depth_contour", 1);
  ASSERT_TRUE(has_layer("/demo/depth_contour")) << "MarkerArray topic not discovered";
  auto grid = h.node->create_publisher<grid_map_msgs::msg::GridMap>("/demo/mbes/grid", 1);
  ASSERT_TRUE(has_layer("/demo/mbes/grid")) << "GridMap topic not discovered";
  new camp::map_tiles::MapTiles(h.map.topLevelLayers(), "late_tiles");
  drain();
  const QStringList names{"/demo/depth_contour", "/demo/mbes/grid", "late_tiles", "openstreetmap"};
  EXPECT_STACK(h.map, names, names);
  EXPECT_EQ(displayOrder(h.map).count("/demo/depth_contour"), 1);
  EXPECT_EQ(displayOrder(h.map).count("/demo/mbes/grid"), 1);
}

// Hidden names (any `/`-separated part starting with `_`) are skipped by
// discovery. On Rolling the buffer-aware middleware adds a hidden
// `<topic>/_buf_cpu` companion for each publisher and subscription; before the
// fix each one got a layer, whose subscription made the next level, and the
// names tree grew until the main thread never returned (one CPU, rolker/camp#262).
TEST(LayerDrawClass, HiddenNamesAreRecognised)
{
  using camp::ros::isHiddenName;
  EXPECT_TRUE(isHiddenName("/demo/depth_contour/_buf_cpu"));
  EXPECT_TRUE(isHiddenName("/_hidden"));
  EXPECT_TRUE(isHiddenName("_hidden/topic"));
  EXPECT_TRUE(isHiddenName("/a/_b/c"));
  EXPECT_FALSE(isHiddenName("/demo/depth_contour"));
  EXPECT_FALSE(isHiddenName("/demo/mbes_grid"));
  EXPECT_FALSE(isHiddenName("/a//b"));
  EXPECT_FALSE(isHiddenName("/"));
  EXPECT_FALSE(isHiddenName(""));
}

TEST(LayerDrawClass, NoLayerForAHiddenName)
{
  QSettings().clear();
  Harness h;
  const auto has_layer = [&h](const QString& name)
  {
    for(int i = 0; i < 200; ++i)
    {
      if(displayOrder(h.map).contains(name))
        return true;
      std::this_thread::sleep_for(std::chrono::milliseconds(25));
      drain();
    }
    return false;
  };
  // Published first, so it is in the graph before the visible topic is found.
  auto hidden = h.node->create_publisher<visualization_msgs::msg::MarkerArray>("/demo/hidden_test/_buf_cpu", 1);
  auto visible = h.node->create_publisher<visualization_msgs::msg::MarkerArray>("/demo/hidden_test", 1);
  ASSERT_TRUE(has_layer("/demo/hidden_test")) << "MarkerArray topic not discovered";
  // A few more graph rounds, for a hidden layer (or a companion's) to show up.
  for(int i = 0; i < 20; ++i)
  {
    std::this_thread::sleep_for(std::chrono::milliseconds(25));
    drain();
  }
  for(const auto& name: displayOrder(h.map))
    EXPECT_FALSE(camp::ros::isHiddenName(name.toStdString())) << "layer for hidden name " << name.toStdString();
  EXPECT_EQ(displayOrder(h.map).count("/demo/hidden_test"), 1);
}

int main(int argc, char** argv)
{
  qputenv("QT_QPA_PLATFORM", "offscreen");
  rclcpp::init(argc, argv);
  QApplication app(argc, argv);
  // Map's ctor writes seeds into QSettings; a test org/app keeps that out of real settings.
  QCoreApplication::setOrganizationName("camp_test");
  QCoreApplication::setApplicationName("test_layer_draw_class");
  ::testing::InitGoogleTest(&argc, argv);
  const int rc = RUN_ALL_TESTS();
  rclcpp::shutdown();
  return rc;
}
