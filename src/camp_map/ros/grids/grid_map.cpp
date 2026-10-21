#include "grid_map.h"
#include "crash_handler.h"
#include <grid_map_ros/grid_map_ros.hpp>
#include "../../map_view/web_mercator.h"
#include <geometry_msgs/msg/pose_stamped.hpp>
#include "../node.h"
#include "marine_autonomy/gz4d_geo.h"
#include <tf2/utils.h>
#include "grid_layer.h"
#include <marine_colormap/palette.hpp>
#include <marine_colormap/color.hpp>
#include <QColor>
#include <QMenu>
#include <QAction>
#include <QSettings>
#include <tuple>

namespace camp
{
namespace ros
{
namespace grids
{

std::pair<double, double> colourRange(double data_min, double data_max,
                                      marine_colormap::RangeMode mode, float lo, float hi)
{
  if(mode == marine_colormap::RangeMode::Manual)
    return std::make_pair(static_cast<double>(lo), static_cast<double>(hi));
  return std::make_pair(data_min, data_max);
}

GridMap::GridMap(MapItem* parent, Node* node, QString topic):
  Layer(parent, node, topic), topic_(topic.toStdString())
{
  qRegisterMetaType<GridMapLayerData>("GridMapLayerData");
  qRegisterMetaType<GridMapData>("GridMapData");

  connect(this, &GridMap::newGridData, this, &GridMap::updateGrid);

  subscribe();
  setStatus("[grid_map_msgs/msg/GridMap]");
  // [camp#208] Seed the visibility mirror from real state. A QGraphicsItem is
  // VISIBLE from construction, and setVisibleHelper() returns before
  // itemChange() when the state is unchanged — so map::Layer::readSettings()'s
  // setVisible(true) fires no event. Without this seed the mirror stays false
  // for the whole life of any layer the operator never toggles, and the layer
  // renders nothing while looking enabled. Parenting is complete here, so
  // isVisible() is meaningful; this runs on the GUI thread.
  visible_.store(isVisible(), std::memory_order_relaxed);
}


GridMap::~GridMap()
{
  // [camp#209] Drop the subscription FIRST. shutdown_ alone was not enough: a
  // callback arriving after it was set could still take the mutex and reach
  // requestRenderLocked(), launching a NEW worker bound to `this` that the
  // captured `pending` future below does not cover. Resetting the subscription
  // stops callbacks at the source.
  subscription_.reset();

  // Stop the worker from relaunching, then wait for the in-flight render so it
  // can't touch this object after destruction.
  QFuture<void> pending;
  {
    QMutexLocker lock(&mutex_);
    shutdown_ = true;
    pending = process_future_;
  }
  pending.waitForFinished();
}

void GridMap::startRenderLocked()
{
  // Snapshot the inputs under the lock so the worker is fully isolated from
  // mutex_-guarded state.
  rendering_ = true;
  process_future_ = QtConcurrent::run(this, &GridMap::processGridMap, last_msg_, colormap_name_,
                                      range_model_.mode(), range_model_.lo(), range_model_.hi());
}

void GridMap::requestRenderLocked()
{
  // [camp#209] Never start work once teardown has begun — belt to the
  // subscription reset in the destructor.
  if(shutdown_)
    return;
  if(rendering_)
    render_pending_ = true;   // coalesce; onProcessFinished() will pick it up
  else
    startRenderLocked();
}

void GridMap::onProcessFinished()
{
  QMutexLocker lock(&mutex_);
  if(!shutdown_ && render_pending_)
  {
    render_pending_ = false;
    startRenderLocked();      // rendering_ stays true across the relaunch
  }
  else
    rendering_ = false;
}

void GridMap::subscribe()
{
  if(subscription_ || !node_ || !node_->node())
    return;
  rclcpp::QoS qos(1);
  qos.durability_best_available();
  subscription_ = node_->node()->create_subscription<grid_map_msgs::msg::GridMap>(topic_, qos, std::bind(&GridMap::gridMapCallback, this, std::placeholders::_1));
}

void GridMap::unsubscribe()
{
  subscription_.reset();
}

QVariant GridMap::itemChange(GraphicsItemChange change, const QVariant& value)
{
  // [camp#208] Becoming visible is the only chance to draw a latched dataset that
  // arrived while this layer was hidden — nothing will republish it.
  if(change == ItemVisibleHasChanged)
  {
    const bool shown = value.toBool();
    // [camp#208] Mirror for the ROS callback thread — see visible_.
    visible_.store(shown, std::memory_order_relaxed);
    if(shown)
    {
      subscribe();
      QMutexLocker lock(&mutex_);
      if(has_last_msg_)
        requestRenderLocked();
    }
    else
      unsubscribe();   // nobody looks: do not receive and copy grids for nothing
  }
  return Layer::itemChange(change, value);
}

void GridMap::gridMapCallback(const grid_map_msgs::msg::GridMap &data)
{
  QMutexLocker lock(&mutex_);
  last_msg_ = data;       // [camp#63] keep the latest for colormap re-render
  has_last_msg_ = true;
  // [camp#208] Keep the message (a re-render on show or on a colormap change
  // needs it) but do NOT rasterise for a layer the operator has switched off.
  // The render is the expensive half: a grid-sized ARGB image plus its pixmap,
  // held for as long as the layer exists. itemChange() above repaints on show.
  // [camp#208] visible_ not isVisible(): this is the ROS callback thread.
  if(visible_.load(std::memory_order_relaxed))
    requestRenderLocked();
}

void GridMap::processGridMap(grid_map_msgs::msg::GridMap data, std::string colormap_name,
                             marine_colormap::RangeMode range_mode, float range_lo,
                             float range_hi)
{
  // [#217] First statement of a QtConcurrent worker: give this pool thread an
  // alternate signal stack, without which a stack-overflow SIGSEGV here cannot
  // be reported at all. Idempotent — a thread_local pointer test — so the pool
  // pays for it once per thread, not once per task. Guarded by the
  // check_worker_alt_stacks test; see camp_crash/crash_handler.h.
  camp_crash::install_thread_alt_stack();

  GridMapData grid_data;
  if(renderToData(data, colormap_name, range_mode, range_lo, range_hi, grid_data))
    emit newGridData(grid_data);
  onProcessFinished();
}

bool GridMap::renderToData(const grid_map_msgs::msg::GridMap &data,
                           const std::string &colormap_name,
                           marine_colormap::RangeMode range_mode, float range_lo,
                           float range_hi, GridMapData &grid_data)
{
  // [camp#141] Resolve the palette once for the whole message; unknown -> grayscale.
  const marine_colormap::Palette* palette = marine_colormap::find_palette(colormap_name);
  if(!palette)
    palette = marine_colormap::find_palette("grayscale");
  grid_map::GridMap grid_map;
  auto node = node_->node();
  rclcpp::Clock clock;
  if(!grid_map::GridMapRosConverter::fromMessage(data, grid_map))
  {
    RCLCPP_WARN_STREAM_THROTTLE(node->get_logger(), clock, 2000, "Unable to convert GridMap message");
    return false;
  }
  if(grid_map.getLayers().empty())
  {
    RCLCPP_WARN_STREAM_THROTTLE(node->get_logger(), clock, 2000, "Got GridMap message with no layers");
    return false;
  }
  try
  {
    grid_data.center = transformToWebMercator(data.info.pose, data.header);
  }
  catch (tf2::TransformException &ex)
  {
    RCLCPP_WARN_STREAM(node->get_logger(), ex.what());
    return false;
  }
  grid_data.meters_per_pixel = data.info.resolution;

  for(const auto & layer: grid_map.getLayers())
  {
    GridMapLayerData grid_layer_data;
    grid_layer_data.layer_name = layer;
    auto size = grid_map.getSize();
    grid_layer_data.grid_image = QImage(size.x(), size.y(), QImage::Format_ARGB32);
    grid_layer_data.grid_image.fill(Qt::transparent);

    double min_value = std::numeric_limits<double>::max();
    double max_value = std::numeric_limits<double>::lowest();

    for(grid_map::GridMapIterator iterator(grid_map); !iterator.isPastEnd(); ++iterator)
    {
      double value = grid_map.at(layer, *iterator);
      min_value = std::min(min_value, value);
      max_value = std::max(max_value, value);
    }

    // A Manual range replaces the data extents: the palette is stretched over the
    // pinned [lo, hi] and values beyond it saturate (Palette::sample clamps).
    std::tie(min_value, max_value) = colourRange(min_value, max_value, range_mode,
                                                 range_lo, range_hi);
    grid_layer_data.range = std::make_pair(min_value, max_value);

    // If all values are identical, slightly adjust the range
    // This avoids division by zero and treats the value as a flag
    // Indicating a valid cell (This assumes invalid cells hold nan)
    if(min_value == max_value)
    {
      min_value -= 1.0;
    }

    if(min_value < max_value)
    {
      for(grid_map::GridMapIterator iterator(grid_map); !iterator.isPastEnd(); ++iterator)
      {
        double value = grid_map.at(layer, *iterator);
        if(!std::isnan(value))
        {
          // [camp#63 / camp#141] Normalised value -> colour via the selected
          // marine_colormap palette (Palette::sample clamps to [0,1]); invalid
          // (NaN) cells are left transparent by the fill above. Default grayscale.
          value = (value - min_value) / (max_value - min_value);
          const marine_colormap::Rgba8 c =
            marine_colormap::to_rgba8(palette->sample(static_cast<float>(value)));
          grid_layer_data.grid_image.setPixelColor(
            QPoint(size.x()-1-iterator.getUnwrappedIndex().x(), iterator.getUnwrappedIndex().y()),
            QColor(c.r, c.g, c.b, c.a));
        }
      }
    }
    grid_data.layers.push_back(grid_layer_data);
  }
  return true;
}

void GridMap::updateGrid(const GridMapData& data)
{
  setWebMercatorPositionAndScale(data.center, data.meters_per_pixel);
  for(const auto& layer_data: data.layers)
  {
    updateGridLayer(layer_data);
  }
}

GridLayer * GridMap::gridLayer(const QString & layer_name) const
{
  for(auto item: childItems())
  {
    GridLayer * layer = qgraphicsitem_cast<GridLayer*>(item);
    if(layer && layer->objectName() == layer_name)
      return layer;
  }
  return nullptr;
}

void GridMap::updateGridLayer(const GridMapLayerData& data)
{
  GridLayer * layer = gridLayer(QString::fromStdString(data.layer_name));
  if(!layer)
  {
    layer = new GridLayer(this, node_, data.layer_name.c_str());
  }
  layer->updateGridLayer(data);
}

void GridMap::setColormap(const std::string& name)
{
  {
    QMutexLocker lock(&mutex_);
    if(name == colormap_name_)
      return;
    colormap_name_ = name;
    if(has_last_msg_)             // re-render the cached grid with the new ramp
      requestRenderLocked();      // coalesced: not lost even if a render is in flight
  }
  writeSettings();                // QSettings I/O outside the lock
}

void GridMap::setRangeOverride(float lo, float hi)
{
  {
    QMutexLocker lock(&mutex_);
    range_model_.set_manual(lo, hi);
    if(has_last_msg_)
      requestRenderLocked();
  }
  writeSettings();
}

void GridMap::resetRangeToAuto()
{
  {
    QMutexLocker lock(&mutex_);
    range_model_.reset();
    if(has_last_msg_)
      requestRenderLocked();
  }
  writeSettings();
}

void GridMap::contextMenu(QMenu* menu)
{
  Layer::contextMenu(menu);
  // [camp#141] Expose the FULL marine_colormap registry, not just the legacy ramps.
  std::string current;
  {
    QMutexLocker lock(&mutex_);
    current = colormap_name_;
  }
  QMenu* colormap_menu = menu->addMenu("Colormap");
  for(const std::string& name : marine_colormap::palette_names())
  {
    QAction* action = colormap_menu->addAction(QString::fromStdString(name));
    action->setCheckable(true);
    action->setChecked(name == current);
    connect(action, &QAction::triggered, this, [this, name]() { setColormap(name); });
  }
  // A pinned range (seeded by a settings file, e.g. the demo's) can be released here;
  // pinning one is a settings-file matter (range_mode/range_min/range_max), as for
  // the live coverage layer's keys.
  bool manual;
  {
    QMutexLocker lock(&mutex_);
    manual = range_model_.mode() == marine_colormap::RangeMode::Manual;
  }
  QAction* auto_range = menu->addAction("Colour range follows the data");
  auto_range->setCheckable(true);
  auto_range->setChecked(!manual);
  auto_range->setEnabled(manual);
  connect(auto_range, &QAction::triggered, this, [this]() { resetRangeToAuto(); });
}

void GridMap::readSettings()
{
  Layer::readSettings();
  QSettings settings;
  settings.beginGroup("MapItem");
  settings.beginGroup(itemID());
  // [camp#141] Persisted palette name; case-insensitive read + registry-validated
  // (unknown -> grayscale).
  // Literal default avoids reading colormap_name_ without holding mutex_; the
  // registry-validation below already falls back to "grayscale" for unknowns.
  std::string name = settings.value(
    "colormap", "grayscale").toString().toLower().toStdString();
  if(!marine_colormap::palette_index(name))
    name = "grayscale";
  // Persisted colour range, the keys SonarLiveCacheLayer uses (camp#142): "manual"
  // with both bounds pins the scale; anything else leaves it following the data.
  const QString range_mode = settings.value("range_mode", "auto").toString();
  const bool has_manual_range = range_mode == "manual" &&
    settings.contains("range_min") && settings.contains("range_max");
  const float range_min = settings.value("range_min", 0.0).toFloat();
  const float range_max = settings.value("range_max", 1.0).toFloat();
  settings.endGroup();
  settings.endGroup();
  QMutexLocker lock(&mutex_);
  colormap_name_ = name;
  if(has_manual_range)
    range_model_.set_manual(range_min, range_max);
  else
    range_model_.reset();
}

void GridMap::writeSettings()
{
  Layer::writeSettings();
  QSettings settings;
  settings.beginGroup("MapItem");
  settings.beginGroup(itemID());
  std::string name;
  bool manual;
  float lo, hi;
  {
    QMutexLocker lock(&mutex_);   // snapshot; QSettings I/O stays unlocked
    name = colormap_name_;
    manual = range_model_.mode() == marine_colormap::RangeMode::Manual;
    lo = range_model_.lo();
    hi = range_model_.hi();
  }
  settings.setValue("colormap", QString::fromStdString(name));
  settings.setValue("range_mode", manual ? "manual" : "auto");
  settings.setValue("range_min", lo);
  settings.setValue("range_max", hi);
  settings.endGroup();
  settings.endGroup();
}

}  // namespace grids
}  // namespace ros
}  // namespace camp
