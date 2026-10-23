#ifndef MAP_MAP_H
#define MAP_MAP_H

#include <QAbstractItemModel>

#include "../map_view/map_view.h"

class QGraphicsScene;
class QGraphicsItem;
class QMenu;

namespace camp
{

namespace tools
{
  class ToolsManager;
}

namespace map
{
  class MapItem;
  class TopLevelItem;
  class LayerList;
  class Layer;

/// Implements a model to use with Model/View widgets
/// and provides a QGraphicsScene for viewing
/// in a QGraphicsView.
class Map: public QAbstractItemModel
{
  Q_OBJECT
public:
  explicit Map(QObject *parent = 0);
  ~Map() = default;

  // QAbstractItemModel overrides

  Qt::ItemFlags flags(const QModelIndex & index) const override;
  QVariant data(const QModelIndex & index, int role) const override;
  QVariant headerData(int section, Qt::Orientation orientation, int role) const override;
  int rowCount(const QModelIndex & parent) const override;
  int columnCount(const QModelIndex & parent) const override;
  QModelIndex index(int row, int column, const QModelIndex & parent) const override;
  QModelIndex parent(const QModelIndex & child) const override;

  bool setData(const QModelIndex &index, const QVariant &value, int role=Qt::EditRole) override;

  Qt::DropActions supportedDropActions() const override;

  QStringList mimeTypes() const override;
  QMimeData *mimeData(const QModelIndexList &indexes) const override;
  bool canDropMimeData(const QMimeData* data, Qt::DropAction action, int row, int col, const QModelIndex& parent) const override;
  bool dropMimeData(const QMimeData * data, Qt::DropAction action, int row, int col, const QModelIndex& parent) override;

  /// Returns a pointer to the associated QGraphicsScene object
  /// or nullptr if it can't be found.
  QGraphicsScene* scene() const;

  /// Returns the persistent scene-root item. It is created at construction,
  /// added directly to the scene at the origin with an identity transform, and
  /// outlives any loaded chart. Top-level overlays parent to it so they remain
  /// in the scene independent of whether a BackgroundRaster (depth chart) is
  /// loaded (camp#59 PR6 increment 2). Its scenePos() is (0,0), which the
  /// GeoGraphicsItem::geoToPixel parent-offset shim relies on.
  QGraphicsItem* rootItem() const;

  /// Called by map items to indicate that data relevant to the tree view has changed.
  void updateDisplay(const MapItem* map_item, const QVector<int> &roles = QVector<int>());

  /// Notifies the view of the change then sets the child's parent.
  /// Row specifies the position in the new parent's child list.
  /// If row is 0, default, the item is added at the top of the list.
  /// If row is -1, the item is added at the end of the list.
  void setMapItemParent(MapItem* child_item, MapItem* parent_item, int row = 0);

  /// (field 2026-10-23) Moves a top-level layer to the top of its DrawClass:
  /// directly below the lowest sibling of a higher class, or to the very top when
  /// there is none (map.cpp has the tie-break for orders a drag has mixed). A layer that is not a direct child of the top-level LayerList
  /// is left alone. Only the given layer moves, so an order the operator made by
  /// dragging in the Layers tab is kept; it is reported to views as a row move.
  /// Called by Layer on insertion and from Layer::setDrawClass().
  void placeInDrawClass(Layer* layer);

  /// Sets context menu items for given index
  void contextMenuFor(QMenu* menu, const QModelIndex& index);

  LayerList* topLevelLayers() const;

  /// Returns the ToolsManager this map owns. The ROS node and interaction
  /// tools are parented to it; the app layer attaches the ROS node here so
  /// the map core stays ROS-free.
  tools::ToolsManager* toolsManager() const;
signals:
  void viewportChanged(camp::MapView::Viewport viewport);

private:
  QModelIndex index(const MapItem* map_item) const;

  MapItem* top_level_items_;
  tools::ToolsManager* tools_manager_ = nullptr;
};

} // namespace map
} // namespace camp

#endif
