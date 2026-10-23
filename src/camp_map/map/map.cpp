#include "map.h"
#include <QGraphicsScene>
#include "../tools/tools_manager.h"
#include "layer_list.h"
#include "../background/background_manager.h"
#include "map_item_mime_data.h"
#include <QMenu>
#include "layer.h"

#include <QDebug>

namespace camp
{
namespace map
{

Map::Map(QObject *parent):
  QAbstractItemModel(parent)
{
  auto scene = new QGraphicsScene(this);
  top_level_items_ = new MapItem("CAMP");
  scene->addItem(top_level_items_);

  new LayerList(top_level_items_);

  tools_manager_ = new tools::ToolsManager(top_level_items_);
  auto background_manager = new background::BackgroundManager(tools_manager_);
  background_manager->createDefaultLayers();

  // The ROS node is attached by the application layer (see MainWindow) via
  // toolsManager(), so the map core has no ROS dependency.
}

tools::ToolsManager* Map::toolsManager() const
{
  return tools_manager_;
}


QGraphicsScene* Map::scene() const
{
  for(auto child: children())
  {
    auto scene = qobject_cast<QGraphicsScene*>(child);
    if(scene)
      return scene;
  }
  return nullptr;
}

QGraphicsItem* Map::rootItem() const
{
  return top_level_items_;
}


Qt::ItemFlags Map::flags(const QModelIndex & index) const
{
  Qt::ItemFlags f = QAbstractItemModel::flags(index);
  auto map_item = reinterpret_cast<MapItem*>(index.internalPointer());
  if(map_item)
    map_item->updateFlags(f);
  return f;
}


QVariant Map::data(const QModelIndex & index, int role) const
{
  QVariant data;
  auto map_item = reinterpret_cast<MapItem*>(index.internalPointer());
  if(map_item)
    switch(role)
    {
      case Qt::DisplayRole:
      {
        QString display = map_item->objectName();
        auto status = map_item->status();
        if(!status.isEmpty())
          display += " "+status;
        data.setValue(display);
        break;
      }
      case Qt::EditRole:
        data.setValue(map_item->objectName());
        break;
      case Qt::CheckStateRole:
        if(flags(index)&Qt::ItemIsUserCheckable)
        {
          if(map_item->isVisible())
            data.setValue(Qt::Checked);
          else
            data.setValue(Qt::Unchecked);
        }
        break;
    }

  return data;
}

bool Map::setData(const QModelIndex &index, const QVariant &value, int role)
{
  auto map_item = reinterpret_cast<MapItem*>(index.internalPointer());
  if(map_item)
    switch(role)
    {
      case Qt::EditRole:
        map_item->setObjectName(value.value<QString>());
        emit dataChanged(index, index, QVector<int>(1,role));
        return true;
      case Qt::CheckStateRole:
        map_item->setVisible(value.value<Qt::CheckState>());
        emit dataChanged(index, index, QVector<int>(1,role));
        return true;
    }
  return false;
}

QVariant Map::headerData(int section, Qt::Orientation orientation, int role) const
{
  QVariant data;
  if(orientation == Qt::Horizontal && role == Qt::DisplayRole && section == 0)
    data.setValue(QString("Name"));
  return data;
}

int Map::rowCount(const QModelIndex & parent) const
{
  if(parent.isValid())
  {
    if(parent.column() == 0)
    {
      auto map_item = reinterpret_cast<MapItem*>(parent.internalPointer());
      if(map_item)
        return map_item->childMapItems().size();
    }
    return 0;
  }
  return top_level_items_->childMapItems().size();
}


int Map::columnCount(const QModelIndex & parent) const
{
  if(!parent.isValid() || parent.column() == 0)
    return 1;
  return 0;
}


QModelIndex Map::index(int row, int column, const QModelIndex& parent) const
{
  MapItem* parent_map_item = reinterpret_cast<MapItem*>(parent.internalPointer());
  if(!parent_map_item)
    parent_map_item =top_level_items_;

  if(!parent.isValid() || parent.column() == 0)
  {
    if(row >= 0 && column == 0)
    {
      auto map_items = parent_map_item->childMapItems();
      if(row < map_items.size())
      {
        // Items are stored in order they are rendered, but we
        // want to show items which are drawn last at the top of the list.
        // For example, a ship track should be drawn over a background map so will be later in the list than the background map.
        int list_row = map_items.size()-1-row;
        return createIndex(row, column, map_items[list_row]);
      }
    }
  }
  return QModelIndex();
}

QModelIndex Map::index(const MapItem* map_item) const
{
  if(map_item != nullptr && map_item != top_level_items_)
  {
    auto parent_item = map_item->parentMapItem();
    if(parent_item)
    {
      auto parent_index = index(parent_item);
      if(!parent_index.isValid() && parent_item != top_level_items_)
      {
        // parent not in model
        return QModelIndex();
      }
      auto siblings = parent_item->childConstMapItems();
      // reverse list index, see index(int, int, const QModelIndex&) for details
      int list_row = siblings.size()-1-siblings.indexOf(map_item);
      auto ret = index(list_row, 0, index(parent_item));
      assert(map_item == ret.internalPointer());
      return ret;
    }
  }
  return QModelIndex();
}


QModelIndex Map::parent(const QModelIndex & child) const
{
  MapItem* child_item = reinterpret_cast<MapItem*>(child.internalPointer());
  if(child_item)
  {
    MapItem* parent_item = child_item->parentMapItem();
    assert(((void*)(parent_item) != this));
    if(parent_item)
    {
      auto grandparent_item = parent_item->parentMapItem();
      assert(((void*)(grandparent_item) != this));
      if(grandparent_item)
      {
        // Reverse row index number. See Map::index for details.
        auto parent_siblings = grandparent_item->childMapItems();
        int parent_row = parent_siblings.size()-1-parent_siblings.indexOf(parent_item);

        return createIndex(parent_row, 0, parent_item);
      }
    }
  }
  return QModelIndex();
}

Qt::DropActions Map::supportedDropActions() const
{
  return Qt::MoveAction;
}

QStringList Map::mimeTypes() const
{
  QStringList types;
  types << MapItem::MimeType;
  return types;
}

QMimeData * Map::mimeData(const QModelIndexList &indexes) const
{
  if(!indexes.empty())
  {
    auto map_item = reinterpret_cast<MapItem*>(indexes.front().internalPointer());
    if(map_item)
    {
      MapItemMimeData *mimeData = new MapItemMimeData;
      mimeData->setMapItem(map_item);
      return mimeData;
    }
  }
  return nullptr;
}

bool Map::canDropMimeData(const QMimeData* data, Qt::DropAction action, int row, int col, const QModelIndex& parent) const
{
  auto parent_item = reinterpret_cast<MapItem*>(parent.internalPointer());
  if(parent_item)
    return parent_item->canDropMimeData(data, action, row, col);
  return false;
}

bool Map::dropMimeData(const QMimeData * data, Qt::DropAction action, int row, int col, const QModelIndex& parent)
{
  auto parent_item = reinterpret_cast<MapItem*>(parent.internalPointer());
  if(parent_item)
    if(action == Qt::MoveAction && col == 0)
    {
      auto map_item_data = qobject_cast<const MapItemMimeData*>(data);
      if(map_item_data)
      {
        auto map_item = map_item_data->mapItem();
        if(map_item)
        {
          setMapItemParent(map_item, parent_item, row);
          return true;
        }
      }
    }
  return false;
}

void Map::updateDisplay(const MapItem* map_item, const QVector<int> &roles)
{
  auto item_index = index(map_item);
  emit dataChanged(item_index, item_index, roles);
}


void Map::setMapItemParent(MapItem* child_item, MapItem* parent_item, int row)
{
  if(!child_item)
    return;

  // Check if already in the model
  auto existing_index = index(child_item);
  if(existing_index.isValid())
  {
    auto old_parent_item = child_item->parentMapItem();
    if(old_parent_item == parent_item)
    {
      if(existing_index.row() == row)
        return; // no change
      // if we are moving down in the same list, account for our old spot.
      if(existing_index.row() < row)
        row -= 1;
    }

    beginRemoveRows(existing_index.parent(), existing_index.row(), existing_index.row());
    child_item->setParentItem(nullptr);
    endRemoveRows();
  }
 
  if(parent_item)
  {
    auto parent_index = index(parent_item);
    // [#59] A negative or out-of-range row means "append at the end" — the
    // documented contract, and what a drag-drop onto the parent (rather than
    // between rows) delivers as row == -1. Normalise before beginInsertRows: a
    // raw -1 (or row > count) is an invalid insert position that violates the
    // QAbstractItemModel protocol. The moving child was already detached above,
    // so childMapItems() here excludes it, making count the valid append index.
    const int child_count = parent_item->childMapItems().size();
    if(row < 0 || row > child_count)
      row = child_count;
    beginInsertRows(parent_index, row, row);
    child_item->setParentItem(parent_item);
    if(row > 0)
    {
      auto siblings = parent_item->childMapItems();
      auto stack_before_target = siblings.rbegin();
      for(int i = 0; i < row && stack_before_target+1 != siblings.rend(); i++)
        ++stack_before_target;
      if(child_item != *stack_before_target)
        child_item->stackBefore(*stack_before_target);
    }
    endInsertRows();
  }
  else
  {
    child_item->setParentItem(nullptr);
  }
}

namespace
{
// A top-level child that is not a Layer stacks with the vector overlays.
DrawClass drawClassOf(const MapItem* item)
{
  auto* layer = dynamic_cast<const Layer*>(item);
  return layer ? layer->drawClass() : DrawClass::Vector;
}
} // namespace

void Map::placeInDrawClass(Layer* layer)
{
  if(!layer)
    return;
  auto* layers = qgraphicsitem_cast<LayerList*>(layer->parentMapItem());
  if(!layers)
    return;

  // Render order, bottom first; the model shows it reversed (see index()).
  const auto siblings = layers->childMapItems();
  const int current = siblings.indexOf(layer);
  if(current < 0)
    return;
  const DrawClass draw_class = layer->drawClass();

  // The slot is directly below `above`, the lowest higher-class sibling. Normally
  // the classes are contiguous and that is also above every lower-class sibling.
  // After a drag has mixed them, prefer the lowest higher-class sibling that sits
  // above the highest lower-class one (so a vector dragged under the basemap does
  // not drag new rasters under it too); when there is none, still never cover a
  // higher class (so a basemap overlay dragged to the top does not lift new
  // rasters over the vectors).
  int highest_lower = -1;
  for(int i = 0; i < siblings.size(); i++)
    if(siblings[i] != layer && drawClassOf(siblings[i]) < draw_class)
      highest_lower = i;
  int above_index = -1;
  for(int i = highest_lower+1; i < siblings.size() && above_index < 0; i++)
    if(siblings[i] != layer && drawClassOf(siblings[i]) > draw_class)
      above_index = i;
  for(int i = 0; i < siblings.size() && above_index < 0; i++)
    if(siblings[i] != layer && drawClassOf(siblings[i]) > draw_class)
      above_index = i;
  MapItem* above = above_index >= 0 ? siblings[above_index] : nullptr;

  // Destination as a model row before the move: just under `above` in the list,
  // or row 0 (the top). beginMoveRows refuses a move onto the current position.
  const int n = siblings.size();
  const int source_row = n-1-current;
  const int destination_row = above ? n-above_index : 0;
  auto parent_index = index(layers);
  if(!beginMoveRows(parent_index, source_row, source_row, parent_index, destination_row))
    return;
  // stackBefore() only ever moves an item down, so an item that has to go up is
  // first lifted to the top by re-adding it (as setMapItemParent does).
  if(!above || current < above_index)
  {
    layer->setParentItem(nullptr);
    layer->setParentItem(layers);
  }
  if(above)
    layer->stackBefore(above);
  endMoveRows();
}

void Map::contextMenuFor(QMenu* menu, const QModelIndex& index)
{
  auto map_item = reinterpret_cast<MapItem*>(index.internalPointer());
  if(map_item)
    map_item->contextMenu(menu);
}

LayerList* Map::topLevelLayers() const
{
  for(auto item: top_level_items_->childMapItems())
  {
    auto layers = qgraphicsitem_cast<LayerList*>(item);
    if(layers)
      return layers;
  }
  return nullptr;
}


} // namespace map
} // namespace camp
