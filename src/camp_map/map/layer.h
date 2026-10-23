#ifndef MAP_LAYER_H
#define MAP_LAYER_H

#include "map_item.h"

namespace camp
{
namespace map
{

/// (field 2026-10-23) Where a top-level layer stacks among its siblings in the
/// Layers list, bottom to top. A new top-level layer is placed at the TOP of its
/// own class — above every layer of its class or a lower one, below every layer of
/// a higher class — instead of on top of everything, so a raster that is
/// discovered late cannot bury a vector overlay that was discovered early (the
/// demo's depth contour under the CUBE's grid). Within a class, newest is on top.
/// Placement happens only when the layer is inserted (or its class is set): a
/// drag-reorder in the Layers tab goes through Map::setMapItemParent() with an
/// explicit row and is never undone. See Map::placeInDrawClass().
enum class DrawClass
{
  Background = 0,  ///< basemap tiles (MapTiles) and charts / opened rasters (RasterLayer)
  Raster = 1,      ///< data rasters: ROS grids, live coverage, GGGS tile-sets
  Vector = 2,      ///< everything drawn as geometry; the default for a Layer
};

// Base class for map layers.
class Layer: public MapItem
{
public:
  Layer(MapItem* parent, const QString& object_name);

  enum { Type = LayerType };

  int type() const override
  {
    // Enable the use of qgraphicsitem_cast with this item.
    return Type;
  }

  /// [#59 PR5] Whether this layer offers a Layers-tab "Remove" action. True by
  /// default (user-loaded charts, discovered ROS layers). System-owned overlay
  /// containers whose owner keeps a raw pointer to them (e.g. the AIS / Collision
  /// Monitor managers' anchor layer) set this false so the user can't delete the
  /// layer out from under the owner.
  void setRemovable(bool removable) { removable_ = removable; }
  bool isRemovable() const { return removable_; }

  /// [#59 ADR-0003] Detach this layer from the Map model (firing
  /// rowsAboutToBeRemoved so owners can sync their bookkeeping), drop it from
  /// the scene so it stops rendering at once, then delete it after the current
  /// event unwinds. This is the only correct way to remove a Layer/MapItem: a
  /// raw `delete` bypasses the model and leaves the Layers-tab tree view with
  /// dangling rows. The "Remove" context action and programmatic owners (e.g.
  /// the markers managers deleting cleared/expired markers) share this path.
  void removeFromMap();

  /// This layer's draw class (DrawClass::Vector unless a subclass set another).
  DrawClass drawClass() const { return draw_class_; }

protected:
  /// Sets the draw class and, if this is a top-level layer, re-places it at the
  /// top of that class (Map::placeInDrawClass). Subclasses call it from their
  /// constructor: the MapItem constructor has already inserted the layer on top
  /// of the list by then, and a virtual could not be asked from there.
  void setDrawClass(DrawClass draw_class);

  /// [camp#90] Called by removeFromMap() (the "Remove" action and any
  /// programmatic detach), but NOT on app shutdown — which destroys layers
  /// without going through removeFromMap, so persisted layers survive a normal
  /// quit. Subclasses persisted as app state (RasterLayer, GggsTileLayer)
  /// override this to drop themselves from their QSettings restore list so a
  /// removed layer stays removed across sessions.
  virtual void onRemovedFromMap() {}

  /// [#59 ADR-0003] Adds a "Remove" entry (unless setRemovable(false)). Detaches
  /// through the Map model — owners that track specific layers (e.g. the
  /// project's chart/depth bookkeeping) react via the model's
  /// rowsAboutToBeRemoved — then deletes the layer.
  void contextMenu(QMenu* menu) override;
  void updateFlags(Qt::ItemFlags& flags) const override;
  void readSettings() override;
  void writeSettings() override;

private:
  bool removable_ = true;
  DrawClass draw_class_ = DrawClass::Vector;

};

} // namespace map
} // namespace camp

#endif
