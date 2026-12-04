#ifndef MAP_MAP_ITEM_MIME_DATA_H
#define MAP_MAP_ITEM_MIME_DATA_H

#include <QMimeData>

namespace camp
{
namespace map
{

class MapItem;

// QMimeData subclass used to handle pointers to MapItems.
class MapItemMimeData: public QMimeData
{
  Q_OBJECT
public:
  // The type argument of QMimeData::retrieveData: Qt 6 changed it from
  // QVariant::Type to QMetaType, so no one signature overrides it on both.
#if QT_VERSION >= QT_VERSION_CHECK(6, 0, 0)
  using RetrieveDataType = QMetaType;
#else
  using RetrieveDataType = QVariant::Type;
#endif

  bool hasFormat(const QString &mimeType) const override;
  QStringList formats() const override;
  QVariant retrieveData(const QString& mimeType, RetrieveDataType type) const override;

  MapItem* mapItem() const;
  void setMapItem(MapItem* map_item);
  bool hasMapItem() const;

private:
  MapItem* map_item_ = nullptr;
};

} // namespace map
} // namespace camp

#endif
