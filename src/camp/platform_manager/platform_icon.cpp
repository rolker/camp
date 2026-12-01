#include "platform_manager/platform_icon.h"

#include <QPainter>
#include <QPen>

namespace camp
{

void paintPlatformIcon(QPainter* painter, const QPainterPath& hull,
                       const QPainterPath& planned_path, const QColor& color)
{
  painter->save();

  QPen outline_pen;
  outline_pen.setCosmetic(true);
  outline_pen.setColor(color);
  outline_pen.setWidth(kPlatformOutlineWidth);

  // The planned path is a line, never filled.
  if(!planned_path.isEmpty())
  {
    painter->setPen(outline_pen);
    painter->setBrush(Qt::NoBrush);
    painter->drawPath(planned_path);
  }

  if(!hull.isEmpty())
  {
    // Winding fill: the hull and triangle are simple closed polygons (or a
    // circle when there is no heading), so either rule fills them, but
    // winding cannot leave a hole if a future outline self-overlaps.
    QPainterPath hull_path = hull;
    hull_path.setFillRule(Qt::WindingFill);

    QColor fill = color;
    fill.setAlphaF(color.alphaF()*0.5);
    painter->setPen(Qt::NoPen);
    painter->setBrush(fill);
    painter->drawPath(hull_path);

    // Black band just inside the outline: a wide black stroke clipped to the
    // hull, so only its inner half is drawn and the icon does not grow.
    QColor black(Qt::black);
    black.setAlphaF(color.alphaF());
    QPen inline_pen;
    inline_pen.setCosmetic(true);
    inline_pen.setColor(black);
    inline_pen.setWidth(kPlatformInlineWidth);
    painter->save();
    painter->setClipPath(hull_path, Qt::IntersectClip);
    painter->setPen(inline_pen);
    painter->setBrush(Qt::NoBrush);
    painter->drawPath(hull_path);
    painter->restore();

    // The coloured outline on top, exactly as before.
    painter->setPen(outline_pen);
    painter->setBrush(Qt::NoBrush);
    painter->drawPath(hull_path);
  }

  painter->restore();
}

}  // namespace camp
