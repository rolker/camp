#ifndef CAMP_PLATFORM_ICON_H
#define CAMP_PLATFORM_ICON_H

#include <QColor>
#include <QPainterPath>

class QPainter;

namespace camp
{

/// Cosmetic (device-pixel) width of the platform's coloured hull outline.
constexpr int kPlatformOutlineWidth = 4;

/// Cosmetic width of the black pen stroked under the outline, clipped to the
/// hull. Only its inner half survives the clip, and the coloured outline's
/// inner half covers part of that, so this leaves
/// (kPlatformInlineWidth - kPlatformOutlineWidth) / 2 px of black visible just
/// inside the colour.
constexpr int kPlatformInlineWidth = 8;

/// Paint a platform icon: the planned path as a plain coloured line, then the
/// hull (ship outline or zoomed-out triangle; a closed path) filled with the
/// platform colour at half its alpha, a black band just inside the edge, and
/// the coloured outline on top. The black band and the fill stay inside the
/// hull, so the icon covers no more pixels than the outline alone did; the
/// black is what keeps the boat visible on a background of its own colour.
///
/// `color`'s own alpha scales everything (fill, black band, outline), so a
/// translucent platform colour stays translucent.
void paintPlatformIcon(QPainter* painter, const QPainterPath& hull,
                       const QPainterPath& planned_path, const QColor& color);

}  // namespace camp

#endif  // CAMP_PLATFORM_ICON_H
