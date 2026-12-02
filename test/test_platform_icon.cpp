// Platform icon painting (Ocean Discovery Day 2026-10-23): a boat drawn only
// as a 4 px outline in its own colour vanishes on a background of that colour
// (a white boat on a light chart, an orange one on a yellow chart). The icon
// is now the same outline with the hull filled at half alpha and a black band
// just INSIDE the colour, so it reads on any background without growing.
//
// Pinned here:
//  - the hull centre is the boat colour at about 50% over the background;
//  - just inside the edge is black, and the coloured outline is still there;
//  - nothing is drawn beyond the old outline (the icon did not grow);
//  - the planned path is a line, not filled;
//  - the pens stay cosmetic (same pixels under a scaling transform);
//  - the platform colour's own alpha scales the whole icon.

#include <gtest/gtest.h>

#include <cmath>

#include <QGuiApplication>
#include <QImage>
#include <QPainter>
#include <QPainterPath>
#include <QTransform>

#include "platform_manager/platform_icon.h"

namespace
{

const QColor kBackground(20, 40, 120);   // dark blue water
const QColor kBoat(255, 128, 0);         // demo orange (clownfish)

// A ship outline built the way ShipTrack::drawShipOutline builds it: an open
// polyline that returns to its start (no closeSubpath). Stern edge at y=80,
// sides at x=20 and x=60, kinks at y=40, bow at (40,10). `s` scales item
// coordinates so the cosmetic-pen test can draw it under a transform.
QPainterPath shipHull(qreal s = 1.0)
{
  QPainterPath p;
  p.moveTo(20*s, 80*s);
  p.lineTo(60*s, 80*s);
  p.lineTo(60*s, 40*s);
  p.lineTo(40*s, 10*s);
  p.lineTo(20*s, 40*s);
  p.lineTo(20*s, 80*s);
  return p;
}

// A zoomed-out triangle, as ShipTrack::drawTriangle builds it.
QPainterPath triangleHull()
{
  QPainterPath p;
  p.moveTo(40, 10);
  p.lineTo(15, 70);
  p.lineTo(65, 70);
  p.lineTo(40, 10);
  return p;
}

// An open V-shaped planned path to the right of the hull.
QPainterPath vPath()
{
  QPainterPath p;
  p.moveTo(80, 10);
  p.lineTo(100, 80);
  p.lineTo(120, 10);
  return p;
}

QImage render(const QPainterPath& hull, const QPainterPath& planned,
              const QColor& color, const QTransform& t = QTransform())
{
  QImage img(140, 100, QImage::Format_ARGB32_Premultiplied);
  img.fill(kBackground);
  QPainter painter(&img);
  painter.setRenderHint(QPainter::Antialiasing, true);  // as CAMP's view does
  painter.setTransform(t);
  camp::paintPlatformIcon(&painter, hull, planned, color);
  painter.end();
  return img;
}

bool near(const QColor& a, const QColor& b, int tol = 6)
{
  return std::abs(a.red() - b.red()) <= tol &&
         std::abs(a.green() - b.green()) <= tol &&
         std::abs(a.blue() - b.blue()) <= tol;
}

QColor blend50(const QColor& fg, const QColor& bg)
{
  return QColor((fg.red() + bg.red())/2, (fg.green() + bg.green())/2,
                (fg.blue() + bg.blue())/2);
}

::testing::AssertionResult pixelIs(const QImage& img, int x, int y, const QColor& want)
{
  QColor got = img.pixelColor(x, y);
  if(near(got, want))
    return ::testing::AssertionSuccess();
  return ::testing::AssertionFailure()
      << "pixel (" << x << "," << y << ") is " << got.name().toStdString()
      << ", want " << want.name().toStdString();
}

}  // namespace

TEST(PlatformIcon, HullCentreIsHalfAlphaFill)
{
  QImage img = render(shipHull(), QPainterPath(), kBoat);
  EXPECT_TRUE(pixelIs(img, 40, 60, blend50(kBoat, kBackground)));
}

TEST(PlatformIcon, BlackBandJustInsideTheColouredOutline)
{
  QImage img = render(shipHull(), QPainterPath(), kBoat);
  // Left side at x=20: the 4 px outline covers x 18..22, the black band the
  // next 2 px inside it (22..24).
  EXPECT_TRUE(pixelIs(img, 20, 60, kBoat));         // on the edge: colour
  EXPECT_TRUE(pixelIs(img, 23, 60, Qt::black));     // just inside: black
  EXPECT_TRUE(pixelIs(img, 59, 60, kBoat));         // right edge at x=60
  EXPECT_TRUE(pixelIs(img, 56, 60, Qt::black));
  EXPECT_TRUE(pixelIs(img, 40, 79, kBoat));         // stern edge at y=80
  EXPECT_TRUE(pixelIs(img, 40, 76, Qt::black));
  // Past the band, back to the fill.
  EXPECT_TRUE(pixelIs(img, 27, 60, blend50(kBoat, kBackground)));
}

TEST(PlatformIcon, NothingDrawnBeyondTheOldOutline)
{
  QImage img = render(shipHull(), QPainterPath(), kBoat);
  // The old 4 px outline reached 2 px outside the edge (x=18); allow 1 px of
  // antialiasing, and nothing at all beyond that.
  for(int y = 0; y < img.height(); ++y)
    for(int x = 0; x < img.width(); ++x)
    {
      bool beyond = x < 17 || x > 62 || y > 82 || y < 7;
      if(beyond)
      {
        ASSERT_EQ(img.pixelColor(x, y), kBackground) << "drawn at " << x << "," << y;
      }
    }
  // Outside the left side, beside the hull: background.
  EXPECT_TRUE(pixelIs(img, 16, 60, kBackground));
}

TEST(PlatformIcon, TriangleGetsTheSameTreatment)
{
  QImage img = render(triangleHull(), QPainterPath(), kBoat);
  EXPECT_TRUE(pixelIs(img, 40, 55, blend50(kBoat, kBackground)));
  // Base edge at y=70.
  EXPECT_TRUE(pixelIs(img, 40, 69, kBoat));
  EXPECT_TRUE(pixelIs(img, 40, 66, Qt::black));
  EXPECT_TRUE(pixelIs(img, 40, 74, kBackground));
}

TEST(PlatformIcon, PlannedPathIsALineNotFilled)
{
  QImage img = render(shipHull(), vPath(), kBoat);
  // On the line.
  EXPECT_TRUE(pixelIs(img, 100, 79, kBoat));
  // Inside the V (would be filled if the path were treated as a hull).
  EXPECT_TRUE(pixelIs(img, 100, 40, kBackground));
  // And no black band along the path.
  for(int x = 85; x <= 115; ++x)
    EXPECT_FALSE(near(img.pixelColor(x, 40), Qt::black, 20)) << "black at x=" << x;
}

TEST(PlatformIcon, PensAreCosmetic)
{
  // Item coordinates 10x smaller, scaled up by the view: the same pixels.
  QImage img = render(shipHull(0.1), QPainterPath(), kBoat, QTransform::fromScale(10, 10));
  EXPECT_TRUE(pixelIs(img, 20, 60, kBoat));
  EXPECT_TRUE(pixelIs(img, 23, 60, Qt::black));
  EXPECT_TRUE(pixelIs(img, 40, 60, blend50(kBoat, kBackground)));
  EXPECT_TRUE(pixelIs(img, 16, 60, kBackground));
}

TEST(PlatformIcon, ColourAlphaScalesTheWholeIcon)
{
  QColor clear = kBoat;
  clear.setAlpha(0);
  QImage img = render(shipHull(), vPath(), clear);
  for(int y = 0; y < img.height(); ++y)
    for(int x = 0; x < img.width(); ++x)
      ASSERT_EQ(img.pixelColor(x, y), kBackground) << "drawn at " << x << "," << y;
}

TEST(PlatformIcon, WhiteBoatOnWhiteStillShows)
{
  // The case this change exists for: a white boat on a light background is
  // still outlined by black.
  QImage img(140, 100, QImage::Format_ARGB32_Premultiplied);
  img.fill(Qt::white);
  QPainter painter(&img);
  painter.setRenderHint(QPainter::Antialiasing, true);
  camp::paintPlatformIcon(&painter, shipHull(), QPainterPath(), Qt::white);
  painter.end();
  EXPECT_TRUE(pixelIs(img, 23, 60, Qt::black));
}

int main(int argc, char** argv)
{
  qputenv("QT_QPA_PLATFORM", "offscreen");
  QGuiApplication app(argc, argv);
  ::testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
