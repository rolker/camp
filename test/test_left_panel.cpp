// --hide-left-panel: the left column of the main window snapped shut for one run.
//
// MainWindow cannot be built in a gtest (roslink + managers), so the test drives
// a plain QMainWindow whose central widget is a horizontal QSplitter laid out
// like mainwindow.ui (a left column, then the map) through the same
// camp::collapseFirstPane() MainWindow::hideLeftPanel() calls;
// check_hide_left_panel guards that call and the option that reaches it.
//
// Two properties: the pane really is collapsed (size 0, the map takes the width),
// whether the call comes before or after the first layout; and NOTHING of it is
// remembered: QMainWindow::saveState() is byte-identical before and after the
// collapse, which is what CAMP writes to MainWindow/state on close.
#include <gtest/gtest.h>
#include <QApplication>
#include <QByteArray>
#include <QMainWindow>
#include <QSplitter>
#include <QWidget>
#include "left_panel.h"

namespace
{

struct Window
{
    QMainWindow window;
    QSplitter *splitter;
    QWidget *left;
    QWidget *map;

    Window()
    {
        splitter = new QSplitter(Qt::Horizontal);
        left = new QWidget;
        map = new QWidget;
        splitter->addWidget(left);
        splitter->addWidget(map);
        window.setCentralWidget(splitter);
        window.resize(1200, 800);
    }

    void show()
    {
        window.show();
        QApplication::processEvents();
    }
};

}  // namespace

TEST(LeftPanel, CollapsesAfterTheFirstLayout)
{
    Window w;
    w.show();
    ASSERT_GT(w.splitter->sizes()[0], 0);
    EXPECT_TRUE(camp::collapseFirstPane(w.splitter));
    QApplication::processEvents();
    const QList<int> sizes = w.splitter->sizes();
    EXPECT_EQ(sizes[0], 0);
    EXPECT_GT(sizes[1], 1000);
}

TEST(LeftPanel, CollapsesWhenCalledBeforeTheWindowIsShown)
{
    // main() applies the option before show(): every size is still 0 then.
    Window w;
    EXPECT_TRUE(camp::collapseFirstPane(w.splitter));
    w.show();
    const QList<int> sizes = w.splitter->sizes();
    EXPECT_EQ(sizes[0], 0);
    EXPECT_GT(sizes[1], 1000);
}

TEST(LeftPanel, TheOperatorCanDragItOpenAgain)
{
    Window w;
    w.show();
    camp::collapseFirstPane(w.splitter);
    w.splitter->setSizes({300, 900});
    QApplication::processEvents();
    EXPECT_GT(w.splitter->sizes()[0], 0);
}

TEST(LeftPanel, NothingOfItIsSaved)
{
    Window w;
    w.show();
    const QByteArray state_before = w.window.saveState();
    const QByteArray geometry_before = w.window.saveGeometry();
    camp::collapseFirstPane(w.splitter);
    QApplication::processEvents();
    ASSERT_EQ(w.splitter->sizes()[0], 0);
    EXPECT_EQ(w.window.saveState(), state_before);
    EXPECT_EQ(w.window.saveGeometry(), geometry_before);
    // And restoring that state does not reopen or re-collapse anything either:
    // the pane is not part of it.
    EXPECT_TRUE(w.window.restoreState(state_before));
    QApplication::processEvents();
    EXPECT_EQ(w.splitter->sizes()[0], 0);
}

TEST(LeftPanel, ASplitterWithOnePaneIsLeftAlone)
{
    QSplitter one(Qt::Horizontal);
    one.addWidget(new QWidget);
    EXPECT_FALSE(camp::collapseFirstPane(&one));
    EXPECT_FALSE(camp::collapseFirstPane(nullptr));
}

int main(int argc, char **argv)
{
    qputenv("QT_QPA_PLATFORM", "offscreen");
    QApplication app(argc, argv);
    ::testing::InitGoogleTest(&argc, argv);
    return RUN_ALL_TESTS();
}
