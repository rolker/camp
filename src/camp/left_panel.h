#ifndef LEFT_PANEL_H
#define LEFT_PANEL_H

#include <QList>
#include <QSplitter>

namespace camp
{

// Collapse the first pane of a splitter, as if its handle had been dragged to the
// edge and snapped shut: the pane is given a size of 0 and the rest of the
// splitter takes all the width. Only the current run is affected. QSplitter sizes
// are not part of QMainWindow::saveState() (that covers toolbars and dock
// widgets), and CAMP persists no splitter state of its own, so a collapse here
// is never written to the settings and the next start opens the pane the way the
// operator last left it (test_left_panel pins both).
//
// The operator can drag the pane back open: the handle stays, nothing is hidden
// or disabled. Lives in a header of its own so MainWindow (which cannot be
// constructed in a gtest: it pulls in roslink and the manager classes) and the
// test share one call.
//
// Returns false, and does nothing, for a splitter with fewer than two panes.
inline bool collapseFirstPane(QSplitter *splitter)
{
    if(splitter == nullptr || splitter->count() < 2)
        return false;
    // Before the first layout every size is 0 and a plain copy would be all
    // zeros, which QSplitter spreads evenly; weights do what is meant in both
    // states: pane 0 gets nothing, the others share the width in proportion to
    // what they have (or equally, before a layout).
    QList<int> sizes = splitter->sizes();
    bool laid_out = false;
    for(int i = 1; i < sizes.size(); i++)
        if(sizes[i] > 0)
            laid_out = true;
    if(!laid_out)
        for(int i = 1; i < sizes.size(); i++)
            sizes[i] = 1;
    sizes[0] = 0;
    splitter->setSizes(sizes);
    return true;
}

} // namespace camp

#endif // LEFT_PANEL_H
