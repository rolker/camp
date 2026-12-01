# --hide-left-panel must reach the splitter, and must not be remembered.
#
# test_left_panel proves camp::collapseFirstPane() collapses a splitter's first
# pane and that QMainWindow::saveState() is unchanged by it. What it cannot prove
# is the wiring in the executable, because MainWindow cannot be built in a gtest
# (roslink + managers): that main.cpp turns the option into a
# MainWindow::hideLeftPanel() call, that hideLeftPanel() collapses mainSplitter
# (the central widget's left column / map splitter) through collapseFirstPane(),
# and that nobody has started persisting that splitter (a saveState()/sizes()
# write of mainSplitter into QSettings would make the collapse stick, which is
# exactly what the option promises not to do). Source checks, like
# check_pan_mode_at_launch.
#
# Invoked as: cmake -DSOURCE_DIR=<repo root> -P <this file>

if(NOT DEFINED SOURCE_DIR)
  message(FATAL_ERROR "check_hide_left_panel: SOURCE_DIR is not set")
endif()

function(_read_code_lines path out_var)
  if(NOT EXISTS "${path}")
    message(FATAL_ERROR
      "check_hide_left_panel: no '${path}'. The guard cannot run; if the file "
      "moved, point this check at its new home rather than deleting the test.")
  endif()
  file(READ "${path}" _content)
  string(REPLACE ";" "\;" _content "${_content}")
  string(REPLACE "\n" ";" _lines "${_content}")
  set(_code "")
  foreach(_line IN LISTS _lines)
    string(REGEX MATCH "^[ \t]*(//|\\*|/\\*)" _is_comment "${_line}")
    if(_is_comment STREQUAL "")
      list(APPEND _code "${_line}")
    endif()
  endforeach()
  set(${out_var} "${_code}" PARENT_SCOPE)
endfunction()

_read_code_lines("${SOURCE_DIR}/src/camp/main.cpp" _main)
_read_code_lines("${SOURCE_DIR}/src/camp/mainwindow.cpp" _window)

set(_option_wired FALSE)
set(_show_after_option FALSE)
set(_seen_option FALSE)
foreach(_line IN LISTS _main)
  if(_line MATCHES "\"--hide-left-panel\"")
    set(_seen_option TRUE)
  endif()
  if(_line MATCHES "hideLeftPanel[ \t]*\\(")
    set(_option_wired TRUE)
  endif()
  if(_seen_option AND _line MATCHES "w\\.show[ \t]*\\(")
    set(_show_after_option TRUE)
  endif()
endforeach()
if(NOT _seen_option OR NOT _option_wired)
  message(FATAL_ERROR
    "check_hide_left_panel: main.cpp no longer turns \"--hide-left-panel\" into a "
    "MainWindow::hideLeftPanel() call. camp_launch.py's hide_left_panel argument "
    "and the marine_simulation demo pass that option.")
endif()
if(NOT _show_after_option)
  message(FATAL_ERROR
    "check_hide_left_panel: main.cpp shows the window before it handles "
    "--hide-left-panel. Apply the option first so the window never appears with "
    "the panel open and then snaps it shut.")
endif()

set(_collapses FALSE)
foreach(_line IN LISTS _window)
  if(_line MATCHES "collapseFirstPane[ \t]*\\([ \t]*m_ui->mainSplitter[ \t]*\\)")
    set(_collapses TRUE)
  endif()
  if(_line MATCHES "mainSplitter->(saveState|sizes)[ \t]*\\(")
    message(FATAL_ERROR
      "check_hide_left_panel: mainwindow.cpp reads mainSplitter's state or sizes "
      "(${_line}). If that is written to QSettings, --hide-left-panel becomes "
      "remembered, which it promises not to be: the next start would open with the "
      "panel shut. Persist the splitter only with an explicit opt-out for that "
      "option, and extend this check.")
  endif()
endforeach()
if(NOT _collapses)
  message(FATAL_ERROR
    "check_hide_left_panel: MainWindow::hideLeftPanel() no longer calls "
    "camp::collapseFirstPane(m_ui->mainSplitter), the call test_left_panel pins.")
endif()

message(STATUS "check_hide_left_panel: OK")
