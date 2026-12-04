cmake_minimum_required(VERSION 3.28)

project(camp)

set(CMAKE_CXX_STANDARD 20)
if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(grid_map_ros REQUIRED)
find_package(marine_ais_msgs REQUIRED)
find_package(marine_sensor_msgs REQUIRED)
find_package(message_filters REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(nav2_msgs REQUIRED)
find_package(pluginlib REQUIRED)
find_package(marine_autonomy REQUIRED)
find_package(marine_colormap REQUIRED)
find_package(marine_colormap_widgets REQUIRED)
find_package(marine_interfaces REQUIRED)
find_package(marine_tiled_raster_store REQUIRED)
find_package(marine_nav_interfaces REQUIRED)
find_package(marine_nav_tasks REQUIRED)

find_package(qt_gui_cpp REQUIRED)
find_package(std_srvs REQUIRED)
find_package(rqt_gui_cpp REQUIRED)
find_package(tf2 REQUIRED)
# 0.36.13: the Jazzy release that first ships the tf2_ros/*.hpp headers camp
# includes. Its config-version file accepts any newer version (Rolling, Lyrical).
find_package(tf2_ros 0.36.13 REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(visualization_msgs REQUIRED)


set(CMAKE_AUTOMOC ON)
set(CMAKE_AUTORCC ON)
set(CMAKE_AUTOUIC ON)

if(CMAKE_VERSION VERSION_LESS "3.7.0")
    set(CMAKE_INCLUDE_CURRENT_DIR ON)
endif()

# Follow ROS's Qt packages (marine_colormap ADR-0003): use the Qt major that
# qt_gui_cpp uses on the distro camp is built for, never one chosen by distro
# name or by which Qt happens to be installed (Ubuntu 24.04 has Qt 6 too, while
# Jazzy's rqt is Qt 5). qt_gui_cpp states the major in
# qt_gui_cpp_USE_QT_MAJOR_VERSION (Humble to Kilted, Lyrical); Rolling's
# qt_gui_cpp no longer sets it and instead finds Qt 6 itself. Same rule as
# marine_colormap_widgets, so the two always agree.
#
# Every target links Qt by its versioned name, Qt${CAMP_QT_MAJOR}::X, never the
# versionless Qt::X (ADR-0003 again): rqt_helm_manager is exported through
# export_camp, so its Qt links are part of camp's exported interface, and a
# versionless name there could resolve to whichever Qt a consumer finds first.
# The rest follow the same rule so there is one way to write a Qt link here.
if(qt_gui_cpp_USE_QT_MAJOR_VERSION MATCHES "^[0-9]+$")
  set(CAMP_QT_MAJOR ${qt_gui_cpp_USE_QT_MAJOR_VERSION})
elseif(TARGET Qt6::Widgets)
  set(CAMP_QT_MAJOR 6)
else()
  message(FATAL_ERROR
    "camp: cannot tell which Qt major qt_gui_cpp uses. "
    "Expected qt_gui_cpp to set qt_gui_cpp_USE_QT_MAJOR_VERSION, or to "
    "define the Qt6::Widgets target (Rolling); got "
    "qt_gui_cpp_USE_QT_MAJOR_VERSION='${qt_gui_cpp_USE_QT_MAJOR_VERSION}'.")
endif()

set(CAMP_QT_COMPONENTS Core Gui Widgets Test Concurrent Positioning Network Svg Xml)
if(CAMP_QT_MAJOR EQUAL 6)
  # Qt 6 moved the QOpenGL* classes out of Gui and QGraphicsSvgItem out of Svg.
  list(APPEND CAMP_QT_COMPONENTS OpenGL SvgWidgets)
endif()
find_package(Qt${CAMP_QT_MAJOR} REQUIRED COMPONENTS ${CAMP_QT_COMPONENTS})

if(CAMP_QT_MAJOR EQUAL 5 AND Qt5Widgets_VERSION VERSION_LESS 5.15.0)
    message(FATAL_ERROR "Minimum supported Qt5 version is 5.15 "
        "(camp_ros bridges use the Qt 5.10+ functor overload of "
        "QMetaObject::invokeMethod; ROS 2 Jazzy ships Qt 5.15).")
endif()
message(STATUS "camp: Qt ${Qt${CAMP_QT_MAJOR}Widgets_VERSION} "
  "(major ${CAMP_QT_MAJOR}, from qt_gui_cpp)")

find_package(GDAL REQUIRED)
include_directories(${GDAL_INCLUDE_DIR})

find_package(Doxygen)

if (DOXYGEN_FOUND)
    doxygen_add_docs(
        docs
        ${PROJECT_SOURCE_DIR}
    )
endif()

# ============================================================================
# libcamp_crash — crash diagnostics; ROS-free, Qt-free                  [#217]
# ============================================================================
# The signal / std::terminate handlers, the async-signal-safe emitters, and the
# per-thread alternate signal stacks.
#
# It is a LIBRARY rather than a couple of files in the executable for one
# reason: `install_thread_alt_stack()` has to be callable from the first
# statement of every thread CAMP starts, and CAMP starts threads in camp_map and
# camp_map_ros (GraphThread, every QtConcurrent worker) — which cannot call into
# the executable that links them. Compiled into the executable only, those
# threads had no symbol to call and no report for a stack-overflow SIGSEGV.
#
# **No ROS, no Qt — neither in the headers nor in what it links.** camp_map is
# ROS-free by design (ADR-0002) and links this, so a dependency here would
# become a dependency there. The one ROS-dependent piece of #217 — resolving the
# ROS logging directory — is deliberately NOT here; it is
# src/camp/crash_log_path.cpp, in the executable, which already has rclcpp.
add_library(camp_crash SHARED
    src/camp_crash/crash_handler.cpp
)

# PUBLIC: consumers include "crash_handler.h" and call into it, and the
# executable reaches the header transitively through camp_map_ros.
target_include_directories(camp_crash PUBLIC
    ${CMAKE_CURRENT_SOURCE_DIR}/src/camp_crash
)

install(TARGETS camp_crash
    LIBRARY DESTINATION lib
    ARCHIVE DESTINATION lib
    RUNTIME DESTINATION bin)


set(SOURCES
    src/camp/autonomousvehicleproject.cpp
    src/camp/avoid_area.cpp
    src/camp/depth_raster.cpp
    src/camp/detailsview.cpp
    src/camp/crash_log_path.cpp
    src/camp/geographicsitem.cpp
    src/camp/georeferenced.cpp
    src/camp/main.cpp
    src/camp/mainwindow.cpp
    src/camp/collision_monitor/collision_monitor.cpp
    src/camp/collision_monitor/collision_monitor_manager.cpp
    src/camp/footprint/footprint.cpp
    src/camp/footprint/footprint_manager.cpp
    src/camp/mission_insertion.cpp
    src/camp/missionitem.cpp
    src/camp/mission_manager/mission_manager.cpp
    src/camp/orbit.cpp
    src/camp/orbitdetails.cpp
    src/camp/platform_manager/platform.cpp
    src/camp/platform_manager/platform_icon.cpp
    src/camp/platform_manager/platform_manager.cpp
    src/camp/platform_manager/path_clear_monitor.cpp
    src/camp/platform_manager/path_clear_policy.cpp
    src/camp/platform_manager/track_clear.cpp
    src/camp/projectview.cpp
    src/camp/ros/node_thread.cpp
    src/camp/ros/ros_context.cpp
    src/camp/ros/ros_object.cpp
    src/camp/ros/ros_widget.cpp
    src/camp/searchpattern.cpp
    src/camp/surveypattern.cpp
    src/camp/surveypatterndetails.cpp
    src/camp/trackline.cpp
    src/camp/tracklinedetails.cpp
    src/camp/waypoint.cpp
    src/camp/waypointdetails.cpp

    src/camp/vector/vectordataset.cpp
    src/camp/group.cpp
    src/camp/vector/point.cpp
    src/camp/vector/linestring.cpp
    src/camp/vector/polygon.cpp
    src/camp/geographicsmissionitem.cpp
    src/camp/surveyarea.cpp
    src/camp/measuringtool.cpp
    src/camp/behavior.cpp
    src/camp/behaviordetails.cpp
    src/camp/astar.cpp
    src/camp/ship_track.cpp
    src/camp/ais/ais_contact.cpp
    src/camp/ais/ais_manager.cpp
    src/camp/helm_manager/helm_manager.cpp
    src/camp/running_tasks/running_tasks_model.cpp
    src/camp/running_tasks/running_tasks_view.cpp
    src/camp/running_tasks/task_overlay_item.cpp
    src/camp/running_tasks/running_tasks_overlay.cpp
    src/camp/roslink.cpp
    src/camp/nav_source.cpp
)

set ( RESOURCES
    src/camp/main.qrc
)

set (UIS
    src/camp/behaviordetails.ui
    src/camp/platform_manager/platform.ui
    src/camp/platform_manager/platform_manager.ui
    src/camp/orbitdetails.ui
    src/camp/mainwindow.ui
    src/camp/collision_monitor/collision_monitor.ui
    src/camp/waypointdetails.ui
    src/camp/helm_manager/helm_manager_config.ui
    src/camp/helm_manager/helm_manager.ui
    src/camp/roslink.ui
    src/camp/surveypatterndetails.ui
    src/camp/mission_manager/mission_manager.ui
    src/camp/tracklinedetails.ui
)

add_executable(CCOMAutonomousMissionPlanner ${SOURCES} ${RESOURCES} ${UIS})

# [#217] Export the executable's dynamic symbols so backtrace_symbols_fd()
# resolves function names instead of bare addresses. CMake-portable -rdynamic.
#
# Tradeoff, accepted deliberately: this puts every global symbol across CAMP's
# ~100 translation units into .dynsym, with the executable first in the global
# search scope — so a later-loaded Qt plugin / GDAL driver / ROS component that
# happens to define a same-named symbol binds to CAMP's definition instead of
# its own. Scoping it with a --dynamic-list would avoid that, at the cost of
# maintaining the list; unresolvable backtraces were judged the worse problem
# (#215). Revisit here if a plugin ever misbehaves in a way that smells like
# symbol interposition.
#
# Guarded by the check_camp_exports test below — do not delete one without the
# other.
set_target_properties(CCOMAutonomousMissionPlanner PROPERTIES ENABLE_EXPORTS ON)

target_include_directories(CCOMAutonomousMissionPlanner
    PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/src/camp
)

target_include_directories(CCOMAutonomousMissionPlanner PUBLIC ${grid_map_ros_INCLUDE_DIRS})
target_link_libraries(CCOMAutonomousMissionPlanner
    ${geometry_msgs_TARGETS}
    ${grid_map_ros_LIBRARIES}
    message_filters::message_filters
    ${marine_ais_msgs_TARGETS}
    ${nav_msgs_TARGETS}
    ${nav2_msgs_TARGETS}
    marine_autonomy::marine_autonomy
    ${marine_interfaces_TARGETS}
    ${marine_nav_interfaces_TARGETS}
    marine_nav_tasks::marine_nav_tasks

    rclcpp::rclcpp
    ${std_srvs_TARGETS}
    tf2::tf2
    tf2_geometry_msgs::tf2_geometry_msgs
    tf2_ros::tf2_ros
    ${visualization_msgs_TARGETS}
)

target_link_libraries(CCOMAutonomousMissionPlanner
    Qt${CAMP_QT_MAJOR}::Widgets
    Qt${CAMP_QT_MAJOR}::Concurrent
    Qt${CAMP_QT_MAJOR}::Network
    Qt${CAMP_QT_MAJOR}::Positioning
    Qt${CAMP_QT_MAJOR}::Svg
)
if(CAMP_QT_MAJOR EQUAL 6)
  # Qt 6 moved QGraphicsSvgItem (roslink.cpp, vector/point.cpp) from Svg to
  # SvgWidgets.
  target_link_libraries(CCOMAutonomousMissionPlanner Qt${CAMP_QT_MAJOR}::SvgWidgets)
endif()

target_link_libraries(CCOMAutonomousMissionPlanner ${GDAL_LIBRARY} yaml-cpp)

# [#59 PR3a] Deployed camp adopts the shared map framework. camp_map_ros links
# camp_map transitively and propagates the src/camp_map PUBLIC include path, so the
# Web-Mercator scene (camp::map::Map), web_mercator helpers, and raster::RasterLayer
# resolve from headers rooted at src/camp_map (e.g. "map/map.h"). See ADR-0002.
target_link_libraries(CCOMAutonomousMissionPlanner camp_map_ros)

# [#217] Reached transitively through camp_map too, but main.cpp and
# node_thread.cpp include "crash_handler.h" and call it directly, so name it
# here rather than depend on another target's link line staying as it is.
target_link_libraries(CCOMAutonomousMissionPlanner camp_crash)

install (TARGETS CCOMAutonomousMissionPlanner
    DESTINATION lib/${PROJECT_NAME})


#rqt plugins

set(rqt_helm_manager_SRCS
  src/camp/helm_manager/rqt_helm_manager.cpp
  src/camp/helm_manager/helm_manager.cpp
  src/camp/ros/ros_context.cpp
)

add_library(rqt_helm_manager SHARED
  ${rqt_helm_manager_SRCS}
)

target_include_directories(rqt_helm_manager
    PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/src/camp
    ${CMAKE_CURRENT_SOURCE_DIR}/src/camp/helm_manager
)

target_link_libraries(rqt_helm_manager
  ${marine_interfaces_TARGETS}
  rqt_gui_cpp::rqt_gui_cpp
  rclcpp::rclcpp
  tf2_ros::tf2_ros
)

target_link_libraries(rqt_helm_manager
  Qt${CAMP_QT_MAJOR}::Core
  Qt${CAMP_QT_MAJOR}::Widgets
)

install(FILES
  plugins.xml
  DESTINATION share/${PROJECT_NAME}
)

install(TARGETS rqt_helm_manager
  EXPORT export_${PROJECT_NAME}
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)


pluginlib_export_plugin_description_file(rqt_gui "plugins.xml")

ament_export_targets(export_${PROJECT_NAME} HAS_LIBRARY_TARGET)
# The packages whose targets rqt_helm_manager's exported interface names, so a
# find_package(camp) consumer defines them. Qt by its per-module package, as
# marine_colormap_widgets exports Qt<N>Widgets.
ament_export_dependencies(
  Qt${CAMP_QT_MAJOR}Core
  Qt${CAMP_QT_MAJOR}Widgets
  rqt_gui_cpp
  rclcpp
  tf2_ros
  marine_interfaces
)


# ============================================================================
# libcamp_map — shared map substrate, pure Qt/GDAL (ROS-free)   [#59 PR2]
# ============================================================================
# The shared, self-contained map core: layer model, Web-Mercator scene, OSM/WMTS
# tiles, reprojected rasters, tree view, interaction tools. The ROS node is
# attached by the application layer (MainWindow) via Map::toolsManager(), so
# this library has no ROS dependency. Linked by CCOMAutonomousMissionPlanner.

set(CAMP_MAP_SOURCES
    src/camp_map/background/add_tile_layer_dialog.cpp
    src/camp_map/background/background_manager.cpp
    src/camp_map/catalog/catalog_model.cpp
    src/camp_map/catalog/catalog_browser.cpp
    src/camp_map/map/map.cpp
    src/camp_map/map/map_item.cpp
    src/camp_map/map/map_item_mime_data.cpp
    src/camp_map/map/layer_list.cpp
    src/camp_map/map/layer.cpp
    src/camp_map/map_tiles/cached_tile_loader.cpp
    src/camp_map/map_tiles/map_tiles.cpp
    src/camp_map/map_tiles/tile.cpp
    src/camp_map/map_tiles/tile_address.cpp
    src/camp_map/map_tiles/tile_layout.cpp
    src/camp_map/map_tiles/osm.cpp
    src/camp_map/map_tiles/wms.cpp
    src/camp_map/map_tree_view/map_item_delegate.cpp
    src/camp_map/map_tree_view/map_tree_view.cpp
    src/camp_map/map_view/map_view.cpp
    src/camp_map/map_view/web_mercator.cpp
    src/camp_map/raster/colormap_range_dialog.cpp
    src/camp_map/raster/opacity_range_dialog.cpp
    src/camp_map/raster/raster_gl_renderer.cpp
    src/camp_map/raster/raster_layer.cpp
    src/camp_map/raster/shoreline_anchor.cpp
    src/camp_map/raster/gggs_tile.cpp
    src/camp_map/raster/gggs_tile_layer.cpp
    src/camp_map/raster/gggs_store_source.cpp
    src/camp_map/tools/layer_manager.cpp
    src/camp_map/tools/map_tool.cpp
    src/camp_map/tools/tools_manager.cpp
    src/camp_map/util/cached_file_loader.cpp
    src/camp_map/vector/vector_feature_item.cpp
    src/camp_map/vector/vector_layer.cpp
    src/camp_map/vector/vector_parse.cpp
    src/camp_map/vector/vector_style.cpp
    src/camp_map/wmts/capabilities.cpp
    src/camp_map/wmts/layer.cpp
    src/camp_map/wmts/tile_matrix_set.cpp
)

add_library(camp_map SHARED ${CAMP_MAP_SOURCES})

# src/camp_map on the include path is PUBLIC so it propagates to camp_map_ros and
# the executables (header includes are rooted at src/camp_map, e.g. "map/map.h").
target_include_directories(camp_map PUBLIC
    ${CMAKE_CURRENT_SOURCE_DIR}/src/camp_map
)

target_link_libraries(camp_map
    PUBLIC
        Qt${CAMP_QT_MAJOR}::Core
        Qt${CAMP_QT_MAJOR}::Gui
        Qt${CAMP_QT_MAJOR}::Widgets
        Qt${CAMP_QT_MAJOR}::Concurrent
        Qt${CAMP_QT_MAJOR}::Network
        Qt${CAMP_QT_MAJOR}::Xml
        Qt${CAMP_QT_MAJOR}::Positioning
        # [camp#142] marine_colormap was PRIVATE under camp#141 because the colormap
        # was only a std::string name with no marine_colormap type in any camp_map
        # header. The per-layer range override (camp#142) adds a
        # marine_colormap::RangeModel VALUE member to the raster layer headers
        # (gggs_tile_layer.h / raster_layer.h / sonar_live_cache_layer.h), so the
        # type — and <marine_colormap/transfer.hpp> — now appears in camp_map's
        # public headers. Link PUBLIC so the include dir + symbols propagate to every
        # consumer of those headers (camp_map_ros, the camp executable, the tests).
        marine_colormap::marine_colormap
        # [camp#103 / ADR-0013] The LOD level selector (lod_level_selector.h,
        # included by gggs_tile_layer.cpp and the tests) calls
        # gggs::Level::fromCellSize from marine_autonomy. PUBLIC so the include
        # dir propagates to every consumer of camp_map headers (the tests
        # include the selector directly).
        marine_autonomy::marine_autonomy
        # [#217] The QtConcurrent workers in this library call
        # camp_crash::install_thread_alt_stack() on entry. PUBLIC so the include
        # dir and the link propagate to camp_map_ros, whose workers call it too.
        # camp_crash is ROS-free and Qt-free by construction, so this does not
        # cost camp_map the ROS-free boundary of ADR-0002.
        camp_crash
    PRIVATE
        # [camp#142 PR2] The interactive colorbar dialog (colormap_range_dialog.cpp)
        # is the only user of the widget, and only in the .cpp — the public header
        # forward-declares QWidget and exposes no widget type — so link PRIVATE.
        marine_colormap_widgets::marine_colormap_widgets
        ${GDAL_LIBRARY}
)
if(CAMP_QT_MAJOR EQUAL 6)
  # Qt 6 moved QOpenGLTexture, QOpenGLShaderProgram and QOpenGLFramebufferObject
  # from Gui to OpenGL. PUBLIC: camp_map's raster headers use them, so the
  # consumers (camp_map_ros, the executable, the GL tests) need it too.
  target_link_libraries(camp_map PUBLIC Qt${CAMP_QT_MAJOR}::OpenGL)
endif()

install(TARGETS camp_map
    LIBRARY DESTINATION lib
    ARCHIVE DESTINATION lib
    RUNTIME DESTINATION bin)

# ============================================================================
# libcamp_map_ros — ROS-dependent map layers; links libcamp_map   [#59 PR2]
# ============================================================================
# The camp_map ROS layer set (geometry, grids, markers) + node/name plumbing.
# Boundary verified one-directional after inverting Map's node creation: the
# src/camp_map core has zero ROS includes; only this layer depends on
# rclcpp/tf2/messages.

set(CAMP_MAP_ROS_SOURCES
    src/camp_map/ros/geometry/geometry_manager.cpp
    src/camp_map/ros/geometry/polygon.cpp
    src/camp_map/ros/graph_thread.cpp
    src/camp_map/ros/grids/bathymetry_render.cpp
    src/camp_map/ros/grids/grid_layer.cpp
    src/camp_map/ros/grids/grid_manager.cpp
    src/camp_map/ros/grids/grid_map.cpp
    src/camp_map/ros/grids/occupancy_grid.cpp
    src/camp_map/ros/layer.cpp
    src/camp_map/ros/live_coverage/sonar_live_tile.cpp
    src/camp_map/ros/live_coverage/sonar_live_cache_layer.cpp
    src/camp_map/ros/live_coverage/sonar_live_cache_manager.cpp
    src/camp_map/ros/markers/marker.cpp
    src/camp_map/ros/markers/marker_namespace.cpp
    src/camp_map/ros/markers/markers.cpp
    src/camp_map/ros/markers/markers_manager.cpp
    src/camp_map/ros/name.cpp
    src/camp_map/ros/names_manager.cpp
    src/camp_map/ros/node.cpp
    src/camp_map/ros/node_thread.cpp
    src/camp_map/ros/transform_cache.cpp
)

add_library(camp_map_ros SHARED ${CAMP_MAP_ROS_SOURCES})

# Plain signature (no PUBLIC keyword): the ROS dependencies below are linked
# with the plain target_link_libraries form too, and CMake forbids mixing the
# two on one target. The plain form still links camp_map transitively, so
# camp_map's PUBLIC Qt + include-dir usage requirements propagate downstream.
# [camp#121] GDAL is linked directly here (not just transitively via camp_map,
# which links it PRIVATE): the live tile cache's write-through / warm-load
# (sonar_live_tile.cpp) calls GDAL itself.
target_link_libraries(camp_map_ros camp_map ${GDAL_LIBRARY})

target_include_directories(camp_map_ros PUBLIC ${grid_map_ros_INCLUDE_DIRS})
target_link_libraries(camp_map_ros
    ${geometry_msgs_TARGETS}
    ${grid_map_ros_LIBRARIES}
    ${marine_ais_msgs_TARGETS}
    marine_autonomy::marine_autonomy
    marine_colormap::marine_colormap
    ${marine_interfaces_TARGETS}
    marine_tiled_raster_store::marine_tiled_raster_store
    rclcpp::rclcpp
    tf2::tf2
    tf2_ros::tf2_ros
    tf2_geometry_msgs::tf2_geometry_msgs
)

install(TARGETS camp_map_ros
    LIBRARY DESTINATION lib
    ARCHIVE DESTINATION lib
    RUNTIME DESTINATION bin)

install (DIRECTORY launch
    DESTINATION share/${PROJECT_NAME}
)

install (DIRECTORY workspace
    DESTINATION share/${PROJECT_NAME})


# ----------------------------------------------------------------------------
# Tests
# ----------------------------------------------------------------------------
# Tests for the camp_ros bridge templates and the ports built on them.
# See docs/decisions/0001-topicbridge-and-executor-contract.md for the
# threading/TF contract these tests pin down.
if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  find_package(std_msgs REQUIRED)

  # TopicBridge / TfDispatcher / RosContext
  ament_add_gtest(test_topic_bridge
    test/test_topic_bridge.cpp
    src/camp/ros/ros_context.cpp
  )
  target_include_directories(test_topic_bridge PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/src/camp
    ${CMAKE_CURRENT_SOURCE_DIR}/src/camp_map
  )
  target_link_libraries(test_topic_bridge
    rclcpp::rclcpp
    tf2_ros::tf2_ros
    tf2_geometry_msgs::tf2_geometry_msgs
    message_filters::message_filters
    ${std_msgs_TARGETS}
    ${geometry_msgs_TARGETS}
    ${visualization_msgs_TARGETS}
  )
  target_link_libraries(test_topic_bridge
    Qt${CAMP_QT_MAJOR}::Core
    Qt${CAMP_QT_MAJOR}::Test
  )

  # camp_ros::NodeThread: its TransformListener subscribes to /tf from camp's
  # own node (rolker/unh_marine_autonomy#415 cause 14). Its own executable
  # because the test has to rclcpp::shutdown() to stop the thread's executor.
  # src/camp comes first so "ros/node_thread.h" is camp's, not camp_map's;
  # src/camp_map supplies ros/tf2_ros_compat.h.
  ament_add_gtest(test_node_thread
    test/test_node_thread.cpp
    src/camp/ros/node_thread.cpp
    src/camp/ros/ros_context.cpp
  )
  target_include_directories(test_node_thread PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/src/camp
    ${CMAKE_CURRENT_SOURCE_DIR}/src/camp_map
  )
  target_link_libraries(test_node_thread
    camp_crash
    rclcpp::rclcpp
    tf2_ros::tf2_ros
  )
  target_link_libraries(test_node_thread
    Qt${CAMP_QT_MAJOR}::Core
  )


  # Crash diagnostics (#217): death tests that raise real fatal signals and an
  # uncaught exception in forked children, asserting both the preserved exit
  # status and a backtrace with RESOLVED SYMBOL NAMES.
  #
  # ENABLE_EXPORTS is set on this target too, independently of the main
  # executable — so these tests do NOT guard the flag on
  # CCOMAutonomousMissionPlanner. The check_camp_exports test below is what
  # does that.
  # [#217] Links the SHIPPED libcamp_crash rather than recompiling its source
  # into the test: since the promotion to a library, the artifact camp_map and
  # camp_map_ros link is the one that has to work, and a private recompile could
  # stay green while the installed library did not. crash_log_path.cpp is still
  # compiled in — it belongs to the executable, not the library.
  ament_add_gtest(test_crash_handler
    test/test_crash_handler.cpp
    src/camp/crash_log_path.cpp
  )
  target_include_directories(test_crash_handler PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/src/camp
  )
  target_link_libraries(test_crash_handler camp_crash)
  set_target_properties(test_crash_handler PROPERTIES ENABLE_EXPORTS ON)
  target_link_libraries(test_crash_handler
    rclcpp::rclcpp
  )

  # [#217] The actual ENABLE_EXPORTS regression guard: assert that the SHIPPED
  # executable exports its own symbols. test_crash_handler sets the property on
  # itself, so deleting it from CCOMAutonomousMissionPlanner would otherwise
  # leave every test green while every field crash dump reverted to bare
  # addresses.
  #
  # Registered UNCONDITIONALLY. Skipping registration when readelf is missing
  # left a fully green test run with the guard silently absent, announced only
  # by a configure-time message(WARNING) that nobody reads in colcon output.
  # READELF is passed through even as READELF_EXECUTABLE-NOTFOUND; the script
  # turns that into a FATAL_ERROR, so a host without binutils fails the test
  # loudly instead of quietly dropping the check.
  find_program(READELF_EXECUTABLE NAMES readelf llvm-readelf)
  add_test(NAME check_camp_exports
    COMMAND ${CMAKE_COMMAND}
      -DEXECUTABLE=$<TARGET_FILE:CCOMAutonomousMissionPlanner>
      -DREADELF=${READELF_EXECUTABLE}
      -P ${CMAKE_CURRENT_SOURCE_DIR}/cmake/check_dynamic_symbols.cmake)

  # [#217] Coverage guard for the per-thread alternate signal stacks. Every
  # QtConcurrent::run() site hands work to a pool thread, and a pool thread
  # without an alternate stack cannot report a stack-overflow SIGSEGV — the
  # crash class #215 is suspected of. Nothing about adding a new
  # QtConcurrent::run() call announces that, so this fails the test run when a
  # worker entry point does not call camp_crash::install_thread_alt_stack().
  # [#217] The other half of the promotion-to-a-library decision: camp_map links
  # libcamp_crash, so libcamp_crash's dependencies are camp_map's, and camp_map
  # is ROS-free by design (ADR-0002). Asserted against the built .so, because
  # that boundary erodes by one plausible #include at a time.
  add_test(NAME check_crash_lib_deps
    COMMAND ${CMAKE_COMMAND}
      -DLIBRARY=$<TARGET_FILE:camp_crash>
      -DREADELF=${READELF_EXECUTABLE}
      -P ${CMAKE_CURRENT_SOURCE_DIR}/cmake/check_crash_lib_deps.cmake)

  add_test(NAME check_worker_alt_stacks
    COMMAND ${CMAKE_COMMAND}
      -DSOURCE_DIR=${CMAKE_CURRENT_SOURCE_DIR}
      -P ${CMAKE_CURRENT_SOURCE_DIR}/cmake/check_worker_alt_stacks.cmake)

  # [camp#22 round-11 should-fix] ADR-0016 D16's pan-mode ARROW cursor has to be in
  # force at launch, which means MainWindow must call ProjectView::setPanMode()
  # AFTER setupUi() applies the .ui's ScrollHandDrag property (Qt's setDragMode()
  # installs the open hand with it). ProjectView cannot be constructed in a gtest
  # harness — it pulls in roslink / platform_manager / mission_manager /
  # helm_manager — and what regresses here is the ORDER of two constructor calls,
  # so this is a source check, like check_worker_alt_stacks above.
  add_test(NAME check_pan_mode_at_launch
    COMMAND ${CMAKE_COMMAND}
      -DSOURCE_DIR=${CMAKE_CURRENT_SOURCE_DIR}
      -P ${CMAKE_CURRENT_SOURCE_DIR}/cmake/check_pan_mode_at_launch.cmake)

  # Colormap characterization tests (camp#63 / camp#141): the marine_colormap
  # palettes, the exposed registry, and the name-resolution rules the layers use.
  ament_add_gtest(test_color_map
    test/test_color_map.cpp
  )
  target_link_libraries(test_color_map
    marine_colormap::marine_colormap
    Qt${CAMP_QT_MAJOR}::Core
  )

  # Shoreline anchor holder (camp#181 / ADR-0015): the source-agnostic seam that
  # resolves the land/sea break to an absolute data value — D3 fallback precedence,
  # D6's "an absent anchor is never 0.0", and the changed() no-op contract. Qt-only
  # (no GL, no ROS), so it runs everywhere.
  ament_add_gtest(test_shoreline_anchor
    test/test_shoreline_anchor.cpp
    src/camp_map/raster/shoreline_anchor.cpp
  )
  target_link_libraries(test_shoreline_anchor
    Qt${CAMP_QT_MAJOR}::Core
  )

  # Collision-monitor polygon converter unit tests
  ament_add_gtest(test_collision_monitor_converter
    test/test_collision_monitor_converter.cpp
  )
  target_include_directories(test_collision_monitor_converter PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/src/camp
  )
  target_link_libraries(test_collision_monitor_converter
    rclcpp::rclcpp
    tf2::tf2
    tf2_ros::tf2_ros
    tf2_geometry_msgs::tf2_geometry_msgs
    ${geometry_msgs_TARGETS}
    marine_autonomy::marine_autonomy
  )
  target_link_libraries(test_collision_monitor_converter
    Qt${CAMP_QT_MAJOR}::Core
    Qt${CAMP_QT_MAJOR}::Positioning
  )

  # RunningTasksModel::hasTaskPoses guard (camp#129 P2)
  ament_add_gtest(test_running_tasks_model
    test/test_running_tasks_model.cpp
    src/camp/running_tasks/running_tasks_model.cpp
  )
  target_include_directories(test_running_tasks_model PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/src/camp
  )
  target_link_libraries(test_running_tasks_model
    rclcpp::rclcpp
    ${geometry_msgs_TARGETS}
    ${marine_nav_interfaces_TARGETS}
    marine_nav_tasks::marine_nav_tasks
  )
  target_link_libraries(test_running_tasks_model
    Qt${CAMP_QT_MAJOR}::Core
    Qt${CAMP_QT_MAJOR}::Widgets
  )

  # Planned-path clearing (received_global_plan is only ever replaced by its
  # publisher): the pure decision, and the GUI-thread adapter Platform uses.
  ament_add_gtest(test_path_clear_policy
    test/test_path_clear_policy.cpp
    src/camp/platform_manager/path_clear_policy.cpp
  )
  target_include_directories(test_path_clear_policy PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/src/camp
  )

  ament_add_gtest(test_path_clear_monitor
    test/test_path_clear_monitor.cpp
    src/camp/platform_manager/path_clear_monitor.cpp
    src/camp/platform_manager/path_clear_policy.cpp
  )
  target_include_directories(test_path_clear_monitor PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/src/camp
  )
  target_link_libraries(test_path_clear_monitor
    ${marine_nav_interfaces_TARGETS}
  )
  target_link_libraries(test_path_clear_monitor
    Qt${CAMP_QT_MAJOR}::Core
    Qt${CAMP_QT_MAJOR}::Test
  )

  # Platform icon painting: the hull is filled with the boat colour at half
  # alpha with a black band just inside the coloured outline (so a boat stands
  # out on any background) without growing; the planned path stays a line.
  ament_add_gtest(test_platform_icon
    test/test_platform_icon.cpp
    src/camp/platform_manager/platform_icon.cpp
  )
  target_include_directories(test_platform_icon PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/src/camp
  )
  target_link_libraries(test_platform_icon
    Qt${CAMP_QT_MAJOR}::Core
    Qt${CAMP_QT_MAJOR}::Gui
  )

  # Clearing a platform's drawn track (clear_tracks service, Settings > Clear
  # tracks): what is removed and what is kept so the platform stays drawn.
  ament_add_gtest(test_track_clear
    test/test_track_clear.cpp
    src/camp/platform_manager/track_clear.cpp
  )
  target_include_directories(test_track_clear PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/src/camp
  )
  target_link_libraries(test_track_clear
    Qt${CAMP_QT_MAJOR}::Core
    Qt${CAMP_QT_MAJOR}::Positioning
  )

  # AIS unknown speed/course must not render as a number (uninitialised cog,
  # and int() of NaN, both surfaced as huge values in the hover label)
  ament_add_gtest(test_ais_contact_state
    test/test_ais_contact_state.cpp
    src/camp/ais/ais_contact.cpp
    src/camp/ship_track.cpp
    src/camp/geographicsitem.cpp
    src/camp/georeferenced.cpp
    src/camp/ros/ros_object.cpp
    src/camp_map/map_view/web_mercator.cpp
  )
  target_include_directories(test_ais_contact_state PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/src/camp
    ${CMAKE_CURRENT_SOURCE_DIR}/src/camp_map
  )
  target_link_libraries(test_ais_contact_state
    rclcpp::rclcpp
    ${marine_ais_msgs_TARGETS}
    tf2::tf2
    tf2_geometry_msgs::tf2_geometry_msgs
    ${geometry_msgs_TARGETS}
  )
  target_link_libraries(test_ais_contact_state
    Qt${CAMP_QT_MAJOR}::Core
    Qt${CAMP_QT_MAJOR}::Widgets
    Qt${CAMP_QT_MAJOR}::Positioning
    ${GDAL_LIBRARY}
  )

  # AISManager's own topic scan skips hidden names: on Rolling a subscription to
  # a hidden `<topic>/_buf_cpu` companion would make the next level, one more
  # per scan (rolker/camp#262). FootprintManager and CollisionMonitorManager
  # scan the same way.
  ament_add_gtest(test_ais_manager_discovery
    test/test_ais_manager_discovery.cpp
    src/camp/ais/ais_manager.cpp
    src/camp/ais/ais_contact.cpp
    src/camp/ship_track.cpp
    src/camp/geographicsitem.cpp
    src/camp/georeferenced.cpp
    src/camp/ros/ros_object.cpp
    src/camp/ros/ros_context.cpp
  )
  target_include_directories(test_ais_manager_discovery PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/src/camp
    ${CMAKE_CURRENT_SOURCE_DIR}/src/camp_map
  )
  target_link_libraries(test_ais_manager_discovery
    camp_map_ros
    rclcpp::rclcpp
    ${marine_ais_msgs_TARGETS}
    tf2::tf2
    tf2_geometry_msgs::tf2_geometry_msgs
    ${geometry_msgs_TARGETS}
  )
  target_link_libraries(test_ais_manager_discovery
    Qt${CAMP_QT_MAJOR}::Core
    Qt${CAMP_QT_MAJOR}::Widgets
    Qt${CAMP_QT_MAJOR}::Positioning
    ${GDAL_LIBRARY}
  )

  # earth<-frame transform cache / staleness decision (#59 — TF-gap flicker fix)
  ament_add_gtest(test_transform_cache
    test/test_transform_cache.cpp
    src/camp_map/ros/transform_cache.cpp
  )
  target_include_directories(test_transform_cache PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/src/camp_map
  )
  target_link_libraries(test_transform_cache
    rclcpp::rclcpp
    tf2::tf2
    tf2_ros::tf2_ros
    ${geometry_msgs_TARGETS}
  )

  # DepthRaster safe-degradation (#59 PR6 — depth extracted from BackgroundRaster)
  ament_add_gtest(test_depth_raster
    test/test_depth_raster.cpp
    src/camp/depth_raster.cpp
    src/camp/georeferenced.cpp
  )
  target_include_directories(test_depth_raster PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/src/camp
  )
  target_link_libraries(test_depth_raster
    Qt${CAMP_QT_MAJOR}::Core
    Qt${CAMP_QT_MAJOR}::Positioning
    ${GDAL_LIBRARY}
  )

  # [camp#152] VectorDataset GDAL/OGR handle-leak regression. parseVectorLayers
  # creates and destroys each layer's OGRCoordinateTransformation and every
  # OGRPointIterator and must leave the process-wide open-dataset count at
  # baseline. NOTE: GetOpenDatasets() can see the GDAL *dataset* handle but NOT
  # the OGRCoordinateTransformation pipelines that are the primary ~180 KB leak —
  # those are proven only under valgrind (run this binary with
  # `valgrind --leak-check=full`; "definitely lost" must be 0). Linked against
  # the standalone vector_parse TU so the leak path is exercised without the
  # MissionItem / AutonomousVehicleProject item graph. [camp#22] That TU now
  # lives in src/camp_map/vector/ (compiled into camp_map) so the read-only
  # VectorLayer can call it; the test still compiles it directly rather than
  # linking camp_map, keeping the source set narrow.
  ament_add_gtest(test_vector_dataset_cleanup
    test/test_vector_dataset_cleanup.cpp
    src/camp_map/vector/vector_parse.cpp
  )
  target_include_directories(test_vector_dataset_cleanup PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/src/camp_map
  )
  target_link_libraries(test_vector_dataset_cleanup
    Qt${CAMP_QT_MAJOR}::Core
    Qt${CAMP_QT_MAJOR}::Positioning
    ${GDAL_LIBRARY}
  )

  # [camp#22] Feature attributes + geometry coverage in parseVectorLayers: typed
  # fields round-trip (and an unset field stays ABSENT, which is what lets the
  # styling path tell "no value" from a low value), multi-part geometries emit one
  # ParsedGeometry per part, and 25D variants are no longer dropped. Same narrow
  # source set as test_vector_dataset_cleanup — the TU, not the camp_map library.
  ament_add_gtest(test_vector_parse_attributes
    test/test_vector_parse_attributes.cpp
    src/camp_map/vector/vector_parse.cpp
  )
  target_include_directories(test_vector_parse_attributes PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/src/camp_map
  )
  target_link_libraries(test_vector_parse_attributes
    Qt${CAMP_QT_MAJOR}::Core
    Qt${CAMP_QT_MAJOR}::Positioning
    ${GDAL_LIBRARY}
  )

  # [camp#22] Insertion-target rule for a restored VectorDataset: an explicitly
  # requested parent wins, nullptr falls back to the project's current group.
  # Narrow source set (the seam's own TU) — AutonomousVehicleProject, where the
  # defect lived, is not constructible in a test harness. Pure pointer logic: no
  # Qt, no GDAL, nothing to link but gtest.
  ament_add_gtest(test_mission_insertion
    test/test_mission_insertion.cpp
    src/camp/mission_insertion.cpp
  )
  target_include_directories(test_mission_insertion PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/src/camp
  )

  # [camp#22] Attribute-driven styling for the read-only vector layer: the range
  # is computed over the features that HAVE a value, an all-equal field maps to the
  # middle of the ramp instead of dividing by zero (totally — including above 2^53,
  # where the old max-1.0 offset was a no-op), and a missing / non-numeric value
  # gets the documented no-data colour rather than palette index 0. Headless free
  # functions (vector_style.cpp) — no QApplication, no GL, no Map model.
  ament_add_gtest(test_vector_layer_styling
    test/test_vector_layer_styling.cpp
    src/camp_map/vector/vector_style.cpp
  )
  target_include_directories(test_vector_layer_styling PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/src/camp_map
  )
  target_link_libraries(test_vector_layer_styling
    marine_colormap::marine_colormap
    Qt${CAMP_QT_MAJOR}::Core
    Qt${CAMP_QT_MAJOR}::Gui
    Qt${CAMP_QT_MAJOR}::Positioning
  )

  # [camp#22 / camp#213] VectorLayer teardown: the parse runs on a QtConcurrent
  # worker that reads the layer's members, so the destructor must abort and JOIN it
  # — the destroy-during-load case here is the racing shape. The open-dataset
  # baseline also proves the worker's RAII closes the GDAL handle on the aborted
  # path, and the load assertions keep the teardown check non-vacuous.
  ament_add_gtest(test_vector_layer_teardown
    test/test_vector_layer_teardown.cpp
  )
  target_include_directories(test_vector_layer_teardown PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/src/camp_map
  )
  target_link_libraries(test_vector_layer_teardown
    camp_map
    Qt${CAMP_QT_MAJOR}::Core
    Qt${CAMP_QT_MAJOR}::Gui
    Qt${CAMP_QT_MAJOR}::Widgets
    Qt${CAMP_QT_MAJOR}::Concurrent
    Qt${CAMP_QT_MAJOR}::Positioning
    ${GDAL_LIBRARY}
  )

  # [camp#22] One vector feature item: hover hit-testing (a line's shape must be
  # STROKED or Qt never picks it, so hover-to-inspect silently fails on all line
  # data), the in-scene attribute LABEL and the no-mouse-button contract, and
  # coordinate validity (a .prj-less shapefile read as degrees, or a NaN from a
  # failed transform, must not be projected into the scene at all). The label is
  # not a tooltip: the tooltip version was tried and rejected in the operator GUI
  # test of 2026-09-15 (ADR-0016 D5).
  ament_add_gtest(test_vector_feature_item
    test/test_vector_feature_item.cpp
  )
  target_include_directories(test_vector_feature_item PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/src/camp_map
  )
  target_link_libraries(test_vector_feature_item
    camp_map
    Qt${CAMP_QT_MAJOR}::Core
    Qt${CAMP_QT_MAJOR}::Gui
    Qt${CAMP_QT_MAJOR}::Widgets
    Qt${CAMP_QT_MAJOR}::Positioning
  )

  # [camp#22 / ADR-0003 §4 / camp#90] Vector-layer list persistence: add de-dups,
  # removal STICKS across a restart (the half whose absence makes a removed layer
  # come back) while a drag-REORDER does not un-persist, the settings key
  # round-trips, and per-layer style is keyed by full path rather than basename
  # (camp#126's collision).
  ament_add_gtest(test_vector_layer_persistence
    test/test_vector_layer_persistence.cpp
  )
  target_include_directories(test_vector_layer_persistence PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/src/camp_map
  )
  target_link_libraries(test_vector_layer_persistence
    camp_map
    Qt${CAMP_QT_MAJOR}::Core
    Qt${CAMP_QT_MAJOR}::Gui
    Qt${CAMP_QT_MAJOR}::Widgets
    Qt${CAMP_QT_MAJOR}::Positioning
    Qt${CAMP_QT_MAJOR}::Test
    ${GDAL_LIBRARY}
  )

  # A* shoal avoidance + unknown-depth-as-obstacle (#59 PR6 — depth/A* decoupled
  # from BackgroundRaster). Pure std C++; no Qt/ROS link needed.
  ament_add_gtest(test_astar
    test/test_astar.cpp
    src/camp/astar.cpp
  )
  target_include_directories(test_astar PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/src/camp
  )

  # camp::map::Map item-model correctness (#59 — model-mutation paths added by
  # the BackgroundRaster retirement: stacked-layer inserts + the Layers-tab
  # Remove action). Runs the QAbstractItemModelTester check in CI by linking
  # the shared camp_map library.
  ament_add_gtest(test_map_model
    test/test_map_model.cpp
  )
  target_include_directories(test_map_model PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/src/camp_map
  )
  target_link_libraries(test_map_model
    camp_map
    Qt${CAMP_QT_MAJOR}::Widgets
    Qt${CAMP_QT_MAJOR}::Test
  )

  # [camp#117] Background tile-layer persistence: first-run OSM seed (sentinel-
  # gated, so removing every layer sticks), restore round-trip with dedup,
  # add-from-preset path, and de-persist-on-remove. Network never fires in the
  # offscreen tests: layouts are built but no view paints tiles.
  # [camp#118] Per-tile WMS GetMap URL generation (ADR-0012): bbox expansion vs
  # the OSM tile math, required GetMap parameters, grid identity with the OSM
  # layout. Pure logic — no network, no GUI.
  # [camp#177] Shared-cache image gate: Content-Type fast reject + decode
  # authority, and the CachedFileClient opt-in contract.
  ament_add_gtest(test_cached_file_loader_validation
    test/test_cached_file_loader_validation.cpp
  )
  target_include_directories(test_cached_file_loader_validation PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/src/camp_map
  )
  target_link_libraries(test_cached_file_loader_validation
    camp_map
    Qt${CAMP_QT_MAJOR}::Core
    Qt${CAMP_QT_MAJOR}::Gui
    Qt${CAMP_QT_MAJOR}::Widgets
  )

  ament_add_gtest(test_wms_url_generation
    test/test_wms_url_generation.cpp
  )
  target_include_directories(test_wms_url_generation PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/src/camp_map
  )
  target_link_libraries(test_wms_url_generation
    camp_map
    Qt${CAMP_QT_MAJOR}::Core
    Qt${CAMP_QT_MAJOR}::Gui
    Qt${CAMP_QT_MAJOR}::Widgets
  )

  # [camp#242] Resize anchor: the map centre must survive a resize (window-manager
  # maximize after the startup restore, edge drag, dock panel). ProjectView cannot
  # be constructed in a gtest (roslink + managers), so the test drives a plain
  # QGraphicsView through the same camp::keepCenterOnResize() ProjectView's
  # constructor calls; check_project_view_resize_anchor guards that call.
  ament_add_gtest(test_view_resize_anchor
    test/test_view_resize_anchor.cpp
  )
  target_include_directories(test_view_resize_anchor PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/src/camp
  )
  target_link_libraries(test_view_resize_anchor
    Qt${CAMP_QT_MAJOR}::Widgets
  )
  add_test(NAME check_project_view_resize_anchor
    COMMAND ${CMAKE_COMMAND}
      -DSOURCE_DIR=${CMAKE_CURRENT_SOURCE_DIR}
      -P ${CMAKE_CURRENT_SOURCE_DIR}/cmake/check_project_view_resize_anchor.cmake)

  # --hide-left-panel: the left column snapped shut for one run, nothing of it
  # saved. MainWindow cannot be constructed in a gtest, so the test drives a plain
  # QMainWindow + QSplitter through the same camp::collapseFirstPane() that
  # MainWindow::hideLeftPanel() calls; check_hide_left_panel guards that call and
  # that main() wires the option to it.
  ament_add_gtest(test_left_panel
    test/test_left_panel.cpp
  )
  target_include_directories(test_left_panel PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/src/camp
  )
  target_link_libraries(test_left_panel
    Qt${CAMP_QT_MAJOR}::Widgets
  )
  add_test(NAME check_hide_left_panel
    COMMAND ${CMAKE_COMMAND}
      -DSOURCE_DIR=${CMAKE_CURRENT_SOURCE_DIR}
      -P ${CMAKE_CURRENT_SOURCE_DIR}/cmake/check_hide_left_panel.cmake)

  ament_add_gtest(test_background_persistence
    test/test_background_persistence.cpp
  )
  target_include_directories(test_background_persistence PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/src/camp_map
  )
  target_link_libraries(test_background_persistence
    camp_map
    Qt${CAMP_QT_MAJOR}::Widgets
    Qt${CAMP_QT_MAJOR}::Test
  )

  # MapTiles auto-refresh timer + bounded-memory eviction (#99 Phase 2). The
  # bounded-memory case is the #98 tile-lifecycle regression gate: refresh cycles
  # must delete old Tile children, not accumulate them. Links the shared camp_map
  # library where MapTiles/Tile live.
  ament_add_gtest(test_map_tiles_refresh
    test/test_map_tiles_refresh.cpp
  )
  target_include_directories(test_map_tiles_refresh PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/src/camp_map
  )
  target_link_libraries(test_map_tiles_refresh
    camp_map
    Qt${CAMP_QT_MAJOR}::Widgets
    Qt${CAMP_QT_MAJOR}::Test
  )

  # MapTiles bounded-memory LRU eviction (#98). The within-cycle regression gate:
  # panning a small viewport across a large deeper zoom level mints tiles via
  # paint(); deferred evictIfNeeded() must keep tiles_ bounded by the cap rather
  # than growing until OOM. Links the shared camp_map library where MapTiles/Tile
  # live.
  ament_add_gtest(test_map_tiles_eviction
    test/test_map_tiles_eviction.cpp
  )
  target_include_directories(test_map_tiles_eviction PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/src/camp_map
  )
  target_link_libraries(test_map_tiles_eviction
    camp_map
    Qt${CAMP_QT_MAJOR}::Widgets
    Qt${CAMP_QT_MAJOR}::Test
  )

  # GGGS GPU-warp tile layer (camp#90 / I4): GggsTile extent-from-geotransform +
  # NoData/range handling, and the shader-warp == web_mercator::geoToMap parity
  # anchor. Links camp_map (GggsTile + web_mercator) and GDAL (synthetic tiles).
  ament_add_gtest(test_gggs_tile
    test/test_gggs_tile.cpp
  )
  target_include_directories(test_gggs_tile PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/src/camp_map
  )
  target_link_libraries(test_gggs_tile
    camp_map
    Qt${CAMP_QT_MAJOR}::Core
    Qt${CAMP_QT_MAJOR}::Gui
    Qt${CAMP_QT_MAJOR}::Positioning
    ${GDAL_LIBRARY}
  )

  # GGGS offscreen-FBO render (camp#90 / I4): warps a synthetic tile in the
  # layer's own GL context and checks the QImage is non-empty + oriented.
  # Self-skips when no offscreen GL context is available.
  ament_add_gtest(test_gggs_render
    test/test_gggs_render.cpp
  )
  target_include_directories(test_gggs_render PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/src/camp_map
  )
  target_link_libraries(test_gggs_render
    camp_map
    Qt${CAMP_QT_MAJOR}::Core
    Qt${CAMP_QT_MAJOR}::Gui
    Qt${CAMP_QT_MAJOR}::Widgets
    Qt${CAMP_QT_MAJOR}::Positioning
    ${GDAL_LIBRARY}
  )

  # [camp#239 / ADR-0017] CPU reference for uncertainty-driven opacity (pure maths).
  ament_add_gtest(test_opacity_ramp
    test/test_opacity_ramp.cpp
  )
  target_include_directories(test_opacity_ramp PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/src/camp_map
  )

  # [camp#134] Shared RasterGlRenderer unit tests (ADR-0007): the unified shader's
  # NaN + finite-sentinel discard, LUT bake, Nearest sampling, and the RGBA bypass
  # path, driven directly with hand-built textures. Self-skips with no offscreen GL.
  ament_add_gtest(test_raster_gl_renderer
    test/test_raster_gl_renderer.cpp
  )
  target_include_directories(test_raster_gl_renderer PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/src/camp_map
  )
  target_compile_definitions(test_raster_gl_renderer PRIVATE
    CAMP_TEST_FIXTURE_DIR="${CMAKE_CURRENT_SOURCE_DIR}/test/fixtures"
  )
  target_link_libraries(test_raster_gl_renderer
    camp_map
    Qt${CAMP_QT_MAJOR}::Core
    Qt${CAMP_QT_MAJOR}::Gui
    Qt${CAMP_QT_MAJOR}::Widgets
    Qt${CAMP_QT_MAJOR}::Positioning
    ${GDAL_LIBRARY}
  )

  # GGGS layer-level band selection (camp#108): a 2-band tile-set renders band 1
  # by default; setBand(2) reloads and shifts the auto-range so the render differs.
  # Self-skips when no offscreen GL context is available.
  ament_add_gtest(test_gggs_band_select
    test/test_gggs_band_select.cpp
  )
  target_include_directories(test_gggs_band_select PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/src/camp_map
  )
  target_link_libraries(test_gggs_band_select
    camp_map
    Qt${CAMP_QT_MAJOR}::Core
    Qt${CAMP_QT_MAJOR}::Gui
    Qt${CAMP_QT_MAJOR}::Widgets
    Qt${CAMP_QT_MAJOR}::Positioning
    ${GDAL_LIBRARY}
  )

  # [camp#96] RasterLayer GDAL handle-leak regression: a load + two colormap
  # re-renders must return the process-wide open-dataset count to its baseline,
  # proving loadAndReprojectFile RAII-closes its source dataset + warped VRT.
  ament_add_gtest(test_raster_layer_gdal_cleanup
    test/test_raster_layer_gdal_cleanup.cpp
  )
  target_include_directories(test_raster_layer_gdal_cleanup PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/src/camp_map
  )
  target_link_libraries(test_raster_layer_gdal_cleanup
    camp_map
    Qt${CAMP_QT_MAJOR}::Core
    Qt${CAMP_QT_MAJOR}::Gui
    Qt${CAMP_QT_MAJOR}::Widgets
    Qt${CAMP_QT_MAJOR}::Concurrent
    Qt${CAMP_QT_MAJOR}::Positioning
    ${GDAL_LIBRARY}
  )

  # [camp#102] GGGS tile-set default-off visibility + persistence round-trip
  # (non-GL state machine — the highest-risk logic of the lazy/async change).
  ament_add_gtest(test_gggs_visibility
    test/test_gggs_visibility.cpp
  )
  target_include_directories(test_gggs_visibility PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/src/camp_map
  )
  target_link_libraries(test_gggs_visibility
    camp_map
    Qt${CAMP_QT_MAJOR}::Core
    Qt${CAMP_QT_MAJOR}::Gui
    Qt${CAMP_QT_MAJOR}::Widgets
    Qt${CAMP_QT_MAJOR}::Positioning
    ${GDAL_LIBRARY}
  )

  # [camp#104] GggsStoreSource folder-scan discovery builds the expected generic
  # CatalogItem tree from a temp store (groups/leaves, tile-free subtrees pruned).
  # Pure directory scan — no GL/GDAL.
  ament_add_gtest(test_catalog_source
    test/test_catalog_source.cpp
  )
  target_include_directories(test_catalog_source PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/src/camp_map
  )
  target_link_libraries(test_catalog_source
    camp_map
    Qt${CAMP_QT_MAJOR}::Core
  )

  # [camp#104] GggsStoreSource::instantiate() adds exactly one flat top-level
  # GggsTileLayer (model stays valid; dedup-on-select prevents duplicates).
  ament_add_gtest(test_gggs_flat_layer_spawn
    test/test_gggs_flat_layer_spawn.cpp
  )
  target_include_directories(test_gggs_flat_layer_spawn PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/src/camp_map
  )
  target_link_libraries(test_gggs_flat_layer_spawn
    camp_map
    Qt${CAMP_QT_MAJOR}::Core
    Qt${CAMP_QT_MAJOR}::Gui
    Qt${CAMP_QT_MAJOR}::Widgets
    Qt${CAMP_QT_MAJOR}::Positioning
    Qt${CAMP_QT_MAJOR}::Test
    ${GDAL_LIBRARY}
  )

  # [camp#104] Flat-layer persistence reset (ADR-0005): select persists the dir,
  # createDefaultLayers() restores (deduped, skips missing), remove de-persists,
  # and the retired GggsStores/roots key is ignored + cleared once on startup.
  ament_add_gtest(test_gggs_persistence
    test/test_gggs_persistence.cpp
  )
  target_include_directories(test_gggs_persistence PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/src/camp_map
  )
  target_link_libraries(test_gggs_persistence
    camp_map
    Qt${CAMP_QT_MAJOR}::Core
    Qt${CAMP_QT_MAJOR}::Gui
    Qt${CAMP_QT_MAJOR}::Widgets
    Qt${CAMP_QT_MAJOR}::Positioning
    ${GDAL_LIBRARY}
  )

  # [camp#126] Flat store layer is named by its last two path components
  # ("parent/leaf") so stores sharing a leaf stay distinguishable. Empty/absent
  # tile-set dirs keep the naming assertion GL/GDAL-free.
  ament_add_gtest(test_gggs_layer_name
    test/test_gggs_layer_name.cpp
  )
  target_include_directories(test_gggs_layer_name PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/src/camp_map
  )
  target_link_libraries(test_gggs_layer_name
    camp_map
    Qt${CAMP_QT_MAJOR}::Core
    Qt${CAMP_QT_MAJOR}::Gui
    Qt${CAMP_QT_MAJOR}::Widgets
    Qt${CAMP_QT_MAJOR}::Positioning
    ${GDAL_LIBRARY}
  )

  # [camp#104] CatalogBrowser seed (browsed store root) persistence (ADR-0005
  # browser-seed amendment): seedRoot persists under CatalogBrowser/seeds and a
  # fresh browser + restoreSeeds rebuilds the top-level node; restore skips a
  # missing root; seeding dedups; removeSeed de-persists. Widget/model level —
  # discovery only stats `*.tif` filenames, so no GL/GDAL.
  ament_add_gtest(test_catalog_browser_seeds
    test/test_catalog_browser_seeds.cpp
  )
  target_include_directories(test_catalog_browser_seeds PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/src/camp_map
  )
  target_link_libraries(test_catalog_browser_seeds
    camp_map
    Qt${CAMP_QT_MAJOR}::Core
    Qt${CAMP_QT_MAJOR}::Gui
    Qt${CAMP_QT_MAJOR}::Widgets
    Qt${CAMP_QT_MAJOR}::Positioning
    ${GDAL_LIBRARY}
  )

  # [camp#104] GggsTileLayer::rescan() add/no-op contract (the surface reshaped by
  # the Round-2 must-fix): nothing-new -> false + extent untouched; a newly-landed
  # tile -> true + extent grows. Synchronous scan/merge — no GL, no load worker.
  ament_add_gtest(test_gggs_rescan
    test/test_gggs_rescan.cpp
  )
  target_include_directories(test_gggs_rescan PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/src/camp_map
  )
  target_link_libraries(test_gggs_rescan
    camp_map
    Qt${CAMP_QT_MAJOR}::Core
    Qt${CAMP_QT_MAJOR}::Gui
    Qt${CAMP_QT_MAJOR}::Widgets
    Qt${CAMP_QT_MAJOR}::Positioning
    ${GDAL_LIBRARY}
  )

  # [camp#180] GggsTileLayer::getElevation() — the store depth-at-cursor query.
  # Headless (GL-free): builds a layer + waitForLoad() (pure GDAL), then samples
  # the resident tile buffers. Same link surface as test_gggs_rescan.
  ament_add_gtest(test_gggs_elevation
    test/test_gggs_elevation.cpp
  )
  target_include_directories(test_gggs_elevation PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/src/camp_map
  )
  target_link_libraries(test_gggs_elevation
    camp_map
    Qt${CAMP_QT_MAJOR}::Core
    Qt${CAMP_QT_MAJOR}::Gui
    Qt${CAMP_QT_MAJOR}::Widgets
    Qt${CAMP_QT_MAJOR}::Positioning
    ${GDAL_LIBRARY}
  )

  # [camp#195 / uma-ADR-0013 D4] GggsTileLayer viewport-scoped retention: a
  # synthetic tile strip panned far wider than the residency budget must keep the
  # resident count bounded while the visited count grows, without ever evicting
  # the current viewport's working set. Headless/GL-free, same link surface as
  # test_gggs_rescan.
  ament_add_gtest(test_gggs_eviction
    test/test_gggs_eviction.cpp
  )
  target_include_directories(test_gggs_eviction PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/src/camp_map
  )
  target_link_libraries(test_gggs_eviction
    camp_map
    Qt${CAMP_QT_MAJOR}::Core
    Qt${CAMP_QT_MAJOR}::Gui
    Qt${CAMP_QT_MAJOR}::Widgets
    Qt${CAMP_QT_MAJOR}::Positioning
    ${GDAL_LIBRARY}
  )

  # [camp#195 / uma-ADR-0013 D4] TileResidency — the splice partition that makes
  # current-frame protection structural. Pure C++ (no Qt/GL/GDAL): header-only
  # type, so nothing to link but gtest itself.
  ament_add_gtest(test_tile_residency
    test/test_tile_residency.cpp
  )
  target_include_directories(test_tile_residency PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/src/camp_map
  )

  # [camp#121] Live tile cache (Part B): warm-load + patch-apply/dequantize
  # (SonarLiveTile, GDAL) and the downtime-gap reconcile + prune timestamp-gate
  # (the node-boundary catalog conversion + TileCatalogReconciler). Headless: no
  # Qt event loop, no ROS node, no boat — links camp_map_ros for SonarLiveTile +
  # the conversions, and GDAL for the synthetic cached tiles.
  ament_add_gtest(test_sonar_live_cache
    test/test_sonar_live_cache.cpp
  )
  target_include_directories(test_sonar_live_cache PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/src/camp_map
  )
  target_link_libraries(test_sonar_live_cache
    marine_autonomy::marine_autonomy
    ${marine_interfaces_TARGETS}
    marine_tiled_raster_store::marine_tiled_raster_store
    rclcpp::rclcpp
  )
  target_link_libraries(test_sonar_live_cache
    camp_map_ros
    Qt${CAMP_QT_MAJOR}::Core
    ${GDAL_LIBRARY}
  )

  # (field 2026-10-21) Discovered ROS grid layers: RosLayers/default_visible for a
  # top-level layer with no saved `visible`, and a GridMap / OccupancyGrid that holds
  # a subscription only while shown (subscriber counts for shown, toggled and
  # default-hidden layers). Offscreen Qt and a real rclcpp node adopted by ros::Node,
  # so it links camp_map_ros, the ROS deps its headers need, GDAL and Qt
  # Widgets/Positioning. (camp#249) Its GridMapMessages cases publish real GridMap
  # messages and check the Layers model with QAbstractItemModelTester (Qt Test).
  ament_add_gtest(test_grid_layer_visibility
    test/test_grid_layer_visibility.cpp
  )
  target_include_directories(test_grid_layer_visibility PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/src/camp_map
  )
  target_include_directories(test_grid_layer_visibility PUBLIC ${grid_map_ros_INCLUDE_DIRS})
  target_link_libraries(test_grid_layer_visibility
    ${geometry_msgs_TARGETS}
    ${grid_map_ros_LIBRARIES}
    marine_autonomy::marine_autonomy
    marine_colormap::marine_colormap
    ${marine_interfaces_TARGETS}
    marine_tiled_raster_store::marine_tiled_raster_store
    ${nav_msgs_TARGETS}
    rclcpp::rclcpp
    tf2_ros::tf2_ros
  )
  target_link_libraries(test_grid_layer_visibility
    camp_map_ros
    Qt${CAMP_QT_MAJOR}::Core
    Qt${CAMP_QT_MAJOR}::Gui
    Qt${CAMP_QT_MAJOR}::Widgets
    Qt${CAMP_QT_MAJOR}::Positioning
    Qt${CAMP_QT_MAJOR}::Test
    ${GDAL_LIBRARY}
  )

  # (field 2026-10-23) Top-level layers stack by draw class (background < raster <
  # vector) whatever their discovery order, newest on top within a class, and a
  # Layers-tab drag is never undone (Map::placeInDrawClass). Covers the real layer
  # types too — GridMap/OccupancyGrid/Markers/Polygon on an adopted rclcpp node, as
  # test_grid_layer_visibility does — so it links camp_map_ros and the same deps.
  ament_add_gtest(test_layer_draw_class
    test/test_layer_draw_class.cpp
  )
  target_include_directories(test_layer_draw_class PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/src/camp_map
  )
  target_include_directories(test_layer_draw_class PUBLIC ${grid_map_ros_INCLUDE_DIRS})
  target_link_libraries(test_layer_draw_class
    ${geometry_msgs_TARGETS}
    ${grid_map_ros_LIBRARIES}
    marine_autonomy::marine_autonomy
    marine_colormap::marine_colormap
    ${marine_interfaces_TARGETS}
    marine_tiled_raster_store::marine_tiled_raster_store
    ${nav_msgs_TARGETS}
    rclcpp::rclcpp
    tf2_ros::tf2_ros
    ${visualization_msgs_TARGETS}
  )
  target_link_libraries(test_layer_draw_class
    camp_map_ros
    Qt${CAMP_QT_MAJOR}::Core
    Qt${CAMP_QT_MAJOR}::Gui
    Qt${CAMP_QT_MAJOR}::Widgets
    Qt${CAMP_QT_MAJOR}::Positioning
    Qt${CAMP_QT_MAJOR}::Test
    ${GDAL_LIBRARY}
  )

  # (field 2026-10-21) A GridMap's colour range: the data extents in Auto mode, the
  # pinned [lo, hi] in Manual mode (grids::colourRange, pure).
  ament_add_gtest(test_grid_map_range
    test/test_grid_map_range.cpp
  )
  target_include_directories(test_grid_map_range PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/src/camp_map
  )
  target_include_directories(test_grid_map_range PUBLIC ${grid_map_ros_INCLUDE_DIRS})
  target_link_libraries(test_grid_map_range
    ${geometry_msgs_TARGETS}
    ${grid_map_ros_LIBRARIES}
    marine_autonomy::marine_autonomy
    marine_colormap::marine_colormap
    ${marine_interfaces_TARGETS}
    marine_tiled_raster_store::marine_tiled_raster_store
    rclcpp::rclcpp
    tf2_ros::tf2_ros
  )
  target_link_libraries(test_grid_map_range
    camp_map_ros
    Qt${CAMP_QT_MAJOR}::Core
    Qt${CAMP_QT_MAJOR}::Gui
  )

  # [camp 2b2e44d] The bathymetry composite of a ROS GridMap layer: quality mapping,
  # hill shade, pixel composition, the renderer on a synthetic grid (orientation, NaN
  # handling, the 1000 x 1000 timing bench) and the settings round trip. Pure: no ROS
  # node, no GL, QImage only.
  ament_add_gtest(test_bathymetry_render
    test/test_bathymetry_render.cpp
  )
  target_include_directories(test_bathymetry_render PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/src/camp_map
  )
  target_include_directories(test_bathymetry_render PUBLIC ${grid_map_ros_INCLUDE_DIRS})
  target_link_libraries(test_bathymetry_render
    ${geometry_msgs_TARGETS}
    ${grid_map_ros_LIBRARIES}
    marine_autonomy::marine_autonomy
    marine_colormap::marine_colormap
    ${marine_interfaces_TARGETS}
    marine_tiled_raster_store::marine_tiled_raster_store
    rclcpp::rclcpp
    tf2_ros::tf2_ros
  )
  target_link_libraries(test_bathymetry_render
    camp_map_ros
    Qt${CAMP_QT_MAJOR}::Core
    Qt${CAMP_QT_MAJOR}::Gui
  )

  # [camp#142] Per-layer colormap range override persist/restore round-trip across
  # ALL THREE raster layers (GggsTileLayer + RasterLayer in camp_map;
  # SonarLiveCacheLayer in camp_map_ros). GL-free: the RangeModel is pure data and
  # renderImage() is never called — only the public range API + read/writeSettings
  # are exercised, so these RUN (not SKIP) in-container. Links camp_map_ros (which
  # pulls camp_map + marine_colormap transitively) plus the ROS deps the sonar layer
  # header needs, GDAL (RasterLayer's ctor opens GDAL), and the Qt Widgets/Positioning
  # the layers + QSettings/QApplication use.
  ament_add_gtest(test_range_persist
    test/test_range_persist.cpp
  )
  target_include_directories(test_range_persist PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/src/camp_map
  )
  target_link_libraries(test_range_persist
    ${geometry_msgs_TARGETS}
    marine_autonomy::marine_autonomy
    marine_colormap::marine_colormap
    ${marine_interfaces_TARGETS}
    marine_tiled_raster_store::marine_tiled_raster_store
    rclcpp::rclcpp
    tf2_ros::tf2_ros
  )
  target_link_libraries(test_range_persist
    camp_map_ros
    Qt${CAMP_QT_MAJOR}::Core
    Qt${CAMP_QT_MAJOR}::Gui
    Qt${CAMP_QT_MAJOR}::Widgets
    Qt${CAMP_QT_MAJOR}::Positioning
    ${GDAL_LIBRARY}
  )

  # [camp#160] Bounded eviction + overview pyramid, layer level. Same offscreen
  # QApplication + Map harness as test_range_persist (GL-free / ROS-free).
  ament_add_gtest(test_sonar_live_eviction
    test/test_sonar_live_eviction.cpp
  )
  target_include_directories(test_sonar_live_eviction PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/src/camp_map
  )
  target_link_libraries(test_sonar_live_eviction
    ${geometry_msgs_TARGETS}
    marine_autonomy::marine_autonomy
    marine_colormap::marine_colormap
    ${marine_interfaces_TARGETS}
    marine_tiled_raster_store::marine_tiled_raster_store
    rclcpp::rclcpp
    tf2_ros::tf2_ros
  )
  target_link_libraries(test_sonar_live_eviction
    camp_map_ros
    Qt${CAMP_QT_MAJOR}::Core
    Qt${CAMP_QT_MAJOR}::Gui
    Qt${CAMP_QT_MAJOR}::Widgets
    Qt${CAMP_QT_MAJOR}::Positioning
    ${GDAL_LIBRARY}
  )

  # [field 2026-08-27] Catalog prune-on-absence must propagate into the derived overview
  # pyramid (ADR-0010 D7): stale overviews leave memory and disk, ancestors that still
  # have a catalogued descendant are kept, and one that lost only SOME descendants is
  # rebuilt from the survivors. Same offscreen harness (GL-free / ROS-free).
  ament_add_gtest(test_sonar_live_overview_prune
    test/test_sonar_live_overview_prune.cpp
  )
  target_include_directories(test_sonar_live_overview_prune PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/src/camp_map
  )
  target_link_libraries(test_sonar_live_overview_prune
    ${geometry_msgs_TARGETS}
    marine_autonomy::marine_autonomy
    marine_colormap::marine_colormap
    ${marine_interfaces_TARGETS}
    marine_tiled_raster_store::marine_tiled_raster_store
    rclcpp::rclcpp
    tf2_ros::tf2_ros
  )
  target_link_libraries(test_sonar_live_overview_prune
    camp_map_ros
    Qt${CAMP_QT_MAJOR}::Core
    Qt${CAMP_QT_MAJOR}::Gui
    Qt${CAMP_QT_MAJOR}::Widgets
    Qt${CAMP_QT_MAJOR}::Positioning
    ${GDAL_LIBRARY}
  )

  # [field 2026-08-27] Coarse overview data may be drawn ONLY as a placeholder for a
  # fine tile that is known to exist and has not loaded, clipped to that tile's own
  # footprint (ADR-0010 D5): nothing coarse while the fine tiles are resident, a
  # clipped placeholder where one is missing, zoom-out coverage after eviction, and
  # nothing at all over unsurveyed water. Same offscreen harness (GL-free / ROS-free).
  ament_add_gtest(test_sonar_live_placeholder_draw
    test/test_sonar_live_placeholder_draw.cpp
  )
  target_include_directories(test_sonar_live_placeholder_draw PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/src/camp_map
  )
  target_link_libraries(test_sonar_live_placeholder_draw
    ${geometry_msgs_TARGETS}
    marine_autonomy::marine_autonomy
    marine_colormap::marine_colormap
    ${marine_interfaces_TARGETS}
    marine_tiled_raster_store::marine_tiled_raster_store
    rclcpp::rclcpp
    tf2_ros::tf2_ros
  )
  target_link_libraries(test_sonar_live_placeholder_draw
    camp_map_ros
    Qt${CAMP_QT_MAJOR}::Core
    Qt${CAMP_QT_MAJOR}::Gui
    Qt${CAMP_QT_MAJOR}::Widgets
    Qt${CAMP_QT_MAJOR}::Positioning
    ${GDAL_LIBRARY}
  )

  # [camp#172] On-demand reload of evicted fine tiles (the ADR-0013 hook), with the
  # ADR-0010 D6 hysteresis guard. Same offscreen harness (GL-free / ROS-free).
  ament_add_gtest(test_sonar_live_reload
    test/test_sonar_live_reload.cpp
  )
  target_include_directories(test_sonar_live_reload PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/src/camp_map
  )
  target_link_libraries(test_sonar_live_reload
    ${geometry_msgs_TARGETS}
    marine_autonomy::marine_autonomy
    marine_colormap::marine_colormap
    ${marine_interfaces_TARGETS}
    marine_tiled_raster_store::marine_tiled_raster_store
    rclcpp::rclcpp
    tf2_ros::tf2_ros
  )
  target_link_libraries(test_sonar_live_reload
    camp_map_ros
    Qt${CAMP_QT_MAJOR}::Core
    Qt${CAMP_QT_MAJOR}::Gui
    Qt${CAMP_QT_MAJOR}::Widgets
    Qt${CAMP_QT_MAJOR}::Positioning
    ${GDAL_LIBRARY}
  )

  # [camp#208] Multi-band NoData must survive the GeoTIFF round trip, or empty
  # cells come back drawable and a near-empty tile paints solid.
  ament_add_gtest(test_sonar_live_tile_nodata
    test/test_sonar_live_tile_nodata.cpp
  )
  target_link_libraries(test_sonar_live_tile_nodata camp_map_ros)

  # [camp#168] Spawned-source tracking clears on layer destruction so the live
  # coverage layer can be re-added after remove. White-box on the manager's
  # tracking seam; same offscreen harness (GL-free / ROS-free).
  ament_add_gtest(test_sonar_live_cache_manager_respawn
    test/test_sonar_live_cache_manager_respawn.cpp
  )
  target_include_directories(test_sonar_live_cache_manager_respawn PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/src/camp_map
  )
  target_link_libraries(test_sonar_live_cache_manager_respawn
    ${geometry_msgs_TARGETS}
    marine_autonomy::marine_autonomy
    marine_colormap::marine_colormap
    ${marine_interfaces_TARGETS}
    marine_tiled_raster_store::marine_tiled_raster_store
    rclcpp::rclcpp
    tf2_ros::tf2_ros
  )
  target_link_libraries(test_sonar_live_cache_manager_respawn
    camp_map_ros
    Qt${CAMP_QT_MAJOR}::Core
    Qt${CAMP_QT_MAJOR}::Gui
    Qt${CAMP_QT_MAJOR}::Widgets
    Qt${CAMP_QT_MAJOR}::Positioning
    ${GDAL_LIBRARY}
  )

  # [camp#169] Latched catalog buffered across a disabled window; reconcile
  # (and requests) fire on every enable. Same offscreen harness.
  ament_add_gtest(test_sonar_live_catalog_resume
    test/test_sonar_live_catalog_resume.cpp
  )
  target_include_directories(test_sonar_live_catalog_resume PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/src/camp_map
  )
  target_link_libraries(test_sonar_live_catalog_resume
    ${geometry_msgs_TARGETS}
    marine_autonomy::marine_autonomy
    marine_colormap::marine_colormap
    ${marine_interfaces_TARGETS}
    marine_tiled_raster_store::marine_tiled_raster_store
    rclcpp::rclcpp
    tf2_ros::tf2_ros
  )
  target_link_libraries(test_sonar_live_catalog_resume
    camp_map_ros
    Qt${CAMP_QT_MAJOR}::Core
    Qt${CAMP_QT_MAJOR}::Gui
    Qt${CAMP_QT_MAJOR}::Widgets
    Qt${CAMP_QT_MAJOR}::Positioning
    ${GDAL_LIBRARY}
  )

  # [field 2026-08-27] The coverage_catalog subscription QoS must stay VOLATILE to match
  # the operator-side udp_bridge republisher. No ROS graph / Qt / GL needed.
  ament_add_gtest(test_sonar_live_catalog_qos
    test/test_sonar_live_catalog_qos.cpp
  )
  target_include_directories(test_sonar_live_catalog_qos PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/src/camp_map
  )
  target_link_libraries(test_sonar_live_catalog_qos
    ${geometry_msgs_TARGETS}
    marine_autonomy::marine_autonomy
    marine_colormap::marine_colormap
    ${marine_interfaces_TARGETS}
    marine_tiled_raster_store::marine_tiled_raster_store
    rclcpp::rclcpp
    tf2_ros::tf2_ros
  )
  target_link_libraries(test_sonar_live_catalog_qos
    camp_map_ros
    Qt${CAMP_QT_MAJOR}::Core
    Qt${CAMP_QT_MAJOR}::Gui
    Qt${CAMP_QT_MAJOR}::Widgets
    Qt${CAMP_QT_MAJOR}::Positioning
    ${GDAL_LIBRARY}
  )

  # [camp#170] Tile dimension/byte validation before allocation (crash guard).
  # Same offscreen harness.
  ament_add_gtest(test_sonar_live_tile_validation
    test/test_sonar_live_tile_validation.cpp
  )
  target_include_directories(test_sonar_live_tile_validation PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/src/camp_map
  )
  target_link_libraries(test_sonar_live_tile_validation
    ${geometry_msgs_TARGETS}
    marine_autonomy::marine_autonomy
    marine_colormap::marine_colormap
    ${marine_interfaces_TARGETS}
    marine_tiled_raster_store::marine_tiled_raster_store
    rclcpp::rclcpp
    tf2_ros::tf2_ros
  )
  target_link_libraries(test_sonar_live_tile_validation
    camp_map_ros
    Qt${CAMP_QT_MAJOR}::Core
    Qt${CAMP_QT_MAJOR}::Gui
    Qt${CAMP_QT_MAJOR}::Widgets
    Qt${CAMP_QT_MAJOR}::Positioning
    ${GDAL_LIBRARY}
  )
endif()


ament_package(
)
