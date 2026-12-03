#include "footprint_manager.h"

#include <QTimer>

#include "footprint/footprint.h"
#include "ros/graph_thread.h"  // camp::ros::isHiddenName (camp_map)

FootprintManager::FootprintManager(QObject* parent):
  camp_ros::ROSObject(parent)
{
  scan_timer_ = new QTimer(this);
  connect(scan_timer_, &QTimer::timeout, this, &FootprintManager::scanForSources);
  scan_timer_->start(1000);
}

void FootprintManager::scanForSources()
{
  if(!node_)
    return;

  auto topics = node_->get_topic_names_and_types();
  for(const auto& topic: topics)
  {
    const auto& name = topic.first;
    // Hidden names (a part starting with `_`, such as Rolling's `<topic>/_buf_cpu`
    // companions) are skipped, as in camp_map's graph discovery.
    if(camp::ros::isHiddenName(name))
      continue;
    // PolygonStamped is a generic type, so we match by name. Nav2 publishes
    // `published_footprint` from BOTH local_costmap and global_costmap (same
    // boat outline) — match only the local one so we don't draw two overlapping
    // footprints. The substring is namespace-prefix agnostic (e.g. /bizzy/...).
    if(name.find("local_costmap/published_footprint") == std::string::npos)
      continue;
    if(footprints_.find(name) != footprints_.end())
      continue;
    for(const auto& type: topic.second)
    {
      if(type == "geometry_msgs/msg/PolygonStamped")
      {
        auto* fp = new Footprint(this, m_anchor);
        fp->setObjectName(name.c_str());
        fp->nodeStarted(node_, transform_buffer_);
        fp->setTopic(name);
        footprints_[name] = fp;
        break;
      }
    }
  }
}

void FootprintManager::updateBackground()
{
  for(auto& entry: footprints_)
    entry.second->updateBackground();
}
