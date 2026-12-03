#ifndef CAMP_RQT_HELM_MANAGER_H
#define CAMP_RQT_HELM_MANAGER_H

// Rolling's rqt_gui_cpp has only plugin.hpp, Jazzy's only plugin.h.
#if __has_include(<rqt_gui_cpp/plugin.hpp>)
#include <rqt_gui_cpp/plugin.hpp>
#else
#include <rqt_gui_cpp/plugin.h>
#endif
#include <QWidget>

namespace Ui
{
class HelmManagerPlugin;
}


namespace camp {

class HelmManagerPlugin: public rqt_gui_cpp::Plugin
{
    Q_OBJECT
public:
  HelmManagerPlugin();

  virtual void initPlugin(qt_gui_cpp::PluginContext& context);
  virtual void shutdownPlugin();
  virtual void saveSettings(qt_gui_cpp::Settings& plugin_settings, qt_gui_cpp::Settings& instance_settings) const;
  virtual void restoreSettings(const qt_gui_cpp::Settings& plugin_settings, const qt_gui_cpp::Settings& instance_settings);


private:
  void on_robotNamespaceLineEdit_editingFinished();

  Ui::HelmManagerPlugin* m_ui;
  QWidget* m_widget;

};

} // namespace camp

#endif
