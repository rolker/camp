#include "crash_log_path.h"

#include <unistd.h>

#include <exception>
#include <string>

// Rolling replaced rclcpp::get_logging_directory() (rclcpp/logger.hpp) with
// rclcpp::get_log_directory() in its own header; Jazzy has only the former.
#if __has_include("rclcpp/log_directory.hpp")
#include "rclcpp/log_directory.hpp"
#else
#include "rclcpp/logger.hpp"
#endif

namespace camp_crash
{

std::string crash_log_path()
{
  std::string dir;
  try
  {
    // Throws rclcpp::exceptions::RCLError if the directory cannot be
    // resolved. Caught here so a bad log dir degrades to stderr-only rather
    // than terminating CAMP before it has a window — a diagnostics feature
    // must not become a startup failure on the hosts it serves.
#if __has_include("rclcpp/log_directory.hpp")
    dir = rclcpp::get_log_directory().string();
#else
    dir = rclcpp::get_logging_directory().string();
#endif
  }
  catch (const std::exception&)
  {
    return std::string();
  }

  if (dir.empty())
    return std::string();

  return dir + "/camp_crash_" + std::to_string(::getpid()) + ".log";
}

} // namespace camp_crash
