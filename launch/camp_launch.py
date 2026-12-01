from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch.substitutions import PathJoinSubstitution
from launch.substitutions import PythonExpression
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
  # Workspace directory only. CAMP is not given a background raster at launch:
  # it draws an OpenStreetMap backdrop of its own, and any charts the operator
  # opens are app state that CAMP persists and restores by itself. Forcing one
  # here also made it stick -- the command-line chart is loaded through
  # openBackground(), which persists it, so it came back on subsequent starts
  # even once the argument was removed.
  #
  # hide_left_panel:=true starts CAMP with its left column (logo, ROS link,
  # platforms, mission and layer trees) snapped shut for this run only. CAMP
  # saves no splitter state, so the next start opens it as the operator last
  # left it. The executable ignores an empty argument, which is what a false
  # value turns into here.
  return LaunchDescription([
    DeclareLaunchArgument(
      'hide_left_panel', default_value='false',
      description='true: start with the left panel collapsed, this run only.'),
    Node(
      package='camp',
      executable='CCOMAutonomousMissionPlanner',
      name='camp',
      arguments=[
        PathJoinSubstitution([
          FindPackageShare('camp'),
          'workspace/'
        ]),
        PythonExpression([
          "'--hide-left-panel' if '", LaunchConfiguration('hide_left_panel'),
          "'.strip().lower() in ('true', '1', 'yes', 'on') else ''"]),
      ],
      emulate_tty=True
    )
  ])
