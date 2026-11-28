import sys
if sys.prefix == '/usr':
    sys.real_prefix = sys.prefix
    sys.prefix = sys.exec_prefix = '/home/aimee/RSSGroupProject/ros2_ws/install/b31ys_path_planning'
