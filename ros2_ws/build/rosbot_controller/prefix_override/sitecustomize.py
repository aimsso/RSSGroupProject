import sys
if sys.prefix == '/usr':
    sys.real_prefix = sys.prefix
    sys.prefix = sys.exec_prefix = '/home/aimee/RSSGroupProject/ros2_ws/install/rosbot_controller'
