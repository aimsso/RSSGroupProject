import sys
if sys.prefix == '/usr':
    sys.real_prefix = sys.prefix
    sys.prefix = sys.exec_prefix = '/home/aimee/Assignment3RSS/ros2_ws/src/b31ys_kalman/install/b31ys_kalman'
