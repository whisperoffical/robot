import sys
if sys.prefix == '/usr':
    sys.real_prefix = sys.prefix
    sys.prefix = sys.exec_prefix = '/home/smz/桌面/robot/install/wheeltec_robot_keyboard'
