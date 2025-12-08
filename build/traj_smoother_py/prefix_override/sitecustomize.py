import sys
if sys.prefix == '/usr':
    sys.real_prefix = sys.prefix
    sys.prefix = sys.exec_prefix = '/home/zwh/work/7.gitlab/v1.1/robot_base_v1.1/install/traj_smoother_py'
