import sys
if sys.prefix == '/usr':
    sys.real_prefix = sys.prefix
    sys.prefix = sys.exec_prefix = '/home/suneerth/mpc_nav_proj_fixed/install/mpc_nav_proj'
