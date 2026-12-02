import sys
if sys.prefix == '/usr':
    sys.real_prefix = sys.prefix
    sys.prefix = sys.exec_prefix = '/home/dars5070/ros2_humble_ws/.simulation_runtimes/cp13_round_trip/install/amir_compliance_control'
