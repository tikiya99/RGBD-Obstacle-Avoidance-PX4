#!/usr/bin/env python3
"""One-shot: set PX4 params over MAVLink after SITL boot.

The simulated baro in this environment gives the EKF ~2 m of altitude bias and
metre-level drift, which poisons the obstacle map frame. Reference height to
GPS instead (clean in SITL). Params persist in the SITL's parameters.bson.

Usage: python3 scripts/set_sitl_params.py   (SITL must be running)
"""
import sys
import time

from pymavlink import mavutil

PARAMS = {
    'EKF2_HGT_REF': 1,       # height reference: GPS (baro sim is drifty here)
    'EKF2_BARO_CTRL': 0,     # stop fusing the drifty baro entirely
}

m = mavutil.mavlink_connection('udpin:127.0.0.1:14550')
print('waiting for heartbeat...')
m.wait_heartbeat(timeout=30)
print(f'connected: sys {m.target_system}')

for name, val in PARAMS.items():
    m.mav.param_set_send(m.target_system, m.target_component,
                         name.encode(), float(val),
                         mavutil.mavlink.MAV_PARAM_TYPE_INT32)
    ack = m.recv_match(type='PARAM_VALUE', blocking=True, timeout=5)
    print(f'{name} = {val} -> ack: {ack.param_value if ack else "TIMEOUT"}')

print('done — restart SITL (or reboot FCU) for EKF params to take effect')
