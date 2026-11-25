"""Loopback test stimulus: publish a G1 (unitree_hg) LowState_ with valid CRC on DDS topic rt/lowstate at 50 Hz.
Run in `g1_shell.sh sim --py`. Never run against the real interface."""
import sys, time
from unitree_sdk2py.core.channel import ChannelPublisher, ChannelFactoryInitialize
from unitree_sdk2py.idl.default import unitree_hg_msg_dds__LowState_
from unitree_sdk2py.idl.unitree_hg.msg.dds_ import LowState_
from unitree_sdk2py.utils.crc import CRC

ChannelFactoryInitialize(0, "lo")
pub = ChannelPublisher("rt/lowstate", LowState_); pub.Init()
crc = CRC(); msg = unitree_hg_msg_dds__LowState_(); msg.imu_state.rpy = [0.1, 0.2, 0.3]
dur = float(sys.argv[1]) if len(sys.argv) > 1 else 15
t0 = time.time()
while time.time() - t0 < dur:
    msg.tick += 1; msg.crc = crc.Crc(msg); pub.Write(msg, 0.5); time.sleep(0.02)
