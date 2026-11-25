"""Loopback test: print rt/lowstate samples seen by the Python SDK (tick + imu rpy). Run in `g1_shell.sh sim --py`."""
import sys, time
from unitree_sdk2py.core.channel import ChannelSubscriber, ChannelFactoryInitialize
from unitree_sdk2py.idl.unitree_hg.msg.dds_ import LowState_

ChannelFactoryInitialize(0, "lo")
sub = ChannelSubscriber("rt/lowstate", LowState_); sub.Init()
dur = float(sys.argv[1]) if len(sys.argv) > 1 else 10
t0 = time.time(); n = 0
while time.time() - t0 < dur:
    m = sub.Read(1)
    if m is not None:
        n += 1
        if n <= 3: print("SDK saw rt/lowstate: tick=%d rpy=%s" % (m.tick, list(m.imu_state.rpy)), flush=True)
print("received", n, flush=True)
