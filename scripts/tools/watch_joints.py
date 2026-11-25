"""Loopback check: sample rt/lowstate for N seconds and print min/max of selected joints (default: ankles 4,5,10,11) plus pelvis height proxy via imu rpy.
Run in `g1_shell.sh sim --py`. Used to verify robot motion without looking at the GUI."""
import sys, time
from unitree_sdk2py.core.channel import ChannelSubscriber, ChannelFactoryInitialize
from unitree_sdk2py.idl.unitree_hg.msg.dds_ import LowState_
ChannelFactoryInitialize(0, "lo")
sub = ChannelSubscriber("rt/lowstate", LowState_); sub.Init()
dur = float(sys.argv[1]) if len(sys.argv) > 1 else 6
idx = [int(x) for x in sys.argv[2].split(",")] if len(sys.argv) > 2 else [4, 5, 10, 11]
lo = {i: 9e9 for i in idx}; hi = {i: -9e9 for i in idx}; n = 0; t0 = time.time()
while time.time() - t0 < dur:
    m = sub.Read(1)
    if m is None: continue
    n += 1
    for i in idx:
        q = m.motor_state[i].q; lo[i] = min(lo[i], q); hi[i] = max(hi[i], q)
print("samples", n)
for i in idx: print("joint %d q range [%.3f, %.3f] rad (span %.3f)" % (i, lo[i], hi[i], hi[i] - lo[i]))
