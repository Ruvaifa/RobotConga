import sys
from collections import defaultdict
import numpy as np
import matplotlib.pyplot as plt
from mcap.reader import make_reader
from mcap_ros2.decoder import DecoderFactory

path = sys.argv[1]
topics = ["/tb1/conga/pose", "/tb2/conga/pose", "/tb2/conga/reference"]
d = defaultdict(list)
with open(path, "rb") as f:
    r = make_reader(f, decoder_factories=[DecoderFactory()])
    for _, ch, m, msg in r.iter_decoded_messages(topics=topics):
        p = msg.pose.position
        d[ch.topic].append((m.log_time * 1e-9, p.x, p.y))
d = {k: np.array(v) for k, v in d.items()}
t0 = min(v[0, 0] for v in d.values())
for v in d.values():
    v[:, 0] -= t0
l, f, ref = d["/tb1/conga/pose"], d["/tb2/conga/pose"], d["/tb2/conga/reference"]

# straight-line gap between robots, and follower error against the reference
lx, ly = np.interp(f[:, 0], l[:, 0], l[:, 1]), np.interp(f[:, 0], l[:, 0], l[:, 2])
gap = np.hypot(lx - f[:, 1], ly - f[:, 2])
rx, ry = np.interp(f[:, 0], ref[:, 0], ref[:, 1]), np.interp(f[:, 0], ref[:, 0], ref[:, 2])
err = np.hypot(rx - f[:, 1], ry - f[:, 2])
print(f"gap mean {gap.mean():.3f} m, tracking error mean {err.mean():.3f} m, rms {np.sqrt((err**2).mean()):.3f} m")

fig, ax = plt.subplots(1, 3, figsize=(16, 5))
ax[0].plot(l[:, 1], l[:, 2], label="tb1 (leader)")
ax[0].plot(f[:, 1], f[:, 2], label="tb2 (follower)")
ax[0].plot(ref[:, 1], ref[:, 2], "--", label="reference")
ax[0].set_aspect("equal"); ax[0].set_title("Trajectory (m)"); ax[0].legend()
ax[1].plot(f[:, 0], gap); ax[1].axhline(1.0, ls="--"); ax[1].set_title("Gap between robots (m)")
ax[2].plot(f[:, 0], err); ax[2].set_title("Follower tracking error (m)")
for a in ax[1:]: a.set_xlabel("time (s)")
plt.tight_layout(); plt.savefig("results/hardware_trajectory.png", dpi=150); plt.show()