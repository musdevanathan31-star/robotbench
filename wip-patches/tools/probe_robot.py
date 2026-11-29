"""Load the ADB robot and pickle every placed part's id, part name and matrix, then print key connectors in studs."""
import pickle, sys, time
import numpy as np
from technik.tdl.assemble import load

t = time.time()
a = load(sys.argv[1])
print("load s", round(time.time() - t, 1), "ok", a.ok)
for d in a.diagnostics:
    if d.severity == "error":
        print("ERR", d)
data = {i.id: (i.part.name, i.matrix) for i in a.placed()}
pickle.dump(data, open(sys.argv[2], "wb"))
xs = np.array([m[:3, 3] for _, m in data.values()])
print("bbox studs min", (xs.min(0) / 20).round(1), "max", (xs.max(0) / 20).round(1))

def world(pid, cname):
    inst = a.instances[pid]
    c = inst.part.connector(cname)
    M = inst.matrix
    return (M[:3, :3] @ c.center + M[:3, 3]) / 20, M[:3, :3] @ c.axis

for pid, cname in [
    ("front/motor_gear", "center"), ("front/motor", "output"), ("rear/motor", "output"),
    ("front_frame_pin_1", "c"), ("front_frame_pin_2", "c"), ("front_frame_pin_1", "b"),
    ("front/front_beam", "hole[1]"), ("front/front_beam", "hole[15]"),
    ("front/frame", "hole[1]"), ("front/frame", "hole[38]"),
    ("hub", "top[1]"),
]:
    try:
        p, ax = world(pid, cname)
        print(f"{pid}.{cname}: pos {p.round(2)} axis {ax.round(2)}")
    except Exception as e:
        print(pid, cname, "ERR", e)
for pid in a.instances:
    if pid.startswith("rear/") and ("gear" in pid or "motor" in pid):
        print("rear part", pid, a.instances[pid].part.name)
