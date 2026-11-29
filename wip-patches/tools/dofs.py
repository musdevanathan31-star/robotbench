"""List the free motions of a model: for each null-space vector, the moving bodies."""
import sys
import numpy as np
from technik.tdl.assemble import load
from technik.solve import mechanism as m

a = load(sys.argv[1])
mech = m.analyze(a)
A, _ = m.constraint_rows(mech)
if mech.idle:
    A = np.concatenate([A, m._idle_rows(mech)])
# hold ground
n = len(mech.bodies)
G = np.zeros((6, 6 * n)); G[:, 6*mech.ground:6*mech.ground+6] = np.eye(6)
A = np.concatenate([A, G])
null = m._nullspace(A)
print("dof", null.shape[1])
for k in range(null.shape[1]):
    v = null[:, k]
    mv = [mech.group_name(g) for g in range(n) if np.linalg.norm(v[6*g:6*g+6]) > 1e-6]
    print(k, mv[:15])
