"""Check the built assets (scripts/build_assets.py) carry what the extension needs.

    ~/isaacsim/python.sh isaaclab/seed_rh8d_isaaclab/scripts/check_assets.py

Per USD: a default prim with one articulation root under it, nothing left
instanced, the fixed base, the hand's physics settings (materials, the
palm/forearm filter, contact reporting on the five pads, palm and forearm colliders
as convex pieces or decomposed) and every phalanx and motor joint. Exits non-zero on a
missing item.
"""
import os
import sys

from isaacsim import SimulationApp

app = SimulationApp({'headless': True})
from pxr import PhysxSchema, Usd, UsdPhysics  # noqa: E402

DATA = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'src', 'seed_rh8d_isaaclab', 'assets',
                    'data')
FINGERS = ('thumb', 'index', 'middle', 'ring', 'little')
ASSETS = {'rh8d_right.usd': 'r_', 'rh8d_left.usd': 'l_', 'franka_rh8d_right.usd': 'r_'}
failures = []


def check(ok, msg):
    print(('  PASS  ' if ok else '  FAIL  ') + msg, flush=True)
    if not ok:
        failures.append(msg)


for name, p in ASSETS.items():
    st = Usd.Stage.Open(os.path.join(DATA, name))
    prims = list(st.Traverse())
    dp = st.GetDefaultPrim()
    roots = [x for x in prims if x.HasAPI(UsdPhysics.ArticulationRootAPI)]
    check(dp.IsValid() and len(roots) == 1 and str(roots[0].GetPath()).startswith(str(dp.GetPath())),
          f'{name}: default prim {dp.GetPath()}, one articulation root under it')
    check(not any(x.IsInstance() for x in prims), f'{name}: nothing instanced')
    # the importer's fix_base joint (from a non-body, the robot root) must be gone
    def is_body(path):
        return st.GetPrimAtPath(path).HasAPI(UsdPhysics.RigidBodyAPI)
    anchored = [x for x in prims if x.IsA(UsdPhysics.FixedJoint)
                and not all(is_body(t) for t in UsdPhysics.Joint(x).GetBody0Rel().GetTargets())]
    check(not anchored, f'{name}: no world anchor baked in - fix_root_link anchors each clone ({[a.GetName() for a in anchored]})')
    names = {x.GetName() for x in prims}
    want = [f'{p}{f}_{s}_joint' for f in FINGERS for s in ('proximal', 'medial', 'distal')]
    want += [p + a for a in ('wrist_rotation_joint', 'wrist_adduction_joint', 'wrist_flexion_joint',
                             'thumb_adduction_joint')]
    check(all(w in names for w in want), f'{name}: all 15 phalanx + 4 direct joints')
    check(sum(1 for x in prims if x.HasAPI(UsdPhysics.MaterialAPI)) >= 2, f'{name}: pad and shell materials')
    filt = {x.GetName(): [t.name for t in UsdPhysics.FilteredPairsAPI(x).GetFilteredPairsRel().GetTargets()]
            for x in prims if x.HasAPI(UsdPhysics.FilteredPairsAPI)}
    check(filt.get(p + 'palm') == [p + 'forearm'], f'{name}: palm/forearm pair filtered ({filt})')
    rep = sorted(x.GetName() for x in prims if x.HasAPI(PhysxSchema.PhysxContactReportAPI))
    check(rep == sorted(f'{p}{f}_fingertip' for f in FINGERS), f'{name}: contact reporting on the pads')
    # every mesh collider by the link (rigid body) it belongs to - the description may split a
    # link's collision into several convex pieces
    def link_of(x):
        while x.IsValid() and not x.HasAPI(UsdPhysics.RigidBodyAPI):
            x = x.GetParent()
        return x.GetName() if x.IsValid() else '?'
    approx = {}
    for x in prims:
        if x.HasAPI(UsdPhysics.MeshCollisionAPI):
            approx.setdefault(link_of(x), set()).add(UsdPhysics.MeshCollisionAPI(x).GetApproximationAttr().Get())
    dec = sorted(n for n, a in approx.items() if 'convexDecomposition' in a)
    other = sorted({a for n, s in approx.items() if n not in dec for a in s})
    # the concave palm and forearm: decomposed when they are one mesh, one hull per piece when the
    # description splits them into convex pieces; every other link one hull
    pieces = {n: sum(1 for x in prims if x.HasAPI(UsdPhysics.MeshCollisionAPI) and link_of(x) == n)
              for n in (p + 'palm', p + 'forearm')}
    concave_ok = all((pieces[n] > 1 and approx.get(n) == {'convexHull'}) or
                     (pieces[n] == 1 and approx.get(n) == {'convexDecomposition'}) for n in pieces)
    rest = sorted({a for n, s in approx.items() if n not in pieces for a in s})
    check(concave_ok and rest == ['convexHull'],
          f'{name}: palm and forearm as convex pieces or decomposed, the rest hulls ({pieces}; decomposed: {dec}; '
          f'others: {rest})')

print('ALL CHECKS PASSED' if not failures else f'{len(failures)} FAILURE(S)', flush=True)
rc = 1 if failures else 0
app.close()     # may end the process itself; the result is printed above
sys.exit(rc)
