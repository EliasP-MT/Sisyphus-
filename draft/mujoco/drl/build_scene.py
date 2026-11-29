#!/usr/bin/env python3
"""One-time conversion of the complete robot STEP into MuJoCo-ready assets.

What it does
  1. Reads the STEP assembly tree (names + placements) with OpenCascade XCAF.
  2. Splits it into the **arm** (under "REF ElRobot") and the **static robot**
     (LeKiwi base, letter dispenser, upper box...).
  3. Registers the arm: fits the rigid transform between the STEP `base_link`
     (+ first servo) and the official URDF meshes with ICP. This gives the arm
     mount pose in the robot (CAD) frame, so no hand-measured offset is needed.
  4. Writes one visual OBJ per static part, plus convex collision pieces
     (convex hull, or CoACD decomposition for concave parts such as the box).
  5. Writes `manifest.json` (mount pose, floor height, per-link STEP centroids
     used later to recover the joint angles of the CAD pose).

All output coordinates are metres in the CAD frame of the robot
(origin = centre of the LeKiwi base plate top, z up).

Usage:  rl_arm/.venv/bin/python rl_arm/build_scene.py cad/full_robot_box_complete.step
"""
import argparse
import hashlib
import json
import re
import time
from pathlib import Path

import numpy as np
from scipy.spatial import ConvexHull, cKDTree

HERE = Path(__file__).resolve().parent
URDF_ASSETS = next((d for d in [HERE/'.sdk/hardware/elrobot/simulation/assets',
                    HERE.parent/'arm_control/.sdk/hardware/elrobot/simulation/assets'] if d.is_dir()),
                   HERE/'.sdk/hardware/elrobot/simulation/assets')
ARM_ROOT = 'REF ElRobot'
# STEP parts rigidly attached to the arm base (used for registration).
ARM_FIXED = ['base_link', 'ST3215_1_v1_1']


# ----------------------------------------------------------------------------- STEP reading
def read_assembly(path):
    """Return [(path_names, shape_with_placement)] for every leaf part."""
    from OCP.STEPCAFControl import STEPCAFControl_Reader
    from OCP.TCollection import TCollection_ExtendedString
    from OCP.TDataStd import TDataStd_Name
    from OCP.TDF import TDF_Label, TDF_LabelSequence
    from OCP.TDocStd import TDocStd_Document
    from OCP.TopLoc import TopLoc_Location
    from OCP.XCAFDoc import XCAFDoc_DocumentTool

    doc = TDocStd_Document(TCollection_ExtendedString('XmlOcaf'))
    reader = STEPCAFControl_Reader()
    reader.SetNameMode(True)
    if reader.ReadFile(str(path)) != 1:
        raise ValueError(f'Cannot read STEP {path}')
    reader.Transfer(doc)
    tool = XCAFDoc_DocumentTool.ShapeTool_s(doc.Main())

    def name(label):
        attr = TDataStd_Name()
        return attr.Get().ToExtString() if label.FindAttribute(TDataStd_Name.GetID_s(), attr) else ''

    leaves = []

    def walk(label, location, names):
        ref = label
        if tool.IsReference_s(label):
            ref = TDF_Label()
            tool.GetReferredShape_s(label, ref)
            location = location.Multiplied(tool.GetLocation_s(label))
        names = names+[name(ref) or name(label)]
        if tool.IsAssembly_s(ref):
            children = TDF_LabelSequence()
            tool.GetComponents_s(ref, children)
            for i in range(1, children.Length()+1):
                walk(children.Value(i), location, names)
        else:
            leaves.append((names, tool.GetShape_s(ref).Moved(location)))

    roots = TDF_LabelSequence()
    tool.GetFreeShapes(roots)
    for i in range(1, roots.Length()+1):
        walk(roots.Value(i), TopLoc_Location(), [])
    return leaves


def tessellate(shape, deflection_mm):
    """Triangle mesh of a shape, in metres, with outward orientation."""
    from OCP.BRep import BRep_Tool
    from OCP.BRepMesh import BRepMesh_IncrementalMesh
    from OCP.TopAbs import TopAbs_FACE, TopAbs_REVERSED
    from OCP.TopExp import TopExp_Explorer
    from OCP.TopLoc import TopLoc_Location
    from OCP.TopoDS import TopoDS

    BRepMesh_IncrementalMesh(shape, deflection_mm, False, 0.5, False).Perform()
    vertices, faces = [], []
    explorer = TopExp_Explorer(shape, TopAbs_FACE)
    while explorer.More():
        face = TopoDS.Face_s(explorer.Current())
        location = TopLoc_Location()
        mesh = BRep_Tool.Triangulation_s(face, location)
        if mesh is not None:
            start = len(vertices)
            transform = location.Transformation()
            for n in range(1, mesh.NbNodes()+1):
                p = mesh.Node(n).Transformed(transform)
                vertices.append((p.X()/1000, p.Y()/1000, p.Z()/1000))
            reversed_face = face.Orientation() == TopAbs_REVERSED
            for n in range(1, mesh.NbTriangles()+1):
                a, b, c = mesh.Triangle(n).Get()
                faces.append((start+a-1, start+c-1, start+b-1) if reversed_face else (start+a-1, start+b-1, start+c-1))
        explorer.Next()
    return np.asarray(vertices, dtype=float).reshape(-1, 3), np.asarray(faces, dtype=np.int64).reshape(-1, 3)


def volume_centroid(shape):
    from OCP.BRepGProp import BRepGProp
    from OCP.GProp import GProp_GProps
    props = GProp_GProps()
    BRepGProp.VolumeProperties_s(shape, props)
    c = props.CentreOfMass()
    return abs(props.Mass())/1e9, [c.X()/1000, c.Y()/1000, c.Z()/1000]


# ----------------------------------------------------------------------------- mesh helpers
def read_stl(path):
    data = Path(path).read_bytes()
    if data[:5] == b'solid' and b'facet' in data[:400]:
        v = [list(map(float, line.split()[1:4])) for line in data.decode().splitlines() if line.strip().startswith('vertex')]
        tris = np.asarray(v).reshape(-1, 3, 3)
    else:
        n = int.from_bytes(data[80:84], 'little')
        rec = np.frombuffer(data[84:84+50*n], dtype=np.dtype([('n', '<3f4'), ('v', '<9f4'), ('a', '<u2')]))
        tris = rec['v'].reshape(-1, 3, 3).astype(float)
    return tris/1000  # URDF meshes are in mm


def sample_surface(tris, count, rng):
    area = 0.5*np.linalg.norm(np.cross(tris[:, 1]-tris[:, 0], tris[:, 2]-tris[:, 0]), axis=1)
    idx = rng.choice(len(tris), count, p=area/area.sum())
    u, v = rng.random((2, count))
    flip = u+v > 1
    u[flip], v[flip] = 1-u[flip], 1-v[flip]
    t = tris[idx]
    return t[:, 0]+u[:, None]*(t[:, 1]-t[:, 0])+v[:, None]*(t[:, 2]-t[:, 0])


def rigid_fit(a, b):
    """R, t minimising |R a + t - b| (Kabsch)."""
    ca, cb = a.mean(0), b.mean(0)
    u, _, vt = np.linalg.svd((a-ca).T @ (b-cb))
    d = np.sign(np.linalg.det(vt.T @ u.T))
    r = vt.T @ np.diag([1, 1, d]) @ u.T
    return r, cb-r @ ca


def icp(source, target, iterations=60):
    """Rigid ICP from source points (URDF) onto target points (STEP)."""
    tree = cKDTree(target)
    r, t = np.eye(3), target.mean(0)-source.mean(0)
    for _ in range(iterations):
        moved = source @ r.T+t
        dist, idx = tree.query(moved)
        keep = dist < np.percentile(dist, 90)
        r, t = rigid_fit(source[keep], target[idx[keep]])
    dist, _ = tree.query(source @ r.T+t)
    return r, t, float(np.sqrt(np.mean(dist**2)))


def write_obj(path, vertices, faces):
    with open(path, 'w') as f:
        f.write('# metres, robot CAD frame\n')
        f.writelines(f'v {x:.6f} {y:.6f} {z:.6f}\n' for x, y, z in vertices)
        f.writelines(f'f {a+1} {b+1} {c+1}\n' for a, b, c in faces)


def slug(text):
    return re.sub(r'[^A-Za-z0-9]+', '_', text).strip('_')[:60]


def collision_pieces(vertices, faces, volume, threshold):
    """Convex hull if the part is nearly convex, CoACD pieces otherwise."""
    hull = ConvexHull(vertices)
    if volume <= 0 or volume/hull.volume > 0.75:
        return [(vertices[hull.vertices], None)], 'hull'
    import coacd
    coacd.set_log_level('error')
    parts = coacd.run_coacd(coacd.Mesh(vertices, faces), threshold=threshold, max_convex_hull=24)
    return [(np.asarray(v), None) for v, _ in parts], f'coacd({len(parts)})'


# ----------------------------------------------------------------------------- main
def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument('step', type=Path)
    p.add_argument('--output', type=Path, default=HERE/'assets/robot')
    p.add_argument('--deflection-mm', type=float, default=0.6)
    p.add_argument('--coacd-threshold', type=float, default=0.06)
    p.add_argument('--min-collision-volume-cm3', type=float, default=1.0)
    a = p.parse_args()
    if not URDF_ASSETS.is_dir():
        raise SystemExit('URDF assets missing: run rl_arm/setup.sh first')

    t0 = time.time()
    leaves = read_assembly(a.step)
    print(f'{len(leaves)} parts read in {time.time()-t0:.0f} s')
    out = a.output
    (out/'visual').mkdir(parents=True, exist_ok=True)
    (out/'collision').mkdir(parents=True, exist_ok=True)
    for old in list((out/'visual').glob('*.obj'))+list((out/'collision').glob('*.obj')):
        old.unlink()

    rng = np.random.default_rng(0)
    arm_parts, static_parts, all_z = {}, [], []
    for names, shape in leaves:
        vertices, faces = tessellate(shape, a.deflection_mm)
        if len(faces) == 0:
            print('  skip (no geometry):', ' / '.join(names))
            continue
        volume, centroid = volume_centroid(shape)
        all_z.append(vertices[:, 2].min())
        if any(n.startswith(ARM_ROOT) for n in names):
            arm_parts[names[-1]] = dict(vertices=vertices, faces=faces, centroid=centroid, volume=volume)
            continue
        static_parts.append(dict(names=names, vertices=vertices, faces=faces, volume=volume, centroid=centroid))

    # --- arm registration (URDF mesh frame -> robot CAD frame)
    src = np.vstack([sample_surface(read_stl(URDF_ASSETS/f'{n}.stl'), 6000, rng) for n in ARM_FIXED])
    dst = np.vstack([sample_surface(arm_parts[n]['vertices'][arm_parts[n]['faces']], 6000, rng) for n in ARM_FIXED])
    rot, trans, rms = icp(src, dst)
    from scipy.spatial.transform import Rotation
    yaw_pitch_roll = Rotation.from_matrix(rot).as_euler('zyx', degrees=True)
    print(f'arm mount: xyz={np.round(trans*1000, 1)} mm, zyx={np.round(yaw_pitch_roll, 2)} deg, ICP rms={rms*1000:.2f} mm')
    if rms > 0.002:
        print('  WARNING: arm base registration rms > 2 mm, check the STEP base_link')

    # --- static parts: visuals + collision pieces
    manifest_parts = []
    for i, part in enumerate(static_parts):
        stem = f'{i:03d}_{slug(part["names"][-1])}'
        write_obj(out/'visual'/f'{stem}.obj', part['vertices'], part['faces'])
        entry = dict(name=' / '.join(part['names'][1:]), visual=f'visual/{stem}.obj', volume_cm3=round(part['volume']*1e6, 2),
                     collision=[])
        if part['volume']*1e6 >= a.min_collision_volume_cm3:
            pieces, method = collision_pieces(part['vertices'], part['faces'], part['volume'], a.coacd_threshold)
            for k, (v, _) in enumerate(pieces):
                hull = ConvexHull(v)
                name = f'collision/{stem}_{k:02d}.obj'
                write_obj(out/name, v, hull.simplices)
                entry['collision'].append(name)
            entry['collision_method'] = method
        manifest_parts.append(entry)
        print(f'  {stem:50s} {entry["volume_cm3"]:9.1f} cm3  {entry.get("collision_method", "visual only")}')

    manifest = dict(
        source=a.step.name,
        source_sha256=hashlib.sha256(a.step.read_bytes()).hexdigest(),
        frame='robot CAD frame, metres, z up',
        floor_z_m=float(min(all_z)),
        arm_mount=dict(xyz_m=trans.tolist(), rotation_matrix=rot.tolist(), icp_rms_m=rms),
        arm_link_centroids_m={k: v['centroid'] for k, v in arm_parts.items()},
        static_parts=manifest_parts)
    (out/'manifest.json').write_text(json.dumps(manifest, indent=1)+'\n')
    print(f'done in {time.time()-t0:.0f} s -> {out}')


if __name__ == '__main__':
    main()
