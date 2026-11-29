"""MuJoCo model of the complete robot for arm-motion learning.

- Arm: official ElRobot URDF (7 joints + gripper), placed on the robot with the
  mount pose recovered from the complete STEP by `build_scene.py`.
- Static robot: LeKiwi base, letter dispenser and upper box from the STEP
  (visual meshes + convex collision pieces). The base is fixed to the world:
  this model is for arm motion with the base standing still.
- Position actuators on the 7 arm joints (ST3215-like: position servo,
  torque limited to the URDF effort 2.94 N·m). Gripper held by its own actuator,
  jaws coupled to the gear like the URDF mimic joints.
"""
import json
import tempfile
import xml.etree.ElementTree as ET
from pathlib import Path

import mujoco
import numpy as np
from scipy.spatial.transform import Rotation

HERE = Path(__file__).resolve().parent
URDF = HERE/'.sdk/hardware/elrobot/simulation/elrobot_follower.urdf'
ASSETS = HERE/'assets/robot'
ARM_JOINTS = [f'rev_motor_{i:02d}' for i in range(1, 8)]
GRIPPER_JOINT = 'rev_motor_08'
TCP_LINK = 'Gripper_Base_v1_1'

DEFAULTS = dict(
    timestep=0.002,
    kp=50.0,                # N·m/rad: ST3215 reaches its 2.94 N·m stall torque at ~3° error (estimate, to identify)
    damping=0.6,            # N·m·s/rad joint damping
    armature=0.01,          # kg·m², reflected rotor inertia (nominal)
    effort=2.94,            # N·m, URDF limit
    tcp_offset=(0.0, 0.10, 0.0),  # m in Gripper_Base frame (centre between the jaws)
    gripper_closed=0.0,
)


def _arm_spec():
    if not URDF.is_file():
        raise SystemExit('URDF missing: run rl_arm/setup.sh')
    root = ET.parse(URDF).getroot()
    ext = ET.SubElement(root, 'mujoco')
    ET.SubElement(ext, 'compiler', meshdir=str(URDF.parent/'assets'), discardvisual='false',
                  fusestatic='false', balanceinertia='true')
    for mesh in root.iter('mesh'):
        mesh.set('filename', Path(mesh.get('filename')).name)
    with tempfile.TemporaryDirectory() as tmp:
        path = Path(tmp)/'elrobot.urdf'
        ET.ElementTree(root).write(path)
        spec = mujoco.MjSpec.from_file(str(path))
    for body in spec.bodies:  # URDF gives the gripper gear zero inertia: use a small solid-sphere value
        if body.name != 'world' and not np.all(np.nan_to_num(body.fullinertia[:3]) > 0) and not np.all(body.inertia > 0):
            body.fullinertia = [np.nan]+[0]*5
            body.inertia = [1e-8]*3
    return spec


def manifest():
    path = ASSETS/'manifest.json'
    if not path.is_file():
        raise SystemExit('Robot assets missing: run rl_arm/build_scene.py on the STEP first')
    return json.loads(path.read_text())


def build_spec(params=None):
    p = {**DEFAULTS, **(params or {})}
    info = manifest()
    spec = mujoco.MjSpec()
    spec.modelname = 'postal_robot_arm'
    spec.option.timestep = p['timestep']
    spec.option.integrator = mujoco.mjtIntegrator.mjINT_IMPLICITFAST
    spec.compiler.degree = False
    spec.compiler.boundmass, spec.compiler.boundinertia = 1e-3, 1e-8  # URDF gear link has zero inertia
    spec.visual.global_.offwidth, spec.visual.global_.offheight = 1280, 960

    world = spec.worldbody
    tex = spec.add_texture(name='grid', type=mujoco.mjtTexture.mjTEXTURE_2D, builtin=mujoco.mjtBuiltin.mjBUILTIN_CHECKER,
                           rgb1=[.82, .84, .86], rgb2=[.72, .74, .77], width=256, height=256)
    spec.add_material(name='floor', textures=['', 'grid'], texrepeat=[8, 8])
    world.add_geom(name='floor', type=mujoco.mjtGeom.mjGEOM_PLANE, size=[2, 2, .05],
                   pos=[0, 0, info['floor_z_m']], material='floor', contype=0, conaffinity=1)
    world.add_light(pos=[0.3, -0.6, 1.2], dir=[-0.2, 0.5, -1], diffuse=[.8, .8, .8])
    world.add_light(pos=[-0.5, 0.5, 1.0], dir=[0.4, -0.4, -1], diffuse=[.4, .4, .4])

    # --- robot body: fixed to the world, or (mobile_base) on planar x / y / yaw joints like the holonomic Kiwi
    chassis = world.add_body(name='chassis')
    mobile = bool(p.get('mobile_base'))
    if mobile:
        chassis.mass, chassis.inertia, chassis.ipos = 3.0, [0.03, 0.03, 0.05], [0, 0, -0.04]
        for name, kind, axis in [('base_x', mujoco.mjtJoint.mjJNT_SLIDE, [1, 0, 0]),
                                 ('base_y', mujoco.mjtJoint.mjJNT_SLIDE, [0, 1, 0]),
                                 ('base_yaw', mujoco.mjtJoint.mjJNT_HINGE, [0, 0, 1])]:
            chassis.add_joint(name=name, type=kind, axis=axis, damping=0.0)
    for i, part in enumerate(info['static_parts']):
        vis = f'vis_{i:03d}'
        spec.add_mesh(name=vis, file=str(ASSETS/part['visual']))
        rgba = [.35, .55, .85, 1] if 'box' in part['name'].lower() or 'DISPENSER' in part['name'] else [.25, .25, .28, 1]
        chassis.add_geom(name=vis, type=mujoco.mjtGeom.mjGEOM_MESH, meshname=vis, rgba=rgba,
                         contype=0, conaffinity=0, group=1, density=0)
        for k, col in enumerate(part['collision']):
            name = f'col_{i:03d}_{k:02d}'
            spec.add_mesh(name=name, file=str(ASSETS/col))
            chassis.add_geom(name=name, type=mujoco.mjtGeom.mjGEOM_MESH, meshname=name, rgba=[1, .5, 0, .3],
                             contype=2 if mobile else 0, conaffinity=1, group=3, density=0)

    # --- arm, attached at the registered mount pose
    mount = info['arm_mount']
    quat = Rotation.from_matrix(np.asarray(mount['rotation_matrix'])).as_quat()[[3, 0, 1, 2]]
    frame = chassis.add_frame(name='arm_mount', pos=mount['xyz_m'], quat=quat)
    arm = _arm_spec()
    frame.attach_body(arm.worldbody.first_body(), '', '')

    for geom in spec.geoms:
        if geom.name.startswith(('vis_', 'col_')) or geom.name == 'floor':
            continue
        geom.contype, geom.conaffinity = 1, 1   # arm: self-collision + static parts
        geom.group = 2
        geom.rgba = [.92, .92, .92, 1]
    for name in ARM_JOINTS+[GRIPPER_JOINT]:
        joint = spec.joint(name)
        joint.damping, joint.armature = p['damping'], p['armature']
        act = spec.add_actuator(name=name, target=name, trntype=mujoco.mjtTrn.mjTRN_JOINT)
        act.set_to_position(kp=p['kp'])
        act.ctrlrange = joint.range
        act.forcerange = [-p['effort'], p['effort']]
    if mobile:  # wheel-level control is abstracted as velocity servos on the planar joints
        for name, kv, limit, force in [('base_x', 60, .15, 40), ('base_y', 60, .15, 40), ('base_yaw', 6, .6, 6)]:
            act = spec.add_actuator(name=name, target=name, trntype=mujoco.mjtTrn.mjTRN_JOINT)
            act.set_to_velocity(kv=kv)
            act.ctrlrange, act.forcerange = [-limit, limit], [-force, force]
    # URDF mimic: jaw slides = ±0.0115 m/rad × gripper gear angle
    for jaw, k in [('rev_motor_08_1', -0.0115), ('rev_motor_08_2', 0.0115)]:
        spec.add_equality(type=mujoco.mjtEq.mjEQ_JOINT, name1=jaw, name2=GRIPPER_JOINT, data=[0, k, 0, 0, 0] + [0]*6)
        spec.joint(jaw).armature = 0.001

    _add_contact_exclusions(spec)
    if mobile:  # the arm base sits on the plate: once the chassis moves, these pairs are no longer world-static
        for b in ('base_link', 'ST3215_1_v1_1', 'Joint_01_1'):
            spec.add_exclude(bodyname1='chassis', bodyname2=b)
    spec.body(TCP_LINK).add_site(name='tcp', pos=list(p['tcp_offset']), size=[.006, 0, 0], rgba=[1, 0, 0, 1], group=2)
    world.add_site(name='goal', pos=[0, .25, .2], size=[.012, 0, 0], rgba=[0, .8, .2, .6], group=0)
    world.add_camera(name='overview', pos=[0.55, -0.45, 0.45], xyaxes=[0.63, 0.77, 0, -0.3, 0.25, 0.92])
    _add_task_objects(spec, p)
    return spec


GRIPPER_BODIES = ['Gripper_Base_v1_1', 'ST3215_8_v1_1', 'Gripper_Gear_v1_1', 'Gripper_Jaw_01_v1_1', 'Gripper_Jaw_02_v1_1']


def _add_task_objects(spec, p):
    """Optional letter (in the dispenser or held), mailbox and Kiwi camera, for the postal skills."""
    from . import tasks
    world = spec.worldbody
    half = [tasks.LETTER['length']/2, tasks.LETTER['width']/2, tasks.LETTER['thickness']/2]
    # Letter frame: x = long side, y = width (text up), z = normal of the name face.
    letter = p.get('letter')
    if letter == 'dispenser':
        body = world.add_body(name='letter')
        body.add_geom(name='letter_geom', type=mujoco.mjtGeom.mjGEOM_BOX, size=half, rgba=[.97, .95, .85, 1],
                      contype=0, conaffinity=1, group=0)
        for g in ['Gripper_Jaw_01_v1_1', 'Gripper_Jaw_02_v1_1']:   # the jaws close on it
            spec.add_exclude(bodyname1='letter', bodyname2=g)
    elif letter == 'held':
        body = spec.body(TCP_LINK).add_body(name='letter')   # pose set by the env (grasp transform)
        body.add_geom(name='letter_geom', type=mujoco.mjtGeom.mjGEOM_BOX, size=half, rgba=[.97, .95, .85, 1],
                      contype=1, conaffinity=1, group=0, density=80)
        for g in GRIPPER_BODIES:
            spec.add_exclude(bodyname1='letter', bodyname2=g)
    if letter:
        body.add_site(name='letter_center', size=[.004, 0, 0], rgba=[0, 0, 1, 1], group=2)
        body.add_geom(name='letter_name', type=mujoco.mjtGeom.mjGEOM_BOX, size=[half[0]*.6, half[1]*.25, 1e-4],
                      pos=[0, 0, half[2]+1e-4], rgba=[.1, .1, .5, 1], contype=0, conaffinity=0, group=0)
    if p.get('mailbox'):
        m = tasks.MAILBOX
        w, h, d, t = m['slot_width'], m['slot_height'], m['depth'], 0.01
        box = world.add_body(name='mailbox')   # origin = slot centre, +y = inward normal; pose set by the env
        parts = {  # name: (centre, half sizes) in the mailbox frame
            'front_top': ([0, t/2, h/2+.04], [w/2+.06, t/2, .04]),
            'front_bottom': ([0, t/2, -h/2-.10], [w/2+.06, t/2, .10]),
            'front_left': ([-w/2-.03, t/2, 0], [.03, t/2, h/2]),
            'front_right': ([w/2+.03, t/2, 0], [.03, t/2, h/2]),
            'back': ([0, d+t/2, -.06], [w/2+.06, t/2, .14]),
            'left': ([-w/2-.06+t/2, d/2, -.06], [t/2, d/2, .14]),
            'right': ([w/2+.06-t/2, d/2, -.06], [t/2, d/2, .14]),
            'top': ([0, d/2, .08-t/2], [w/2+.06, d/2, t/2]),
            'bottom': ([0, d/2, -.2+t/2], [w/2+.06, d/2, t/2]),
        }
        for name, (pos, size) in parts.items():
            box.add_geom(name=f'mb_{name}', type=mujoco.mjtGeom.mjGEOM_BOX, pos=pos, size=size,
                         rgba=[.75, .2, .15, .55 if name in ('top', 'left') else 1], contype=0, conaffinity=3, group=0)
        box.add_site(name='slot', size=[.005, 0, 0], rgba=[1, 1, 0, 1], group=0)
    c, f, u = tasks.camera_axes()
    robot = spec.body('chassis')   # the Kiwi camera moves with the base
    robot.add_camera(name='kiwi', pos=c.tolist(), xyaxes=np.r_[np.cross(f, u), u].tolist(),
                     fovy=float(np.degrees(2*np.arctan(tasks.CAMERA['height']/2/tasks.CAMERA['fy']))))
    robot.add_site(name='kiwi_camera', pos=c.tolist(), size=[.008, 0, 0], rgba=[0, 0, 0, 1], group=0)


def build_model(params=None):
    return build_spec(params).compile()


def _add_contact_exclusions(spec):
    """Links that touch by design: each link with its parent and grandparent, and the gripper mechanism."""
    parent = {j.find('child').get('link'): j.find('parent').get('link') for j in ET.parse(URDF).getroot().iter('joint')}
    pairs = set()
    for child, par in parent.items():
        pairs.add(frozenset((child, par)))
        if par in parent:
            pairs.add(frozenset((child, parent[par])))
    pairs |= {frozenset((a, b)) for a in GRIPPER_BODIES for b in GRIPPER_BODIES if a != b}
    for a, b in sorted(tuple(sorted(x)) for x in pairs):
        spec.add_exclude(bodyname1=a, bodyname2=b)


def arm_ids(model):
    qadr = np.array([model.jnt_qposadr[model.joint(n).id] for n in ARM_JOINTS])
    dadr = np.array([model.jnt_dofadr[model.joint(n).id] for n in ARM_JOINTS])
    act = np.array([model.actuator(n).id for n in ARM_JOINTS])
    limits = np.array([model.jnt_range[model.joint(n).id] for n in ARM_JOINTS])
    return qadr, dadr, act, limits
