"""Geometry of the three postal skills, in the robot (CAD) frame, metres.

  grasp    take the letter by the part sticking out of the dispenser's front gate
  present  hold the letter in front of the Kiwi camera, name face towards it, text upright
  insert   push the letter long edge first (across its width) through the mailbox slot

Goals are expressed **on the letter**, not on the gripper, so the policy can hold
the letter in any feasible way. Letter frame (columns): x = long side (text
direction), y = width (text "up"), z = normal of the name face.

Gripper conventions (checked on the model): the jaws close along x of
`Gripper_Base_v1_1`, the fingers point along its y. The `tcp` site of the task
models is the grip point, 2 cm inside the fingertips.

Values marked MEASURE are estimates to replace with measurements on the robot.
"""
import numpy as np

LETTER = dict(length=0.12, width=0.09, thickness=0.002)   # MEASURE (must fit the 13 cm gate)
GRIP_OFFSET = (0.0, 0.09, 0.0)   # grip point 1 cm inside the fingertips; the palm hull is 1.2 cm further back

DISPENSER = dict(
    gate=(-0.126, 0.127, 0.0625),  # centre of the exit slot in the front gate (STEP: gate x -0.192..-0.060)
    out=0.08,                      # how much of the letter width sticks out of the gate, m (MEASURE)
    jitter=0.008,
    # Assumption: name face up, top of the text towards the exit (+y). MEASURE.
)

CAMERA = dict(  # Kiwi base camera: front of the base, 2 cm below the arm base (~7.5 cm above the floor)
    position=(0.0, 0.11, -0.02),  # MEASURE x/y; floor is at z = -0.093
    pitch_down_deg=0.0,           # MEASURE
    fx=857.7, fy=864.3, cx=372.3, cy=217.4, width=640, height=480,  # rover/config/camera-intrinsics.json
    distance=(0.22, 0.36),        # letter centre distance; the env also checks the actual letter is fully in the image
    max_face_deg=40.0,            # name face may be turned this much away from the camera.
                                  # Reachability (2026-11-15): from this low camera the best reachable is ~30-37 deg
    margin_px=10,
)

MAILBOX = dict(  # slot/box sizes from digital_twin/config.json (MEASURE)
    # Reachability study (2026-11-15), base fixed: a slot straight ahead is almost never reachable;
    # the best spot is beside the robot (+x side), ~24 cm from the arm base, 36 cm above the floor.
    # The insert skill can now move the base (x, y, yaw), so the box is placed where navigation
    # leaves it: in front of the robot, roughly parked, and the policy repositions the robot.
    slot=(0.0, 0.52, 0.267),      # robot stopped ~35 cm before the box: it has to drive closer
    yaw_deg=0.0,                  # slot inward normal = +y (robot facing the box)
    slot_width=0.20, slot_height=0.06, depth=0.18,
    jitter_xy=0.06, jitter_z=0.02, jitter_yaw_deg=20.0,
    insert_depth=0.015,           # letter centre past the slot plane = more than half inside (6 of 9 cm), then release
    max_tilt_deg=20.0,            # letter may be tilted from flat
    max_yaw_deg=35.0,             # width axis may be oblique to the slot normal (12 cm letter, 20 cm slot)
    pre_insert=0.065,             # waypoint: letter centre this far in front of the slot plane
)


def frame(x, y):
    """Rotation with columns x, y, x×y (y orthonormalised against x)."""
    x = np.asarray(x, float)/np.linalg.norm(x)
    y = np.asarray(y, float)-np.dot(y, x)*x
    y /= np.linalg.norm(y)
    return np.column_stack([x, y, np.cross(x, y)])


def camera_axes():
    p = np.deg2rad(CAMERA['pitch_down_deg'])
    forward = np.array([0, np.cos(p), -np.sin(p)])
    up = np.array([0, np.sin(p), np.cos(p)])
    return np.asarray(CAMERA['position'], float), forward, up


def project(points):
    """Pixel coordinates (u right, v down) and depth of world points in the Kiwi camera."""
    c, f, u = camera_axes()
    right = np.cross(f, u)
    rel = np.atleast_2d(points)-c
    z = rel @ f
    return np.column_stack([CAMERA['cx']+CAMERA['fx']*(rel @ right)/z, CAMERA['cy']-CAMERA['fy']*(rel @ u)/z]), z


def letter_corners(center, mat):
    hl, hw = LETTER['length']/2, LETTER['width']/2
    return np.array([center+sx*hl*mat[:, 0]+sy*hw*mat[:, 1] for sx in (-1, 1) for sy in (-1, 1)])


def in_view(center, mat):
    px, z = project(letter_corners(center, mat))
    m = CAMERA['margin_px']
    return bool(np.all(z > 0.05) and np.all((px[:, 0] > m) & (px[:, 0] < CAMERA['width']-m)
                                             & (px[:, 1] > m) & (px[:, 1] < CAMERA['height']-m)))


# ----------------------------------------------------------------------------- tasks
def dispenser_letter(rng):
    """Pose of the letter waiting in the dispenser."""
    gx, gy, gz = DISPENSER['gate']
    j = rng.uniform(-1, 1, 2)*DISPENSER['jitter']
    center = np.array([gx+j[0], gy+DISPENSER['out']-LETTER['width']/2+j[1], gz])
    return center, np.eye(3)


def grasp_region(center, mat):
    """Boxes (letter frame) where the grip point may be: bands 5-10 mm inside the edges that stick out
    of the gate (outer long edge, and both short ends). The palm stops the letter ~1 cm behind the grip point,
    so the jaws can only pinch near an edge."""
    hl, hw = LETTER['length']/2, LETTER['width']/2
    gate_w = DISPENSER['gate'][1]-center[1]   # gate plane in letter y
    z = [-.003, .003]
    return np.array([
        [[-hl+.012, hl-.012], [hw-.010, hw-.005], z],        # outer long edge
        [[hl-.010, hl-.005], [gate_w+.015, hw-.010], z],     # +x short end
        [[-hl+.005, -hl+.010], [gate_w+.015, hw-.010], z],   # -x short end
    ])


def grasp_goal(rng):
    center, mat = dispenser_letter(rng)
    return dict(letter_center=center, letter_mat=mat, region=grasp_region(center, mat))


def present_goal(rng):
    """Name face towards the camera, text upright and horizontal, letter fully in the image."""
    c, f, u = camera_axes()
    for _ in range(100):
        d = rng.uniform(*CAMERA['distance'])
        # slightly above the axis: the camera is only 7.5 cm above the floor and the letter is often vertical
        center = c+d*f+rng.uniform(-.015, .015)*np.cross(f, u)+rng.uniform(.012, .02)*u
        mat = frame(np.cross(f, u), u)    # x = image right, y = image up, z = towards the camera
        # Text may be rotated by any multiple of 90 deg: the OCR rotates the image first.
        # (Reachability: the letter is held by its short end, so it is usually presented vertically.)
        mats = [mat @ frame([np.cos(a), np.sin(a), 0], [-np.sin(a), np.cos(a), 0]) for a in np.deg2rad([0, 90, 180, 270])]
        # Keep the orientations that fit in the image here (horizontal fits closer than vertical).
        mats = [m for m in mats if in_view(center, m)]
        if mats:
            return dict(letter_center=center, letter_mats=mats)
    raise RuntimeError('camera distance range never fits the letter in the image')


def mailbox_pose(rng):
    m = MAILBOX
    c = np.asarray(m['slot'], float)+np.r_[rng.uniform(-1, 1, 2)*m['jitter_xy'], rng.uniform(-1, 1)*m['jitter_z']]
    yaw = np.deg2rad(m['yaw_deg']+rng.uniform(-1, 1)*m['jitter_yaw_deg'])
    return c, yaw


def insert_goal(rng, mailbox=None):
    """Letter flat (either face up), width along the slot normal (either long edge leading)."""
    c, yaw = mailbox if mailbox is not None else mailbox_pose(rng)
    inward = np.array([-np.sin(yaw), np.cos(yaw), 0.0])
    along = np.array([np.cos(yaw), np.sin(yaw), 0.0])
    mats = [frame(sa*along, sw*inward) for sa in (1, -1) for sw in (1, -1)]
    mats = [m for m in mats if abs(m[2, 2]) > .99]   # all four are flat; keep for clarity
    return dict(letter_center=c+inward*MAILBOX['insert_depth'], pre_center=c-inward*MAILBOX['pre_insert'],
                letter_mats=mats, slot=c, yaw=yaw, inward=inward)
