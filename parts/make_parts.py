"""
Printed parts for the single-link arm (vertical plane) built around a
GA25-370 gear motor (4 mm D-shaft, 3.5 mm across the flat, 2x M3 on a 17 mm pitch).

Outputs (in ./parts):
  pendulum_arm.stl      - arm in the style of the video's pendulum.stl (round pivot,
                          straight rod, round disc), scaled up ~1.56x, with a D-bore hub,
                          M3 set screw + nut trap, and a weight pocket in the disc
  motor_bracket.stl     - base + upright plate holding the motor horizontal,
                          motor cradle, and a ring of holes for M4 end-stop pegs
  assembly_preview.stl  - everything placed together (for viewing only, do not print)

Usage:  python make_parts.py
All dimensions in mm. Change the parameters below and re-run if a fit is off.
"""
import os
import numpy as np
import trimesh
from trimesh.creation import box, cylinder, extrude_polygon
from shapely.geometry import Point, box as sbox

# ---------------- shaft / screws ----------------
SHAFT_D       = 4.0 + 0.2   # D-shaft round diameter + print clearance
SHAFT_FLAT    = 3.5 + 0.1   # round edge to flat, + clearance
M3_CLEAR      = 3.3
M3_NUT_AF     = 5.5 + 0.4   # nut across flats + clearance
M3_NUT_T      = 2.4 + 0.4

# ---------------- arm (pendulum style) ----------------
ARM_LEN       = 100.0       # pivot centre to disc centre (video pendulum: 64)
PIVOT_D       = 28.0        # round end around the shaft  (video: 18)
ROD_W         = 14.0        # rod width                    (video: 10)
DISC_D        = 48.0        # disc at the end              (video: 32)
ARM_T         = 8.0         # plate thickness              (video: 6)
BOSS_D        = 18.0        # hub boss on the outer face
BOSS_H        = 16.0        # total hub length from the motor-side face
SETSCREW_Z    = 3.8         # set screw height above the motor-side face
POCKET_D      = 36.0        # weight pocket in the disc (open on the outer face)
POCKET_DEPTH  = 6.0
FILLET        = 4.0

# ---------------- bracket ----------------
PLATE_T       = 4.0         # upright plate (shaft sticks out 10 - 4 = 6 mm)
MOTOR_D       = 25.0
BOSS_HOLE     = 7.8         # gearbox boss is 7 mm
HOLE_PITCH    = 17.0        # GA25 face: M3 pair and screw-head pair, both 17 mm apart
M3_CBORE_D    = 6.5         # counterbore so M3 pan heads sit below the plate face
M3_CBORE_H    = 2.0
HEAD_RELIEF_D = 6.2         # clearance for the gearbox's own screw heads (5 mm)
PEG_R         = 38.0        # radius of the end-stop peg ring
PEG_D         = 4.4         # M4 bolts as pegs
PEG_STEP_DEG  = 15
ARM_GAP       = 0.6         # gap between plate front and arm
BASE_T        = 5.0
CLEARANCE     = 15.0        # disc edge to base when hanging
AXIS_Z        = BASE_T + CLEARANCE + ARM_LEN + DISC_D / 2   # shaft height
# -------------------------------------------------

ENGINE = 'manifold'


def U(*ms):
    return trimesh.boolean.union(list(ms), engine=ENGINE)


def D(a, *bs):
    return trimesh.boolean.difference([a] + list(bs), engine=ENGINE)


def tbox(x0, x1, y0, y1, z0, z1):
    return box(extents=[x1 - x0, y1 - y0, z1 - z0],
               transform=trimesh.transformations.translation_matrix(
                   [(x0 + x1) / 2, (y0 + y1) / 2, (z0 + z1) / 2]))


def cyl(r, axis, center, length, sections=64):
    """cylinder of radius r along 'x'|'y'|'z' centred on center"""
    c = cylinder(radius=r, height=length, sections=sections)
    if axis == 'x':
        c.apply_transform(trimesh.transformations.rotation_matrix(np.pi / 2, [0, 1, 0]))
    elif axis == 'y':
        c.apply_transform(trimesh.transformations.rotation_matrix(np.pi / 2, [1, 0, 0]))
    c.apply_translation(center)
    return c


# ============ 1. pendulum-style arm ============
# arm frame: shaft axis = +Z through (0,0); z = 0 is the face toward the motor;
# the arm points along +X (it hangs straight down when mounted).
def make_arm():
    outline = (Point(0, 0).buffer(PIVOT_D / 2, 128)
               .union(sbox(0, -ROD_W / 2, ARM_LEN, ROD_W / 2))
               .union(Point(ARM_LEN, 0).buffer(DISC_D / 2, 128)))
    outline = outline.buffer(FILLET, 64).buffer(-FILLET, 64)   # rounded joints
    plate = extrude_polygon(outline, ARM_T)
    boss = cyl(BOSS_D / 2, 'z', [0, 0, BOSS_H / 2], BOSS_H)
    arm = U(plate, boss)

    d_profile = Point(0, 0).buffer(SHAFT_D / 2, 64).intersection(
        sbox(-(SHAFT_FLAT - SHAFT_D / 2), -5, 5, 5))         # flat faces -X
    bore = extrude_polygon(d_profile, BOSS_H + 2)
    bore.apply_translation([0, 0, -1])

    # M3 set screw from the short (-X) end onto the flat, nut dropped in from the outer face
    screw = cyl(M3_CLEAR / 2, 'x', [-10, 0, SETSCREW_Z], 20)
    nut_x = -6.5
    nut_half_corner = M3_NUT_AF / 2 / np.cos(np.pi / 6)
    nut = tbox(nut_x - M3_NUT_T / 2, nut_x + M3_NUT_T / 2,
               -M3_NUT_AF / 2, M3_NUT_AF / 2,
               SETSCREW_Z - nut_half_corner - 0.2, BOSS_H + 1)

    # weight pocket in the disc + M3 hole to bolt washers/nuts in
    pocket = cyl(POCKET_D / 2, 'z', [ARM_LEN, 0, ARM_T - POCKET_DEPTH / 2 + 0.5], POCKET_DEPTH + 1)
    bolt = cyl(M3_CLEAR / 2, 'z', [ARM_LEN, 0, ARM_T / 2], ARM_T + 2, 32)
    return D(arm, bore, screw, nut, pocket, bolt)


# ============ 2. motor bracket ============
def make_bracket():
    W = 55.0                                  # half width
    base = tbox(-W, W, -60, 50, 0, BASE_T)
    plate_top = AXIS_Z + PEG_R + 8
    plate = tbox(-W, W, -PLATE_T, 0, 0, plate_top)

    # side gussets (triangles in the YZ plane) at the plate edges
    from shapely.geometry import Polygon
    tri = Polygon([(-PLATE_T, BASE_T), (-PLATE_T, plate_top - 20), (-58, BASE_T)])
    gussets = []
    for x0 in (-W, W - 4):
        g = extrude_polygon(tri, 4.0)
        M = np.array([[0, 0, 1, x0], [1, 0, 0, 0], [0, 1, 0, 0], [0, 0, 0, 1]], float)
        g.apply_transform(M)
        gussets.append(g)

    # motor cradle under the body, behind the plate (open frame to save plastic)
    groove_bottom = AXIS_Z - MOTOR_D / 2
    cradle = tbox(-18, 18, -32, -18, 0, groove_bottom + 6)
    cradle = D(cradle,
               cyl(MOTOR_D / 2 + 0.3, 'y', [0, -25, AXIS_Z], 30),
               tbox(-15, 15, -27.5, -22.5, groove_bottom - 5.5, groove_bottom - 2.5),   # zip-tie tunnel
               tbox(-12, 12, -40, -10, BASE_T + 8, groove_bottom - 12))                # lightening window
    body = U(base, plate, cradle, *gussets)

    cuts = [cyl(BOSS_HOLE / 2, 'y', [0, -PLATE_T / 2, AXIS_Z], PLATE_T + 2)]
    h = HOLE_PITCH / 2
    for dz in (-h, h):   # M3 mounting pair (vertical), counterbored on the front face
        cuts.append(cyl(M3_CLEAR / 2 + 0.1, 'y', [0, -PLATE_T / 2, AXIS_Z + dz], PLATE_T + 2))
        cuts.append(cyl(M3_CBORE_D / 2, 'y', [0, (-M3_CBORE_H + 0.5) / 2, AXIS_Z + dz], M3_CBORE_H + 0.5))
    for dx in (-h, h):   # relief for the gearbox's own screw heads (horizontal pair)
        cuts.append(cyl(HEAD_RELIEF_D / 2, 'y', [dx, -PLATE_T / 2, AXIS_Z], PLATE_T + 2))
    for a in np.arange(0, 360, PEG_STEP_DEG):   # end-stop peg ring, 0 deg = straight down
        t = np.radians(a)
        cuts.append(cyl(PEG_D / 2, 'y', [PEG_R * np.sin(t), -PLATE_T / 2, AXIS_Z - PEG_R * np.cos(t)],
                        PLATE_T + 2, sections=32))
    for x in (-W + 8, W - 8):   # base mounting holes
        for y in (-52, 42):
            cuts.append(cyl(2.3, 'z', [x, y, BASE_T / 2], BASE_T + 3, sections=32))
    return D(body, *cuts)


def arm_pose(deg=0.0):
    """transform from arm frame to bracket frame; deg = arm angle from hanging"""
    R = np.eye(4)
    R[:3, :3] = np.array([[0, -1, 0],    # arm X -> -Z (down), arm Y -> -X, arm Z -> +Y
                          [0, 0, 1],
                          [-1, 0, 0]], float)
    R[:3, 3] = [0, ARM_GAP, AXIS_Z]
    return trimesh.transformations.rotation_matrix(np.radians(deg), [0, 1, 0], [0, 0, AXIS_Z]) @ R


def assembly(arm, bracket):
    a = arm.copy()
    a.apply_transform(arm_pose(0))
    motor = cyl(MOTOR_D / 2, 'y', [0, -PLATE_T - 32, AXIS_Z], 64)
    pegs = [cyl(2.0, 'y', [PEG_R * np.sin(np.radians(t)), 17, AXIS_Z - PEG_R * np.cos(np.radians(t))], 40, 24)
            for t in (150, -150)]
    return trimesh.util.concatenate([bracket, a, motor] + pegs)


if __name__ == '__main__':
    out = os.path.dirname(os.path.abspath(__file__))   # writes next to this script (parts/)
    os.makedirs(out, exist_ok=True)
    arm = make_arm()
    arm.export(os.path.join(out, 'pendulum_arm.stl'))
    br = make_bracket()
    br.export(os.path.join(out, 'motor_bracket.stl'))
    assembly(arm, br).export(os.path.join(out, 'assembly_preview.stl'))
    print('shaft height above table:', AXIS_Z)
    for n, m in (('arm', arm), ('bracket', br)):
        print(n, 'watertight', m.is_watertight, 'extents', np.round(m.extents, 1),
              'volume cm3', round(m.volume / 1000, 1))
