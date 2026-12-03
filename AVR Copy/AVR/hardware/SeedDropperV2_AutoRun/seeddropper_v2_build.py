"""Seed Dropper V2 for the AVR drone (DEXI-10), generated as a Fusion 360 design.

HOW TO RUN (Fusion 360, any computer)
    1. Open (or make active) the design you want it in:
         - a design whose name starts with "Seed Dropper": the script rebuilds
           V2 INSIDE that design. It first exports a STEP backup to
           export/SeedDropper_BEFORE_V2_<date>.step, then hides the old
           geometry and renames its components OLD_... (nothing is deleted).
         - anything else (or nothing open): it makes a NEW design.
    2. Shift+S (Scripts and Add-Ins) > "+" next to "My Scripts" >
       "Script or add-in from device" > pick THIS SeedDropperV2 folder.
    3. Select SeedDropperV2 > Run. STLs + SeedDropperV2.step go to the
       export/ folder next to this file.
    4. Ctrl+S to save the design.

    PORTABLE: there are no hardcoded paths. Every file path is built from the
    folder this .py lives in, so the folder can be copied anywhere (USB stick,
    another laptop, OneDrive or not). Fusion needs the folder, the .py and the
    .manifest to share the same name: SeedDropperV2.

    Every size is in the SETTINGS block below (millimetres). Change a number,
    run again, and you get fresh geometry and fresh STLs.

THE MECHANISM (one positional 180 degree servo, two colours per module)
    A "pocket rotor" sits between a floor and a cap. The rotor has one
    through-hole (pocket) under each storage tube, exactly one seed deep, so
    only ONE seed can ever be inside it. The floor has a single outlet.

        home  (servo 90)  : every pocket sits under its tube and fills with one seed
        servo 90 - 60 = 30 : the LEFT tube's pocket swings over the outlet, its seed
                             falls down the nozzle; the other pocket swings the
                             other way over solid floor (it is full, so nothing
                             else can enter it)
        servo 90 + 60 = 150: same for the RIGHT tube
        back to 90         : the empty pocket returns under its own tube and refills

    An empty pocket never crosses another tube or the outlet on its way, so a
    seed can't end up in the wrong colour or drop twice. This is exactly the
    move the AVR dashboard already makes (home 90, "Move size" 60, out and back).

    A single servo can serve only TWO colours this way: any third position
    would be reached by passing over one of the first two. So red gets its own
    small module (MODULES below), on DEXI servo row 1, which is what the
    dashboard's Dropper 3 already expects (AVR_RED_PIN=1).

PARTS (each is its own component and its own STL)
    base      floor (outlet, servo shaft hole), servo bosses and the long
              outlet nozzle underneath, 4 rod lugs
    ring      spacer ring around the rotor (sets the rotor gap)
    rotor     pocket disc, servo-horn recess underneath
    cap       top plate + storage tubes (tube bottoms are the shear edge)
    mount     top plate bolted to the drone; slots fit an unknown hole pattern

    The stack is clamped by 4 lengths of M3 threaded rod through the lugs of
    base, ring and cap, continuing up to the mount plate. There is a gap
    (LOAD_GAP) between the tube tops and the mount plate so seeds can be
    loaded from the side while the dropper is on the drone.

ALL FASTENERS ARE M3: threaded rod + nuts for the stack, M3 screws + nuts for
the servo flange, M3 screws into the rotor through the servo horn (drill the
horn's holes to 3 mm), M3 to the frame.
"""

import math
import os
import time
import traceback

import adsk.core
import adsk.fusion

# ---------------------------------------------------------------------------
# SETTINGS (millimetres / degrees)
# ---------------------------------------------------------------------------

# Seeds: the 2026 manual allows spheres 5/8" to 7/8" (15.9 to 22.2 mm).
# The smallest legal seed gives the smallest dropper. Measure YOUR seeds and
# put the largest one you measured here.
SEED_D = 15.9
BORE = SEED_D + 1.6          # tube / pocket hole: 0.8 mm clearance each side
POCKET_T = SEED_D + 0.8      # rotor thickness = pocket depth: one seed, never two
STORE = 6                    # seeds stored in a tube ABOVE the pocket (6 + 1 = 7)

R = 26.0                     # pitch radius of tubes, pockets and outlet
OUTLET_ANG = -90.0           # outlet direction (front of the dropper = -Y)
TURN = 60.0                  # rotor turn for a drop (= dashboard "Move size")

# Which modules to build. Each entry: name, x offset of the whole module,
# and the tube angles. -150 = left tube (dropped at servo 90-60),
# -30 = right tube (dropped at servo 90+60). Red uses one tube only.
MODULES = [
    ("GB", 0.0, [OUTLET_ANG - TURN, OUTLET_ANG + TURN]),   # Green left, Blue right
    ("RED", 130.0, [OUTLET_ANG - TURN]),                   # Red, its own servo (row 1)
]

FLOOR_T = 3.0                # floor plate thickness
GAP = 0.5                    # rotor clearance above floor and below cap
RING_W = 3.0                 # spacer ring wall
CAP_T = 3.0                  # cap plate thickness
TUBE_WALL = 1.6              # storage tube wall
LOAD_GAP = 22.0              # gap between tube tops and mount plate (side loading)
MOUNT_T = 4.0                # mount plate thickness

NOZZLE_L = 70.0              # nozzle length below the floor (longer = easier to aim)
NOZZLE_ID = BORE + 4.0       # a little bigger than the pocket: tolerates servo angle error
NOZZLE_WALL = 2.0

# Servo: standard size positional servo (TD-8135MG 180 deg version, MG996R,
# DS3218 180 deg...). MEASURE yours and edit these.
SERVO_L = 40.5               # case length
SERVO_W = 20.0               # case width
SERVO_SHAFT_FROM_END = 10.2  # output shaft centre to the near end of the case
SERVO_HOLE_PITCH_L = 49.5    # flange hole centres, along the length
SERVO_HOLE_PITCH_W = 10.0    # flange hole centres, across the width
SERVO_TOP_TO_FLANGE = 10.0   # flange top surface up to the case top (= boss height)
SERVO_BOSS_HUB_D = 15.0      # hole in the floor for the case's output boss / spline

HORN_D = 24.0                # round (disc) servo horn diameter
HORN_T = 2.5                 # horn disc thickness
HORN_SCREW_R = 8.5           # radius of the 4 M3 horn screws (drill the horn to 3 mm)

# Team rule (2026-12-01): every hole a screw goes into is exactly 3.0 mm,
# no added print clearance. Used for the rod lugs, servo flange, horn screws,
# mount rod holes and mount slots.
SCREW_HOLE_D = 3.0
M3_CLEAR = SCREW_HOLE_D      # was 3.4 (M3 clearance)
M3_TAP = SCREW_HOLE_D        # was 2.6 (self-tapping M3)
# The servo's OWN output-shaft screw through the rotor centre is left at its
# old size until its thread size is confirmed (see README / thread notes).
SERVO_CENTRE_SCREW_D = 3.4
M3_HEAD_D = 6.5              # counterbore for an M3 socket head

LUG_R = 5.0                  # rod lug radius
LUG_ANGLES = [45.0, 135.0, 225.0, 315.0]

# Frame mount: slots so it fits whatever hole spacing the frame has. Replace
# MOUNT_SLOTS with the real holes once the frame is measured.
MOUNT_W = 128.0              # plate length (x)
MOUNT_D = 30.0               # ear width (y) outside the rod square
MOUNT_SLOTS = [              # (x0, y0, x1, y1): M3 slots, centre line ends
    (-60.0, -10.0, -44.0, -10.0), (-60.0, 10.0, -44.0, 10.0),
    (44.0, -10.0, 60.0, -10.0), (44.0, 10.0, 60.0, 10.0),
]

# All paths are relative to THIS script's folder (no user names, no drive
# letters), so the SeedDropperV2 folder works wherever it is copied.
SCRIPT_DIR = os.path.dirname(os.path.realpath(os.path.abspath(__file__)))
EXPORT_DIR = os.path.join(SCRIPT_DIR, "export")


def ensure_export_dir():
    """Make export/ next to the script and prove it is writable.

    Raises a clear error (before anything in the design is touched) if the
    folder can't be written, e.g. the script sits in a read-only location.
    """
    os.makedirs(EXPORT_DIR, exist_ok=True)
    probe = os.path.join(EXPORT_DIR, ".write_test")
    try:
        with open(probe, "w") as f:
            f.write("ok")
        os.remove(probe)
    except OSError as e:
        raise RuntimeError(
            "Can't write to the export folder:\n{}\n\n{}\n\n"
            "Copy the SeedDropperV2 folder somewhere you can write (e.g. Documents "
            "or Downloads) and add it to My Scripts again.".format(EXPORT_DIR, e))

# ---------------------------------------------------------------------------
# derived sizes
# ---------------------------------------------------------------------------
ROTOR_R = R + BORE / 2 + 3.0
RING_IN = ROTOR_R + 1.0
RING_OUT = RING_IN + RING_W
LUG_PITCH_R = RING_OUT + LUG_R - 1.0
RING_H = POCKET_T + 2 * GAP
TUBE_L = STORE * SEED_D + 3.0

Z_FLOOR_TOP = 0.0
Z_ROTOR = GAP
Z_CAP = RING_H
Z_TUBE = Z_CAP + CAP_T
Z_MOUNT = Z_TUBE + TUBE_L + LOAD_GAP

NEW = adsk.fusion.FeatureOperations.NewBodyFeatureOperation
JOIN = adsk.fusion.FeatureOperations.JoinFeatureOperation
CUT = adsk.fusion.FeatureOperations.CutFeatureOperation


def polar(ang_deg, r=R):
    a = math.radians(ang_deg)
    return r * math.cos(a), r * math.sin(a)


def check_geometry():
    """Fail early with a clear message if the numbers collide."""
    problems = []
    chord = 2 * R * math.sin(math.radians(TURN / 2))
    if chord < BORE + 2.0:
        problems.append(f"tubes too close to the outlet: chord {chord:.1f} < {BORE + 2:.1f}; raise R")
    if R - (NOZZLE_ID / 2 + NOZZLE_WALL) < SERVO_W / 2 + 1.0:
        problems.append("nozzle hits the servo case; raise R")
    if R - BORE / 2 < HORN_D / 2 + 1.5:
        problems.append("pockets cut into the horn recess; raise R or use a smaller horn")
    if problems:
        raise ValueError("Seed Dropper settings:\n" + "\n".join(problems))


# ---------------------------------------------------------------------------
# small modelling helpers (Fusion works in cm; everything here takes mm)
# ---------------------------------------------------------------------------
def vi(mm):
    return adsk.core.ValueInput.createByReal(mm / 10.0)


def pt(x, y, z=0.0):
    return adsk.core.Point3D.create(x / 10.0, y / 10.0, z / 10.0)


def _extrude(comp, sketch, z0, h, op):
    """Extrude the sketch's single profile from z0 (mm) up by h (mm).

    JOIN/CUT only act on THIS component's own bodies. Without that, Fusion
    may join or cut any body the tool touches, including the hidden OLD_
    geometry or the neighbouring part in the stack.
    """
    if sketch.profiles.count < 1:
        raise RuntimeError("sketch '{}' in '{}' has no closed profile".format(sketch.name, comp.name))
    prof = sketch.profiles.item(0)
    exts = comp.features.extrudeFeatures
    inp = exts.createInput(prof, op)
    inp.setDistanceExtent(False, vi(h))
    if abs(z0) > 1e-9:
        inp.startExtent = adsk.fusion.OffsetStartDefinition.create(vi(z0))
    if op != NEW:
        own = [comp.bRepBodies.item(i) for i in range(comp.bRepBodies.count)]
        if not own:
            raise RuntimeError("'{}': join/cut before the part's first body existed".format(comp.name))
        inp.participantBodies = own
    return exts.add(inp)


def cyl(comp, x, y, z0, r, h, op):
    sk = comp.sketches.add(comp.xYConstructionPlane)
    sk.sketchCurves.sketchCircles.addByCenterRadius(pt(x, y), r / 10.0)
    return _extrude(comp, sk, z0, h, op)


def box(comp, x0, y0, x1, y1, z0, h, op):
    sk = comp.sketches.add(comp.xYConstructionPlane)
    sk.sketchCurves.sketchLines.addTwoPointRectangle(pt(x0, y0), pt(x1, y1))
    return _extrude(comp, sk, z0, h, op)


def slot(comp, x0, y0, x1, y1, z0, h, width, op):
    """Straight slot = rectangle + round ends (three cuts/joins)."""
    cyl(comp, x0, y0, z0, width / 2, h, op)
    cyl(comp, x1, y1, z0, width / 2, h, op)
    length = math.hypot(x1 - x0, y1 - y0)
    if length > 1e-6:
        nx, ny = -(y1 - y0) / length * width / 2, (x1 - x0) / length * width / 2
        sk = comp.sketches.add(comp.xYConstructionPlane)
        lines = sk.sketchCurves.sketchLines
        a, b = pt(x0 + nx, y0 + ny), pt(x1 + nx, y1 + ny)
        c, d = pt(x1 - nx, y1 - ny), pt(x0 - nx, y0 - ny)
        l1 = lines.addByTwoPoints(a, b)
        l2 = lines.addByTwoPoints(l1.endSketchPoint, c)
        l3 = lines.addByTwoPoints(l2.endSketchPoint, d)
        lines.addByTwoPoints(l3.endSketchPoint, l1.startSketchPoint)
        _extrude(comp, sk, z0, h, op)


def lugs(comp, z0, h, op_body=JOIN):
    for a in LUG_ANGLES:
        x, y = polar(a, LUG_PITCH_R)
        cyl(comp, x, y, z0, LUG_R, h, op_body)
        cyl(comp, x, y, z0 - 1, M3_CLEAR / 2, h + 2, CUT)


def new_component(root, name, ox):
    m = adsk.core.Matrix3D.create()
    m.translation = adsk.core.Vector3D.create(ox / 10.0, 0, 0)
    occ = root.occurrences.addNewComponent(m)
    occ.component.name = name
    return occ


# ---------------------------------------------------------------------------
# parts (built in module coordinates: shaft on the Z axis, floor top at z = 0)
# ---------------------------------------------------------------------------
def build_base(comp):
    z0 = -FLOOR_T
    cyl(comp, 0, 0, z0, RING_OUT, FLOOR_T, NEW)
    lugs(comp, z0, FLOOR_T)
    # servo case boss / spline hole
    cyl(comp, 0, 0, z0 - 1, SERVO_BOSS_HUB_D / 2, FLOOR_T + 2, CUT)
    # outlet
    ox, oy = polar(OUTLET_ANG)
    cyl(comp, ox, oy, z0 - 1, NOZZLE_ID / 2, FLOOR_T + 2, CUT)
    # nozzle: printed as part of the base (base prints floor-down, nozzle grows up).
    # Use a filament/colour change at the floor's top layer so it's bright.
    od = NOZZLE_ID / 2 + NOZZLE_WALL
    cyl(comp, ox, oy, z0 - NOZZLE_L, od, NOZZLE_L, JOIN)
    cyl(comp, ox, oy, z0 - NOZZLE_L - 1, NOZZLE_ID / 2, NOZZLE_L + FLOOR_T + 2, CUT)
    # servo flange bosses: servo case lies along X, shaft at the origin,
    # case runs from +SERVO_SHAFT_FROM_END to -(SERVO_L - SERVO_SHAFT_FROM_END)
    centre_x = SERVO_SHAFT_FROM_END - SERVO_L / 2
    for hx in (centre_x + SERVO_HOLE_PITCH_L / 2, centre_x - SERVO_HOLE_PITCH_L / 2):
        bz = z0 - SERVO_TOP_TO_FLANGE
        box(comp, hx - 4.5, -SERVO_W / 2 + 1, hx + 4.5, SERVO_W / 2 - 1, bz, SERVO_TOP_TO_FLANGE, JOIN)
        for hy in (-SERVO_HOLE_PITCH_W / 2, SERVO_HOLE_PITCH_W / 2):
            cyl(comp, hx, hy, bz - 1, M3_CLEAR / 2, SERVO_TOP_TO_FLANGE + 2, CUT)


def build_ring(comp):
    cyl(comp, 0, 0, 0, RING_OUT, RING_H, NEW)
    lugs(comp, 0, RING_H)
    cyl(comp, 0, 0, -1, RING_IN, RING_H + 2, CUT)


def build_rotor(comp, tube_angles):
    cyl(comp, 0, 0, Z_ROTOR, ROTOR_R, POCKET_T, NEW)
    for a in tube_angles:                      # pockets: one seed each
        x, y = polar(a)
        cyl(comp, x, y, Z_ROTOR - 1, BORE / 2, POCKET_T + 2, CUT)
    # horn recess underneath + 4 M3 screws up through the horn
    recess = HORN_T + 0.4
    cyl(comp, 0, 0, Z_ROTOR - 1, HORN_D / 2 + 0.4, recess + 1, CUT)
    for a in (0, 90, 180, 270):
        x, y = polar(a + 45, HORN_SCREW_R)
        cyl(comp, x, y, Z_ROTOR + recess - 0.1, M3_TAP / 2, 8.0, CUT)
    # centre: horn screw through, counterbore from the top for its head
    cyl(comp, 0, 0, Z_ROTOR - 1, SERVO_CENTRE_SCREW_D / 2, POCKET_T + 2, CUT)
    web = recess + 2.2
    cyl(comp, 0, 0, Z_ROTOR + web, M3_HEAD_D / 2, POCKET_T - web + 1, CUT)


def build_cap(comp, tube_angles):
    cyl(comp, 0, 0, Z_CAP, RING_OUT, CAP_T, NEW)
    lugs(comp, Z_CAP, CAP_T)
    for a in tube_angles:
        x, y = polar(a)
        cyl(comp, x, y, Z_TUBE, BORE / 2 + TUBE_WALL, TUBE_L, JOIN)
    for a in tube_angles:
        x, y = polar(a)
        cyl(comp, x, y, Z_CAP - 1, BORE / 2, CAP_T + TUBE_L + 2, CUT)
    # screwdriver access to the rotor's centre screw
    cyl(comp, 0, 0, Z_CAP - 1, 4.0, CAP_T + 2, CUT)


def build_mount(comp):
    half = LUG_PITCH_R * math.cos(math.radians(45)) + LUG_R + 2
    box(comp, -MOUNT_W / 2, -half, MOUNT_W / 2, half, Z_MOUNT, MOUNT_T, NEW)
    # lighten the middle, keep a frame around the rod holes
    box(comp, -half + 14, -half + 14, half - 14, half - 14, Z_MOUNT - 1, MOUNT_T + 2, CUT)
    for a in LUG_ANGLES:
        x, y = polar(a, LUG_PITCH_R)
        cyl(comp, x, y, Z_MOUNT - 1, M3_CLEAR / 2, MOUNT_T + 2, CUT)
    for (x0, y0, x1, y1) in MOUNT_SLOTS:
        slot(comp, x0, y0, x1, y1, Z_MOUNT - 1, MOUNT_T + 2, M3_CLEAR, CUT)


# ---------------------------------------------------------------------------
def is_target_design(app):
    """True when the active document is a design whose name starts with 'Seed Dropper'."""
    doc = app.activeDocument
    design = adsk.fusion.Design.cast(app.activeProduct) if doc else None
    return bool(design and doc.name.lower().startswith("seed dropper"))


def already_built(design):
    """True if V2 parts are already in this design (so we never build twice)."""
    first = MODULES[0][0] + "_base"
    root = design.rootComponent
    return any(root.occurrences.item(i).component.name == first
               for i in range(root.occurrences.count))


def build(app):
    """Build Seed Dropper V2 and export it. Returns the summary text.

    Raises on any problem. Used by run() below (Shift+S script) and by the
    SeedDropperV2_AutoRun add-in (runs by itself when the design is opened).
    """
    check_geometry()

    ensure_export_dir()
    doc = app.activeDocument
    design = adsk.fusion.Design.cast(app.activeProduct) if doc else None
    in_place = bool(design and doc.name.lower().startswith("seed dropper"))
    backup = ""
    if in_place:
        # Rebuild INSIDE the open "Seed Dropper" file. First keep a record of
        # what is there now: a STEP of the current design. The old geometry
        # is only hidden (not deleted), and Fusion's version history keeps
        # the previous version too.
        root = design.rootComponent
        backup = os.path.join(EXPORT_DIR, "SeedDropper_BEFORE_V2_{}.step".format(
            time.strftime("%Y-%m-%d_%H%M%S")))
        em = design.exportManager
        em.execute(em.createSTEPExportOptions(backup, root))
        if not os.path.isfile(backup):
            raise RuntimeError("STEP backup was not written - nothing was changed.\n" + backup)
        old_occ = [root.occurrences.item(i) for i in range(root.occurrences.count)]
        old_bodies = [root.bRepBodies.item(i) for i in range(root.bRepBodies.count)]
        for o in old_occ:
            o.isLightBulbOn = False
            try:
                if not o.component.name.startswith("OLD_"):
                    o.component.name = "OLD_" + o.component.name
            except Exception:
                pass   # linked (X-ref) components can't be renamed; hidden is enough
        for b in old_bodies:
            b.isLightBulbOn = False
    else:
        doc = app.documents.add(adsk.core.DocumentTypes.FusionDesignDocumentType)
        design = adsk.fusion.Design.cast(app.activeProduct)
        design.designType = adsk.fusion.DesignTypes.ParametricDesignType
        root = design.rootComponent

    parts = []
    for name, ox, angles in MODULES:
        builders = [
            ("base", build_base, ()),
            ("ring", build_ring, ()),
            ("rotor", build_rotor, (angles,)),
            ("cap", build_cap, (angles,)),
            ("mount", build_mount, ()),
        ]
        for part, fn, args in builders:
            label = f"{name}_{part}"
            try:
                occ = new_component(root, label, ox)
                fn(occ.component, *args)
            except Exception as e:
                raise RuntimeError(f"failed while building {label}: {e}") from e
            parts.append(occ)
            adsk.doEvents()   # keep Fusion responsive during the build

    em = design.exportManager
    for occ in parts:
        opts = em.createSTLExportOptions(occ, os.path.join(EXPORT_DIR, occ.component.name + ".stl"))
        opts.meshRefinement = adsk.fusion.MeshRefinementSettings.MeshRefinementHigh
        if not em.execute(opts):
            raise RuntimeError("STL export failed for " + occ.component.name)
    if not em.execute(em.createSTEPExportOptions(os.path.join(EXPORT_DIR, "SeedDropperV2.step"), root)):
        raise RuntimeError("STEP export of SeedDropperV2 failed")

    return (
        "Seed Dropper V2 built.\n\n"
        f"Rotor {2 * ROTOR_R:.0f} mm, housing {2 * RING_OUT:.0f} mm, "
        f"mount plate to nozzle tip {Z_MOUNT + MOUNT_T + FLOOR_T + NOZZLE_L:.0f} mm.\n"
        f"M3 rod length: about {Z_MOUNT + MOUNT_T + FLOOR_T + 8:.0f} mm per rod (4 per module).\n\n"
        f"STL + STEP written to:\n{EXPORT_DIR}"
        + (f"\n\nOld design hidden (components renamed OLD_...).\nBackup STEP: {backup}\n"
           "Save the file (Ctrl+S) to keep the change; the old version stays in "
           "the file's version history." if in_place else ""))


def run(context):
    ui = None
    try:
        app = adsk.core.Application.get()
        ui = app.userInterface
        ui.messageBox(build(app))
    except Exception:
        if ui:
            ui.messageBox("Seed Dropper V2 failed:\n{}".format(traceback.format_exc()))
