"""Seed Dropper (original design, fixed) for the AVR drone (DEXI-10), Fusion 360.

This rebuilds JAKE'S ORIGINAL Seed Dropper (base_cup, rotor, deck_magazine,
mount_plate: 120 mm body, micro servo in the deck, one metering hole in a
rotor, three tubes at r = 40 mm) with six fixes. Every number of the original
was measured from its STEP export; only what the fixes need was changed.

  1. Colour order: tube angles are kept (RED -45, GREEN +45, BLUE +90 deg from
     the outlet at 0). BLUE's path passes under GREEN's tube, so BLUE is only
     clean once the 7 GREEN seeds are out. See COLOURS and the README.
  2. Rotor no longer drags on the floor: it rides 0.5 mm up on a small thrust
     ring around the centre post (was flat on the floor, 0 mm gap).
  3. Rotor about half the plastic: full height only where it must be (outer
     rim, hub, a collar round the metering hole, 4 spokes); a 3 mm top skin
     is the shear face under the tubes. Was a 159 cm3 near-solid disc.
  4. Long bright nozzle: 70 mm under the floor (was an 8 mm spout).
  5. Tubes, metering hole and nozzle are sized from SEED_D, any legal seed
     (5/8" to 7/8", 15.9 to 22.2 mm, manual p.41/69). Tubes hold exactly 7.
  6. Side loading: the tubes stop LOAD_GAP below the mount plate, which now
     sits on 4 M3 posts instead of plugging into the tube tops, so seeds can
     be loaded with the dropper on the drone.

HOW IT RUNS
    - By itself: the SeedDropperFixed_AutoRun add-in runs this once when
      Fusion starts and saves the result as a NEW design "Seed Dropper Fixed"
      (your original "Seed Dropper" design is never opened or changed).
    - By hand (optional): Shift+S > My Scripts > SeedDropperFixed > Run. It
      always makes a new design.
    STLs + a STEP are written to export/ next to this file. No hardcoded
    paths: everything is relative to this file's folder.
"""

import math
import os
import traceback

import adsk.core
import adsk.fusion

# ---------------------------------------------------------------------------
# SETTINGS (millimetres / degrees)
# ---------------------------------------------------------------------------
# Seed size. The manual allows spheres 5/8" to 7/8" (15.875 to 22.225 mm).
# The rotor's metering hole must match the seeds you actually use (one seed
# deep, so the next one can't hang into it), so set the real size here. The
# original design's 19.5 mm hole was made for 3/4" (19.05 mm) seeds.
SEED_D = 19.05
SEED_MIN, SEED_MAX = 15.875, 22.225
SEEDS_PER_TUBE = 7

BORE = SEED_D + 2.45          # tube / hole bore (original: 21.5 for 3/4")
METER_H = SEED_D + 0.45       # rotor height = metering hole depth (original: 19.5)
TUBE_WALL = 2.5               # original: 26.5 OD on 21.5 bore

R = 40.0                      # pitch radius of tubes, metering hole, outlet (original)
OUTLET_ANG = 0.0              # outlet direction; the metering hole sits over it at home
# Tube angles from the original, colour per tube. Servo home = 90 (rotor 0).
# Drop a colour: turn the rotor so the hole goes under its tube, wait, come
# back to home. Rotor angle = tube angle - OUTLET_ANG.
COLOURS = [("RED", -45.0), ("GREEN", 45.0), ("BLUE", 90.0)]

# Base cup (original: 120 OD, 3 wall, 4 floor, 8 mm centre post)
BODY_D = 120.0
WALL = 3.0
FLOOR_T = 4.0
POST_D = 8.0
POST_H = 6.0
THRUST_D = 16.0               # fix 2: thrust ring the rotor rides on
THRUST_H = 0.5
TOP_GAP = 1.0                 # rotor top to deck underside

# Rotor (original: 112 OD, 8.5 pivot hole 6.75 deep, 25 x 7 horn recess,
# 2 horn screw holes 1.6 at +/-7 mm, 5 deep)
ROTOR_D = 112.0
PIVOT_D = 8.5
PIVOT_DEPTH = 6.75
HORN_RECESS_D = 25.0
HORN_RECESS_H = 7.0
HORN_HOLE_D = 1.6
HORN_HOLE_X = 7.0
HORN_HOLE_DEPTH = 5.0
SKIN = 3.0                    # fix 3: top skin thickness (shear face)
RIM_W = 4.0                   # fix 3: outer rim wall
HUB_D = 32.0                  # fix 3: solid hub round the horn recess
COLLAR_W = 3.0                # fix 3: wall round the metering hole
SPOKE_W = 4.0
SPOKE_ANGLES = [45.0, 135.0, 225.0, 315.0]

# Nozzle (fix 4)
NOZZLE_L = 70.0               # below the floor
NOZZLE_ID = BORE + 2.0        # a little wider than the hole: tolerates servo angle error
NOZZLE_WALL = 2.5

# Deck (original: 4 mm plate, micro servo cutout and M2 servo holes)
DECK_T = 4.0
SERVO_CUT = (-6.0, -6.25, 17.25, 6.25)   # x0, y0, x1, y1 (MG90S / SG90 body)
SERVO_HOLES_X = (-8.5, 19.3)             # flange holes (27.8 pitch)
SERVO_HOLE_D = 1.8                        # M2 self-tapping pilot

# Lugs joining base and deck (original: 10 mm lugs at r = 61, 22.5 deg + 90*k;
# base has 4.0 x 8 holes for M3 heat-set inserts, deck has M3 clearance)
LUG_D = 10.0
LUG_R = 61.0
LUG_ANGLES = [22.5, 112.5, 202.5, 292.5]
INSERT_D = 4.0
INSERT_DEPTH = 8.0
# Team rule (2026-12-01): every hole a screw goes into is exactly 3.0 mm,
# no added print clearance. Servo M2 holes, horn screw holes and heat-set
# insert holes are left as they were until confirmed.
M3_CLEAR = 3.0                # was 3.4
M3_TAP = 3.0                  # was 2.8 (original's M3 self-tap hole)

# Side loading + mount (fix 6)
LOAD_GAP = 26.0               # tube tops to mount plate underside (> SEED_D + 3)
POST_COL_D = 10.0             # mount posts (original had one solid 12 mm post)
POST_COL_BORE = 6.0           # hollow below the screw zone: saves ~45 cm3 over solid posts
POST_COL_R = 40.0
POST_COL_ANGLES = [0.0, 135.0, 202.5, 270.0]
MOUNT_D = 124.0               # original round plate
MOUNT_T = 4.0
MOUNT_EARS = [(50.0, 42.9), (-50.0, 42.9), (50.0, -42.9), (-50.0, -42.9)]  # original, M3
EAR_D = 14.0
MOUNT_CENTRE_HOLE_D = 25.0    # original: servo wire / access

SCRIPT_DIR = os.path.dirname(os.path.realpath(os.path.abspath(__file__)))
EXPORT_DIR = os.path.join(SCRIPT_DIR, "export")
DESIGN_NAME = "Seed Dropper Fixed"

# ---------------------------------------------------------------------------
# derived
# ---------------------------------------------------------------------------
TUBE_OD = BORE + 2 * TUBE_WALL
TUBE_L = SEEDS_PER_TUBE * SEED_D + 3.0
Z_ROTOR = FLOOR_T + THRUST_H
Z_DECK = Z_ROTOR + METER_H + TOP_GAP          # deck underside = cup top
Z_TUBE_TOP = Z_DECK + DECK_T + TUBE_L
Z_MOUNT = Z_TUBE_TOP + LOAD_GAP
CUP_H = Z_DECK

NEW = adsk.fusion.FeatureOperations.NewBodyFeatureOperation
JOIN = adsk.fusion.FeatureOperations.JoinFeatureOperation
CUT = adsk.fusion.FeatureOperations.CutFeatureOperation


def polar(ang_deg, r=R):
    a = math.radians(ang_deg)
    return r * math.cos(a), r * math.sin(a)


def check_geometry():
    """Fail early, before touching anything, if the numbers don't work."""
    p = []
    if not SEED_MIN <= SEED_D <= SEED_MAX:
        p.append(f"SEED_D {SEED_D} is outside the legal 15.9 to 22.2 mm (5/8\" to 7/8\")")
    if METER_H < SEED_D or METER_H >= 2 * SEED_D:
        p.append("METER_H must hold exactly one seed")
    if LOAD_GAP < SEED_D + 3:
        p.append("LOAD_GAP too small to slide a seed in from the side")
    angles = [a for _, a in COLOURS]
    for i, a in enumerate(angles):
        if abs(a - OUTLET_ANG) > 90:
            p.append(f"{COLOURS[i][0]} tube needs more than 90 deg of rotor turn (servo is 180 deg)")
        for b in angles[i + 1:]:
            chord = 2 * R * math.sin(math.radians(abs(a - b) / 2))
            if chord < TUBE_OD + 1:
                p.append(f"tubes at {a} and {b} deg overlap")
    for a in angles + [OUTLET_ANG]:
        for c in POST_COL_ANGLES:
            chord = 2 * R * math.sin(math.radians(abs(a - c) / 2))
            if c != OUTLET_ANG and a != OUTLET_ANG and chord < TUBE_OD / 2 + POST_COL_D / 2 + 1:
                p.append(f"mount post at {c} deg hits the tube at {a} deg")
    if R - BORE / 2 - COLLAR_W < HUB_D / 2:
        p.append("metering hole collar runs into the hub; lower HUB_D")
    if R + BORE / 2 + COLLAR_W > ROTOR_D / 2:
        p.append("metering hole runs off the rotor; raise ROTOR_D")
    if ROTOR_D / 2 > BODY_D / 2 - WALL - 0.5:
        p.append("rotor doesn't fit inside the cup")
    if p:
        raise ValueError("Seed Dropper settings:\n" + "\n".join(p))


# ---------------------------------------------------------------------------
# modelling helpers (Fusion works in cm; everything here takes mm)
# ---------------------------------------------------------------------------
def vi(mm):
    return adsk.core.ValueInput.createByReal(mm / 10.0)


def pt(x, y, z=0.0):
    return adsk.core.Point3D.create(x / 10.0, y / 10.0, z / 10.0)


def _extrude(comp, sketch, z0, h, op):
    """Extrude the sketch's single profile from z0 up by h. JOIN/CUT only
    touch this component's own bodies (never the original design's)."""
    if sketch.profiles.count < 1:
        raise RuntimeError("sketch '{}' in '{}' has no closed profile".format(sketch.name, comp.name))
    exts = comp.features.extrudeFeatures
    inp = exts.createInput(sketch.profiles.item(0), op)
    inp.setDistanceExtent(False, vi(h))
    if abs(z0) > 1e-9:
        inp.startExtent = adsk.fusion.OffsetStartDefinition.create(vi(z0))
    if op != NEW:
        own = [comp.bRepBodies.item(i) for i in range(comp.bRepBodies.count)]
        if not own:
            raise RuntimeError("'{}': join/cut before the part's first body existed".format(comp.name))
        inp.participantBodies = own
    return exts.add(inp)


def cyl(comp, x, y, z0, d, h, op):
    sk = comp.sketches.add(comp.xYConstructionPlane)
    sk.sketchCurves.sketchCircles.addByCenterRadius(pt(x, y), d / 20.0)
    return _extrude(comp, sk, z0, h, op)


def box(comp, x0, y0, x1, y1, z0, h, op):
    sk = comp.sketches.add(comp.xYConstructionPlane)
    sk.sketchCurves.sketchLines.addTwoPointRectangle(pt(x0, y0), pt(x1, y1))
    return _extrude(comp, sk, z0, h, op)


def radial_bar(comp, ang, r0, r1, w, z0, h, op):
    """Straight bar along angle ang from radius r0 to r1, width w."""
    a = math.radians(ang)
    ux, uy = math.cos(a), math.sin(a)
    nx, ny = -uy * w / 2, ux * w / 2
    c = [(r0 * ux + nx, r0 * uy + ny), (r1 * ux + nx, r1 * uy + ny),
         (r1 * ux - nx, r1 * uy - ny), (r0 * ux - nx, r0 * uy - ny)]
    sk = comp.sketches.add(comp.xYConstructionPlane)
    lines = sk.sketchCurves.sketchLines
    l1 = lines.addByTwoPoints(pt(*c[0]), pt(*c[1]))
    l2 = lines.addByTwoPoints(l1.endSketchPoint, pt(*c[2]))
    l3 = lines.addByTwoPoints(l2.endSketchPoint, pt(*c[3]))
    lines.addByTwoPoints(l3.endSketchPoint, l1.startSketchPoint)
    return _extrude(comp, sk, z0, h, op)


def new_component(root, name):
    occ = root.occurrences.addNewComponent(adsk.core.Matrix3D.create())
    occ.component.name = name
    return occ


# ---------------------------------------------------------------------------
# parts (z = 0 is the underside of the base floor, as in the original)
# ---------------------------------------------------------------------------
def build_base_cup(comp):
    cyl(comp, 0, 0, 0, BODY_D, CUP_H, NEW)
    cyl(comp, 0, 0, FLOOR_T, BODY_D - 2 * WALL, CUP_H, CUT)            # cup
    cyl(comp, 0, 0, FLOOR_T - 0.1, THRUST_D, THRUST_H + 0.1, JOIN)      # fix 2
    cyl(comp, 0, 0, FLOOR_T - 0.1, POST_D, POST_H + 0.1, JOIN)          # pivot post
    for a in LUG_ANGLES:                                                # insert lugs
        x, y = polar(a, LUG_R)
        cyl(comp, x, y, 0, LUG_D, CUP_H, JOIN)
        cyl(comp, x, y, CUP_H - INSERT_DEPTH, INSERT_D, INSERT_DEPTH + 1, CUT)
    # fix 4: long nozzle under the outlet (print it in a bright colour)
    ox, oy = polar(OUTLET_ANG)
    cyl(comp, ox, oy, -NOZZLE_L, NOZZLE_ID + 2 * NOZZLE_WALL, NOZZLE_L + 0.1, JOIN)
    cyl(comp, ox, oy, -NOZZLE_L - 1, NOZZLE_ID, NOZZLE_L + FLOOR_T + THRUST_H + 2, CUT)


def build_rotor(comp):
    top = Z_ROTOR + METER_H
    cyl(comp, 0, 0, Z_ROTOR, ROTOR_D, METER_H, NEW)
    # fix 3: hollow it from below, then add back only what has to be full height
    cyl(comp, 0, 0, Z_ROTOR - 1, ROTOR_D - 2 * RIM_W, METER_H - SKIN + 1, CUT)
    cyl(comp, 0, 0, Z_ROTOR, HUB_D, METER_H - SKIN + 0.1, JOIN)
    hx, hy = polar(OUTLET_ANG)
    cyl(comp, hx, hy, Z_ROTOR, BORE + 2 * COLLAR_W, METER_H - SKIN + 0.1, JOIN)
    for a in SPOKE_ANGLES:
        radial_bar(comp, a, HUB_D / 2 - 1, ROTOR_D / 2 - RIM_W + 1, SPOKE_W, Z_ROTOR, METER_H - SKIN + 0.1, JOIN)
    # metering hole (one seed deep), over the outlet at home
    cyl(comp, hx, hy, Z_ROTOR - 1, BORE, METER_H + 2, CUT)
    # pivot on the base's centre post
    cyl(comp, 0, 0, Z_ROTOR - 1, PIVOT_D, PIVOT_DEPTH + 1, CUT)
    # micro servo horn recess + its two screw pilots (from the original)
    cyl(comp, 0, 0, top - HORN_RECESS_H, HORN_RECESS_D, HORN_RECESS_H + 1, CUT)
    for x in (-HORN_HOLE_X, HORN_HOLE_X):
        cyl(comp, x, 0, top - HORN_RECESS_H - HORN_HOLE_DEPTH, HORN_HOLE_D, HORN_HOLE_DEPTH + 0.1, CUT)


def build_deck_magazine(comp):
    z = Z_DECK
    cyl(comp, 0, 0, z, BODY_D, DECK_T, NEW)
    for a in LUG_ANGLES:
        x, y = polar(a, LUG_R)
        cyl(comp, x, y, z, LUG_D, DECK_T, JOIN)
        cyl(comp, x, y, z - 1, M3_CLEAR, DECK_T + 2, CUT)
    for _, a in COLOURS:                                   # tubes (fix 5 sizes)
        x, y = polar(a)
        cyl(comp, x, y, z + DECK_T - 0.1, TUBE_OD, TUBE_L + 0.1, JOIN)
    for a in POST_COL_ANGLES:                              # fix 6: mount posts
        x, y = polar(a, POST_COL_R)
        cyl(comp, x, y, z + DECK_T - 0.1, POST_COL_D, Z_MOUNT - z - DECK_T + 0.1, JOIN)
        cyl(comp, x, y, z + DECK_T, POST_COL_BORE, Z_MOUNT - 14.0 - z - DECK_T, CUT)
        cyl(comp, x, y, Z_MOUNT - 12.0, M3_TAP, 13.0, CUT)
    for _, a in COLOURS:
        x, y = polar(a)
        cyl(comp, x, y, z - 1, BORE, DECK_T + TUBE_L + 2, CUT)
    # micro servo (shaft down, into the rotor's horn recess)
    x0, y0, x1, y1 = SERVO_CUT
    box(comp, x0, y0, x1, y1, z - 1, DECK_T + 2, CUT)
    for x in SERVO_HOLES_X:
        cyl(comp, x, 0, z - 1, SERVO_HOLE_D, DECK_T + 2, CUT)


def build_mount_plate(comp):
    z = Z_MOUNT
    cyl(comp, 0, 0, z, MOUNT_D, MOUNT_T, NEW)
    for (x, y) in MOUNT_EARS:
        cyl(comp, x, y, z, EAR_D, MOUNT_T, JOIN)
        cyl(comp, x, y, z - 1, M3_CLEAR, MOUNT_T + 2, CUT)
    for a in POST_COL_ANGLES:
        x, y = polar(a, POST_COL_R)
        cyl(comp, x, y, z - 1, M3_CLEAR, MOUNT_T + 2, CUT)
    cyl(comp, 0, 0, z - 1, MOUNT_CENTRE_HOLE_D, MOUNT_T + 2, CUT)


PARTS = [
    ("base_cup", build_base_cup),
    ("rotor", build_rotor),
    ("deck_magazine", build_deck_magazine),
    ("mount_plate", build_mount_plate),
]


def ensure_export_dir():
    os.makedirs(EXPORT_DIR, exist_ok=True)
    probe = os.path.join(EXPORT_DIR, ".write_test")
    try:
        with open(probe, "w") as f:
            f.write("ok")
        os.remove(probe)
    except OSError as e:
        raise RuntimeError("Can't write to the export folder:\n{}\n\n{}".format(EXPORT_DIR, e))


def summary():
    lines = [f"Seed size {SEED_D:.2f} mm. Tubes {BORE:.1f} bore x {TUBE_L:.0f} mm (7 seeds), "
             f"metering hole {METER_H:.1f} deep.",
             f"Body {BODY_D:.0f} mm, mount plate to nozzle tip {Z_MOUNT + MOUNT_T + NOZZLE_L:.0f} mm "
             f"(nozzle {NOZZLE_L:.0f} mm), side-loading gap {LOAD_GAP:.0f} mm.",
             "Servo (home 90 = rotor 0): " + ", ".join(
                 f"{c} {90 + a - OUTLET_ANG:.0f}" for c, a in COLOURS) + ".",
             "BLUE passes under GREEN's tube: drop all 7 GREEN before any BLUE."]
    return "\n".join(lines)


def build(app):
    """Make a NEW design, build the 4 parts, export STLs + STEP. Returns text.

    Never opens or changes the original "Seed Dropper" design.
    """
    check_geometry()
    ensure_export_dir()
    doc = app.documents.add(adsk.core.DocumentTypes.FusionDesignDocumentType)
    design = adsk.fusion.Design.cast(app.activeProduct)
    design.designType = adsk.fusion.DesignTypes.ParametricDesignType
    root = design.rootComponent
    occs = []
    for name, fn in PARTS:
        try:
            occ = new_component(root, name)
            fn(occ.component)
        except Exception as e:
            raise RuntimeError(f"failed while building {name}: {e}") from e
        occs.append(occ)
        adsk.doEvents()
    em = design.exportManager
    for occ in occs:
        opts = em.createSTLExportOptions(occ, os.path.join(EXPORT_DIR, occ.component.name + ".stl"))
        opts.meshRefinement = adsk.fusion.MeshRefinementSettings.MeshRefinementHigh
        if not em.execute(opts):
            raise RuntimeError("STL export failed for " + occ.component.name)
    if not em.execute(em.createSTEPExportOptions(os.path.join(EXPORT_DIR, "SeedDropperFixed.step"), root)):
        raise RuntimeError("STEP export failed")
    return doc, "Seed Dropper Fixed built (your original design was not touched).\n\n" + summary() + \
        f"\n\nSTL + STEP written to:\n{EXPORT_DIR}"


def run(context):
    ui = None
    try:
        app = adsk.core.Application.get()
        ui = app.userInterface
        _, msg = build(app)
        ui.messageBox(msg)
    except Exception:
        if ui:
            ui.messageBox("Seed Dropper Fixed failed:\n{}".format(traceback.format_exc()))
