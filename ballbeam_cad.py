"""
Ball-and-beam rig -- parametric CAD (CadQuery)
James Amendola, ENGR 1050 final project

Fittings designed around:
  - TowerPro SG92R micro servo (Adafruit #169)
  - RCWL-1601 ultrasonic sensor (Adafruit #4007)
  - 40 mm ping-pong ball
  - Two 3/8" (9.525 mm) wooden dowels or aluminum rods as the ball track
  - M4 bolt as the pivot axle, M3 screw for the pushrod/beam joint

Coordinate frame (world): X along the beam (sensor end is -X), Y across, Z up.
Z = 0 is the top of the plywood/foam base board.

Run:  python3 ballbeam_cad.py      -> writes STEP + STL files into ./out
Edit the PARAMETERS block, re-run, and every part updates.
"""
import math
import os
import cadquery as cq

# ============================== PARAMETERS ==============================
# --- Track (rails) ---
RAIL_D        = 9.525    # 3/8" dowel diameter. MEASURE yours; dowels vary +/-0.3 mm
RAIL_CLR      = 0.35     # diametral clearance for rail holes (add glue)
RAIL_SPACING  = 24.0     # rail center-to-center distance
RAIL_LEN      = 400.0    # cut length of each rail
BALL_D        = 40.0     # ping-pong ball

# --- Pivot ---
AXLE_Z        = 100.0    # height of the pivot axle above the base
AXLE_DROP     = 18.0     # axle sits this far below the rail centerline
AXLE_HOLE     = 4.4      # M4 bolt clearance

# --- Linkage ---
LINK_X        = 80.0     # where the pushrod grabs the beam (from pivot)
LINK_DROP     = 27.0     # pushrod pin sits this far below rail centerline
LINK_HOLE     = 3.3      # M3 clearance
HORN_R        = 14.0     # radius of the servo-horn hole you use (measure!)
SERVO_SHAFT_Z = 45.0     # height of the servo output shaft above base
HORN_HOLE     = 2.0      # hole for the small horn screw / pin

# --- SG92R servo (datasheet-nominal; measure yours) ---
SERVO_L       = 23.0     # body length
SERVO_W       = 12.2     # body width
SERVO_TAB_SPAN = 32.5    # tab tip to tab tip
SERVO_TAB_HOLE_SPACING = 27.8
SERVO_TAB_T   = 2.5
SERVO_TAB_TO_BOTTOM = 15.9   # tab underside to bottom of case
SERVO_TAB_TO_TOP    = 4.3    # tab top to top of case (shaft side)
SERVO_SHAFT_OFFSET  = 5.6    # shaft axis offset from body center along length
SERVO_CUT_CLR = 0.4

# --- RCWL-1601 sensor ---
CAN_D         = 16.0     # transducer can diameter
CAN_SPACING   = 22.0     # can center-to-center
CAN_DEPTH     = 12.0     # can height above PCB
PCB_W         = 41.0     # PCB width (across the cans) -- MEASURE yours
PCB_H         = 20.0     # PCB height                  -- MEASURE yours
SENSOR_GAP    = 26.0     # min distance from can faces to the ball (blind zone ~20 mm)

# --- General ---
WALL          = 4.0
SCREW_HOLE    = 4.5      # wood screws / M4 to fix parts to the base
CLAMP_W       = 44.0     # width of beam clamps across Y
# ========================================================================

R_RAIL  = RAIL_D / 2
R_BALL  = BALL_D / 2
HALF_S  = RAIL_SPACING / 2
Z_R     = AXLE_Z + AXLE_DROP                                  # rail centerline height
H_BALL  = math.sqrt((R_BALL + R_RAIL) ** 2 - HALF_S ** 2)     # ball center above rail line
Z_BALL  = Z_R + H_BALL
Z_LINK  = Z_R - LINK_DROP
SHAFT_X = LINK_X - HORN_R          # horn level & pointing +X when the beam is level
PUSHROD_LEN = Z_LINK - SERVO_SHAFT_Z
SERVO_BODY_CX = SHAFT_X - SERVO_SHAFT_OFFSET

# Max height any clamp may reach between the rails before the ball rubs it
BALL_BOTTOM_ABOVE_RAIL = H_BALL - R_BALL


# ----------------------------- helpers ----------------------------------
def box(x0, x1, y0, y1, z0, z1):
    return cq.Workplane().add(
        cq.Solid.makeBox(x1 - x0, y1 - y0, z1 - z0, cq.Vector(x0, y0, z0)))


def cyl(r, p, d, h):
    return cq.Workplane().add(
        cq.Solid.makeCylinder(r, h, cq.Vector(*p), cq.Vector(*d)))


def prism_xz(pts, y0, y1):
    """Extrude a polygon drawn in the X-Z plane between y0 and y1."""
    wp = cq.Workplane("XZ", origin=(0, y1, 0))   # XZ normal is -Y
    return wp.polyline(pts).close().extrude(y1 - y0)


def prism_yz(pts, x0, x1):
    """Extrude a polygon drawn in the Y-Z plane between x0 and x1."""
    wp = cq.Workplane("YZ", origin=(x0, 0, 0))   # YZ normal is +X
    return wp.polyline(pts).close().extrude(x1 - x0)


def rail_cuts(x0, x1, blind_to=None):
    """Two rail bores along X at the rail centerline."""
    r = (RAIL_D + RAIL_CLR) / 2
    out = None
    for y in (-HALF_S, HALF_S):
        c = cyl(r, (x0, y, Z_R), (1, 0, 0), x1 - x0)
        out = c if out is None else out.union(c)
    return out


# ----------------------------- printed parts ----------------------------
def beam_clamp(xc, length, depth_below, top_above=0.5, taper=8.0):
    """Saddle clamp that sits UNDER the rails so the ball can roll over it.
    End faces are sloped so they deflect ultrasound downward instead of
    echoing it back to the sensor."""
    zt = Z_R + top_above
    zb = Z_R - depth_below
    h = zt - zb
    t = min(taper, h * 0.8)
    pts = [(xc - length / 2, zt), (xc + length / 2, zt),
           (xc + length / 2 - t, zb), (xc - length / 2 + t, zb)]
    body = prism_xz(pts, -CLAMP_W / 2, CLAMP_W / 2)
    body = body.cut(rail_cuts(xc - length, xc + length))
    return body


def pivot_carriage():
    c = beam_clamp(0.0, 26.0, AXLE_DROP + 11.0)
    c = c.cut(cyl(AXLE_HOLE / 2, (0, -40, AXLE_Z), (0, 1, 0), 80))
    return c


def link_clamp():
    c = beam_clamp(LINK_X, 22.0, 13.0)
    # tab hanging below, offset in Y so the pushrod sits beside it
    tab_y0, tab_y1 = -4.2, 1.8
    tab = prism_xz([(LINK_X - 7, Z_R - 13.0), (LINK_X + 7, Z_R - 13.0),
                    (LINK_X + 6, Z_LINK - 5), (LINK_X - 6, Z_LINK - 5)],
                   tab_y0, tab_y1)
    tab = tab.union(cyl(6, (LINK_X, tab_y0, Z_LINK), (0, 1, 0), tab_y1 - tab_y0))
    c = c.union(tab)
    c = c.cut(cyl(LINK_HOLE / 2, (LINK_X, -20, Z_LINK), (0, 1, 0), 40))
    return c


def pivot_tower():
    cheek_gap = CLAMP_W / 2 + 0.6       # washers take up the slack
    cheek_t = 8.0
    base = box(-32, 32, -44, 44, 0, 5)
    t = base
    for sgn in (-1, 1):
        y0 = sgn * cheek_gap
        y1 = sgn * (cheek_gap + cheek_t)
        ya, yb = min(y0, y1), max(y0, y1)
        cheek = box(-14, 14, ya, yb, 0, AXLE_Z)
        cheek = cheek.union(cyl(14, (0, ya, AXLE_Z), (0, 1, 0), cheek_t))
        t = t.union(cheek)
        # gussets
        yo = yb if sgn > 0 else ya
        yf = sgn * 42
        for gx in (-14, 8):
            g = prism_yz([(yo, 5), (yf, 5), (yo, 55)], gx, gx + 6)
            t = t.union(g)
    t = t.cut(cyl(AXLE_HOLE / 2, (0, -60, AXLE_Z), (0, 1, 0), 120))
    for x in (-24, 24):
        for y in (-36, 36):
            t = t.cut(cyl(SCREW_HOLE / 2, (x, y, -1), (0, 0, 1), 10))
    return t


def servo_bracket():
    """Vertical plate; the servo passes through it with its shaft pointing +Y
    and its tabs screwed to the +Y face."""
    plate_y1 = -8.0                 # tab contact face
    plate_y0 = plate_y1 - 4.0
    x0, x1 = SERVO_BODY_CX - 25, SERVO_BODY_CX + 25
    zt = SERVO_SHAFT_Z + 17
    plate = box(x0, x1, plate_y0, plate_y1, 0, zt)
    flange = box(x0, x1, -44, 4, 0, 5)
    b = plate.union(flange)
    for gx in (x0, x1 - 5):
        b = b.union(prism_yz([(plate_y0, 5), (-43, 5), (plate_y0, zt - 6)], gx, gx + 5))
    # body cut-out
    cl = SERVO_CUT_CLR
    b = b.cut(box(SERVO_BODY_CX - SERVO_L / 2 - cl, SERVO_BODY_CX + SERVO_L / 2 + cl,
                  plate_y0 - 1, plate_y1 + 1,
                  SERVO_SHAFT_Z - SERVO_W / 2 - cl, SERVO_SHAFT_Z + SERVO_W / 2 + cl))
    # tab screw pilot holes
    for dx in (-SERVO_TAB_HOLE_SPACING / 2, SERVO_TAB_HOLE_SPACING / 2):
        b = b.cut(cyl(0.9, (SERVO_BODY_CX + dx, plate_y0 - 1, SERVO_SHAFT_Z), (0, 1, 0), 6))
    # base screw holes
    for dx in (-19, 19):
        for y in (-36, 0):
            b = b.cut(cyl(SCREW_HOLE / 2, (SERVO_BODY_CX + dx, y, -1), (0, 0, 1), 10))
    return b


def pushrod():
    y0, y1 = 2.6, 6.6
    w = 8.0
    rod = box(LINK_X - w / 2, LINK_X + w / 2, y0, y1, SERVO_SHAFT_Z, Z_LINK)
    rod = rod.union(cyl(w / 2, (LINK_X, y0, SERVO_SHAFT_Z), (0, 1, 0), y1 - y0))
    rod = rod.union(cyl(w / 2, (LINK_X, y0, Z_LINK), (0, 1, 0), y1 - y0))
    rod = rod.cut(cyl(HORN_HOLE / 2, (LINK_X, -1, SERVO_SHAFT_Z), (0, 1, 0), 10))
    rod = rod.cut(cyl(LINK_HOLE / 2, (LINK_X, -1, Z_LINK), (0, 1, 0), 10))
    return rod


def sensor_end():
    rail_end = -RAIL_LEN / 2
    stop_x = rail_end + 24.0                     # inner face = ball stop
    stop_top = Z_R + 8.0
    # where the ball center sits when it touches the stop edge
    dz = Z_BALL - stop_top
    ball_cx_min = stop_x + math.sqrt(R_BALL ** 2 - dz ** 2)
    ball_front = ball_cx_min - R_BALL
    can_face_x = ball_front - SENSOR_GAP
    pcb_front_x = can_face_x - CAN_DEPTH
    plate_t = 3.0
    plate_x0 = pcb_front_x
    plate_x1 = pcb_front_x + plate_t
    block = box(plate_x0, stop_x, -CLAMP_W / 2, CLAMP_W / 2, Z_R - 12, stop_top)
    block = block.cut(rail_cuts(rail_end - 1, stop_x + 1))
    # sensor face plate
    pw = PCB_W / 2 + 5
    ztop = Z_BALL + PCB_H / 2 + 4
    plate = box(plate_x0, plate_x1, -pw, pw, Z_R - 12, ztop)
    s = block.union(plate)
    for y in (-CAN_SPACING / 2, CAN_SPACING / 2):
        s = s.cut(cyl(CAN_D / 2 + 0.5, (plate_x0 - 1, y, Z_BALL), (1, 0, 0), plate_t + 2))
    # PCB guides behind the plate (PCB slides in from the top)
    gx0 = plate_x0 - 6
    yi = PCB_W / 2 + 0.4
    zlo = Z_BALL - PCB_H / 2 - 0.4
    for sgn in (-1, 1):
        ya, yb = sorted((sgn * yi, sgn * (yi + 2.4)))
        s = s.union(box(gx0, plate_x0, ya, yb, zlo - 2.0, Z_BALL + PCB_H / 2))
        # corner ledges (middle left open for the header pins)
        la, lb = sorted((sgn * (yi - 6), sgn * yi))
        s = s.union(box(gx0, plate_x0, la, lb, zlo - 2.0, zlo))
    # rear retaining lip at the corners, PCB is held between plate and lip
    pcb_t = 1.6
    for sgn in (-1, 1):
        ya, yb = sorted((sgn * (yi - 2.5), sgn * (yi + 2.4)))
        s = s.union(box(gx0, plate_x0 - pcb_t - 0.4, ya, yb, zlo - 2.0, Z_BALL + PCB_H / 2))
    return s, dict(stop_x=stop_x, can_face_x=can_face_x, pcb_front_x=pcb_front_x,
                   ball_cx_min=ball_cx_min, plate_x0=plate_x0)


def far_stop():
    rail_end = RAIL_LEN / 2
    stop_x = rail_end - 24.0
    b = box(stop_x, rail_end + 10, -CLAMP_W / 2, CLAMP_W / 2, Z_R - 12, Z_R + 12)
    b = b.cut(rail_cuts(stop_x - 1, rail_end + 1))
    return b


# --------------------------- reference parts ----------------------------
def ref_rails():
    r = None
    for y in (-HALF_S, HALF_S):
        c = cyl(R_RAIL, (-RAIL_LEN / 2, y, Z_R), (1, 0, 0), RAIL_LEN)
        r = c if r is None else r.union(c)
    return r


def ref_ball(x=-60.0):
    return cq.Workplane().add(cq.Solid.makeSphere(R_BALL, cq.Vector(x, 0, Z_BALL), angleDegrees1=-90, angleDegrees2=90))


def ref_servo():
    plate_y1 = -8.0
    cx = SERVO_BODY_CX
    body = box(cx - SERVO_L / 2, cx + SERVO_L / 2,
               plate_y1 - SERVO_TAB_TO_BOTTOM, plate_y1 + SERVO_TAB_T + SERVO_TAB_TO_TOP,
               SERVO_SHAFT_Z - SERVO_W / 2, SERVO_SHAFT_Z + SERVO_W / 2)
    tabs = box(cx - SERVO_TAB_SPAN / 2, cx + SERVO_TAB_SPAN / 2,
               plate_y1, plate_y1 + SERVO_TAB_T,
               SERVO_SHAFT_Z - SERVO_W / 2, SERVO_SHAFT_Z + SERVO_W / 2)
    top = plate_y1 + SERVO_TAB_T + SERVO_TAB_TO_TOP
    shaft = cyl(2.4, (SHAFT_X, top, SERVO_SHAFT_Z), (0, 1, 0), 3.5)
    horn = box(SHAFT_X, LINK_X + 3, top + 2.0, top + 3.5,
               SERVO_SHAFT_Z - 2.5, SERVO_SHAFT_Z + 2.5).union(
        cyl(3.5, (SHAFT_X, top + 2.0, SERVO_SHAFT_Z), (0, 1, 0), 1.5))
    return body.union(tabs).union(shaft).union(horn)


def ref_sensor(info):
    x = info["pcb_front_x"]
    pcb = box(x - 1.6, x, -PCB_W / 2, PCB_W / 2, Z_BALL - PCB_H / 2, Z_BALL + PCB_H / 2)
    s = pcb
    for y in (-CAN_SPACING / 2, CAN_SPACING / 2):
        s = s.union(cyl(CAN_D / 2, (x, y, Z_BALL), (1, 0, 0), CAN_DEPTH))
    return s


def ref_base():
    return box(-240, 240, -65, 65, -12, 0)


def ref_axle():
    return cyl(2.0, (0, -34, AXLE_Z), (0, 1, 0), 68)


# ------------------------------ build -----------------------------------
def build():
    se, info = sensor_end()
    printed = {
        "pivot_tower": pivot_tower(),
        "pivot_carriage": pivot_carriage(),
        "link_clamp": link_clamp(),
        "servo_bracket": servo_bracket(),
        "pushrod": pushrod(),
        "sensor_end": se,
        "far_stop": far_stop(),
    }
    refs = {
        "rails_ref": ref_rails(),
        "ball_ref": ref_ball(),
        "servo_ref": ref_servo(),
        "sensor_ref": ref_sensor(info),
        "base_ref": ref_base(),
        "axle_ref": ref_axle(),
    }
    return printed, refs, info


COLORS = {
    "pivot_tower": (0.50, 0.52, 0.56), "pivot_carriage": (0.17, 0.17, 0.18),
    "link_clamp": (0.17, 0.17, 0.18), "servo_bracket": (0.50, 0.52, 0.56),
    "pushrod": (0.17, 0.17, 0.18), "sensor_end": (0.09, 0.27, 0.62),
    "far_stop": (0.09, 0.27, 0.62),
    "rails_ref": (0.94, 0.94, 0.93), "ball_ref": (1.0, 0.52, 0.10),
    "servo_ref": (0.22, 0.24, 0.27), "sensor_ref": (0.89, 0.00, 0.17),
    "base_ref": (0.66, 0.68, 0.71), "axle_ref": (0.6, 0.6, 0.6),
}

if __name__ == "__main__":
    out = os.path.join(os.path.dirname(os.path.abspath(__file__)), "out")
    os.makedirs(os.path.join(out, "stl"), exist_ok=True)
    os.makedirs(os.path.join(out, "step"), exist_ok=True)
    printed, refs, info = build()
    asm = cq.Assembly(name="ball_and_beam")
    for name, part in {**printed, **refs}.items():
        asm.add(part, name=name, color=cq.Color(*COLORS[name]))
    asm.save(os.path.join(out, "ball_and_beam_assembly.step"))
    # print orientation: flat face on the bed, no support needed
    flip_x180 = {"pivot_carriage", "link_clamp"}      # print saddle-face down
    lay_flat = {"pushrod"}                            # print lying on its side
    for name, part in printed.items():
        p = part
        if name in flip_x180:
            p = p.rotate((0, 0, 0), (1, 0, 0), 180)
        if name in lay_flat:
            p = p.rotate((0, 0, 0), (1, 0, 0), 90)
        bb = p.val().BoundingBox()
        placed = p.translate((-bb.center.x, -bb.center.y, -bb.zmin))
        cq.exporters.export(placed, os.path.join(out, "stl", f"{name}.stl"),
                            tolerance=0.05, angularTolerance=0.1)
        cq.exporters.export(part, os.path.join(out, "step", f"{name}.step"))
    print(f"Rail centerline Z = {Z_R:.1f} mm, ball center above rails = {H_BALL:.2f} mm")
    print(f"Ball bottom clears rail centerline by {BALL_BOTTOM_ABOVE_RAIL:.2f} mm")
    print(f"Pushrod hole spacing = {PUSHROD_LEN:.1f} mm")
    print("Sensor:", {k: round(v, 1) for k, v in info.items()})
