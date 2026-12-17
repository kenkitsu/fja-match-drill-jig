"""FJA match-drill jig - parametric concept CAD (CadQuery).

Frame: X along part length, Y through the clevis (hole axis, ring centre on +Y), Z vertical. Units mm.
All dimensions live in params.json; edit there, not here.

Usage
  python build.py                               # meshes for the viewer + 100 mm segment STEPs + jig part STEPs
  python build.py --only clevis,tang            # rebuild STEP only for these parts (viewer meshes always refresh)
  python build.py --variants segment,straight,arcs --assy   # full release set (slow)
  python build.py --list                        # list part ids
"""
import cadquery as cq, math, json, base64, os, sys, struct, argparse
from cadquery import Vector as V

HERE = os.path.dirname(os.path.abspath(__file__))
ap = argparse.ArgumentParser()
ap.add_argument("--out", default=os.path.join(HERE, "viewer"))
ap.add_argument("--params", default=os.path.join(HERE, "params.json"))
ap.add_argument("--only", default="", help="comma-separated part ids to export as STEP (default: all)")
ap.add_argument("--variants", default="segment", help="FJA member STEP variants: segment,straight,arcs")
ap.add_argument("--assy", action="store_true", help="also export the assemblies (slow, large)")
ap.add_argument("--list", action="store_true")
ARGS = ap.parse_args()
OUT = ARGS.out
os.makedirs(OUT + "/step", exist_ok=True)

PRM = json.load(open(ARGS.params))
g = PRM["general"]; sec = PRM["section_in"]; plf = PRM["plf_interface_in"]
SEG, PITCH, D_PIN, BLADE_PITCH, D_BLADE = g["segment_mm"], g["hl_pitch_mm"], g["hl_pin_dia_mm"], g["interface_hole_pitch_mm"], g["interface_pin_dia_mm"]
BASE_L, BASE_W = g["base_module_mm"]
STATION_PITCH, L_MAX = g["station_pitch_max_mm"], g["length_max_mm"]
ARCS, ARC_L = g["arc_radii_mm"], g["arc_length_mm"]
MOD, STN = PRM["module"], PRM["station"]
PAD_X, SLIDE_STROKE, IDX_CLR = MOD["sled_pad_x_mm"], MOD["pitch_slide_stroke_mm"], MOD["index_pin_clearance_mm"]
H_FOOT, H_RAIL, H_CARR, H_YAW = STN["foot_mm"], STN["rail_mm"], STN["carriage_mm"], STN["yaw_plate_mm"]
Y_STROKE, TSLOT_Y = STN["y_stroke_mm"], STN["t_slot_y_mm"]
STATION_FLOOR = -45.0                                   # underside of column and Z-rail (yaw plate top)
BASE_TOP = STATION_FLOOR - (H_FOOT + H_RAIL + H_CARR + H_YAW)

def T(y_in, t_in):  # (half-width in, depth from top in) -> (Y, Z) mm, Z=0 at tang blade tip
    return (y_in * 25.4, (5.0 - t_in) * 25.4)

# Section per the supplied sketch: clevis on top with an open slot up to the shoulders,
# expanding-tube cavity = slot above the tang, tang enters from below, pins low in the legs.
T_SHOULDER, T_FULL, T_SLOT, T_TANG, T_LEG, T_PIN = (sec[k] for k in ("t_shoulder", "t_full_width", "t_slot_top", "t_tang_top", "t_leg_bottom", "t_pin"))
W_OUT, W_SLOT, W_TANG, W_BLADE = sec["half_w_outer"], sec["half_w_slot"], sec["half_w_tang"], sec["half_w_neck"]
NOTCH_DEPTH_MM, NOTCH_HALF_H_MM = sec["notch_depth_mm"], sec["notch_half_height_mm"]
W_PC_OUT, W_PC_SLOT = plf["half_w_outer"], plf["half_w_slot"]
T_PC_TOP_BASE, T_PC_BOT_BASE = plf["t_slot_base_upper"], plf["t_slot_base_lower"]
T_BT, T_BB = plf["t_hole_row_upper"], plf["t_hole_row_lower"]
BLADE_PLF = plf["plf_blade_thickness"] * 25.4
Z_PIN = T(0, T_PIN)[1]; Y_FACE = W_OUT * 25.4
Z_LEG = T(0, T_LEG)[1]                       # bottom edge of the clevis legs = Z datum for the drill module
Z_LEDGE_GAP, DIAMOND_LAND = MOD["z_ledge_inner_gap_mm"], MOD["diamond_land_mm"]
Z_BT = T(0, T_BT)[1]; Z_BB = T(0, T_BB)[1]
Z_PCT, Z_PCB = T(0, T_PC_TOP_BASE)[1], T(0, T_PC_BOT_BASE)[1]
ZC = T(0, (T_SLOT + T_TANG) / 2)[1]          # notch height: mid cavity (placeholder)
Z_CAV0, Z_CAV1 = T(0, T_TANG)[1], T(0, T_SLOT)[1]
CLEVIS = [T(*p) for p in [(-W_PC_OUT,0),(-W_PC_SLOT,0),(-W_PC_SLOT,T_PC_TOP_BASE),(W_PC_SLOT,T_PC_TOP_BASE),(W_PC_SLOT,0),(W_PC_OUT,0),(W_PC_OUT,1.30),(W_OUT,T_FULL),(W_OUT,T_LEG),(W_SLOT,T_LEG),(W_SLOT,T_SLOT),
          (-W_SLOT,T_SLOT),(-W_SLOT,T_LEG),(-W_OUT,T_LEG),(-W_OUT,T_FULL),(-W_PC_OUT,1.30)]]
TANG = [T(*p) for p in [(-0.115,T_TANG),(0.115,T_TANG),(W_TANG,T_TANG+0.04),(W_TANG,T_LEG+0.03),(0.12,3.85),(0.12,3.92),(W_PC_OUT,4.02),
        (W_PC_OUT,5.0),(W_PC_SLOT,5.0),(W_PC_SLOT,T_PC_BOT_BASE),(-W_PC_SLOT,T_PC_BOT_BASE),(-W_PC_SLOT,5.0),(-W_PC_OUT,5.0),(-W_PC_OUT,4.02),
        (-0.12,3.92),(-0.12,3.85),(-W_TANG,T_LEG+0.03),(-W_TANG,T_TANG+0.04)]]

def sweep(wp, length, R=None):
    if R is None:
        return wp.extrude(length / 2, both=True)
    deg = math.degrees(length / R)
    return wp.revolve(deg, (R, 0, 0), (R, 1, 0)).rotate((0, R, 0), (0, R, 1), -deg / 2)

def place_solid(sol, s, R=None):
    if R is None:
        return sol.translate(V(s, 0, 0))
    return sol.rotate(V(0, R, 0), V(0, R, 1), math.degrees(s / R))

def ycyl_solid(d, y0, y1, z, x=0.0):
    return cq.Solid.makeCylinder(d / 2, y1 - y0, V(x, y0, z), V(0, 1, 0))

def ycyl(d, y0, y1, z, x=0.0):
    return cq.Workplane().add(ycyl_solid(d, y0, y1, z, x))

def box(x0, x1, y0, y1, z0, z1):
    return cq.Workplane().box(x1 - x0, y1 - y0, z1 - z0).translate(((x0 + x1) / 2, (y0 + y1) / 2, (z0 + z1) / 2))

def holes_in(length):
    hl = [x for x in [12.5 + PITCH * k for k in range(-400, 400)] if abs(x) < length / 2 - 5]
    bl = [x for x in [25 + BLADE_PITCH * k for k in range(-200, 200)] if abs(x) < length / 2 - 5]
    return hl, bl

def cut_holes(w, xs, d, z, R):
    if not xs: return w
    comp = cq.Compound.makeCompound([place_solid(ycyl_solid(d, -20, 20, z), x, R) for x in xs])
    return w.cut(cq.Workplane().add(comp))

def clevis_member(length, R=None):
    b = sweep(cq.Workplane("YZ").polyline(CLEVIS).close(), length, R)
    for sg in (1, -1):  # V-notches on the outer walls beside the tube cavity (placeholder)
        y0, d = sg * (Y_FACE + 0.6), sg * NOTCH_DEPTH_MM
        h = NOTCH_HALF_H_MM
        b = b.cut(sweep(cq.Workplane("YZ").polyline([(y0, ZC+h), (sg*Y_FACE - d, ZC), (y0, ZC-h)]).close(), length + 2, R))
    hl, bl = holes_in(length)
    return cut_holes(cut_holes(b, hl, D_PIN, Z_PIN, R), bl, D_BLADE, Z_BT, R)

def tang_member(length, R=None):
    g = sweep(cq.Workplane("YZ").polyline(TANG).close(), length, R)
    hl, bl = holes_in(length)
    return cut_holes(cut_holes(g, hl, D_PIN, Z_PIN, R), bl, D_BLADE, Z_BB, R)

def tube_dummy(length, R=None):  # inert stand-in for the expanding tube, fills the cavity with clearance
    h = Z_CAV1 - Z_CAV0 - 1.5
    return sweep(cq.Workplane("YZ").center(0, (Z_CAV0 + Z_CAV1) / 2).slot2D(h, 2 * W_SLOT * 25.4 - 0.8, 90), length, R)

def plf_upper(length, R=None):  # PLF frame: 0.18 in blade into the upper FJA clevis, U-channel above (reference)
    t = BLADE_PLF / 2
    prof = [(-t, Z_PCT + 1.5), (t, Z_PCT + 1.5), (t, 132), (22, 132), (22, 172), (18, 172), (18, 136), (-18, 136), (-18, 172), (-22, 172), (-22, 132), (-t, 132)]
    w = sweep(cq.Workplane("YZ").polyline(prof).close(), length, R)
    _, bl = holes_in(length)
    return cut_holes(w, bl, D_BLADE, Z_BT, R)

def plf_lower(length, R=None):  # PLF frame: blade into the lower FJA clevis, U-channel below (reference)
    t = BLADE_PLF / 2
    prof = [(-t, Z_PCB - 1.5), (t, Z_PCB - 1.5), (t, -5), (22, -5), (22, -45), (18, -45), (18, -9), (-18, -9), (-18, -45), (-22, -45), (-22, -5), (-t, -5)]
    w = sweep(cq.Workplane("YZ").polyline(prof).close(), length, R)
    _, bl = holes_in(length)
    return cut_holes(w, bl, D_BLADE, Z_BB, R)

def keepout_seg():
    return sweep(cq.Workplane("YZ").center(0, (Z_CAV0 + Z_CAV1) / 2).rect(2 * Y_FACE + 4, Z_CAV1 - Z_CAV0 + 4), SEG)

def hl_pin():
    return ycyl(D_PIN, -Y_FACE, Y_FACE + 6.5, Z_PIN).union(ycyl(8.6, -Y_FACE - 2.5, -Y_FACE, Z_PIN))

def hl_collar():
    c = cq.Workplane("XZ").polygon(6, 10.0).extrude(-6.5).translate((0, Y_FACE, Z_PIN))
    return c.cut(ycyl(D_PIN, Y_FACE - 1, Y_FACE + 8, Z_PIN))

TT = BLADE_PLF / 2   # tooling tang half-thickness = PLF blade
def datum_tang():   # rigid PLF simulator: tooling tang into the upper FJA clevis, 2 mm air gap to the clevis tips
    t = box(-35, 35, -TT, TT, Z_PCT + 1.4, 129).union(box(-35, 35, -14, 14, 129, 145)).union(box(-20, 20, 14, 48, 133, 145))
    return t.cut(ycyl(D_BLADE, -15, 15, Z_BT, -25)).cut(ycyl(D_BLADE, -15, 15, Z_BT, 25))

def float_tang():   # PLF simulator on the Z-slide: tooling tang into the lower FJA clevis
    t = box(-35, 35, -TT, TT, -2, Z_PCB - 1.4).union(box(-35, 35, -14, 14, -14, -2))
    return t.cut(ycyl(D_BLADE, -15, 15, Z_BB, -25)).cut(ycyl(D_BLADE, -15, 15, Z_BB, 25))

def interface_pin(z):  # through clevis flange, tooling tang, flange; length follows the clevis width
    w = W_PC_OUT * 25.4 + 0.5
    return ycyl(D_BLADE, -w, w, z).union(ycyl(9, -w - 3, -w, z)).union(ycyl(3, -w - 8, -w - 3, z))

def z_slide():
    return box(-30, 30, -22, 22, -32, -14).union(ycyl(8, 22, 40, -23)).union(ycyl(14, 40, 46, -23))

def z_rail():
    return box(-35, 35, -10, 10, -45, -32).union(box(-35, 35, -18, 18, -45, -41))

def column():
    return box(-20, 20, 48, 78, -45, 145).union(box(-28, 28, 40, 86, -45, -38))

def base_module():  # bench module: ground top, 2 T-slots along X, glass scale in a groove, tapped grid, joint dowels
    z0 = BASE_TOP
    b = box(-BASE_L/2, BASE_L/2, -BASE_W/2, BASE_W/2, z0 - 20, z0)
    pts = [cq.Solid.makeCylinder(5, 30, V(x, y, z0 - 25), V(0, 0, 1))
           for x in [-675 + 150 * i for i in range(10)] for y in (-225, -75, 75, 225)]
    b = b.cut(cq.Workplane().add(cq.Compound.makeCompound(pts)))
    for xx in (-BASE_L/2 + 60, BASE_L/2 - 60):  # alignment dowel bores at module joints
        b = b.cut(cq.Workplane().add(cq.Solid.makeCylinder(6, 30, V(xx, -150, z0 - 25), V(0, 0, 1))))
    for y in TSLOT_Y:  # T-slots: 14 mm throat, 24 mm undercut
        b = b.cut(box(-BASE_L/2 - 1, BASE_L/2 + 1, y - 7, y + 7, z0 - 9, z0 + 1)).cut(box(-BASE_L/2 - 1, BASE_L/2 + 1, y - 12, y + 12, z0 - 16, z0 - 9))
    b = b.cut(box(-BASE_L/2 + 20, BASE_L/2 - 20, -64, -52, z0 - 4, z0 + 1))      # scale groove
    return b.union(box(-BASE_L/2 + 25, BASE_L/2 - 25, -62, -54, z0 - 4, z0 - 1.5))  # glass scale (X datum along the module)

def station_foot():  # clamps in the T-slots; readhead over the module scale gives X; carries the Y rails
    z0 = BASE_TOP; z1 = z0 + H_FOOT
    f = box(-55, 55, -70, 70 + Y_STROKE + 10, z0, z1)
    for y in TSLOT_Y:
        for x in (-47, 47):
            f = f.union(cq.Workplane().add(cq.Solid.makeCylinder(8, 6, V(x, y, z1), V(0, 0, 1))))     # T-bolt heads
    for x in (-30, 30):
        f = f.union(box(x - 8, x + 8, -65, 65 + Y_STROKE + 10, z1, z1 + H_RAIL))                      # Y guide rails
    f = f.union(box(-15, 15, -70, -48, z1, z1 + 10))                                                 # X readhead + display
    yb = 70 + Y_STROKE
    f = f.union(box(-14, 14, yb, yb + 10, z1, z1 + 26))                                              # micrometer block
    return f.union(ycyl(32, yb + 10, yb + 18, z1 + 16)).union(box(-12, 12, yb - 2, yb, z1 + H_RAIL, z1 + 26))  # handwheel

def y_carriage():  # rides the Y rails; set to the recipe sagitta with the micrometer, then clamped
    z0 = BASE_TOP + H_FOOT + H_RAIL
    return box(-40, 40, -45, 122, z0, z0 + H_CARR).union(box(-10, 10, 112, 122, z0, z0 + H_CARR + 6))

def yaw_plate():  # turns about the station origin (FJA centre plane), tangent screw + vernier, 4 clamp bolts in arc slots
    z0 = STATION_FLOOR - H_YAW
    p = box(-40, 40, -45, 100, z0, STATION_FLOOR)
    for x, y in ((-33, -38), (33, -38), (-33, 93), (33, 93)):
        p = p.union(cq.Workplane().add(cq.Solid.makeCylinder(4.5, 4, V(x, y, STATION_FLOOR), V(0, 0, 1))))
    p = p.union(box(-40, -20, 100, 106, z0, STATION_FLOOR))                       # vernier arc segment
    return p.cut(cq.Workplane().add(cq.Solid.makeCylinder(6, 4, V(0, 0, STATION_FLOOR - 3), V(0, 0, 1))))  # pivot mark

def sled():
    s = box(-32, 32, -50, -14, Z_PIN - 15, Z_PIN + 15)
    for x in (-PAD_X, PAD_X):  # Y datum: two hardened pads on the leg face, midway between holes
        s = s.union(box(x - 4, x + 4, -14, -Y_FACE, Z_PIN - 6.5, Z_PIN + 6.5))
    return s.cut(ycyl(12.05, -51, -13, Z_PIN))

def z_ledge_sled():  # removable insert under the sled: 2 hardened fingers hook under the near leg's bottom edge (Z datum)
    zb = Z_LEG - 5
    p = box(-PAD_X - 6, PAD_X + 6, -40, -14, zb, Z_PIN - 15)                       # mounting plate under the sled body
    for x in (-PAD_X, PAD_X):
        p = p.union(box(x - 4, x + 4, -14, -(W_SLOT * 25.4 + Z_LEDGE_GAP), zb, Z_LEG))
    for x in (-PAD_X - 1, PAD_X + 1):                                                # 2 screw heads (dowels hidden)
        p = p.union(cq.Workplane().add(cq.Solid.makeCylinder(3.5, 2.5, V(x, -30, zb - 2.5), V(0, 0, 1))))
    return p

def z_ledge_far():  # removable ledge on the C-bridge, far leg: third seating point, sets roll so the drill axis stays square
    zb = Z_LEG - 5; yb = BRIDGE_Y_IN
    p = box(-4, 4, W_SLOT * 25.4 + Z_LEDGE_GAP, yb, zb, Z_LEG)                      # finger under the far leg
    p = p.union(box(-10, 10, yb, yb + 10, zb, Z_PIN - 9))                            # block bolted to the bridge foot
    return p.union(cq.Workplane().add(cq.Solid.makeCylinder(3.5, 2.5, V(0, yb + 5, zb - 2.5), V(0, 0, 1))))

def slip_bushing():
    b = ycyl(12, -50, -15, Z_PIN).union(ycyl(20, -57, -50, Z_PIN)).union(box(8, 14, -57, -50, Z_PIN - 3, Z_PIN + 3))
    return b.cut(ycyl(4.9, -60, -10, Z_PIN))

def anvil():
    return box(-9, 9, Y_FACE, 18, Z_PIN - 7, Z_PIN + 7).union(ycyl(14, 18, 50, Z_PIN)).cut(ycyl(7, Y_FACE - 1, 30, Z_PIN))

BRIDGE_Y_IN = 50.0
def bridge():
    b = box(-20, 20, -50, -40, Z_PIN + 15, 165).union(box(-20, 20, -50, 60, 155, 165)).union(box(-20, 20, BRIDGE_Y_IN, 60, Z_PIN - 9, 165))
    return b.union(cq.Workplane().add(cq.Solid.makeTorus(10, 2.5, V(0, 5, 172), V(1, 0, 0))))

def pitch_rail():  # on the bridge: precision X slide, lead screw 1 mm/rev with 100-division handwheel, digital readout
    r = box(-45, 45, -40, -34, Z_BT - 10, Z_BT + 10)
    r = r.union(cq.Workplane().add(cq.Solid.makeCylinder(4, 125, V(-45, -31, Z_BT + 16), V(1, 0, 0))))
    r = r.union(cq.Workplane().add(cq.Solid.makeCylinder(16, 8, V(80, -31, Z_BT + 16), V(1, 0, 0))))
    return r.union(box(40, 78, -48, -38, Z_BT - 10, Z_BT + 8))

def index_head():  # rides the pitch slide; its pin drops into the nearest PLF interface (flight) hole = X and Z datum
    h = box(-15, 15, -34, -28, Z_BT - 10, Z_BT + 10).union(box(-12, 12, -28, -17, Z_BT - 12, Z_BT + 12))
    return h.cut(ycyl(D_BLADE + 0.05, -29, -16, Z_BT)).cut(box(-2.5, 2.5, -25, -20, Z_BT, Z_BT + 13))

def index_pin():  # diamond pin: lands bear only in X, flats clear the hole in Z, so it never fights the Z ledge
    d = D_BLADE - IDX_CLR
    p = ycyl(d, -27, -W_PC_SLOT * 25.4 + 2, Z_BT)
    for sg in (1, -1):
        p = p.cut(box(-4, 4, -17, -W_PC_SLOT * 25.4 + 3, Z_BT + sg * (DIAMOND_LAND / 2) + (0 if sg > 0 else -4), Z_BT + sg * (DIAMOND_LAND / 2) + (4 if sg > 0 else 0)))
    return p.union(box(-2, 2, -24, -21, Z_BT, Z_BT + 30)).union(box(-2, 2, -24, -10, Z_BT + 26, Z_BT + 30))

def drill_unit():
    d = ycyl(36, -150, -64, Z_PIN).union(ycyl(18, -64, -57, Z_PIN)).union(box(-12, 12, -140, -95, Z_PIN + 18, Z_PIN + 40))
    return d.union(ycyl(D_PIN - 0.3, -57, 12, Z_PIN))


# kind: seg (FJA member, repeated per 100 mm), hole (per HL hole), station, spin (station pin, s +/- 25),
#       base (per base module), module (drill module, one)
PARTS = [
 dict(id="clevis", name="Clevis member (separable)", kind="seg", col="#3cc93c", exp=[0,0,70], grp="FJA", mat="Al extrusion",
      note="Upper member with a PLF clevis on top. Open slot from the shoulders down; the part above the tang is the tube cavity, with V-notches on its walls (placeholder)."),
 dict(id="tang", name="Tang member", kind="seg", col="#3fb6f0", exp=[0,0,-70], grp="FJA", mat="Al extrusion",
      note="Lower member with a PLF clevis at the bottom; enters the clevis slot from below; pins pass through the legs and tang low in the lug band."),
 dict(id="plf_upper", name="PLF frame, upper (reference)", kind="seg", col="#c8b98a", exp=[0,0,200], grp="PLF (reference)", mat="Al frame",
      note="Fairing-side frame: blade into the clevis member's PLF clevis, bolted through the interface holes. Shown for fit check only."),
 dict(id="plf_lower", name="PLF frame, lower (reference)", kind="seg", col="#c8b98a", exp=[0,0,-200], grp="PLF (reference)", mat="Al frame",
      note="Fairing-side frame: blade into the tang member's PLF clevis. Shown for fit check only."),
 dict(id="tube", name="Inert tube dummy", kind="seg", col="#59606b", exp=[0,0,140], grp="FJA", mat="Polymer / Al, inert",
      note="Stand-in for the expanding tube during drilling; clearance all round so it adds no preload to the notch walls."),
 dict(id="hl_pin", name="Hi-Lite interference pin", kind="hole", col="#e0157f", exp=[0,-60,0], grp="FJA", mat="Ti 6Al-4V (typ.)",
      note="Simplified pin, 3/16 in placeholder diameter."),
 dict(id="hl_collar", name="Hi-Lite collar", kind="hole", col="#b0105f", exp=[0,60,0], grp="FJA", mat="Al / CRES (typ.)",
      note="Simplified hex collar, installed after the joint leaves the jig."),
 dict(id="base_module", name="Base module 1500 × 600", kind="base", col="#aeb6c2", exp=[0,0,-190], grp="Frame", mat="Cast Al tooling plate",
      note="Modules dowel together end to end: 1 for short parts, 6 for 7.5 m. For curved setups each module follows the arc."),
 dict(id="column", name="Datum column", kind="station", col="#7d8796", exp=[0,110,0], grp="Frame", mat="Steel",
      note="Carries the datum tooling tang. Two dowels (one round, one diamond) and four M10 bolts into the yaw plate, so it never moves relative to its Z-rail."),
 dict(id="station_foot", name="Station foot + Y rails", kind="foot", col="#6b7583", exp=[0,0,-150], grp="Frame", mat="Steel, ground",
      note="Clamps in the bench T-slots with four T-bolts. Its readhead over the module's glass scale sets X to the recipe value; carries the Y cross-slide rails, micrometer and handwheel."),
 dict(id="y_carriage", name="Y carriage (sagitta)", kind="yslide", col="#8f99a6", exp=[0,0,-120], grp="Frame", mat="Steel",
      note="Slides on the foot's rails across the bench; set to the recipe Y (sagitta) with the micrometer and digital readout, then clamped."),
 dict(id="yaw_plate", name="Yaw plate", kind="station", col="#a3acb8", exp=[0,0,-95], grp="Frame", mat="Steel",
      note="Turns about a pivot under the FJA centre plane, so rotation never shifts the part. Set with a tangent screw and vernier, then clamped with four bolts in arc slots."),
 dict(id="datum_tang", name="Datum tooling tang (rigid)", kind="station", col="#5d6775", exp=[0,0,120], grp="Interface stations", mat="Tool steel",
      note="Simulates the upper PLF frame blade: 0.18 in thick, same depth and hole pattern. Goes into the clevis's PLF clevis, located only by the interface pins."),
 dict(id="pin_top", name="Interface pin, upper", kind="spin", col="#c9a227", exp=[0,-80,120], grp="Interface stations", mat="Hardened steel",
      note="Pin through the upper PLF clevis and the tooling tang, two per station."),
 dict(id="float_tang", name="Float tooling tang", kind="station", col="#4f5866", exp=[0,0,-95], grp="Interface stations", mat="Tool steel",
      note="Simulates the lower PLF frame blade in the tang's PLF clevis; rides the Z-slide and locks at zero load."),
 dict(id="pin_bot", name="Interface pin, lower", kind="spin", col="#c9a227", exp=[0,-80,-95], grp="Interface stations", mat="Hardened steel",
      note="Pin through the lower PLF clevis and the tooling tang, two per station."),
 dict(id="z_slide", name="Z-slide carriage + lock", kind="station", col="#8a93a1", exp=[0,0,-130], grp="Interface stations", mat="Steel",
      note="Free in Z while seating, then locked with a dial showing no movement."),
 dict(id="z_rail", name="Z-slide rail block", kind="station", col="#9aa3af", exp=[0,0,-160], grp="Interface stations", mat="Steel",
      note="Dowelled and bolted to the yaw plate next to the column."),
 dict(id="sled", name="Bushing sled, 2 chord pads", kind="module", col="#ff6a1a", exp=[0,-90,0], grp="Drill module", mat="Steel, hardened pads",
      note="Y datum: two hardened pads on the clevis leg face, midway between holes, keep the drill axis radial at any radius. Contacts only the lug band."),
 dict(id="slip_bushing", name="Slip bushing", kind="module", col="#d9b44a", exp=[0,-150,0], grp="Drill module", mat="Hardened steel",
      note="Swap drill and ream bushings; size to pilot and final hole."),
 dict(id="z_ledge_sled", name="Z ledge insert, sled side", kind="module", col="#ff8c3a", exp=[0,-60,-60], grp="Drill module", mat="Hardened tool steel",
      note="Removable: 2 dowels + 2 screws under the sled. Two fingers hook under the near clevis leg's bottom edge; with the far ledge they give 3-point Z seating. Swap for worn inserts, another profile, or a shimmed edge distance."),
 dict(id="z_ledge_far", name="Z ledge insert, far side", kind="module", col="#ff8c3a", exp=[0,60,-60], grp="Drill module", mat="Hardened tool steel",
      note="Removable: dowelled and screwed to the C-bridge foot. One finger under the far leg's bottom edge, the third seating point, so the drill axis stays square to the joint in roll."),
 dict(id="anvil", name="Thrust anvil + exit bushing", kind="module", col="#e0701f", exp=[0,90,0], grp="Drill module", mat="Hardened steel",
      note="Coaxial with the drill so thrust stays in the lug band; spring-set contact."),
 dict(id="bridge", name="Module C-bridge", kind="module", col="#c75a12", exp=[0,0,140], grp="Drill module", mat="Al / steel",
      note="Closes the thrust loop over the blade; hangs from a balancer. Carries the pitch slide, so the drill position comes from the index pin, not from the bench."),
 dict(id="pitch_rail", name="Pitch slide, screw + readout", kind="module", col="#a0451a", exp=[0,-60,60], grp="Drill module", mat="Steel, cross-roller slide",
      note="Sets the drill offset from the index pin: lead screw 1 mm/rev, 0.01 mm handwheel, digital readout, clamp. Stroke ±30 mm covers any offset to the nearest flight hole (50 mm pitch)."),
 dict(id="index_head", name="Index head (on pitch slide)", kind="index", col="#d46a1a", exp=[0,-80,80], grp="Drill module", mat="Hardened steel",
      note="Rides the pitch slide; holds the index pin opposite the nearest PLF interface hole."),
 dict(id="index_pin", name="Index pin", kind="index", col="#c9a227", exp=[0,-110,80], grp="Drill module", mat="Hardened steel, ground",
      note="Slip fit in the PLF interface (flight) hole: fixes the module in X and Z on the part's own hole pattern, so pitch errors never add up."),
 dict(id="drill", name="Drill unit (reference)", kind="module", col="#2f3540", exp=[0,-230,0], grp="Drill module", mat="Reference only",
      note="Power-feed drill envelope for clearance only."),
]
FUNCS = dict(hl_pin=hl_pin, hl_collar=hl_collar, base_module=base_module, column=column, datum_tang=datum_tang,
             pin_top=lambda: interface_pin(Z_BT), float_tang=float_tang, pin_bot=lambda: interface_pin(Z_BB),
             z_slide=z_slide, z_rail=z_rail, sled=sled, station_foot=station_foot, y_carriage=y_carriage, yaw_plate=yaw_plate,
             pitch_rail=pitch_rail, z_ledge_sled=z_ledge_sled, z_ledge_far=z_ledge_far, index_head=index_head, index_pin=index_pin, slip_bushing=slip_bushing, anvil=anvil, bridge=bridge, drill=drill_unit)

def step(w, path):
    cq.exporters.export(w, path, exportType="STEP")

def mesh(w, tol=0.08):
    verts, tris = [], []
    for so in w.solids().vals():
        vs, ts = so.tessellate(tol, 0.25)
        o = len(verts); verts += [(v.x, v.y, v.z) for v in vs]; tris += [(a+o, b+o, c+o) for a, b, c in ts]
    return verts, tris

def b64(fmt, arr):
    return base64.b64encode(struct.pack("<%d%s" % (len(arr), fmt), *arr)).decode()

def enc(w):
    v, t = mesh(w)
    return dict(p=b64("f", [c for xyz in v for c in xyz]), i=b64("I", [c for tri in t for c in tri]))

MEMBERS = {"clevis": clevis_member, "tang": tang_member, "tube": tube_dummy, "plf_upper": plf_upper, "plf_lower": plf_lower}
if ARGS.list:
    print("\n".join(f"{p['id']:14s} {p['kind']:8s} {p['name']}" for p in PARTS)); sys.exit()
ONLY = set(x for x in ARGS.only.split(",") if x) or {p["id"] for p in PARTS}
VAR = set(ARGS.variants.split(","))
_cache = {}
def member(pid, L, R=None):
    k = (pid, L, R)
    if k not in _cache: _cache[k] = MEMBERS[pid](L, R)
    return _cache[k]

def seg_files(pid):
    out = [["Repeat segment, 100 mm", f"{pid}_segment_100mm.step", "segment", None, SEG],
           [f"Straight, {L_MAX/1000:g} m", f"{pid}_straight_{L_MAX:.0f}mm.step", "straight", None, L_MAX]]
    out += [[f"R {R/1000:g} m, {ARC_L/1000:g} m arc", f"{pid}_R{R}_arc{ARC_L:.0f}mm.step", "arcs", R, ARC_L] for R in ARCS]
    return out

geoms, cat, objs = {}, [], {}
for p in PARTS:
    e = {k: p[k] for k in ("id", "name", "kind", "col", "exp", "grp", "mat", "note")}
    if p["kind"] == "seg":
        seg = member(p["id"], SEG); geoms[p["id"]] = enc(seg)
        for lab, fn, var, R, L in seg_files(p["id"]):
            if p["id"] in ONLY and var in VAR:
                step(seg if var == "segment" else member(p["id"], L, R), f"{OUT}/step/{fn}")
        e["step"] = [[lab, fn] for lab, fn, *_ in seg_files(p["id"]) if os.path.exists(f"{OUT}/step/{fn}")]
        bb = seg.val().BoundingBox(); e["bbox"] = [None, round(bb.ylen, 1), round(bb.zlen, 1)]
    else:
        w = FUNCS[p["id"]](); objs[p["id"]] = w; geoms[p["id"]] = enc(w)
        fn = f"{p['id']}.step"
        if p["id"] in ONLY: step(w, f"{OUT}/step/{fn}")
        e["step"] = [["Part", fn]] if os.path.exists(f"{OUT}/step/{fn}") else []
        bb = w.val().BoundingBox(); e["bbox"] = [round(bb.xlen, 1), round(bb.ylen, 1), round(bb.zlen, 1)]
        e["c"] = [round((bb.xmin + bb.xmax) / 2, 1), round((bb.ymin + bb.ymax) / 2, 1), round((bb.zmin + bb.zmax) / 2, 1)]
    cat.append(e); print("done", p["id"], flush=True)
geoms["keepout"] = enc(keepout_seg())

# ---------------- layout rules (mirrored in the viewer) ----------------
def layout(L):
    hl, bl = holes_in(L)
    ns = max(3, math.ceil((L - 200) / STATION_PITCH) + 1)
    st = sorted({round((-L/2 + 100 + (L - 200) * i / (ns - 1)) / 50) * 50 for i in range(ns)})
    nb = max(1, math.ceil((L + 200) / BASE_L))
    bases = [(k - (nb - 1) / 2) * BASE_L for k in range(nb)]
    ok = [x for x in hl if all(abs(x - s) >= 75 for s in st)]
    mod = min(ok, key=lambda x: abs(x - L / 5)) if ok else 0
    return hl, st, bases, mod

def nearest_flight(x):  # PLF interface (flight) holes sit at 25 + 50k
    return round((x - 25) / BLADE_PITCH) * BLADE_PITCH + 25

def loc(s, R):
    if R is None:
        return cq.Location(V(s, 0, 0))
    th = s / R
    return cq.Location(V(R * math.sin(th), R * (1 - math.cos(th)), 0), V(0, 0, 1), math.degrees(th))

def assembly(L, R, name, only=None):
    hl, st, bases, mod = layout(L)
    a = cq.Assembly(name=name)
    col = lambda p: cq.Color(*[int(p["col"][i:i+2], 16) / 255 for i in (1, 3, 5)])
    for p in PARTS:
        k = p["kind"]
        if only is not None and p["id"] not in only: continue
        if only is None and p["id"].startswith("plf_"): continue
        if k == "seg":
            w = member(p["id"], L, R)
            a.add(w, name=p["id"], color=col(p)); continue
        w = objs[p["id"]]
        if k in ("foot", "yslide"):  # on the bench module, not rotated with the part: X along the module scale, Y = sagitta
            locs = []
            for s in st:
                sb = min(bases, key=lambda b: abs(s - b))
                xl, yl = (s - sb, 0.0) if R is None else (R * math.sin((s - sb) / R), R * (1 - math.cos((s - sb) / R)))
                locs.append(loc(sb, R) * cq.Location(V(xl, yl if k == "yslide" else 0.0, 0)))
        else:
            xs = {"hole": hl, "station": st, "spin": [s + d for s in st for d in (-25, 25)], "base": bases, "module": [mod],
                  "index": [nearest_flight(mod)]}[k]
            locs = [loc(s, R) for s in xs]
        sub = cq.Assembly(name=p["id"])
        for i, lc in enumerate(locs):
            sub.add(w, name=f"{p['id']}_{i+1}", loc=lc, color=col(p))
        a.add(sub)
    return a

assys = []
FIT = {"clevis", "tang", "tube", "hl_pin", "hl_collar", "plf_upper", "plf_lower"}
R0 = min(ARCS)
for L, R, nm, lab, only in [(L_MAX, None, f"ASSY_straight_{L_MAX:.0f}mm", f"Jig assembly, straight {L_MAX/1000:g} m", None),
                            (ARC_L, R0, f"ASSY_R{R0}_arc{ARC_L:.0f}mm", f"Jig assembly, R {R0/1000:g} m arc {ARC_L/1000:g} m", None),
                            (ARC_L, R0, f"FITCHECK_FJA_PLF_R{R0}_arc{ARC_L:.0f}mm", f"FJA + PLF fit check, R {R0/1000:g} m", FIT)]:
    if ARGS.assy:
        assembly(L, R, nm, only).export(f"{OUT}/step/{nm}.step"); print("assy", nm, flush=True)
    if os.path.exists(f"{OUT}/step/{nm}.step"): assys.append([lab, nm + ".step"])

json.dump(dict(sec=dict(clevis=CLEVIS, tang=TANG, tt=[TT, Z_PCT + 1.4, 129, -2, Z_PCB - 1.4], zbt=Z_BT, zbb=Z_BB, zpin=Z_PIN, zleg=Z_LEG, yface=Y_FACE, padx=PAD_X, zc=ZC, cav=[Z_CAV0, Z_CAV1]), geoms=geoms, parts=cat, assemblies=assys, seg=SEG, pitch=PITCH, zpin=Z_PIN,
               base=[BASE_L, BASE_W], baseTop=BASE_TOP, stationPitch=STATION_PITCH, lmax=L_MAX),
          open(f"{OUT}/model.json", "w"), separators=(",", ":"))
print("ok")
