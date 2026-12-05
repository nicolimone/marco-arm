"""Covers for link 1 (Marco): two thin panels between the legs, flush with their edges.
  - cover_back  : long panel on the side away from the elbow bend; the cables run under it, flat and
                  side by side, held in combs on its underside
  - cover_front : short panel on the side the forearm folds toward; it stops before the distal spacer,
                  because the folded forearm reaches that spacer
Both sit between the legs (friction fit) and are screwed into the spacers with 2.2 mm self-tapping
screws through pads that rest on the spacer faces (pilot holes drilled with the link assembled).
Link frame as in 30_link1.py: shoulder axis = X, link along +Y, legs 30 high (Z -15..15)."""
from pathlib import Path
import runpy
from build123d import *

HERE = Path(__file__).resolve().parent
CAD = HERE.parent
_l1 = runpy.run_path(str(HERE / "30_link1.py"), run_name="lib")
H, x_horn_in, x_pin_in = _l1["H"], _l1["x_horn_in"], _l1["x_pin_in"]
SPACER_Y, SPACER_DY, SPACER_H = _l1["SPACER_Y"], _l1["SPACER_DY"], _l1["SPACER_H"]
INSERT_DEPTH = _l1["INSERT_DEPTH"]

INNER_W = x_pin_in - x_horn_in          # 40.5 between the legs
STEP = (H - SPACER_H) / 2               # 5.0: leg edge -> spacer face
T = 1.6                                 # panel thickness
SIDE_C = 0.15                           # clearance per side against the legs (friction fit)
W = INNER_W - 2 * SIDE_C
xc = (x_horn_in + x_pin_in) / 2         # -1.75: middle between the legs
PAD_H = STEP - T                        # 3.4: pad under the panel down to the spacer face

# panel ends along the link
BACK_Y = (15.0, 125.0)                  # 125: the forearm's round end (R 13 around the elbow axis) starts at 127
FRONT_Y = (15.0, 80.0)                  # stops 3 mm before the distal spacer (83..97)

# screws: one per side of each spacer, kept off the brass inserts (they sit in the middle of the
# spacer, 7 mm deep from each leg), so the screw goes in 4.2 mm from the spacer's shoulder-side face
SCREW_D = 2.5                           # clearance for a 2.2 self-tapping screw
CSK_D = 4.6                             # countersink at the visible face
PAD_W, PAD_L = 6.5, 6.0
SCREW_X = (x_horn_in + 3.6, x_pin_in - 3.6)                   # inside the insert zone in X ...
def screw_y(ys): return ys - SPACER_DY / 2 + 2.8               # ... but 4.2 mm off the insert in Y

# combs for the cables (under the back panel only): slots for, from the horn leg side,
# MZ996 elbow cable, wrist and gripper 9 g cables, the elbow pot wire, one spare
SLOTS = (4.6, 3.8, 3.8, 1.8, 4.6)
TOOTH = 1.2
COMB_H = 3.0
COMB_L = 6.0
COMB_Y = (26.0, 68.0)                  # before the shoulder exit and between the spacers (not near the elbow:
                                        # the elbow servo tabs sit 3.4 mm under the panel there)


def panel(y0, y1, spacers, combs):
    """Panel in the link frame, visible face at Z = +STEP+SPACER_H/2 (= leg edge), pads and combs below."""
    z_top = H / 2
    p = Pos(xc, (y0 + y1) / 2, z_top - T / 2) * Box(W, y1 - y0, T)
    p = chamfer(p.edges().group_by(Axis.Z)[-1], 0.4)           # soft visible edges
    for ys in spacers:
        for x in SCREW_X:
            y = screw_y(ys)
            px = min(max(x, x_horn_in + SIDE_C + PAD_W / 2), x_pin_in - SIDE_C - PAD_W / 2)
            p += Pos(px, y, z_top - T - PAD_H / 2) * Box(PAD_W, PAD_L, PAD_H)
            p -= Pos(x, y, 0) * Cylinder(SCREW_D / 2, H)
            p -= Pos(x, y, z_top) * Cone(SCREW_D / 2, CSK_D / 2 + 0.1, (CSK_D - SCREW_D) / 2 + 0.1,
                                         align=(Align.CENTER, Align.CENTER, Align.MAX))
    comb_w = sum(SLOTS) + TOOTH * (len(SLOTS) + 1)
    for yc in combs:
        x = xc - comb_w / 2
        for s in (0,) + SLOTS:
            x += s
            p += Pos(x + TOOTH / 2, yc, z_top - T - COMB_H / 2) * Box(TOOTH, COMB_L, COMB_H)
            x += TOOTH
    return p


cover_back = panel(*BACK_Y, SPACER_Y, COMB_Y)
cover_front = panel(*FRONT_Y, SPACER_Y[:1], ())


def to_bed(part):
    """Visible face down on the bed (smooth face), pads and combs up."""
    q = Rot(180, 0, 0) * part
    bb = q.bounding_box()
    return Pos(-bb.center().X, -bb.center().Y, -bb.min.Z) * q


if __name__ == "__main__":
    export_step(Compound([cover_back, mirror(cover_front, Plane.XY)]), CAD / "step" / "35_link1_covers.step")
    for name, part in (("back", cover_back), ("front", cover_front)):
        export_stl(to_bed(part), CAD / "stl" / f"35_link1_cover_{name}.stl")
        bb = part.bounding_box()
        print(f"cover_{name}: {bb.size.X:.1f} x {bb.size.Y:.1f} x {bb.size.Z:.1f}  ({part.volume / 1000 * 1.24:.1f} g)")
    print(f"inner width {INNER_W:.1f}, panel width {W:.2f}, step {STEP:.1f}, pad {PAD_H:.1f}, "
          f"screws X {SCREW_X[0]:.1f} / {SCREW_X[1]:.1f}, Y {[round(screw_y(y), 1) for y in SPACER_Y]}")
