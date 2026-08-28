# -*- coding: utf-8 -*-
"""
FreeCAD macro: Parametric EV Motor Mount Bracket
==================================================
Run this INSIDE FreeCAD (Macro -> Macros... -> Execute), or headless:
    freecadcmd freecad_motor_mount_macro.py

Builds two solid bodies in the active document:
  1. "MotorMount_Baseline"  - solid rectangular plate with 4 bolt holes
  2. "MotorMount_Optimized" - the same envelope with an X-brace rib
                              pattern removed (representing the
                              topology-optimization result), plus holes

Edit the PARAMETERS block to match a different topology-optimization
run (dimensions, hole positions, brace waist width, etc).

This gives you an editable, native FreeCAD (.FCStd) parametric model
you can further dress up (fillets, chamfers, draft, ribs) inside FreeCAD,
rather than the coarse STL exported directly from the density field.
"""

import FreeCAD as App
import Part
import math

# ----------------------------------------------------------------------
# PARAMETERS  (mm)  -- match the topology optimization run
# ----------------------------------------------------------------------
Lx = 150.0          # bracket length
Ly = 90.0            # bracket height
THK = 7.0            # thickness

HOLE_R = 3.5          # bolt hole radius
HOLE_EDGE_OFFSET = 1.5   # hole center distance from left/right edge
HOLE_Y_FRACTIONS = [0.15, 0.85]   # hole positions along height (fraction of Ly)

# X-brace void geometry (approximates the SIMP topology-optimization result:
# two triangular voids on the left/right, pinched to a narrow waist at center)
WAIST_WIDTH = 8.0        # width of the connecting waist at mid-length, mm
VOID_APEX_X = [27.0, 123.0]   # x-position where each triangular void comes to a point
FRAME_MARGIN = 4.0        # solid material kept along top/bottom edges at the voids

DOC_NAME = "MotorMount"

# ----------------------------------------------------------------------
doc = App.newDocument(DOC_NAME) if DOC_NAME not in [d.Name for d in App.listDocuments().values()] \
      else App.getDocument(DOC_NAME)

def hole_centers():
    centers = []
    for yf in HOLE_Y_FRACTIONS:
        y = yf * Ly
        centers.append((HOLE_EDGE_OFFSET, y))
        centers.append((Lx - HOLE_EDGE_OFFSET, y))
    return centers

def make_plate_with_holes(name):
    plate = Part.makeBox(Lx, Ly, THK)
    holes = []
    for (x, y) in hole_centers():
        cyl = Part.makeCylinder(HOLE_R, THK * 1.2, App.Vector(x, y, -THK * 0.1))
        holes.append(cyl)
    solid = plate
    for h in holes:
        solid = solid.cut(h)
    obj = doc.addObject("Part::Feature", name)
    obj.Shape = solid
    return obj

# ----------------------------------------------------------------------
# 1. Baseline (solid) design
# ----------------------------------------------------------------------
baseline = make_plate_with_holes("MotorMount_Baseline")

# ----------------------------------------------------------------------
# 2. Optimized design: cut two triangular "bowtie" voids representing the
#    material removed by the SIMP topology optimization result, leaving an
#    X-brace load path from the fixed (left) edge to the loaded (right)
#    bolt points.
# ----------------------------------------------------------------------
def triangular_void_polygon(apex_x, side):
    """side = 'left' or 'right' : which void (they mirror about x=Lx/2)."""
    mid_y = Ly / 2.0
    if side == "left":
        p1 = App.Vector(0.0, FRAME_MARGIN, 0)
        p2 = App.Vector(0.0, Ly - FRAME_MARGIN, 0)
        p3 = App.Vector(apex_x, mid_y + WAIST_WIDTH / 2.0, 0)
        p4 = App.Vector(apex_x, mid_y - WAIST_WIDTH / 2.0, 0)
    else:
        p1 = App.Vector(Lx, FRAME_MARGIN, 0)
        p2 = App.Vector(Lx, Ly - FRAME_MARGIN, 0)
        p3 = App.Vector(apex_x, mid_y + WAIST_WIDTH / 2.0, 0)
        p4 = App.Vector(apex_x, mid_y - WAIST_WIDTH / 2.0, 0)
    pts = [p1, p3, p4, p2, p1]
    wire = Part.makePolygon(pts)
    face = Part.Face(wire)
    return face.extrude(App.Vector(0, 0, THK))

left_void = triangular_void_polygon(VOID_APEX_X[0], "left")
right_void = triangular_void_polygon(VOID_APEX_X[1], "right")

plate = Part.makeBox(Lx, Ly, THK)
optimized_solid = plate.cut(left_void).cut(right_void)

for (x, y) in hole_centers():
    cyl = Part.makeCylinder(HOLE_R, THK * 1.2, App.Vector(x, y, -THK * 0.1))
    optimized_solid = optimized_solid.cut(cyl)

optimized = doc.addObject("Part::Feature", "MotorMount_Optimized")
optimized.Shape = optimized_solid

# ----------------------------------------------------------------------
# 3. Cosmetic fillets on the optimized design (avoid stress-raiser sharp
#    corners at the void boundary -- standard practice after topology
#    optimization / before manufacturing)
# ----------------------------------------------------------------------
try:
    edges_to_fillet = [e for e in optimized.Shape.Edges
                        if e.Length > 2.0 and e.Length < 60.0]
    filleted = optimized.Shape.makeFillet(2.0, edges_to_fillet)
    opt_filleted = doc.addObject("Part::Feature", "MotorMount_Optimized_Filleted")
    opt_filleted.Shape = filleted
except Exception as e:
    App.Console.PrintWarning(f"Fillet step skipped ({e}); use manually in FreeCAD GUI.\n")

doc.recompute()

# ----------------------------------------------------------------------
# 4. Export STEP + STL for downstream use (CAM, FEA re-import, printing)
# ----------------------------------------------------------------------
import Import
export_objs = [doc.getObject("MotorMount_Optimized")]
try:
    Import.export(export_objs, "/tmp/motor_mount_freecad.step")
    App.Console.PrintMessage("Exported STEP to /tmp/motor_mount_freecad.step\n")
except Exception as e:
    App.Console.PrintWarning(f"STEP export skipped: {e}\n")

doc.saveAs("/tmp/motor_mount_freecad.FCStd")
App.Console.PrintMessage("Saved FreeCAD document to /tmp/motor_mount_freecad.FCStd\n")
