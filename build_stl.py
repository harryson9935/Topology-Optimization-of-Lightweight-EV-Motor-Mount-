"""
Convert the 2D SIMP density field into a real, watertight 3D solid (.stl)
representing the topology-optimized EV motor mount bracket.

Method: voxel-face ("Minecraft") meshing.
  1. Threshold + smooth the density field -> binary solid/void mask
  2. Cut 4 circular bolt holes into the mask
  3. For every solid cell: emit a top quad (z=t) and bottom quad (z=0)
  4. For every solid cell edge that borders a void cell (or the domain
     edge): emit a vertical side-wall quad
This guarantees a closed, watertight, manifold mesh with no dependency
on fragile polygon triangulation of non-convex multiply-connected shapes.
"""
import numpy as np
import json
import matplotlib.pyplot as plt

datadir = "/home/claude/motor_mount/data"
outdir = "/home/claude/motor_mount/outputs"

with open(f"{datadir}/results_summary.json") as f:
    S = json.load(f)
Lx, Ly, t = np.array(S["domain_mm"]) / 1000.0  # meters
nelx, nely = S["mesh"]
xPhys = np.load(f"{datadir}/xPhys.npy")
dens = xPhys.reshape(nelx, nely).T  # (nely, nelx)

# ----------------------------------------------------------------------
# 1. Threshold + light smoothing
# ----------------------------------------------------------------------
def box_blur(a, iters=2):
    out = a.copy()
    for _ in range(iters):
        p = np.pad(out, 1, mode='edge')
        out = (p[0:-2,0:-2]+p[0:-2,1:-1]+p[0:-2,2:]+
               p[1:-1,0:-2]+p[1:-1,1:-1]+p[1:-1,2:]+
               p[2:,0:-2]+p[2:,1:-1]+p[2:,2:]) / 9.0
    return out

dens_smooth = box_blur(dens, iters=2)
mask = dens_smooth > 0.5   # (nely, nelx) bool

# ----------------------------------------------------------------------
# 2. Cut bolt holes (rasterized) -- same 4 locations used in the FE model
# ----------------------------------------------------------------------
hole_r_mm = 3.5
hole_centers_mm = [
    (1.5, 0.15*Ly*1000), (1.5, 0.85*Ly*1000),
    (Lx*1000-1.5, 0.15*Ly*1000), (Lx*1000-1.5, 0.85*Ly*1000)
]
ex_mm, ey_mm = Lx*1000/nelx, Ly*1000/nely
xc_mm = (np.arange(nelx) + 0.5) * ex_mm
yc_mm = (np.arange(nely) + 0.5) * ey_mm
Xc, Yc = np.meshgrid(xc_mm, yc_mm)  # (nely, nelx)

n_holes_cut = 0
for (hx, hy) in hole_centers_mm:
    hole_mask = (Xc - hx)**2 + (Yc - hy)**2 <= hole_r_mm**2
    if np.any(hole_mask & mask):
        n_holes_cut += 1
    mask &= ~hole_mask

print(f"Solid cells: {mask.sum()} / {nelx*nely}  ({mask.mean()*100:.1f}% fill)")
print(f"Bolt holes cut: {n_holes_cut}")

# ----------------------------------------------------------------------
# 3. Voxel-face meshing
# ----------------------------------------------------------------------
ex, ey = Lx/nelx, Ly/nely  # element size in meters
triangles = []

def add_quad(p0, p1, p2, p3):
    """Add two triangles for quad p0-p1-p2-p3 (CCW order, given normal)."""
    triangles.append((p0, p1, p2))
    triangles.append((p0, p2, p3))

solid_idx = np.argwhere(mask)  # (j, i) pairs

for (j, i) in solid_idx:
    x0, x1 = i*ex, (i+1)*ex
    y0, y1 = j*ey, (j+1)*ey

    # top face (z = t), normal +z, CCW when viewed from +z
    add_quad((x0,y0,t), (x1,y0,t), (x1,y1,t), (x0,y1,t))
    # bottom face (z = 0), normal -z, CCW when viewed from -z
    add_quad((x0,y0,0), (x0,y1,0), (x1,y1,0), (x1,y0,0))

    # side walls where neighbor is void or out of domain
    # -x neighbor
    if i == 0 or not mask[j, i-1]:
        add_quad((x0,y0,0), (x0,y0,t), (x0,y1,t), (x0,y1,0))
    # +x neighbor
    if i == nelx-1 or not mask[j, i+1]:
        add_quad((x1,y0,0), (x1,y1,0), (x1,y1,t), (x1,y0,t))
    # -y neighbor
    if j == 0 or not mask[j-1, i]:
        add_quad((x0,y0,0), (x1,y0,0), (x1,y0,t), (x0,y0,t))
    # +y neighbor
    if j == nely-1 or not mask[j+1, i]:
        add_quad((x0,y1,0), (x0,y1,t), (x1,y1,t), (x1,y1,0))

triangles = np.array(triangles)
print(f"Total STL triangles: {len(triangles)}")

# ----------------------------------------------------------------------
# 4. Write binary STL (compact, robust, universally readable)
# ----------------------------------------------------------------------
import struct

def write_stl_binary(path, tris, name="motor_mount"):
    with open(path, "wb") as f:
        header = f"Topology-optimized EV motor mount ({name})".encode("ascii")
        f.write(header.ljust(80, b'\0')[:80])
        f.write(struct.pack("<I", len(tris)))
        for (v0, v1, v2) in tris:
            v0 = np.array(v0)*1000; v1 = np.array(v1)*1000; v2 = np.array(v2)*1000  # -> mm
            n = np.cross(v1 - v0, v2 - v0)
            norm = np.linalg.norm(n)
            n = n/norm if norm > 0 else np.array([0,0,1.0])
            f.write(struct.pack("<3f", *n))
            for v in (v0, v1, v2):
                f.write(struct.pack("<3f", *v))
            f.write(struct.pack("<H", 0))

stl_path = f"{outdir}/motor_mount_optimized.stl"
write_stl_binary(stl_path, triangles)
print(f"Saved binary STL: {stl_path}  ({len(triangles)} triangles)")

# ----------------------------------------------------------------------
# 5. Preview outline image (2D, for the report)
# ----------------------------------------------------------------------
fig, ax = plt.subplots(figsize=(7, 4.5))
ax.imshow(mask, cmap="Greys", extent=[0, Lx*1000, 0, Ly*1000], origin="lower")
ax.set_title("Final Solid Model (voxel mesh) with Bolt Holes Cut\n"
              f"{mask.sum()} solid cells -> extruded {t*1000:.0f} mm thick")
ax.set_xlabel("mm"); ax.set_ylabel("mm")
plt.tight_layout()
plt.savefig(f"{outdir}/06_cad_outline_with_holes.png")
plt.close()
print("Saved outline preview image.")
