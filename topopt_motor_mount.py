"""
Topology Optimization of a Lightweight EV Motor Mount Bracket
================================================================
Method   : SIMP (Solid Isotropic Material with Penalization)
Solver   : Plane-stress Q4 finite elements, Optimality Criteria update
Domain   : 2D projection of the motor mount plate (extruded to thickness t)
Material : Aluminum 6061-T6

This script performs:
  1. Static structural FE analysis of the initial (full/solid) design
  2. SIMP-based topology optimization to remove low-load material
  3. Post-processing: von Mises stress recovery, mass/weight reduction,
     factor of safety, and convergence plots

Author: (self project) EV Motor Mount Topology Optimization
"""

import numpy as np
import scipy.sparse as sp
from scipy.sparse.linalg import spsolve
import matplotlib.pyplot as plt
import json
import csv
import os

np.random.seed(0)

# ----------------------------------------------------------------------
# 1. PROBLEM / MATERIAL / GEOMETRY DEFINITION
# ----------------------------------------------------------------------

# --- Physical bracket dimensions (design domain envelope) ---
Lx = 0.150          # length,  m  (150 mm)
Ly = 0.090          # height,  m  (90 mm)
t  = 0.007          # thickness, m (7 mm) -- out-of-plane, plane-stress

# --- Material: Aluminum 6061-T6 ---
E0   = 68.9e9        # Young's modulus, Pa
Emin = 1e-9 * E0      # near-zero stiffness for "void"
nu   = 0.33
rho_mat = 2700.0      # kg/m^3
sigma_yield = 276e6   # Pa

# --- Design loads (representative, documented assumptions) ---
# EV traction motor mass ~ 35 kg -> weight = 343 N
# Dynamic/shock design factor (vibration + road shock, common practice 4-6g) = 5g
motor_mass = 35.0                     # kg
g = 9.81
dynamic_factor = 4.0
F_total_vertical = motor_mass * g * dynamic_factor   # N, split at 2 bolt points
F_vert_each = F_total_vertical / 2.0

# Torque reaction couple from motor (representative peak torque 150 Nm,
# reacted through the two right-edge mounting bolts separated by Ly)
T_motor = 150.0        # Nm, peak reaction torque
F_torque_couple = T_motor / Ly    # N (force couple = T / moment arm)

print(f"Design vertical load per bolt : {F_vert_each:.1f} N")
print(f"Torque reaction couple force  : {F_torque_couple:.1f} N")

# --- FE mesh (design domain discretization) ---
nelx, nely = 150, 90     # elements in x, y
ex, ey = Lx / nelx, Ly / nely

# --- SIMP parameters ---
volfrac = 0.72      # target material fraction -> ~28% weight reduction
penal   = 3.0
rmin    = 4.5        # density filter radius, in elements
move    = 0.2
max_iter = 100
tol_change = 0.01

ndof = 2 * (nelx + 1) * (nely + 1)

# ----------------------------------------------------------------------
# 2. ELEMENT STIFFNESS MATRIX (plane stress, bilinear Q4)
# ----------------------------------------------------------------------
def element_stiffness(E, nu, ex, ey, t):
    k = np.array([
        1/2 - nu/6, 1/8 + nu/8, -1/4 - nu/12, -1/8 + 3*nu/8,
        -1/4 + nu/12, -1/8 - nu/8, nu/6, 1/8 - 3*nu/8
    ])
    KE = E * t / (1 - nu**2) * np.array([
        [k[0], k[1], k[2], k[3], k[4], k[5], k[6], k[7]],
        [k[1], k[0], k[7], k[6], k[5], k[4], k[3], k[2]],
        [k[2], k[7], k[0], k[5], k[6], k[3], k[4], k[1]],
        [k[3], k[6], k[5], k[0], k[7], k[2], k[1], k[4]],
        [k[4], k[5], k[6], k[7], k[0], k[1], k[2], k[3]],
        [k[5], k[4], k[3], k[2], k[1], k[0], k[7], k[6]],
        [k[6], k[3], k[4], k[1], k[2], k[7], k[0], k[5]],
        [k[7], k[2], k[1], k[4], k[3], k[6], k[5], k[0]]
    ])
    return KE

KE = element_stiffness(1.0, nu, ex, ey, t)  # unit-E stiffness, scaled later by SIMP

# ----------------------------------------------------------------------
# 3. MESH CONNECTIVITY
# ----------------------------------------------------------------------
nodenrs = np.arange((nelx + 1) * (nely + 1)).reshape(nelx + 1, nely + 1)
edofVec = 2 * nodenrs[:-1, :-1].reshape(-1, 1) + 2
edofMat = edofVec + np.array([0, 1, 2*nely+2, 2*nely+3, 2*nely+0, 2*nely+1, -2, -1])

iK = np.kron(edofMat, np.ones((8, 1))).flatten()
jK = np.kron(edofMat, np.ones((1, 8))).flatten()

# ----------------------------------------------------------------------
# 4. BOUNDARY CONDITIONS (motor mount specific)
# ----------------------------------------------------------------------
# Fixed edge = bracket bolted flange onto the chassis/subframe (left edge, x=0)
left_nodes = nodenrs[0, :]
fixeddofs = np.union1d(2 * left_nodes, 2 * left_nodes + 1)

alldofs = np.arange(ndof)
freedofs = np.setdiff1d(alldofs, fixeddofs)

# Loads = motor bolted at the right edge (x=Lx), two bolt points near top & bottom.
# Each bolt load is spread over a small patch of nodes (bolt hole bearing patch)
# instead of a single node, to avoid an artificial FE point-load stress singularity.
F = np.zeros(ndof)
j_top_c = int(0.15 * nely)
j_bot_c = int(0.85 * nely)
patch = 3  # +/- nodes around the bolt centerline that share the load

def patch_nodes(j_center):
    js = np.clip(np.arange(j_center - patch, j_center + patch + 1), 0, nely)
    return np.unique(nodenrs[-1, js])

top_patch = patch_nodes(j_top_c)
bot_patch = patch_nodes(j_bot_c)

# vertical (weight) loads -- downward (-y), split across patch nodes
for n in top_patch:
    F[2*n + 1] += -F_vert_each / len(top_patch)
for n in bot_patch:
    F[2*n + 1] += -F_vert_each / len(bot_patch)
# torque reaction couple -- opposite horizontal (x) forces, split across patch nodes
for n in top_patch:
    F[2*n] += -F_torque_couple / len(top_patch)
for n in bot_patch:
    F[2*n] += +F_torque_couple / len(bot_patch)

# Passive solid "bosses" around bolt holes (non-designable, must stay solid)
passive = np.zeros((nely, nelx), dtype=bool)
def mark_passive_boss(cx, cy, r):
    for j in range(nely):
        for i in range(nelx):
            xc, yc = (i+0.5)*ex, (j+0.5)*ey
            if (xc-cx)**2 + (yc-cy)**2 <= r**2:
                passive[j, i] = True

mark_passive_boss(0.0, 0.15*Ly, 0.012)
mark_passive_boss(0.0, 0.85*Ly, 0.012)
mark_passive_boss(Lx, 0.15*Ly, 0.012)
mark_passive_boss(Lx, 0.85*Ly, 0.012)
passive_flat = passive.flatten(order='F')

# ----------------------------------------------------------------------
# 5. DENSITY FILTER (mesh-independency)
# ----------------------------------------------------------------------
nfilter = int(nelx * nely * ((2*(np.ceil(rmin)-1)+1)**2))
iH = np.zeros(nfilter); jH = np.zeros(nfilter); sH = np.zeros(nfilter)
cc = 0
for i1 in range(nelx):
    for j1 in range(nely):
        e1 = i1 * nely + j1
        imin, imax = max(i1 - int(np.ceil(rmin)) + 1, 0), min(i1 + int(np.ceil(rmin)), nelx)
        for i2 in range(imin, imax):
            jmin, jmax = max(j1 - int(np.ceil(rmin)) + 1, 0), min(j1 + int(np.ceil(rmin)), nely)
            for j2 in range(jmin, jmax):
                e2 = i2 * nely + j2
                fac = rmin - np.sqrt((i1-i2)**2 + (j1-j2)**2)
                if fac > 0:
                    iH[cc] = e1; jH[cc] = e2; sH[cc] = fac
                    cc += 1
H = sp.coo_matrix((sH[:cc], (iH[:cc], jH[:cc])), shape=(nelx*nely, nelx*nely)).tocsc()
Hs = np.array(H.sum(1)).flatten()

# ----------------------------------------------------------------------
# 6. OPTIMIZATION LOOP (SIMP + Optimality Criteria)
# ----------------------------------------------------------------------
x = np.full(nelx * nely, volfrac)
x[passive_flat] = 1.0
xPhys = x.copy()

history = {"iter": [], "compliance": [], "volfrac": [], "change": []}
loop, change = 0, 1.0

def solve_fe(xPhys):
    sK = ((KE.flatten()[:, None] * (Emin + xPhys**penal * (E0 - Emin))).flatten(order='F'))
    K = sp.coo_matrix((sK, (iK, jK)), shape=(ndof, ndof)).tocsc()
    K = K[freedofs, :][:, freedofs]
    U = np.zeros(ndof)
    U[freedofs] = spsolve(K, F[freedofs])
    return U

while change > tol_change and loop < max_iter:
    loop += 1
    U = solve_fe(xPhys)

    ce = (np.dot(U[edofMat], KE) * U[edofMat]).sum(1)
    obj = ((Emin + xPhys**penal * (E0 - Emin)) * ce).sum()
    dc = -penal * (E0 - Emin) * xPhys**(penal - 1) * ce
    dv = np.ones(nelx * nely)

    dc = np.asarray(H * (x * dc) / Hs / np.maximum(1e-3, x))
    dv = np.asarray(H * (dv) / Hs)

    # Optimality criteria update with bisection on Lagrange multiplier
    l1, l2 = 1e-9, 1e9
    xnew = x.copy()
    while (l2 - l1) / (l1 + l2) > 1e-3:
        lmid = 0.5 * (l1 + l2)
        xnew = np.maximum(0.0, np.maximum(x - move,
                np.minimum(1.0, np.minimum(x + move, x * np.sqrt(-dc / dv / lmid)))))
        xnew[passive_flat] = 1.0
        xPhys_try = np.asarray(H * xnew) / Hs
        if xPhys_try.sum() > volfrac * nelx * nely:
            l1 = lmid
        else:
            l2 = lmid
    xPhys = np.asarray(H * xnew) / Hs
    change = np.max(np.abs(xnew - x))
    x = xnew

    history["iter"].append(loop)
    history["compliance"].append(float(obj))
    history["volfrac"].append(float(xPhys.mean()))
    history["change"].append(float(change))
    if loop % 10 == 0 or loop == 1:
        print(f"it {loop:3d}  obj(compliance)={obj:10.4e}  vol={xPhys.mean():.3f}  change={change:.4f}")

print(f"Converged after {loop} iterations. Final volume fraction = {xPhys.mean():.4f}")

# ----------------------------------------------------------------------
# 7. FINAL FE SOLVE + STRESS RECOVERY
# ----------------------------------------------------------------------
U = solve_fe(xPhys)
Dmat = E0 / (1 - nu**2) * np.array([[1, nu, 0], [nu, 1, 0], [0, 0, (1-nu)/2]])
B = (1/(2*ex)) * np.array([  # strain-displacement at element center (avg over Q4)
    [-1, 0, 1, 0, 1, 0, -1, 0],
    [0, -1, 0, -1, 0, 1, 0, 1],
    [-1, -1, -1, 1, 1, 1, 1, -1]
]) * np.array([[ey/ex if False else 1]])  # placeholder, corrected below
# Proper B-matrix at element centroid for bilinear quad (xi=eta=0)
def B_matrix(ex, ey):
    dNdxi = np.array([-1, 1, 1, -1]) * 0.25
    dNdeta = np.array([-1, -1, 1, 1]) * 0.25
    dNdx = dNdxi * (2/ex)
    dNdy = dNdeta * (2/ey)
    Bm = np.zeros((3, 8))
    for i in range(4):
        Bm[0, 2*i] = dNdx[i]
        Bm[1, 2*i+1] = dNdy[i]
        Bm[2, 2*i] = dNdy[i]
        Bm[2, 2*i+1] = dNdx[i]
    return Bm

Bm = B_matrix(ex, ey)
Ue = U[edofMat]                      # (nel, 8)
strain = Ue @ Bm.T                   # (nel, 3)
stress = strain @ Dmat.T             # (nel, 3): sxx, syy, sxy
vm = np.sqrt(stress[:,0]**2 - stress[:,0]*stress[:,1] + stress[:,1]**2 + 3*stress[:,2]**2)

solid_mask = xPhys > 0.7   # evaluate stress only where material is retained
max_vm_solid = vm[solid_mask].max()
FOS = sigma_yield / max_vm_solid

max_disp = np.max(np.abs(U))

# ----------------------------------------------------------------------
# 8. MASS / WEIGHT REDUCTION
# ----------------------------------------------------------------------
elem_area = ex * ey
baseline_mass = nelx * nely * elem_area * t * rho_mat
optimized_mass = xPhys.sum() * elem_area * t * rho_mat
weight_reduction_pct = (1 - optimized_mass / baseline_mass) * 100

print(f"Baseline (solid) mass : {baseline_mass*1000:.1f} g")
print(f"Optimized mass        : {optimized_mass*1000:.1f} g")
print(f"Weight reduction      : {weight_reduction_pct:.1f} %")
print(f"Max von Mises stress  : {max_vm_solid/1e6:.1f} MPa")
print(f"Max displacement      : {max_disp*1000:.4f} mm")
print(f"Factor of Safety      : {FOS:.2f}")

# ----------------------------------------------------------------------
# 9. SAVE RESULTS / DATA
# ----------------------------------------------------------------------
outdir = "/home/claude/motor_mount/outputs"
datadir = "/home/claude/motor_mount/data"
os.makedirs(outdir, exist_ok=True)
os.makedirs(datadir, exist_ok=True)

# CSV of iteration history
with open(f"{datadir}/optimization_history.csv", "w", newline="") as f:
    w = csv.writer(f)
    w.writerow(["iteration", "compliance", "volume_fraction", "max_change"])
    for i in range(len(history["iter"])):
        w.writerow([history["iter"][i], history["compliance"][i],
                    history["volfrac"][i], history["change"][i]])

# CSV of element density field (for re-import / CAD reconstruction)
# xPhys is flattened with e = i*nely + j (i=x-index, j=y-index) -> C-order reshape
dens_grid = xPhys.reshape(nelx, nely).T  # (nely, nelx)
np.savetxt(f"{datadir}/density_field.csv", dens_grid, delimiter=",", fmt="%.4f")

# JSON summary of final results
summary = {
    "material": "Aluminum 6061-T6",
    "E_Pa": E0, "nu": nu, "yield_MPa": sigma_yield/1e6, "density_kg_m3": rho_mat,
    "domain_mm": [Lx*1000, Ly*1000, t*1000],
    "mesh": [nelx, nely],
    "volfrac_target": volfrac,
    "loads_N": {"vertical_each_bolt": F_vert_each, "torque_couple_force": F_torque_couple,
                "motor_mass_kg": motor_mass, "dynamic_factor_g": dynamic_factor,
                "peak_motor_torque_Nm": T_motor},
    "results": {
        "iterations": loop,
        "final_volume_fraction": float(xPhys.mean()),
        "baseline_mass_g": baseline_mass*1000,
        "optimized_mass_g": optimized_mass*1000,
        "weight_reduction_pct": weight_reduction_pct,
        "max_von_mises_MPa": max_vm_solid/1e6,
        "max_displacement_mm": max_disp*1000,
        "factor_of_safety": FOS
    }
}
with open(f"{datadir}/results_summary.json", "w") as f:
    json.dump(summary, f, indent=2)

# Save physical arrays needed by downstream scripts (STL export)
np.save(f"{datadir}/xPhys.npy", xPhys)
np.savez(f"{datadir}/mesh_params.npz", nelx=nelx, nely=nely, Lx=Lx, Ly=Ly, t=t)

print("\nSaved: optimization_history.csv, density_field.csv, results_summary.json, xPhys.npy")
