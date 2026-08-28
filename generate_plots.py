"""
Generate figures for the EV Motor Mount topology optimization report:
  1. Boundary condition / load schematic
  2. Convergence history (compliance & volume fraction vs iteration)
  3. Final topology-optimized material density map
  4. Von Mises stress map on the optimized shape
  5. Baseline (solid) vs optimized shape side-by-side comparison
"""
import numpy as np
import matplotlib.pyplot as plt
import matplotlib.patches as mpatches
from matplotlib.patches import FancyArrow, Circle
import json, csv

datadir = "/home/claude/motor_mount/data"
outdir = "/home/claude/motor_mount/outputs"

with open(f"{datadir}/results_summary.json") as f:
    S = json.load(f)

Lx, Ly, t = np.array(S["domain_mm"]) / 1000.0
nelx, nely = S["mesh"]
xPhys = np.load(f"{datadir}/xPhys.npy")
dens = xPhys.reshape(nelx, nely).T  # (nely, nelx); e = i*nely+j -> C-order reshape

hist_it, hist_c, hist_v, hist_ch = [], [], [], []
with open(f"{datadir}/optimization_history.csv") as f:
    r = csv.DictReader(f)
    for row in r:
        hist_it.append(int(row["iteration"]))
        hist_c.append(float(row["compliance"]))
        hist_v.append(float(row["volume_fraction"]))
        hist_ch.append(float(row["max_change"]))

plt.rcParams.update({"font.size": 10, "figure.dpi": 150})

# ------------------------------------------------------------------
# 1. Boundary condition schematic
# ------------------------------------------------------------------
fig, ax = plt.subplots(figsize=(7, 4.5))
ax.add_patch(mpatches.Rectangle((0, 0), Lx*1000, Ly*1000, fill=True,
                                 facecolor="#cfd8e3", edgecolor="k", linewidth=1.5))
# fixed edge hatching (chassis bolted flange)
for yy in np.linspace(0, Ly*1000, 14):
    ax.plot([-4, 0], [yy, yy+3], color="k", linewidth=0.8)
ax.text(-14, Ly*500, "Fixed\n(bolted to\nchassis)", ha="center", va="center", fontsize=8)

j_top_c, j_bot_c = 0.15, 0.85
y_top, y_bot = j_top_c*Ly*1000, j_bot_c*Ly*1000
for y, lbl_dy in [(y_top, 14), (y_bot, -14)]:
    ax.add_patch(Circle((Lx*1000, y), 2.2, facecolor="white", edgecolor="k", zorder=5))
    ax.annotate("", xy=(Lx*1000, y-18), xytext=(Lx*1000, y),
                arrowprops=dict(arrowstyle="-|>", color="crimson", lw=2))
    sign = 1 if y == y_top else -1
    ax.annotate("", xy=(Lx*1000+16*sign, y), xytext=(Lx*1000, y),
                arrowprops=dict(arrowstyle="-|>", color="royalblue", lw=2))

ax.text(Lx*1000+2, y_top-22, "F_weight/2", color="crimson", fontsize=8)
ax.text(Lx*1000+18, y_bot+3, "torque\nreaction", color="royalblue", fontsize=8)
ax.text(Lx*1000+2, y_bot-22, "F_weight/2", color="crimson", fontsize=8)

ax.set_xlim(-30, Lx*1000+45)
ax.set_ylim(-15, Ly*1000+15)
ax.set_aspect("equal")
ax.set_title("Design Domain & Boundary Conditions\nEV Motor Mount Bracket (150 x 90 x 7 mm, Al 6061-T6)")
ax.set_xlabel("mm"); ax.set_ylabel("mm")
plt.tight_layout()
plt.savefig(f"{outdir}/01_boundary_conditions.png")
plt.close()

# ------------------------------------------------------------------
# 2. Convergence history
# ------------------------------------------------------------------
fig, ax1 = plt.subplots(figsize=(7, 4.2))
ax1.plot(hist_it, hist_c, color="#1f4e79", linewidth=2, label="Compliance (strain energy)")
ax1.set_xlabel("Iteration"); ax1.set_ylabel("Compliance", color="#1f4e79")
ax1.tick_params(axis='y', labelcolor="#1f4e79")
ax2 = ax1.twinx()
ax2.plot(hist_it, hist_v, color="#c0392b", linewidth=2, linestyle="--", label="Volume fraction")
ax2.set_ylabel("Volume fraction", color="#c0392b")
ax2.tick_params(axis='y', labelcolor="#c0392b")
ax1.set_title("Topology Optimization Convergence History")
fig.tight_layout()
plt.savefig(f"{outdir}/02_convergence_history.png")
plt.close()

# ------------------------------------------------------------------
# 3. Final density (topology) map
# ------------------------------------------------------------------
fig, ax = plt.subplots(figsize=(7, 4.5))
im = ax.imshow(1 - dens, cmap="gray", extent=[0, Lx*1000, 0, Ly*1000], origin="lower", vmin=0, vmax=1)
ax.set_title(f"Optimized Material Distribution\n(volume fraction = {S['results']['final_volume_fraction']:.2f}, "
             f"{S['results']['weight_reduction_pct']:.1f}% weight reduction)")
ax.set_xlabel("mm"); ax.set_ylabel("mm")
plt.tight_layout()
plt.savefig(f"{outdir}/03_topology_density_map.png")
plt.close()

# ------------------------------------------------------------------
# 4. Von Mises stress map (recomputed here for plotting, on solid regions)
# ------------------------------------------------------------------
# Re-run a quick FE post-process purely for visualization (reuse saved arrays)
import scipy.sparse as sp
from scipy.sparse.linalg import spsolve

E0 = S["E_Pa"]; nu = S["nu"]; Emin = 1e-9*E0
ex_, ey_ = Lx/nelx, Ly/nely

def element_stiffness(E, nu, ex, ey, t):
    k = np.array([
        1/2 - nu/6, 1/8 + nu/8, -1/4 - nu/12, -1/8 + 3*nu/8,
        -1/4 + nu/12, -1/8 - nu/8, nu/6, 1/8 - 3*nu/8])
    KE = E*t/(1-nu**2)*np.array([
        [k[0],k[1],k[2],k[3],k[4],k[5],k[6],k[7]],
        [k[1],k[0],k[7],k[6],k[5],k[4],k[3],k[2]],
        [k[2],k[7],k[0],k[5],k[6],k[3],k[4],k[1]],
        [k[3],k[6],k[5],k[0],k[7],k[2],k[1],k[4]],
        [k[4],k[5],k[6],k[7],k[0],k[1],k[2],k[3]],
        [k[5],k[4],k[3],k[2],k[1],k[0],k[7],k[6]],
        [k[6],k[3],k[4],k[1],k[2],k[7],k[0],k[5]],
        [k[7],k[2],k[1],k[4],k[3],k[6],k[5],k[0]]])
    return KE

KE = element_stiffness(1.0, nu, ex_, ey_, t)
nodenrs = np.arange((nelx+1)*(nely+1)).reshape(nelx+1, nely+1)
edofVec = 2*nodenrs[:-1, :-1].reshape(-1,1) + 2
edofMat = edofVec + np.array([0,1,2*nely+2,2*nely+3,2*nely+0,2*nely+1,-2,-1])
iK = np.kron(edofMat, np.ones((8,1))).flatten()
jK = np.kron(edofMat, np.ones((1,8))).flatten()
ndof = 2*(nelx+1)*(nely+1)

left_nodes = nodenrs[0, :]
fixeddofs = np.union1d(2*left_nodes, 2*left_nodes+1)
freedofs = np.setdiff1d(np.arange(ndof), fixeddofs)

loads = S["loads_N"]
F = np.zeros(ndof)
j_top_c, j_bot_c = int(0.15*nely), int(0.85*nely)
patch = 3
def patch_nodes(jc):
    js = np.clip(np.arange(jc-patch, jc+patch+1), 0, nely)
    return np.unique(nodenrs[-1, js])
top_patch, bot_patch = patch_nodes(j_top_c), patch_nodes(j_bot_c)
for n in top_patch:
    F[2*n+1] += -loads["vertical_each_bolt"]/len(top_patch)
    F[2*n]   += -loads["torque_couple_force"]/len(top_patch)
for n in bot_patch:
    F[2*n+1] += -loads["vertical_each_bolt"]/len(bot_patch)
    F[2*n]   += +loads["torque_couple_force"]/len(bot_patch)

penal = 3.0
xflat = xPhys  # already in correct e = i*nely+j ordering matching edofMat
sK = ((KE.flatten()[:,None]*(Emin + xflat**penal*(E0-Emin))).flatten(order='F'))
K = sp.coo_matrix((sK,(iK,jK)), shape=(ndof,ndof)).tocsc()
K = K[freedofs,:][:,freedofs]
U = np.zeros(ndof)
U[freedofs] = spsolve(K, F[freedofs])

Dmat = E0/(1-nu**2)*np.array([[1,nu,0],[nu,1,0],[0,0,(1-nu)/2]])
def B_matrix(ex, ey):
    dNdxi = np.array([-1,1,1,-1])*0.25
    dNdeta = np.array([-1,-1,1,1])*0.25
    dNdx = dNdxi*(2/ex); dNdy = dNdeta*(2/ey)
    Bm = np.zeros((3,8))
    for i in range(4):
        Bm[0,2*i]=dNdx[i]; Bm[1,2*i+1]=dNdy[i]; Bm[2,2*i]=dNdy[i]; Bm[2,2*i+1]=dNdx[i]
    return Bm
Bm = B_matrix(ex_, ey_)
Ue = U[edofMat]
strain = Ue @ Bm.T
stress = strain @ Dmat.T
vm = np.sqrt(stress[:,0]**2 - stress[:,0]*stress[:,1] + stress[:,1]**2 + 3*stress[:,2]**2)
vm_grid = vm.reshape(nelx, nely).T / 1e6  # MPa, (nely,nelx); e = i*nely+j -> C-order reshape
vm_masked = np.where(dens > 0.3, vm_grid, np.nan)

fig, ax = plt.subplots(figsize=(7.2, 4.5))
im = ax.imshow(vm_masked, cmap="jet", extent=[0, Lx*1000, 0, Ly*1000], origin="lower")
cb = plt.colorbar(im, ax=ax, shrink=0.85)
cb.set_label("von Mises stress (MPa)")
ax.set_title(f"Von Mises Stress Distribution (optimized topology)\n"
             f"Max = {S['results']['max_von_mises_MPa']:.1f} MPa | "
             f"Yield (Al 6061-T6) = {S['yield_MPa']:.0f} MPa | "
             f"FOS = {S['results']['factor_of_safety']:.2f}")
ax.set_xlabel("mm"); ax.set_ylabel("mm")
plt.tight_layout()
plt.savefig(f"{outdir}/04_von_mises_stress.png")
plt.close()

# ------------------------------------------------------------------
# 5. Baseline vs optimized comparison
# ------------------------------------------------------------------
fig, axs = plt.subplots(1, 2, figsize=(10, 4.5))
axs[0].imshow(np.zeros_like(dens), cmap="gray", vmin=0, vmax=1,
              extent=[0, Lx*1000, 0, Ly*1000], origin="lower")
axs[0].set_title(f"Baseline (solid) design\nMass = {S['results']['baseline_mass_g']:.1f} g")
axs[1].imshow(1-dens, cmap="gray", extent=[0, Lx*1000, 0, Ly*1000], origin="lower")
axs[1].set_title(f"Topology-optimized design\nMass = {S['results']['optimized_mass_g']:.1f} g "
                  f"(\u2193{S['results']['weight_reduction_pct']:.1f}%)")
for a in axs:
    a.set_xlabel("mm"); a.set_ylabel("mm")
plt.tight_layout()
plt.savefig(f"{outdir}/05_baseline_vs_optimized.png")
plt.close()

print("All figures saved to", outdir)
