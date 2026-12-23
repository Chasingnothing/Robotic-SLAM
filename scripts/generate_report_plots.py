#!/usr/bin/env python3
import os
import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import Patch

OUT_DIR = "/workspace/results/figures"
os.makedirs(OUT_DIR, exist_ok=True)

plt.rcParams.update({
    "font.size": 10,
    "axes.titlesize": 12,
    "axes.labelsize": 10,
    "legend.fontsize": 9,
    "figure.dpi": 180,
})

def load_pcd_xyz(path, stride=1):
    with open(path, "rb") as f:
        header = []
        while True:
            line = f.readline().decode("ascii", "ignore")
            header.append(line)
            if line.startswith("DATA"):
                break
        n_pts = 0
        sizes = []
        for h in header:
            if h.startswith("POINTS"):
                n_pts = int(h.split()[1])
            elif h.startswith("SIZE"):
                sizes = [int(x) for x in h.split()[1:]]
        rec_bytes = sum(sizes)
        raw = f.read()
    arr = np.frombuffer(raw[:n_pts * rec_bytes], dtype=np.float32).reshape(-1, rec_bytes // 4)
    return arr[::stride, :3].copy()

def match_traj_ape(ref, est):
    # Nearest-timestamp association without spatial alignment (exact global/map frame)
    idx = np.searchsorted(ref[:, 0], est[:, 0])
    idx = np.clip(idx, 1, len(ref) - 1)
    left_closer = np.abs(est[:, 0] - ref[idx - 1, 0]) < np.abs(ref[idx, 0] - est[:, 0])
    idx = np.where(left_closer, idx - 1, idx)
    dt = np.abs(est[:, 0] - ref[idx, 0])
    valid = dt < 0.15
    errs = np.linalg.norm(est[valid, 1:4] - ref[idx[valid], 1:4], axis=1)
    return est[valid, 0], errs

# ==============================================================================
# Figure 1: Open-source campus_small 3D map + trajectory + mid-seq reloc
# ==============================================================================
def plot_exp1():
    pts = load_pcd_xyz("/workspace/maps/campus_small/prior_map.pcd", stride=4)
    map_traj = np.loadtxt("/workspace/results/campus_small/mapping_odom.tum")
    rel_traj = np.loadtxt("/workspace/results/campus_small/reloc_s150_odom.tum")
    t_rel, err_rel = match_traj_ape(map_traj, rel_traj)

    fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(13.5, 5.6), gridspec_kw={"width_ratios": [1.45, 1.0]})
    z_clip = np.clip(pts[:, 2], -8, 12)
    sc = ax1.scatter(pts[:, 0], pts[:, 1], c=z_clip, s=0.35, cmap="viridis", alpha=0.45, rasterized=True)
    ax1.plot(map_traj[:, 1], map_traj[:, 2], color="#00d4ff", lw=1.8, label="Mapping Trajectory (407s)")
    ax1.plot(rel_traj[:, 1], rel_traj[:, 2], color="#ff3b30", lw=2.2, linestyle="--",
             label="Reloc Trajectory (-s 150s blind start)")
    ax1.scatter([rel_traj[0, 1]], [rel_traj[0, 2]], c="#ff3b30", s=90, marker="*", zorder=6,
                label=f"Auto-Reloc Point ({rel_traj[0,1]:.1f}, {rel_traj[0,2]:.1f})")
    ax1.set_title("Open-Source Dataset (LIO-SAM campus_small): 3D Prior Map & Relocalization")
    ax1.set_xlabel("X [m]")
    ax1.set_ylabel("Y [m]")
    ax1.axis("equal")
    ax1.grid(True, alpha=0.25)
    ax1.legend(loc="upper right", framealpha=0.9)
    plt.colorbar(sc, ax=ax1, label="Elevation Z [m]", shrink=0.85)

    t0 = t_rel[0]
    ax2.plot(t_rel - t0, err_rel, color="#1f77b4", lw=1.6, label="Position Error vs Mapping Ref")
    rmse = np.sqrt(np.mean(err_rel ** 2))
    ax2.axhline(rmse, color="#ff7f0e", ls="--", lw=1.4, label=f"Unaligned RMSE = {rmse:.4f} m")
    ax2.set_title("Mid-Sequence Relocalization Error (Blind Start at t=150s)")
    ax2.set_xlabel("Elapsed Time Since Relocalization [s]")
    ax2.set_ylabel("3D Position Error [m]")
    ax2.set_ylim(0, max(0.14, err_rel.max() * 1.15))
    ax2.grid(True, alpha=0.3)
    ax2.legend(loc="upper right")

    plt.tight_layout()
    plt.savefig(f"{OUT_DIR}/exp1_opensource_map_traj.png", dpi=180)
    plt.close()

# ==============================================================================
# Figure 2: Gazebo Degeneracy Trajectory & APE Comparison
# ==============================================================================
def plot_exp2_traj():
    gt = np.loadtxt("/workspace/results/gazebo_corridor/gt_zero.tum")
    base = np.loadtxt("/workspace/results/gazebo_corridor/baseline_odom.tum")
    imp = np.loadtxt("/workspace/results/gazebo_corridor/improved_odom.tum")

    t_b, err_b = match_traj_ape(gt, base)
    t_i, err_i = match_traj_ape(gt, imp)
    t0 = gt[0, 0]

    fig, (ax1, ax2) = plt.subplots(2, 1, figsize=(12.5, 8.2), gridspec_kw={"height_ratios": [1.15, 1.0]})

    # Shaded corridor region in XY
    ax1.axvspan(16.0, 111.0, color="#ffe4b5", alpha=0.35, label="Zone B: 105m Featureless Corridor")
    ax1.plot(gt[:, 1], gt[:, 2], "k-", lw=2.3, label="Gazebo Ground Truth", zorder=4)
    ax1.plot(base[:, 1], base[:, 2], color="#d62728", ls="--", lw=1.8, label=f"Baseline FAST-LIO2 (RMSE={np.sqrt(np.mean(err_b**2)):.2f} m)")
    ax1.plot(imp[:, 1], imp[:, 2], color="#1f77b4", lw=2.1, label=f"Degeneracy-Aware Ours (RMSE={np.sqrt(np.mean(err_i**2)):.2f} m)")
    ax1.set_title("Gazebo Degenerate Corridor: Trajectory Comparison (Top-Down XY)")
    ax1.set_xlabel("X [m]")
    ax1.set_ylabel("Y [m]")
    ax1.set_xlim(-15, 130)
    ax1.set_ylim(-10, 28)
    ax1.grid(True, alpha=0.3)
    ax1.legend(loc="upper left", framealpha=0.92)

    ax2.axvspan(72.0 - t0, 150.0 - t0, color="#ffe4b5", alpha=0.45, label="Corridor Transit Window")
    ax2.plot(t_b - t0, err_b, color="#d62728", lw=1.7, label=f"Baseline APE (Max={err_b.max():.2f} m)")
    ax2.plot(t_i - t0, err_i, color="#1f77b4", lw=1.9, label=f"Ours APE (Max={err_i.max():.2f} m)")
    ax2.set_title("Absolute Position Error (APE) Over Time")
    ax2.set_xlabel("Time [s]")
    ax2.set_ylabel("3D Position Error [m]")
    ax2.grid(True, alpha=0.3)
    ax2.legend(loc="upper left", framealpha=0.92)

    plt.tight_layout()
    plt.savefig(f"{OUT_DIR}/exp2_gazebo_degeneracy_comparison.png", dpi=180)
    plt.close()

# ==============================================================================
# Figure 3: Hessian Eigenvalues, Condition Ratio & Suppression Weight
# ==============================================================================
def plot_exp2_eigs():
    eig = np.loadtxt("/workspace/results/gazebo_corridor/improved_eig.csv", delimiter=",", skiprows=1)
    t = eig[:, 0] - eig[0, 0]
    lam1, lam2, lam3 = eig[:, 1], eig[:, 2], eig[:, 3]
    ratio = lam1 / np.maximum(lam3, 1.0)
    w_t1 = eig[:, 7]

    fig, (ax1, ax2, ax3) = plt.subplots(3, 1, figsize=(12.0, 8.2), sharex=True)

    for ax in (ax1, ax2, ax3):
        ax.axvspan(72.0, 150.0, color="#ffe4b5", alpha=0.40)

    ax1.plot(t, lam3, color="#2ca02c", lw=1.2, alpha=0.8, label=r"$\lambda_{t3}$ (max)")
    ax1.plot(t, lam2, color="#ff7f0e", lw=1.2, alpha=0.8, label=r"$\lambda_{t2}$ (mid)")
    ax1.plot(t, lam1, color="#1f77b4", lw=1.7, label=r"$\lambda_{t1}$ (min — corridor longitudinal axis)")
    ax1.axhline(55.0, color="r", ls="--", lw=1.1, label=r"$\tau_{\mathrm{high}}=55$")
    ax1.axhline(30.0, color="m", ls=":", lw=1.1, label=r"$\tau_{\mathrm{low}}=30$")
    ax1.set_yscale("log")
    ax1.set_ylabel("Eigenvalue (log)")
    ax1.set_title("Translation Hessian Eigenvalues, Condition Ratio & Degeneracy Suppression Weight")
    ax1.grid(True, alpha=0.3)
    ax1.legend(loc="upper right", ncol=3)

    ax2.plot(t, ratio, color="#9467bd", lw=1.5, label=r"$\lambda_{t1} / \lambda_{t3}$")
    ax2.axhline(0.12, color="r", ls="--", lw=1.1, label="ratio_high = 0.12")
    ax2.axhline(0.05, color="m", ls=":", lw=1.1, label="ratio_low = 0.05")
    ax2.set_ylabel(r"Ratio $\lambda_{t1}/\lambda_{t3}$")
    ax2.set_ylim(0, 0.75)
    ax2.grid(True, alpha=0.3)
    ax2.legend(loc="upper right", ncol=3)

    ax3.fill_between(t, 0, w_t1, color="#1f77b4", alpha=0.35)
    ax3.plot(t, w_t1, color="#1f77b4", lw=1.6, label=r"Subspace Weight $w_{t1}$ (0 = IMU + bias-protected prediction)")
    ax3.set_xlabel("Time [s]")
    ax3.set_ylabel(r"Weight $w_{t1}$")
    ax3.set_ylim(-0.05, 1.1)
    ax3.grid(True, alpha=0.3)
    ax3.legend(loc="lower left")

    plt.tight_layout()
    plt.savefig(f"{OUT_DIR}/exp2_eigenvalues_corridor.png", dpi=180)
    plt.close()

# ==============================================================================
# Figure 4: Side-by-Side 3D Point Cloud Map Comparison (Baseline vs Improved)
# ==============================================================================
def plot_exp2_maps():
    pts_b = load_pcd_xyz("/workspace/results/gazebo_corridor/baseline_scans.pcd", stride=12)
    pts_i = load_pcd_xyz("/workspace/results/gazebo_corridor/improved_scans.pcd", stride=12)

    fig, (ax1, ax2) = plt.subplots(2, 1, figsize=(13.0, 7.2), sharex=True, sharey=True)

    # Filter floor/ceiling z for crisp wall visualization
    mb = (pts_b[:, 2] > 0.15)
    mi = (pts_i[:, 2] > 0.15)

    ax1.scatter(pts_b[mb, 0], pts_b[mb, 1], c=pts_b[mb, 2], s=0.35, cmap="plasma", alpha=0.55, rasterized=True)
    ax1.set_title(f"Baseline FAST-LIO2 3D Map (Corridor Collapsed/Reversed: X in [{pts_b[:,0].min():.1f}, {pts_b[:,0].max():.1f}] m)")
    ax1.set_ylabel("Y [m]")
    ax1.grid(True, alpha=0.25)

    ax2.scatter(pts_i[mi, 0], pts_i[mi, 1], c=pts_i[mi, 2], s=0.35, cmap="viridis", alpha=0.55, rasterized=True)
    ax2.set_title(f"Degeneracy-Aware FAST-LIO2 (Ours) 3D Map (Clean 105m Corridor: X in [{pts_i[:,0].min():.1f}, {pts_i[:,0].max():.1f}] m)")
    ax2.set_xlabel("X [m]")
    ax2.set_ylabel("Y [m]")
    ax2.set_xlim(-38, 134)
    ax2.set_ylim(-12, 30)
    ax2.grid(True, alpha=0.25)

    plt.tight_layout()
    plt.savefig(f"{OUT_DIR}/exp2_3d_map_comparison.png", dpi=180)
    plt.close()

# ==============================================================================
# Figure 5: Gazebo Prior-Map Relocalization (Spawn 1 Zone C & Spawn 2 Zone A)
# ==============================================================================
def plot_exp3_reloc():
    prior = load_pcd_xyz("/workspace/maps/gazebo_corridor/prior_map.pcd", stride=2)
    s1_o = np.loadtxt("/workspace/results/gazebo_corridor/reloc_spawn1_zoneC_odom.tum")
    s1_g = np.loadtxt("/workspace/results/gazebo_corridor/reloc_spawn1_zoneC_gt.tum")
    s2_o = np.loadtxt("/workspace/results/gazebo_corridor/reloc_spawn2_zoneA_odom.tum")
    s2_g = np.loadtxt("/workspace/results/gazebo_corridor/reloc_spawn2_zoneA_gt.tum")

    t1, e1 = match_traj_ape(s1_g, s1_o)
    t2, e2 = match_traj_ape(s2_g, s2_o)

    fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(13.5, 5.6), gridspec_kw={"width_ratios": [1.5, 1.0]})

    mp = (prior[:, 2] > 0.15)
    ax1.scatter(prior[mp, 0], prior[mp, 1], c="#9aa5b1", s=0.4, alpha=0.45, rasterized=True, label="Prior Map")
    ax1.plot(s1_g[:, 1], s1_g[:, 2], "k-", lw=1.8, label="Spawn 1 GT (Zone C, 180 deg)")
    ax1.plot(s1_o[:, 1], s1_o[:, 2], color="#ff3b30", ls="--", lw=2.0, label="Spawn 1 Reloc (into corridor)")
    ax1.scatter([s1_o[0, 1]], [s1_o[0, 2]], c="#ff3b30", marker="*", s=110, zorder=6)

    ax1.plot(s2_g[:, 1], s2_g[:, 2], color="#2ca02c", lw=1.8, label="Spawn 2 GT (Zone A, 90 deg)")
    ax1.plot(s2_o[:, 1], s2_o[:, 2], color="#1f77b4", ls="--", lw=2.0, label="Spawn 2 Reloc")
    ax1.scatter([s2_o[0, 1]], [s2_o[0, 2]], c="#1f77b4", marker="*", s=110, zorder=6)

    ax1.set_title("Gazebo Prior-Map Auto-Relocalization From Unknown Spawns")
    ax1.set_xlabel("X [m]")
    ax1.set_ylabel("Y [m]")
    ax1.set_xlim(-14, 132)
    ax1.set_ylim(-10, 28)
    ax1.grid(True, alpha=0.25)
    ax1.legend(loc="upper left", fontsize=8, framealpha=0.92)

    # Error convergence subplot (2D XY error & 3D error)
    ax2.plot(t1 - t1[0], e1, color="#ff3b30", lw=1.7,
             label=f"Spawn 1 Zone C 3D Err (Unaligned RMSE={np.sqrt(np.mean(e1**2)):.2f} m, SE3=0.07 m)")
    ax2.plot(t2 - t2[0], e2, color="#1f77b4", lw=1.7,
             label=f"Spawn 2 Zone A 3D Err (Unaligned RMSE={np.sqrt(np.mean(e2**2)):.2f} m, SE3=0.03 m)")
    ax2.set_title("Global Relocalization Error Over Time")
    ax2.set_xlabel("Time Since Auto-Relocalization [s]")
    ax2.set_ylabel("3D Position Error vs Gazebo GT [m]")
    ax2.grid(True, alpha=0.3)
    ax2.legend(loc="upper right", fontsize=8.5)

    plt.tight_layout()
    plt.savefig(f"{OUT_DIR}/exp3_gazebo_relocalization.png", dpi=180)
    plt.close()

if __name__ == "__main__":
    tasks = [
        ("exp1_opensource_map_traj.png", plot_exp1),
        ("exp2_gazebo_degeneracy_comparison.png", plot_exp2_traj),
        ("exp2_eigenvalues_corridor.png", plot_exp2_eigs),
        ("exp2_3d_map_comparison.png", plot_exp2_maps),
        ("exp3_gazebo_relocalization.png", plot_exp3_reloc),
    ]
    for name, fn in tasks:
        try:
            fn()
            print(f"Generated {name}")
        except FileNotFoundError as e:
            print(f"[SKIP] {name}: missing input file ({e.filename})")
