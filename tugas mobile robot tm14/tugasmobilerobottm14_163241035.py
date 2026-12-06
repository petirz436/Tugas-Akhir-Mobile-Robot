# ============================================================
#  Mobile Robot Assignment - Lab Delivery Robot (TM 14)
#  Nama : M. Fathir Rabbany
#  NIM  : 163241035
#  Kelas: RK-A2
#  Trajectory tracking (Kanayama) + CBF safety filter
#  NumPy + Matplotlib only
# ============================================================
import os
import numpy as np
import matplotlib
if os.environ.get("MPLBACKEND") is None and not os.environ.get("DISPLAY"):
    matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import Circle, Rectangle

# ---------- 1. Route, robot and simulation settings (do not change) ----------
A = 1.5                          # half-width of the route [m]
B = 0.4 * A                      # lobe height [m]
T = 75.0                         # lap period [s]
OMEGA = 2 * np.pi / T            # [rad/s]
PHI_1 = 0.5                      # phase of person 1 on the route [rad]
PHI_2 = np.pi + 0.5              # phase of person 2 on the route [rad]
DT = 0.02                        # [s]
V_MAX, W_MAX = 0.5, 2.0          # [m/s], [rad/s]
L_LOOK = 0.10                    # look-ahead distance for the CBF [m]
X0 = np.array([-0.3, -0.2, 0.0]) # start pose (x, y, theta)

# ---------- 2. The lab map (already defined) ----------
MAP = {
    "walls":  {"xmin": -2.5, "xmax": 2.5, "ymin": -1.5, "ymax": 1.5},    # [m]
    "pillar": {"center": (1.8, 1.0), "size": 0.3},                        # square, [m]
    "persons": [np.array([A * np.sin(PHI_1), B * np.sin(4 * PHI_1)]),     # person 1 [m]
                np.array([A * np.sin(PHI_2), B * np.sin(4 * PHI_2)])],    # person 2 [m]
    "person_radius": 0.20,                                                # [m]
    "margin": 0.15,                                                       # safety margin [m]
}
R_SAFE = MAP["person_radius"] + MAP["margin"]      # R = 0.35 m

# Kanayama controller gains
KX = 1.5
KY = 6.0
KTH = 3.0


def draw_map(ax, show_person=True):
    w = MAP["walls"]
    ax.add_patch(Rectangle((w["xmin"], w["ymin"]), w["xmax"] - w["xmin"],
                           w["ymax"] - w["ymin"], fill=False, lw=2, color="k"))
    cx, cy = MAP["pillar"]["center"]; s = MAP["pillar"]["size"]
    ax.add_patch(Rectangle((cx - s / 2, cy - s / 2), s, s, color="gray"))
    if show_person:
        for i, p in enumerate(MAP["persons"]):
            ax.add_patch(Circle(p, MAP["person_radius"], color="tab:red", alpha=0.6))
            ax.add_patch(Circle(p, R_SAFE, fill=False, ls="--", color="tab:red"))
            ax.text(p[0], p[1], str(i + 1), ha="center", va="center", color="w", weight="bold")
    ax.set_xlim(w["xmin"] - 0.2, w["xmax"] + 0.2)
    ax.set_ylim(w["ymin"] - 0.2, w["ymax"] + 0.2)
    ax.set_aspect("equal"); ax.grid(True, alpha=0.3)
    ax.set_xlabel("x [m]"); ax.set_ylabel("y [m]")


# ---------- 3. Helpers ----------
def wrap(a):
    """Wrap angle to (-pi, pi]."""
    return (a + np.pi) % (2 * np.pi) - np.pi


def saturate(u):
    v, w = u
    return np.array([np.clip(v, -V_MAX, V_MAX), np.clip(w, -W_MAX, W_MAX)])


def step(x, u):
    """Unicycle model, forward Euler."""
    v, w = u
    return x + DT * np.array([v * np.cos(x[2]), v * np.sin(x[2]), w])


# ---------- 4. Reference trajectory ----------
def reference(t):
    """Analytical reference trajectory (xr, yr, thr, vr, wr) at time t."""
    xr = A * np.sin(OMEGA * t)
    yr = B * np.sin(4 * OMEGA * t)

    # First derivatives
    dxr = A * OMEGA * np.cos(OMEGA * t)
    dyr = 4.0 * B * OMEGA * np.cos(4 * OMEGA * t)

    # Second derivatives
    ddxr = -A * (OMEGA ** 2) * np.sin(OMEGA * t)
    ddyr = -16.0 * B * (OMEGA ** 2) * np.sin(4 * OMEGA * t)

    # Heading, linear speed, and angular velocity
    thr = np.arctan2(dyr, dxr)
    vr = np.hypot(dxr, dyr)
    wr = (dxr * ddyr - dyr * ddxr) / (dxr ** 2 + dyr ** 2)
    return xr, yr, thr, vr, wr


# ---------- 5. Controllers ----------
def tracking_controller(x, t):
    """Kanayama trajectory tracking law. Returns u_nom = [v, w]."""
    xr, yr, thr, vr, wr = reference(t)

    # Pose error transformed into the robot body frame
    dx = xr - x[0]
    dy = yr - x[1]
    c, s = np.cos(x[2]), np.sin(x[2])
    ex = c * dx + s * dy
    ey = -s * dx + c * dy
    eth = wrap(thr - x[2])

    # Kanayama control law
    v = vr * np.cos(eth) + KX * ex
    w = wr + vr * (KY * ey + KTH * np.sin(eth))
    return np.array([v, w])


def _solve_2d_qp(u_nom, A_list, b_list):
    """Exact active-set solver for min 0.5*||u - u_nom||^2 s.t. a_i^T u >= b_i."""
    def is_feasible(u):
        return all(np.dot(a, u) >= b - 1e-9 for a, b in zip(A_list, b_list))

    if is_feasible(u_nom):
        return u_nom.copy()

    best_u = None
    best_cost = np.inf

    # Check single active constraint
    for a, b in zip(A_list, b_list):
        denom = np.dot(a, a)
        if denom < 1e-12:
            continue
        lam = max(0.0, (b - np.dot(a, u_nom)) / denom)
        u_cand = u_nom + lam * a
        if is_feasible(u_cand):
            cost = float(np.sum((u_cand - u_nom) ** 2))
            if cost < best_cost:
                best_cost = cost
                best_u = u_cand

    # Check pair of active constraints
    n = len(A_list)
    for i in range(n):
        for j in range(i + 1, n):
            M = np.vstack([A_list[i], A_list[j]])
            if abs(np.linalg.det(M)) < 1e-12:
                continue
            u_cand = np.linalg.solve(M, np.array([b_list[i], b_list[j]]))
            if is_feasible(u_cand):
                cost = float(np.sum((u_cand - u_nom) ** 2))
                if cost < best_cost:
                    best_cost = cost
                    best_u = u_cand

    return best_u if best_u is not None else np.array([0.0, 0.0])


def safety_filter(x, u_nom, gamma):
    """Look-ahead CBF-QP safety filter for the persons in MAP['persons'].
    Returns the safe control input u = [v, w]."""
    c, s = np.cos(x[2]), np.sin(x[2])
    # Look-ahead point p_l = [x + L cos(th), y + L sin(th)]
    p_look = np.array([x[0] + L_LOOK * c, x[1] + L_LOOK * s])
    # Jacobian J(th) such that p_l_dot = J(th) * [v, w]^T
    J = np.array([[c, -L_LOOK * s],
                  [s,  L_LOOK * c]])

    A_list = []
    b_list = []
    for p_obs in MAP["persons"]:
        diff = p_look - p_obs
        h = float(np.dot(diff, diff) - R_SAFE ** 2)
        # h_dot = 2 (p_l - p_obs)^T J(th) u >= -gamma * h
        a = 2.0 * (diff @ J)
        b = -gamma * h
        A_list.append(a)
        b_list.append(b)

    return _solve_2d_qp(u_nom, A_list, b_list)


# ---------- 6. Simulation loop ----------
def simulate(use_filter=False, gamma=2.0, laps=2):
    steps = int(laps * T / DT)
    x = X0.copy()
    log = {"t": [], "x": [], "ref": [], "u_nom": [], "u": []}
    for k in range(steps):
        t = k * DT
        u_nom = tracking_controller(x, t)
        u = safety_filter(x, u_nom, gamma) if use_filter else u_nom
        u = saturate(u)
        log["t"].append(t); log["x"].append(x.copy())
        log["ref"].append(reference(t)[:2]); log["u_nom"].append(u_nom); log["u"].append(u)
        x = step(x, u)
    return {k: np.array(v) for k, v in log.items()}


def compute_metrics(log):
    """Compute tracking and safety metrics from a simulation log."""
    pos = log["x"][:, :2]
    ref = log["ref"]
    err = np.linalg.norm(pos - ref, axis=1)
    half = len(err) // 2

    dists = [np.linalg.norm(pos - p, axis=1) for p in MAP["persons"]]
    min_dist_t = np.minimum(dists[0], dists[1])

    u_nom_sat = np.column_stack([
        np.clip(log["u_nom"][:, 0], -V_MAX, V_MAX),
        np.clip(log["u_nom"][:, 1], -W_MAX, W_MAX),
    ])
    cbf_active = np.linalg.norm(log["u"] - u_nom_sat, axis=1) > 1e-5

    return {
        "d_min": float(min_dist_t.min()),
        "min_dist_t": min_dist_t,
        "err_t": err,
        "err_mean_all": float(err.mean()),
        "err_mean_lap2": float(err[half:].mean()),
        "err_max_lap2": float(err[half:].max()),
        "cbf_active_pct": float(cbf_active.mean() * 100.0),
        "max_v": float(np.max(np.abs(log["u"][:, 0]))),
        "max_w": float(np.max(np.abs(log["u"][:, 1]))),
    }


# ---------- 7. Run simulations & generate plots ----------
def generate_all_plots(out_dir=None, show=False):
    if out_dir is None:
        out_dir = os.path.dirname(os.path.abspath(__file__))

    # Reference trajectory over 1 lap
    tt = np.linspace(0, T, 2000)
    refs = np.array([reference(t) for t in tt])

    # Run simulations (2 laps = 150 s)
    log_nom = simulate(use_filter=False, laps=2)
    log_g05 = simulate(use_filter=True, gamma=0.5, laps=2)
    log_g20 = simulate(use_filter=True, gamma=2.0, laps=2)
    log_g50 = simulate(use_filter=True, gamma=5.0, laps=2)

    m_nom = compute_metrics(log_nom)
    m_g05 = compute_metrics(log_g05)
    m_g20 = compute_metrics(log_g20)
    m_g50 = compute_metrics(log_g50)

    print("=== Reference Trajectory Stats ===")
    print(f"vr in [{refs[:,3].min():.4f}, {refs[:,3].max():.4f}] m/s (limit {V_MAX} m/s)")
    print(f"wr in [{refs[:,4].min():.4f}, {refs[:,4].max():.4f}] rad/s (limit {W_MAX} rad/s)")
    print(f"Person 1: ({MAP['persons'][0][0]:.3f}, {MAP['persons'][0][1]:.3f}) m")
    print(f"Person 2: ({MAP['persons'][1][0]:.3f}, {MAP['persons'][1][1]:.3f}) m")
    print("\n=== Simulation Summary (2 Laps, T = 150 s) ===")
    for name, m in [
        ("Tanpa Safety Filter", m_nom),
        ("CBF (gamma = 0.5)", m_g05),
        ("CBF (gamma = 2.0)", m_g20),
        ("CBF (gamma = 5.0)", m_g50),
    ]:
        print(f"{name:22s} | d_min={m['d_min']:.4f} m | "
              f"err_lap2(mean)={m['err_mean_lap2']:.4f} m | "
              f"err_lap2(max)={m['err_max_lap2']:.4f} m | "
              f"CBF active={m['cbf_active_pct']:5.1f}% | "
              f"max|v|={m['max_v']:.3f} | max|w|={m['max_w']:.3f}")

    # --- Figure 1: Lab map, reference route & reference velocity profiles ---
    fig, axes = plt.subplots(1, 2, figsize=(10.5, 4.0), gridspec_kw={"width_ratios": [1.35, 1.0]})
    draw_map(axes[0])
    axes[0].plot(refs[:, 0], refs[:, 1], "b--", lw=1.6, label="Reference route")
    axes[0].plot(*X0[:2], "ko", ms=6, label="Start pose $X_0$")
    axes[0].set_title("Lab Map and Reference Route")
    axes[0].legend(loc="lower right", fontsize=8)

    ax1 = axes[1]
    ax1.plot(tt, refs[:, 3], "b-", lw=1.5, label="$v_r(t)$ [m/s]")
    ax1.axhline(V_MAX, color="b", ls=":", lw=1.0, alpha=0.7, label="$v_{\\max} = 0.5$ m/s")
    ax1.set_xlabel("Time [s]")
    ax1.set_ylabel("Linear velocity $v_r$ [m/s]", color="b")
    ax1.tick_params(axis="y", labelcolor="b")
    ax1.set_ylim(0, 0.56)
    ax1.grid(True, alpha=0.3)

    ax1_r = ax1.twinx()
    ax1_r.plot(tt, refs[:, 4], "r-", lw=1.3, alpha=0.85, label="$\\omega_r(t)$ [rad/s]")
    ax1_r.axhline(W_MAX, color="r", ls=":", lw=1.0, alpha=0.6)
    ax1_r.axhline(-W_MAX, color="r", ls=":", lw=1.0, alpha=0.6, label="$\\pm\\omega_{\\max} = \\pm 2.0$ rad/s")
    ax1_r.set_ylabel("Angular velocity $\\omega_r$ [rad/s]", color="r")
    ax1_r.tick_params(axis="y", labelcolor="r")
    ax1_r.set_ylim(-2.2, 2.2)
    ax1.set_title("Reference Velocities (1 Lap)")
    lines1, labels1 = ax1.get_legend_handles_labels()
    lines2, labels2 = ax1_r.get_legend_handles_labels()
    ax1.legend(lines1 + lines2, labels1 + labels2, loc="upper right", fontsize=7.5)
    plt.tight_layout()
    fig.savefig(os.path.join(out_dir, "fig1_map_reference.png"), dpi=220)

    # --- Figure 2: Trajectory tracking WITHOUT safety filter ---
    fig, axes = plt.subplots(1, 2, figsize=(10.5, 4.0), gridspec_kw={"width_ratios": [1.35, 1.0]})
    draw_map(axes[0])
    axes[0].plot(log_nom["ref"][:, 0], log_nom["ref"][:, 1], "k--", lw=1.2, label="Reference")
    axes[0].plot(log_nom["x"][:, 0], log_nom["x"][:, 1], "b-", lw=1.6, label="Robot (No filter)")
    axes[0].plot(*X0[:2], "ko", ms=6, label="Start")
    axes[0].set_title("Trajectory Tracking Without Safety Filter")
    axes[0].legend(loc="lower right", fontsize=8)

    axes[1].semilogy(log_nom["t"], m_nom["err_t"], "b-", lw=1.4, label="Position error $\\|p_r - p\\|$")
    axes[1].axvline(T, color="gray", ls="--", lw=1.0, label="End of Lap 1 ($t=75$ s)")
    axes[1].set_title("Tracking Error vs Time (No Filter)")
    axes[1].set_xlabel("Time [s]")
    axes[1].set_ylabel("Tracking Error [m]")
    axes[1].grid(True, which="both", alpha=0.3)
    axes[1].legend(loc="upper right", fontsize=8)
    plt.tight_layout()
    fig.savefig(os.path.join(out_dir, "fig2_tracking_no_filter.png"), dpi=220)

    # --- Figure 3: Trajectory tracking WITH CBF safety filter (gamma = 2.0) ---
    fig, axes = plt.subplots(1, 2, figsize=(10.5, 4.0), gridspec_kw={"width_ratios": [1.35, 1.0]})
    draw_map(axes[0])
    axes[0].plot(log_g20["ref"][:, 0], log_g20["ref"][:, 1], "k--", lw=1.2, label="Reference")
    axes[0].plot(log_g20["x"][:, 0], log_g20["x"][:, 1], "g-", lw=1.7, label="Robot (CBF, $\\gamma=2.0$)")
    axes[0].plot(*X0[:2], "ko", ms=6, label="Start")
    axes[0].set_title("Trajectory Tracking with CBF Safety Filter ($\\gamma = 2.0$)")
    axes[0].legend(loc="lower right", fontsize=8)

    # Control input comparison during Lap 1
    mask1 = log_g20["t"] <= T
    t1 = log_g20["t"][mask1]
    ax_u = axes[1]
    ax_u.plot(t1, np.clip(log_g20["u_nom"][mask1, 0], -V_MAX, V_MAX),
              "b--", lw=1.2, alpha=0.75, label="$v_{\\mathrm{nom}}$")
    ax_u.plot(t1, log_g20["u"][mask1, 0], "b-", lw=1.5, label="$v_{\\mathrm{safe}}$")
    ax_u.plot(t1, np.clip(log_g20["u_nom"][mask1, 1], -W_MAX, W_MAX) * 0.25,
              "r--", lw=1.1, alpha=0.65, label="$0.25\\,\\omega_{\\mathrm{nom}}$")
    ax_u.plot(t1, log_g20["u"][mask1, 1] * 0.25, "r-", lw=1.3, label="$0.25\\,\\omega_{\\mathrm{safe}}$")
    ax_u.set_title("Nominal vs Safe Control Inputs (Lap 1)")
    ax_u.set_xlabel("Time [s]")
    ax_u.set_ylabel("Control Input ($v$ [m/s], $0.25\\omega$ [rad/s])")
    ax_u.grid(True, alpha=0.3)
    ax_u.legend(loc="lower right", fontsize=7.8, ncol=2)
    plt.tight_layout()
    fig.savefig(os.path.join(out_dir, "fig3_cbf_safety_filter.png"), dpi=220)

    # --- Figure 4: Comparison of gamma values (0.5, 2.0, 5.0) ---
    fig, axes = plt.subplots(1, 2, figsize=(10.5, 4.0), gridspec_kw={"width_ratios": [1.2, 1.1]})
    draw_map(axes[0])
    axes[0].plot(log_nom["ref"][:, 0], log_nom["ref"][:, 1], "k--", lw=1.1, label="Reference")
    axes[0].plot(log_g05["x"][:, 0], log_g05["x"][:, 1], color="tab:orange", lw=1.5, label="$\\gamma = 0.5$")
    axes[0].plot(log_g20["x"][:, 0], log_g20["x"][:, 1], color="tab:green", lw=1.5, label="$\\gamma = 2.0$")
    axes[0].plot(log_g50["x"][:, 0], log_g50["x"][:, 1], color="tab:purple", lw=1.3, ls="-.", label="$\\gamma = 5.0$")
    axes[0].set_xlim(-1.7, 1.7)
    axes[0].set_ylim(-0.8, 1.15)
    axes[0].set_title("Avoidance Trajectory vs $\\gamma$")
    axes[0].legend(loc="lower right", fontsize=8)

    axes[1].plot(log_nom["t"], m_nom["min_dist_t"], "b:", lw=1.2, alpha=0.8, label="No filter")
    axes[1].plot(log_g05["t"], m_g05["min_dist_t"], color="tab:orange", lw=1.4, label="$\\gamma = 0.5$")
    axes[1].plot(log_g20["t"], m_g20["min_dist_t"], color="tab:green", lw=1.5, label="$\\gamma = 2.0$")
    axes[1].plot(log_g50["t"], m_g50["min_dist_t"], color="tab:purple", lw=1.2, ls="-.", label="$\\gamma = 5.0$")
    axes[1].axhline(R_SAFE, color="tab:red", ls="--", lw=1.2, label="$R_{\\mathrm{safe}} = 0.35$ m")
    axes[1].axhline(MAP["person_radius"], color="tab:red", ls=":", lw=1.1, label="$r_p = 0.20$ m")
    axes[1].set_title("Minimum Distance to Persons vs Time")
    axes[1].set_xlabel("Time [s]")
    axes[1].set_ylabel("Min Distance to Persons [m]")
    axes[1].set_ylim(0, 1.3)
    axes[1].grid(True, alpha=0.3)
    axes[1].legend(loc="upper right", fontsize=7.5, ncol=2)
    plt.tight_layout()
    fig.savefig(os.path.join(out_dir, "fig4_gamma_comparison.png"), dpi=220)

    if show:
        plt.show()
    else:
        plt.close("all")


if __name__ == "__main__":
    generate_all_plots(show=bool(os.environ.get("DISPLAY") and not os.environ.get("HEADLESS")))

