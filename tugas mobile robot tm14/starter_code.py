# ============================================================
#  Mobile Robot Assignment - Lab Delivery Robot (starter code)
#  Trajectory tracking + safety control, NumPy + Matplotlib only
# ============================================================
import numpy as np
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
    xr = A * np.sin(OMEGA * t)
    yr = B * np.sin(4 * OMEGA * t)
    # TODO (Part 1.1): derive these by hand and fill them in
    thr = 0.0
    vr = 0.0
    wr = 0.0
    return xr, yr, thr, vr, wr


# ---------- 5. Your controllers ----------
def tracking_controller(x, t):
    """TODO (Part 1): Kanayama tracking law. Returns u_nom = [v, w]."""
    return np.array([0.0, 0.0])


def safety_filter(x, u_nom, gamma):
    """TODO (Part 2): CBF safety filter for the persons in MAP["persons"].
    Returns the safe u = [v, w]."""
    return u_nom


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


# ---------- 7. Quick check: draw the map and the route ----------
if __name__ == "__main__":
    tt = np.linspace(0, T, 2000)
    route = np.array([reference(t)[:2] for t in tt])
    fig, ax = plt.subplots(figsize=(8, 5))
    draw_map(ax)
    ax.plot(route[:, 0], route[:, 1], "b--", label="reference route")
    ax.plot(*X0[:2], "ko", label="start")
    ax.set_title("Lab map and route")
    ax.legend(loc="lower right")
    plt.show()