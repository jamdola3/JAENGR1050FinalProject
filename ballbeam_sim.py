"""
Ball-and-beam simulation -- ENGR 1050 final project
Simulates the rig in the CAD model and runs the SAME control loop as
ball_beam_pico.py (filter, PID, anti-windup, tilt clamp, 20 Hz), so gains
found here can be copied straight onto the Pico.

Run:  python3 ballbeam_sim.py        -> writes plots and a demo video to ../media
Needs: numpy, scipy, matplotlib (and ffmpeg for the video)
"""
import math
import os
import numpy as np
from scipy.optimize import minimize
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

OUT = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "media")
os.makedirs(OUT, exist_ok=True)

# ---------------- Geometry from the CAD model (mm) ----------------
PIVOT = (0.0, 100.0)          # pivot axle (x, z)
LINK = (80.0, -9.0)           # pushrod pin, relative to the axle, beam level
HORN_C = (66.0, 45.0)         # servo shaft
HORN_R = 14.0                 # horn hole radius
ROD = 46.0                    # pushrod length
RAIL_DROP = 18.0              # rail centerline above the axle
BALL_UP = 21.66               # ball center above rail centerline
R_BALL = 0.020                # m
RHO = 0.0175                  # m, distance from ball center to its rail-contact axis

# ---------------- Physics ----------------
G = 9.81
# hollow ball (I = 2/3 m R^2) rolling on two rails: a = g sin(theta) / (1 + I/(m rho^2))
K_ACC = 1.0 / (1.0 + (2.0 / 3.0) * (R_BALL / RHO) ** 2)
C_FRICTION = 0.08             # 1/s, rolling resistance (assumed)
X_MIN, X_MAX = -0.1614, 0.158 # end stops (ball-center travel, m, 0 = pivot)
SENSOR_OFFSET = 0.1874        # m: distance reading = x + this
H = 0.001                     # physics step (s)
DT = 0.05                     # control period, same as the Pico code


def _link_pt(theta):
    c, s = math.cos(theta), math.sin(theta)
    return (PIVOT[0] + LINK[0] * c - LINK[1] * s, PIVOT[1] + LINK[0] * s + LINK[1] * c)


def _solve_theta(phi, guess):
    hx, hz = HORN_C[0] + HORN_R * math.cos(phi), HORN_C[1] + HORN_R * math.sin(phi)
    f = lambda t: math.hypot(_link_pt(t)[0] - hx, _link_pt(t)[1] - hz) - ROD
    t = guess
    for _ in range(40):
        d = (f(t + 1e-6) - f(t - 1e-6)) / 2e-6
        step = f(t) / d
        t -= step
        if abs(step) < 1e-11:
            break
    return t


# lookup table: servo offset (deg) -> beam angle (rad), solved from the four-bar linkage
SERVO_DEG = np.arange(-70, 70.01, 0.25)
_tab, _g = {}, 0.0
for d in SERVO_DEG[SERVO_DEG >= 0]:
    _g = _solve_theta(math.radians(d), _g); _tab[round(d, 2)] = _g
_g = 0.0
for d in SERVO_DEG[SERVO_DEG < 0][::-1]:
    _g = _solve_theta(math.radians(d), _g); _tab[round(d, 2)] = _g
BEAM_RAD = np.array([_tab[round(d, 2)] for d in SERVO_DEG])


def beam_angle(servo_deg):
    return float(np.interp(servo_deg, SERVO_DEG, BEAM_RAD))


DEFAULT = dict(kp=2.5, ki=0.0, kd=1.0, setpoint=18.5, alpha=0.5, max_tilt=50.0,
               noise_mm=3.0, servo_speed=600.0, dropout=0.01)


def simulate(T=15.0, x0=0.05, events=(), seed=1, **kw):
    """Run the rig for T seconds. events: list of (time, kind, value)
    kind 'poke' adds velocity (m/s); kind 'setpoint' changes the target (cm)."""
    p = {**DEFAULT, **kw}
    rng = np.random.default_rng(seed)
    x, v, s, cmd = x0, 0.0, 0.0, 0.0
    filt = (x0 + SENSOR_OFFSET) * 100
    integ, prev = 0.0, 0.0
    sp = p["setpoint"]
    ev = sorted(events)
    log = {k: [] for k in ("t", "dist", "meas", "filt", "sp", "servo", "beam_deg")}
    n_ctrl = int(round(DT / H))
    t = 0.0
    for i in range(int(round(T / H))):
        while ev and ev[0][0] <= t:
            _, kind, val = ev.pop(0)
            if kind == "poke":
                v += val
            elif kind == "setpoint":
                sp = val
        if i % n_ctrl == 0:                       # ---- controller (mirrors the Pico loop) ----
            d_true = (x + SENSOR_OFFSET) * 100
            d = None if rng.random() < p["dropout"] else d_true + rng.normal() * p["noise_mm"] / 10
            if d is not None and 2 < d < 40:
                filt = p["alpha"] * d + (1 - p["alpha"]) * filt
            err = filt - sp
            integ = max(-50, min(50, integ + err * DT))
            deriv = (err - prev) / DT
            prev = err
            cmd = max(-p["max_tilt"], min(p["max_tilt"], p["kp"] * err + p["ki"] * integ + p["kd"] * deriv))
            log["t"].append(t); log["dist"].append(d_true); log["meas"].append(np.nan if d is None else d)
            log["filt"].append(filt); log["sp"].append(sp); log["servo"].append(s)
            log["beam_deg"].append(math.degrees(beam_angle(s)))
        # ---- servo: rate-limited ----
        step = p["servo_speed"] * H
        e = cmd - s
        s += e if abs(e) <= step else math.copysign(step, e)
        # ---- ball ----
        a = -K_ACC * G * math.sin(beam_angle(s)) - C_FRICTION * v
        v += a * H
        x += v * H
        if x < X_MIN:
            x, v = X_MIN, -0.3 * v
        elif x > X_MAX:
            x, v = X_MAX, -0.3 * v
        t += H
    return {k: np.array(val) for k, val in log.items()}


def step_metrics(log, t0, target, start):
    m = log["t"] >= t0
    t, d = log["t"][m] - t0, log["dist"][m]
    size = abs(target - start)
    sign = np.sign(target - start)
    overshoot = max(0.0, np.max((d - target) * sign)) / size * 100
    outside = np.where(np.abs(d - target) > 1.0)[0]
    settle = t[outside[-1]] if len(outside) else 0.0
    if len(outside) and outside[-1] >= len(t) - 1:
        settle = float("nan")
    ss = np.mean(np.abs(d[t > t[-1] - 2] - target))
    itae = np.trapezoid(t * np.abs(d - target), t)
    return dict(overshoot=overshoot, settle=settle, ss_err=ss, itae=itae)


STEP_EVENTS = [(0.0, "setpoint", 25.0)]
STEP_START = 12.0


def step_cost(k, seed=7):
    kp, ki, kd = k
    if min(k) < 0 or kp > 12 or ki > 3 or kd > 6:
        return 1e6
    log = simulate(T=10.0, x0=STEP_START / 100 - SENSOR_OFFSET, events=STEP_EVENTS, seed=seed,
                   kp=kp, ki=ki, kd=kd, setpoint=STEP_START)
    m = step_metrics(log, 0.0, 25.0, STEP_START)
    chatter = np.sum(np.abs(np.diff(log["servo"])))
    return m["itae"] + 0.002 * chatter


# =========================== figures ===========================
# Theme: "Safety Signal & Grid" -- charcoal, safety orange, light-gray callouts
BG, PANEL, INK, MUTE, LINE = "#141517", "#1e2023", "#eceae6", "#9da1a8", "#2e3136"
ORANGE, ORANGE2, GREY, LIGHT = "#ff5a00", "#ff7900", "#6e737b", "#c9ccd1"
RED, BLUE = ORANGE, ORANGE   # main highlighted series
plt.rcParams.update({
    "font.family": ["Barlow", "DejaVu Sans"], "font.size": 11, "figure.dpi": 130, "savefig.bbox": "tight",
    "figure.facecolor": BG, "axes.facecolor": BG, "savefig.facecolor": BG,
    "axes.edgecolor": MUTE, "axes.labelcolor": INK, "text.color": INK,
    "xtick.color": MUTE, "ytick.color": MUTE, "axes.grid": True, "grid.color": LINE, "grid.linewidth": 0.8,
    "axes.spines.top": False, "axes.spines.right": False, "legend.labelcolor": INK,
    "axes.titlesize": 15, "axes.titleweight": "bold", "axes.titlelocation": "left"})
TITLE_FONT = dict(fontfamily=["Chakra Petch", "DejaVu Sans"], fontweight="bold")


def fig_kinematics():
    fig, ax = plt.subplots(figsize=(6.4, 3.6))
    ax.plot(SERVO_DEG, np.degrees(BEAM_RAD), color=ORANGE, lw=2.6)
    ax.axhspan(-8, 8, color=LIGHT, alpha=0.08, label="Usable range (±8° beam)")
    ax.set_xlabel("Servo horn angle from level (deg)")
    ax.set_ylabel("Beam angle (deg)")
    ax.set_title("Linkage: servo angle → beam angle", **TITLE_FONT)
    slope = np.degrees(BEAM_RAD[np.argmin(abs(SERVO_DEG - 5))] - BEAM_RAD[np.argmin(abs(SERVO_DEG + 5))]) / 10
    ax.text(-65, 6, f"Near level: {1 / slope:.1f}° of servo per 1° of beam", fontsize=10)
    ax.legend(loc="lower right", frameon=False)
    fig.savefig(os.path.join(OUT, "sim_kinematics.png")); plt.close(fig)
    return 1 / slope


def fig_openloop():
    """Physics check: hold the beam at a fixed tilt with no controller and compare
    the simulated ball to the hand-calculated constant-acceleration answer."""
    tilt_servo = 10.0
    th = beam_angle(tilt_servo)
    x, v, xs, ts = 0.10, 0.0, [], []
    for i in range(1200):
        a = -K_ACC * G * math.sin(th)
        v += a * H; x += v * H
        if i % 20 == 0:
            xs.append(x); ts.append(i * H)
    ts, xs = np.array(ts), np.array(xs)
    analytic = 0.10 - 0.5 * K_ACC * G * math.sin(th) * ts ** 2
    fig, ax = plt.subplots(figsize=(6.4, 3.4))
    ax.plot(ts, analytic * 100, color=ORANGE, lw=7, alpha=0.45, label="Hand calculation  x = x₀ − ½·a·t²")
    ax.plot(ts, xs * 100, color=INK, lw=1.6, label="Simulation (1 ms steps)")
    ax.set_xlabel("Time (s)"); ax.set_ylabel("Ball position from pivot (cm)")
    ax.set_title(f"Physics check: beam fixed at {math.degrees(th):.2f}°, no control", **TITLE_FONT)
    ax.legend(frameon=False)
    fig.savefig(os.path.join(OUT, "sim_physics_check.png")); plt.close(fig)
    return float(np.max(np.abs(analytic - xs)) * 1000)


def fig_sensor():
    log = simulate(T=6.0, x0=0.0, kp=0, ki=0, kd=0, seed=3)
    fig, ax = plt.subplots(figsize=(6.4, 3.4))
    ax.plot(log["t"], log["meas"], ".", color=GREY, ms=5, label="Raw sensor (±3 mm noise, 1% dropouts)")
    ax.plot(log["t"], log["filt"], color=ORANGE, lw=2.4, label="Filtered (ALPHA = 0.5)")
    ax.plot(log["t"], log["dist"], color=LIGHT, lw=1.3, ls="--", label="True distance")
    ax.set_xlabel("Time (s)"); ax.set_ylabel("Distance from sensor (cm)")
    ax.set_title("Sensor model, ball held still", **TITLE_FONT)
    ax.legend(frameon=False, fontsize=9, loc="upper right")
    ax.set_ylim(17.6, 20.4)
    fig.savefig(os.path.join(OUT, "sim_sensor.png")); plt.close(fig)


def fig_pid_compare():
    cases = [("P only  (Kp 2.5)", dict(kp=2.5, ki=0, kd=0), GREY),
             ("PD  (Kp 2.5, Kd 1.0)", dict(kp=2.5, ki=0, kd=1.0), LIGHT),
             ("PID  (Kp 2.5, Ki 0.2, Kd 1.2)", dict(kp=2.5, ki=0.2, kd=1.2), ORANGE)]
    fig, ax = plt.subplots(figsize=(7.2, 3.8))
    res = {}
    for name, g, col in cases:
        log = simulate(T=12, x0=STEP_START / 100 - SENSOR_OFFSET, events=STEP_EVENTS, setpoint=STEP_START, seed=5, **g)
        ax.plot(log["t"], log["dist"], color=col, lw=2, label=name)
        res[name] = step_metrics(log, 0, 25, STEP_START)
    ax.plot(log["t"], log["sp"], color=INK, ls=":", lw=1.6, label="Setpoint")
    ax.set_ylim(0, 36)
    ax.set_xlabel("Time (s)"); ax.set_ylabel("Ball distance from sensor (cm)")
    ax.set_title("Step 12 → 25 cm: P vs PD vs PID", **TITLE_FONT)
    ax.legend(frameon=False, fontsize=9, loc="lower right")
    fig.savefig(os.path.join(OUT, "sim_pid_compare.png")); plt.close(fig)
    return res


def fig_optimize():
    x0 = np.array([2.5, 0.0, 1.0])
    hist = [step_cost(x0)]
    res = minimize(step_cost, x0, method="Nelder-Mead", callback=lambda xk: hist.append(step_cost(xk)),
                   options=dict(maxiter=120, xatol=1e-3, fatol=1e-3,
                                initial_simplex=[x0, x0 + [1, 0, 0], x0 + [0, 0.15, 0], x0 + [0, 0, 0.5]]))
    kopt = res.x
    hand = simulate(T=10, x0=STEP_START / 100 - SENSOR_OFFSET, events=STEP_EVENTS, setpoint=STEP_START, seed=11)
    opt = simulate(T=10, x0=STEP_START / 100 - SENSOR_OFFSET, events=STEP_EVENTS, setpoint=STEP_START, seed=11,
                   kp=kopt[0], ki=kopt[1], kd=kopt[2])
    fig, (a1, a2) = plt.subplots(1, 2, figsize=(10, 3.6), gridspec_kw=dict(width_ratios=[1, 1.5]))
    a1.plot(np.arange(len(hist)), hist, color=ORANGE, lw=2.2, marker="o", ms=3)
    a1.axhline(step_cost(x0), color=MUTE, ls="--", lw=1)
    a1.text(1, step_cost(x0), " starting gains", va="bottom", fontsize=9, color=MUTE)
    a1.set_xlabel("Nelder-Mead iteration"); a1.set_ylabel("Cost (ITAE + chatter)")
    a1.set_title("Optimizer convergence", **TITLE_FONT)
    a2.plot(hand["t"], hand["dist"], color=GREY, lw=2.2, label="Starter gains 2.5 / 0 / 1.0")
    a2.plot(opt["t"], opt["dist"], color=ORANGE, lw=2.4, label=f"Optimized {kopt[0]:.2f} / {kopt[1]:.2f} / {kopt[2]:.2f}")
    a2.plot(hand["t"], hand["sp"], color=INK, ls=":", lw=1.6, label="Setpoint")
    a2.set_xlabel("Time (s)"); a2.set_ylabel("Distance (cm)"); a2.set_title("Step response, fresh noise seed", **TITLE_FONT)
    a2.legend(frameon=False, fontsize=9, loc="lower right")
    fig.tight_layout()
    fig.savefig(os.path.join(OUT, "sim_optimization.png")); plt.close(fig)
    return kopt, step_cost(x0), res.fun, step_metrics(hand, 0, 25, STEP_START), step_metrics(opt, 0, 25, STEP_START)


def demo_video(gains, fname="demo_sim.mp4", T=24.0, fps=25):
    """Side-view animation + live plot. Ball starts off-target, gets poked twice,
    then the setpoint steps 18.5 -> 12 -> 25 cm."""
    events = [(5.0, "poke", 0.35), (9.0, "setpoint", 12.0), (14.0, "setpoint", 25.0), (19.0, "poke", -0.35)]
    log = simulate(T=T, x0=0.08, events=events, seed=21, **gains)
    import matplotlib.animation as anim
    fig = plt.figure(figsize=(9.6, 5.4), dpi=100)
    ax = fig.add_axes([0.03, 0.40, 0.94, 0.58]); ax.set_xlim(-250, 250); ax.set_ylim(-5, 228)
    ax.set_aspect("equal"); ax.axis("off")
    bx = fig.add_axes([0.08, 0.11, 0.88, 0.25])
    bx.set_xlim(0, T); bx.set_ylim(0, 36); bx.set_xlabel("Time (s)"); bx.set_ylabel("Distance (cm)")
    ax.add_patch(plt.Rectangle((-240, -5), 480, 5, color="#a8adb5"))
    ax.add_patch(plt.Rectangle((-14, 0), 28, 100, color="#7f858f"))
    ax.add_patch(plt.Rectangle((36, 0), 50, 62, color="#7f858f"))
    beam_ln, = ax.plot([], [], color="#efefef", lw=13, solid_capstyle="round")
    sens_ln, = ax.plot([], [], color="#e4002b", lw=7)
    stop_ln, = ax.plot([], [], color="#17459e", lw=8)
    horn_ln, = ax.plot([], [], color=LIGHT, lw=4)
    import matplotlib.patheffects as pe
    rod_ln, = ax.plot([], [], color="#1c1c1e", lw=4, path_effects=[pe.Stroke(linewidth=6, foreground="#8a8f96"), pe.Normal()])
    ball = plt.Circle((0, 0), 20, fc="#ff8519", ec="#ffb066", lw=1.2); ax.add_patch(ball)
    sp_mk, = ax.plot([], [], marker="^", color=ORANGE2, ms=11, ls="none")
    title = ax.text(0, 214, "", ha="center", fontsize=20, weight="bold", fontfamily="Chakra Petch", color=ORANGE)
    caption = ax.text(0, 197, "", ha="center", fontsize=11, color=LIGHT)
    ax.plot([0], [100], "o", color=BG, ms=4)
    l_true, = bx.plot([], [], color=ORANGE, lw=2.2, label="Ball")
    l_sp, = bx.plot([], [], color=INK, ls=":", lw=1.6, label="Setpoint")
    bx.legend(frameon=False, loc="upper right", fontsize=9)
    times = np.arange(0, T, 1 / fps)
    idx = np.searchsorted(log["t"], times).clip(0, len(log["t"]) - 1)

    def B(u, w, th):
        c, s = math.cos(th), math.sin(th)
        return PIVOT[0] + u * c - (w + RAIL_DROP) * s, PIVOT[1] + u * s + (w + RAIL_DROP) * c

    def labels(t):
        if t < 5: return "Ball starts 8 cm off target", "Controller pulls it back to 18.5 cm"
        if t < 9: return "Disturbance: ball poked", "Beam tilts to catch it"
        if t < 14: return "Setpoint step to 12 cm", "Ball moves toward the sensor"
        if t < 19: return "Setpoint step to 25 cm", ""
        return "Disturbance: poked the other way", ""

    def draw(k):
        i = idx[k]
        s = log["servo"][i]; th = math.radians(log["beam_deg"][i])
        x_mm = (log["dist"][i] / 100 - SENSOR_OFFSET) * 1000
        a, b = B(-200, 0, th), B(200, 0, th)
        beam_ln.set_data([a[0], b[0]], [a[1], b[1]])
        s0, s1 = B(-214, 10, th), B(-214, 32, th); sens_ln.set_data([s0[0], s1[0]], [s0[1], s1[1]])
        f0, f1 = B(200, -10, th), B(200, 10, th); stop_ln.set_data([f0[0], f1[0]], [f0[1], f1[1]])
        ph = math.radians(s)
        hp = (HORN_C[0] + HORN_R * math.cos(ph), HORN_C[1] + HORN_R * math.sin(ph))
        lp = _link_pt(th)
        horn_ln.set_data([HORN_C[0], hp[0]], [HORN_C[1], hp[1]])
        rod_ln.set_data([hp[0], lp[0]], [hp[1], lp[1]])
        ball.center = B(x_mm, BALL_UP, th)
        spx = (log["sp"][i] / 100 - SENSOR_OFFSET) * 1000
        sp_mk.set_data([B(spx, -16, th)[0]], [B(spx, -16, th)[1]])
        t1, t2 = labels(times[k]); title.set_text(t1); caption.set_text(t2)
        l_true.set_data(log["t"][:i + 1], log["dist"][:i + 1]); l_sp.set_data(log["t"][:i + 1], log["sp"][:i + 1])
        return []

    a = anim.FuncAnimation(fig, draw, frames=len(times), interval=1000 / fps)
    a.save(os.path.join(OUT, fname), writer=anim.FFMpegWriter(fps=fps, bitrate=1800,
                                                              extra_args=["-pix_fmt", "yuv420p", "-preset", "veryfast"]))
    plt.close(fig)


if __name__ == "__main__":
    ratio = fig_kinematics()
    err_mm = fig_openloop()
    fig_sensor()
    cmp = fig_pid_compare()
    kopt, c0, c1, m_hand, m_opt = fig_optimize()
    print(f"servo:beam ratio {ratio:.2f}, physics check max error {err_mm:.4f} mm, K_ACC {K_ACC:.3f}")
    for k, m in cmp.items():
        print(k, {a: round(b, 2) for a, b in m.items()})
    print("optimized gains", np.round(kopt, 3), f"cost {c0:.1f} -> {c1:.1f} ({100 * (1 - c1 / c0):.0f}% lower)")
    print("hand", {a: round(b, 2) for a, b in m_hand.items()})
    print("opt ", {a: round(b, 2) for a, b in m_opt.items()})
    demo_video(dict(kp=round(kopt[0], 2), ki=round(kopt[1], 2), kd=round(kopt[2], 2)))
    print("video done")
