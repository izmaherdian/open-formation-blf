"""Pustaka bersama skenario v2 (derivation-report-v2): geometri, skenario, metrik, gambar standar, panel bukti.

Semua teks gambar/GIF berbahasa Inggris; komentar Bahasa Indonesia.
"""

from __future__ import annotations

import sys
from dataclasses import dataclass, replace
from pathlib import Path

import numpy as np

SIM_ROOT = Path(__file__).resolve().parents[1]
RUN_ROOT = Path(__file__).resolve().parent
for _p in (str(SIM_ROOT), str(RUN_ROOT)):
    if _p not in sys.path:
        sys.path.insert(0, _p)

import matplotlib.pyplot as plt  # noqa: E402

from _anim import Series, TimePlot  # noqa: E402
from _common import COL2, PALETTE, panel_label  # noqa: E402
from core.barrier import edge_blf_value_grad  # noqa: E402
from core.graph import Edge  # noqa: E402
from core.lyapunov import edge_sublevel_interval  # noqa: E402
from core.params import OMRSParams, load_params  # noqa: E402
from core.reconfiguration import JoinRequest, LeaveRequest  # noqa: E402
from core.world import OpenFormationScenario, SimulationResult  # noqa: E402

# ---------------------------------------------------------------- geometri formasi
# Keputusan user 4 Des 2026 (menggantikan sisi 0,6/1,5 m): SEMUA target edge seragam |delta^d_k| = b = 1,0 m
# (tengah antara d_min dan d_max). Kasus terburuk dibuat lewat POSISI AWAL, bukan lewat target.
# Sudut tikungan bebas; dipilih 2*asin(0,6) = 73,7 deg supaya jembatan leave (lompat-satu) = 1,20 m:
#   jembatan tidak mepet d_max -> waktu paruh terbukti tercepat (132 s tim, 91 s sesudah leave, gain v2).
Z_WORK = 1.6  # ketinggian kerja (m)
B_EDGE = 1.0  # panjang target semua edge (m)
BRIDGE = 1.2  # panjang jembatan lompat-satu (m)
SHORT, LONG = B_EDGE, B_EDGE  # alias lama (semua edge sama panjang)
# urutan rantai lengkap misi: 7 - 0 - 1 - 2 - 3 - 4 - 5 - 6 (7 dan 6 = slot pendatang di kedua ujung)
CHAIN_ORDER = (7, 0, 1, 2, 3, 4, 5, 6)
TURN_DEG = float(np.degrees(2.0 * np.arcsin(BRIDGE / (2.0 * B_EDGE))))  # 73,74 deg
CHAIN_SIDES = (B_EDGE,) * 7
CHAIN_ANGLES = (TURN_DEG,) * 6  # sudut dalam di robot 0, 1, 2, 3, 4, 5


def _build_chain(sides, angles_deg, z0: float = Z_WORK) -> np.ndarray:
    """Titik zig-zag datar: arah belok bergantian kiri-kanan, sudut dalam = angles_deg."""
    pts = [np.zeros(2)]
    heading, sgn = 0.0, 1.0
    pts.append(pts[0] + sides[0] * np.array([np.cos(heading), np.sin(heading)]))
    for k, ang in enumerate(angles_deg):
        heading += sgn * np.radians(180.0 - ang)
        sgn = -sgn
        pts.append(pts[-1] + sides[k + 1] * np.array([np.cos(heading), np.sin(heading)]))
    p2 = np.array(pts)
    p2 -= p2.mean(axis=0)
    return np.column_stack([p2, np.full(len(p2), z0)])


_FULL = _build_chain(CHAIN_SIDES, CHAIN_ANGLES)
# MISSION_TARGETS[i] = slot robot i (0..5 tim awal, 6 & 7 pendatang)
MISSION_TARGETS = np.zeros((8, 3))
for _pos, _r in enumerate(CHAIN_ORDER):
    MISSION_TARGETS[_r] = _FULL[_pos]
MISSION_TARGETS -= MISSION_TARGETS[:6].mean(axis=0) - np.array([0.0, 0.0, Z_WORK])
MISSION_EDGES: tuple[Edge, ...] = ((0, 1), (1, 2), (2, 3), (3, 4), (4, 5))
MISSION_JOIN_ROBOTS = (6, 7)
# keluar: robot 3 (jembatan 2-4 = 1,20 m), robot 1 (jembatan 0-2 = 1,20 m), robot 6 (ujung)
MISSION_LEAVE_ROBOTS = (3, 1, 6)
# pad lepas landas (lantai) robot pendatang 6 dan 7, serong di luar ujung rantai
MISSION_PADS = np.array([MISSION_TARGETS[6] + [1.0, -1.0, -1.45], MISSION_TARGETS[7] + [-1.0, 1.0, -1.45]])


def worst_chain(n: int = 6) -> np.ndarray:
    """Slot tim awal (robot 0..n-1); target seragam b = 1,0 m (nama lama dipertahankan)."""
    return MISSION_TARGETS[:n].copy()


# kondisi awal terburuk tim tetap: tiga sisi mepet dinding (0,50 dekat d_min; 1,60 dekat d_max; 0,52) dan dua sisi
# di target. Energi pegas awal = 0,496 + 0,438 + 0,406 = 1,34 ~ 0,95 c_bar (c_bar = 1,408 untuk b = 1): ini yang
# TERBURUK yang masih menjamin konvergensi (lima sisi mepet dinding memberi 2,36 > c_bar).
WALL_LENGTHS = (0.50, 1.00, 1.60, 1.00, 0.52)


def wall_start(desired: np.ndarray, lengths=WALL_LENGTHS) -> np.ndarray:
    """Posisi awal mepet dinding untuk rantai 0-1-...-n: arah tiap sisi tetap, panjangnya diganti `lengths`."""
    init = desired.copy()
    for k, dk in enumerate(lengths):
        seg = desired[k + 1] - desired[k]
        init[k + 1] = init[k] + seg * dk / np.linalg.norm(seg)
    return init - (init.mean(axis=0) - desired.mean(axis=0))


def edge_lengths(desired: np.ndarray, edges) -> dict:
    """Panjang target tiap edge |delta^d_k|."""
    return {e: float(np.linalg.norm(desired[e[0]] - desired[e[1]])) for e in edges}


def params_v2() -> OMRSParams:
    """Parameter desain v2 dari YAML (c=0,05; admisi; jembatan dari formasi)."""
    return load_params()


def params_v1(p: OMRSParams | None = None) -> OMRSParams:
    """Parameter desain v1 (kondisi jelek): c=1,5, tanpa admisi, jembatan proyeksi."""
    base = load_params() if p is None else p
    return replace(base, c_level=1.5, admission=False, bridge_target_mode="projected", budget_gate=False,
                   parallel_joins=False)


def chain_edges(n: int) -> tuple[Edge, ...]:
    return tuple((i, i + 1) for i in range(n - 1))


def team_energy(pos: np.ndarray, desired: np.ndarray, edges, d_min: float, d_max: float) -> float:
    """Energi pegas total W_bar (posisi saja)."""
    tot = 0.0
    for i, j in edges:
        dd = desired[i] - desired[j]
        w, _ = edge_blf_value_grad((pos[i] - pos[j]) - dd, dd, d_min, d_max)
        tot += w
    return float(tot)


def perturb_to_energy(desired: np.ndarray, edges, w_target: float, d_min: float, d_max: float,
                      seed: int = 0, fixed_dir: np.ndarray | None = None, planar: bool = True) -> np.ndarray:
    """Posisi awal = target + s*arah acak, dengan s dipilih (bisection) agar W_bar = w_target.

    planar=True: gangguan hanya di bidang x-y supaya zig-zag tetap datar dan mudah dibaca dari atas.
    """
    rng = np.random.default_rng(seed)
    direction = rng.normal(size=desired.shape) if fixed_dir is None else fixed_dir.copy()
    if planar and fixed_dir is None:
        direction[:, 2] = 0.0
    direction -= direction.mean(axis=0)
    direction /= np.linalg.norm(direction)
    lo, hi = 0.0, 1.0
    while True:
        try:
            if team_energy(desired + hi * direction, desired, edges, d_min, d_max) > w_target:
                break
        except Exception:
            break
        hi *= 2.0
    for _ in range(60):
        mid = 0.5 * (lo + hi)
        try:
            w = team_energy(desired + mid * direction, desired, edges, d_min, d_max)
        except Exception:
            w = np.inf
        if w > w_target:
            hi = mid
        else:
            lo = mid
    return desired + lo * direction


def fixed_team_scenario(name: str, desired: np.ndarray, edges, init_pos: np.ndarray, duration: float,
                        p: OMRSParams, init_vel: np.ndarray | None = None, dt: float | None = None) -> OpenFormationScenario:
    n = desired.shape[0]
    return OpenFormationScenario(
        name=name,
        desired_positions=desired,
        initial_positions=init_pos,
        initial_velocities=np.zeros_like(init_pos) if init_vel is None else init_vel,
        initial_active=np.ones(n, dtype=bool),
        initial_edges=tuple(edges),
        join_requests=(),
        leave_requests=(),
        duration=duration,
        dt=p.dt if dt is None else dt,
        d_min=p.d_min,
        d_max=p.d_max,
    )


def mission_bill(p: OMRSParams, n_joins: int = 2, n_bridges: int = 2) -> float:
    """Total tagihan event misi (dihitung dari parameter desain): join 1 edge = W_eps + v_join^2/2, jembatan
    1,20 m tanpa pagar = W_eps (gerbang memasang jembatan hanya bila tenang, jadi rho0 = 0), leave <= 0."""
    return n_joins * (p.w_eps + 0.5 * p.v_join ** 2) + n_bridges * p.w_eps


def mission_v0_init(p: OMRSParams, margin: float = 0.1) -> float:
    """Energi awal TERBURUK yang dioptimalkan: sebesar mungkin, tetapi semua event misi tetap muat dengan sisa
    margin*c (supaya gerbang tidak menahan event selamanya): V0(t0) = (1 - margin) c - total tagihan."""
    return (1.0 - margin) * p.c_level - mission_bill(p)


def mission_scenario(p: OMRSParams, duration: float = 40.0, v0_init: float | None = None,
                     join_times=(2.0, 2.5), leave_times=(5.0, 5.5, 12.0), seed: int = 3,
                     leave_robots=MISSION_LEAVE_ROBOTS) -> OpenFormationScenario:
    """Misi TERBURUK (target seragam b = 1,0 m): tim 6 robot mulai kusut dengan energi awal sebesar mungkin yang
    masih memuat semua tagihan event (MISSION_V0_INIT), 2 join beradmisi di kedua ujung (1 edge), lalu leave
    beruntun saat join masih berjalan: robot 3 (jembatan 2-4 = 1,20 m), robot 1 (jembatan 0-2 = 1,20 m), robot 6
    (ujung). Gerbang anggaran menunda event yang belum muat."""
    des = MISSION_TARGETS.copy()
    init = des.copy()
    if v0_init is None:
        v0_init = mission_v0_init(p)
    init[:6] = perturb_to_energy(des[:6], MISSION_EDGES, v0_init, p.d_min, p.d_max, seed=seed)
    init[6] = MISSION_PADS[0]
    init[7] = MISSION_PADS[1]
    active = np.array([True] * 6 + [False] * 2)
    joins = tuple(JoinRequest(robot=r, time=tj, num_edges=1) for r, tj in zip(MISSION_JOIN_ROBOTS, join_times))
    leaves = tuple(LeaveRequest(robot=r, time=tl) for r, tl in zip(leave_robots, leave_times))
    return OpenFormationScenario(
        name="mission_worst",
        desired_positions=des,
        initial_positions=init,
        initial_velocities=np.zeros_like(init),
        initial_active=active,
        initial_edges=MISSION_EDGES,
        join_requests=joins,
        leave_requests=leaves,
        duration=duration,
        dt=p.dt,
        d_min=p.d_min,
        d_max=p.d_max,
    )


# ----------------------------------------------------------------- metrik


def t95(res: SimulationResult) -> float:
    """Waktu pertama error formasi <= 5% error awal dan tetap di bawahnya."""
    e = res.formation_error
    thr = 0.05 * max(e[0], 1e-12)
    above = np.flatnonzero(e > thr)
    if above.size == 0:
        return 0.0
    last = above[-1]
    return float(res.t[min(last + 1, len(res.t) - 1)]) if last + 1 < len(res.t) else float("inf")


def rebound(res: SimulationResult) -> float:
    """Rasio 'overshoot': kenaikan error setelah minimum pertama (0 = monoton turun)."""
    e = res.formation_error
    run_min = np.minimum.accumulate(e)
    return float(np.max(e - run_min) / max(e[0], 1e-12))


def peak_u(res: SimulationResult) -> float:
    return float(np.max(np.linalg.norm(res.controls, axis=2)))


def interval_for(b: float, c: float, d_min: float, d_max: float, rho: float = 0.0) -> tuple[float, float]:
    return edge_sublevel_interval(b, d_min, d_max + rho, c)


def edge_distance_history(res: SimulationResult) -> dict[Edge, np.ndarray]:
    """Jarak tiap edge aktif sepanjang waktu (NaN saat edge belum/tidak aktif)."""
    edges = sorted({e for hist in res.established_edges_history for e in hist})
    out = {e: np.full(len(res.t), np.nan) for e in edges}
    for k, hist in enumerate(res.established_edges_history):
        for e in hist:
            i, j = e
            out[e][k] = float(np.linalg.norm(res.positions[k, i] - res.positions[k, j]))
    return out


# ----------------------------------------------------------------- grafik waktu standar untuk animasi


def energy_plots(res, c: float) -> list[TimePlot]:
    """Dua grafik: V0(t) vs anggaran B(t) dan level c; jarak edge min/maks vs dinding."""
    return [
        TimePlot([Series(np.maximum(res.v0, 1e-9), "$V_0$"),
                  Series(np.maximum(res.budget, 1e-9), "$B$", PALETTE["blue"], "--")],
                 "energy", log=True, hlines=((c, "$c$"),),
                 formula=r"$V_0^+\leq V_0^-+\Theta_l,\quad V_0(t)\leq B<c$"),
        TimePlot([Series(res.min_active_edge_dist, r"$\mathrm{min}\,d_k$"),
                  Series(res.max_active_edge_dist, r"$\mathrm{max}\,d_k$", PALETTE["blue"])],
                 "distance (m)", hlines=((res.d_min, ""), (res.d_max, "")),
                 formula=r"$W_{\rm rad}(d_k)\leq V_0\leq B\ \Rightarrow\ d_{\min}<d_k<d_{\max}$"),
    ]


@dataclass
class MissionSummary:
    max_v0: float
    budget_final: float
    min_d: float
    max_d: float
    max_speed: float
    all_ok: bool


def summarize_mission(res: SimulationResult, c: float) -> MissionSummary:
    max_v0 = float(np.max(res.v0))
    bf = float(res.budget[-1])
    mind = float(np.nanmin(res.min_active_edge_dist[np.isfinite(res.min_active_edge_dist)]))
    maxd = float(np.nanmax(res.max_active_edge_dist))
    vmax = float(np.max(res.max_speed))
    ok = bool(np.all(res.v0 <= res.budget + 1e-9) and bf < c and res.d_min < mind and maxd < res.d_max)
    return MissionSummary(max_v0, bf, mind, maxd, vmax, ok)


def mission_figure(res, c: float, compare=None):
    """Gambar 1x4 gaya IEEE: (a) V0 vs B vs c, (b) jarak edge, (c) pagar rho, (d) kecepatan vs sqrt(2B).

    `compare` (opsional) = hasil pembanding yang digambar abu-abu putus-putus.
    """
    fig, axs = plt.subplots(1, 4, figsize=(COL2, 1.75))
    runs = [(res, PALETTE["dark"], "-")] + ([(compare, PALETTE["gray"], "--")] if compare is not None else [])
    for r, col, ls in runs:
        axs[0].semilogy(r.t, np.maximum(r.v0, 1e-9), ls, color=col)
        axs[1].plot(r.t, r.min_active_edge_dist, ls, color=col)
        axs[1].plot(r.t, r.max_active_edge_dist, ls, color=col)
        rho_t = np.array([max([v[0] for v in h.values()], default=0.0) for h in r.prospective_edges_history])
        axs[2].plot(r.t, rho_t, ls, color=col)
        axs[3].plot(r.t, r.max_speed, ls, color=col)
    axs[0].semilogy(res.t, np.maximum(res.budget, 1e-9), color=PALETTE["blue"], lw=0.9, label="$B(t)$")
    axs[0].axhline(c, color=PALETTE["red"], ls=":", lw=0.9, label="$c$")
    axs[0].set_ylabel("$V_0$")
    axs[0].legend(loc="lower left")
    axs[0].set_ylim(1e-8, 0.3)
    for d in (res.d_min, res.d_max):
        axs[1].axhline(d, color=PALETTE["red"], ls=":", lw=0.9)
    axs[1].set_ylabel("$d_k$ (m)")
    axs[2].set_ylabel(r"$\mathrm{max}_k\,\rho_k$ (m)")
    axs[3].plot(res.t, np.sqrt(2 * np.maximum(res.budget, 0)), color=PALETTE["blue"], lw=0.9, label=r"$\sqrt{2B}$")
    axs[3].set_ylabel(r"$\mathrm{max}_i\,|v_i|$ (m/s)")
    axs[3].legend(loc="center right")
    for ax, lab in zip(axs, "abcd"):
        ax.set_xlabel("$t$ (s)")
        panel_label(ax, f"({lab})")
    fig.tight_layout(w_pad=0.6)
    return fig


# ----------------------------------------------------------------- simulator 2-robot ringan (01)


@dataclass
class LiteResult:
    """Hasil simulasi ringan dengan atribut yang sama seperti SimulationResult (duck typing untuk _anim)."""

    t: np.ndarray
    positions: np.ndarray
    velocities: np.ndarray
    omega: np.ndarray
    controls: np.ndarray
    v0: np.ndarray
    w_total: np.ndarray
    p_diss: np.ndarray
    d_min: float
    d_max: float
    kind: str
    collided_at: float | None = None

    def __post_init__(self) -> None:
        n_t, n = self.positions.shape[:2]
        self.active_mask = np.ones((n_t, n), dtype=bool)
        self.staging_mask = np.zeros((n_t, n), dtype=bool)
        self.established_edges_history = [((0, 1),)] * n_t
        self.prospective_edges_history = [{}] * n_t
        d = np.linalg.norm(self.positions[:, 0] - self.positions[:, 1], axis=1)
        self.min_active_edge_dist = d
        self.max_active_edge_dist = d
        self.max_speed = np.max(np.linalg.norm(self.velocities, axis=2), axis=1)
        self.budget = np.full(n_t, self.v0[0])
        self.p_fence = np.zeros(n_t)
        self.budget_events = []
        self.formation_error = np.abs(d - d[-1])


def pair_sim(kind: str, b: float, d0: float, v_close: float, T: float, p: OMRSParams,
             alpha: float | None = None, beta: float | None = None, k_d: float | None = None,
             dt: float = 0.002) -> LiteResult:
    """Dua robot di sumbu x: robot 1 di kiri, robot 0 di kanan sejauh d0, saling mendekat dengan v_close.

    kind = "blf" (pegas berdinding W_k) atau "spring" (pegas biasa 1/2|e|^2). Filter & u = -q - k_d*omega sama.
    """
    a = p.alpha if alpha is None else alpha
    bt = p.beta if beta is None else beta
    kd = p.k_d if k_d is None else k_d
    delta = np.array([b, 0.0, 0.0])

    def pot(x):
        e = (x[0] - x[1]) - delta
        if kind == "spring":
            return 0.5 * float(e @ e), e
        return edge_blf_value_grad(e, delta, p.d_min, p.d_max)

    def f(state):
        x, v, w = state
        _, g = pot(x)
        q = np.array([g, -g])
        u = -q - kd * w
        return np.array([v, u, -a * w + bt * v]), u

    x = np.array([[d0, 0, 0], [0.0, 0, 0]], dtype=float)
    v = np.array([[-0.5 * v_close, 0, 0], [0.5 * v_close, 0, 0]], dtype=float)
    w = np.zeros_like(x)
    n_steps = int(round(T / dt))
    rec = max(1, int(round(0.01 / dt)))
    ts, X, Vs, Ws, U, V0, WT, PD = [], [], [], [], [], [], [], []
    collided = None
    for s in range(n_steps + 1):
        st = np.array([x, v, w])
        try:
            k1, u = f(st)
            if s % rec == 0:
                wv, _ = pot(x)
                ts.append(s * dt)
                X.append(x.copy())
                Vs.append(v.copy())
                Ws.append(w.copy())
                U.append(u.copy())
                WT.append(wv)
                V0.append(wv + 0.5 * float(np.sum(v * v)) + kd / (2 * bt) * float(np.sum(w * w)))
                PD.append(-kd * a / bt * float(np.sum(w * w)))
            k2, _ = f(st + 0.5 * dt * k1)
            k3, _ = f(st + 0.5 * dt * k2)
            k4, _ = f(st + dt * k3)
        except FloatingPointError:
            break
        st = st + dt / 6 * (k1 + 2 * k2 + 2 * k3 + k4)
        x, v, w = st
        if collided is None and abs(x[0, 0] - x[1, 0]) <= p.d_min:
            collided = s * dt
    return LiteResult(np.array(ts), np.array(X), np.array(Vs), np.array(Ws), np.array(U), np.array(V0),
                      np.array(WT), np.array(PD), p.d_min, p.d_max, kind, collided)
