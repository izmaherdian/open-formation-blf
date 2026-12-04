"""Formation Manager bebas kecepatan untuk tim terbuka (v1 Bab 3).

Implementasi 100% bebas kecepatan:
- Dinamika relaksasi Hukum kontrol 3.1 Pers. (3.2):
    drho_k/dt = max([-c_rho]^+_{rho_k}, v_bar_c - lambda_rho * s_k)
  hanya memakai jarak d_k = ||x_i - x_j|| (tidak pernah mengakses kecepatan v_i, v_j).
- Protokol join & leave (make-before-break) mengikuti Bab 3.2 v1.
- Menyediakan saklar opsional `asymmetric_join_staging` (default False = teori murni v1).
"""

from __future__ import annotations

from dataclasses import dataclass
from typing import Literal

import numpy as np

from .barrier import edge_blf_value_grad
from .graph import Edge, canonical_edge, connected_components, is_connected
from .lyapunov import edge_budget_constants, prospective_rho_dot


@dataclass(frozen=True)
class JoinRequest:
    """Permintaan robot baru bergabung ke formasi aktif."""

    robot: int
    time: float
    num_edges: int = 1


@dataclass(frozen=True)
class LeaveRequest:
    """Permintaan robot aktif keluar dari formasi (dengan make-before-break jika perlu)."""

    robot: int
    time: float
    target_desired_positions: np.ndarray | None = None


@dataclass
class ProspectiveEdgeState:
    """Keadaan satu prospective / bridging edge dengan pagar elastis d_max + rho_k(t)."""

    edge: Edge
    desired_relative: np.ndarray
    rho: float
    assigned_at: float
    purpose: Literal["join", "bridge"]
    candidate_robot: int | None = None


@dataclass(frozen=True)
class InteractionSpec:
    """Satu interaksi BLF pada graf aktif + prospective untuk evaluasi kontroler."""

    edge: Edge
    desired_relative: np.ndarray
    r_upper: float
    is_prospective: bool
    purpose: Literal["established", "join", "bridge"]
    one_sided_robot: int | None = None


@dataclass(frozen=True)
class ManagerEvent:
    """Kejadian diskrit yang dipicu Formation Manager (sebelum/sesudah switch)."""

    time: float
    kind: Literal[
        "join_start", "join_request", "join_admit", "join_activate", "join_held",
        "bridge_start", "leave_wait", "leave_complete",
    ]
    robot: int
    edges_added: tuple[Edge, ...] = ()
    edges_removed: tuple[Edge, ...] = ()


class VelocityFreeFormationManager:
    """Formation Manager bebas kecepatan untuk rekonfigurasi join dan make-before-break leave."""

    def __init__(
        self,
        desired_positions: np.ndarray,
        initial_active: np.ndarray,
        initial_edges: tuple[Edge, ...],
        join_requests: tuple[JoinRequest, ...],
        leave_requests: tuple[LeaveRequest, ...],
        d_min: float,
        d_max: float,
        c_rho: float,
        v_bar_c: float,
        lambda_rho: float,
        eps_rho: float,
        min_switch_dwell_time: float = 0.0,
        asymmetric_join_staging: bool = False,
        activation_margin: float = 0.08,
        admission: bool = False,
        w_eps: float = 0.002,
        v_join: float = 0.05,
        bridge_target_mode: Literal["projected", "formation"] = "projected",
        budget_gate: bool = False,
        c_level: float = float("inf"),
        parallel_joins: bool = False,
        omega_ratio: float | None = None,
        omega_margin: float = 0.8,
    ) -> None:
        self.desired_positions = np.asarray(desired_positions, dtype=float).copy()
        self.num_robots = self.desired_positions.shape[0]
        self.active = np.asarray(initial_active, dtype=bool).copy()
        self.staging = np.zeros(self.num_robots, dtype=bool)
        self.established_edges: set[Edge] = {canonical_edge(*e) for e in initial_edges}
        self.prospective: dict[Edge, ProspectiveEdgeState] = {}

        self.join_requests = tuple(sorted(join_requests, key=lambda r: (r.time, r.robot)))
        self.leave_requests = tuple(sorted(leave_requests, key=lambda r: (r.time, r.robot)))

        self.d_min = float(d_min)
        self.d_max = float(d_max)
        self.c_rho = float(c_rho)
        self.v_bar_c = float(v_bar_c)
        self.lambda_rho = float(lambda_rho)
        self.eps_rho = float(eps_rho)
        self.min_switch_dwell_time = float(min_switch_dwell_time)
        self.asymmetric_join_staging = bool(asymmetric_join_staging)
        self.activation_margin = float(activation_margin)
        # Parameter v2: admisi join (Asumsi A4) dan target jembatan dari x^d (Asumsi A5)
        self.admission = bool(admission)
        self.w_eps = float(w_eps)
        self.v_join = float(v_join)
        # Proksi kecepatan posisi-saja: untuk gerak lambat omega_r ~ (beta/alpha) v_r. Ambang admisi
        # |omega_r| <= omega_margin * (beta/alpha) * v_join. None = ambang lama 0,5 v_join (hanya benar bila
        # beta/alpha ~ 0,5; tertanam diam-diam di gain lama, tertangkap 4 Des 2026 saat gain diganti).
        self.omega_ratio = None if omega_ratio is None else float(omega_ratio)
        self.omega_margin = float(omega_margin)
        self.bridge_target_mode = bridge_target_mode
        # Robot yang menunggu admisi: robot -> edge yang akan dipasang (tim belum merasakannya)
        self.waiting: dict[int, tuple[Edge, ...]] = {}
        # Gerbang anggaran v2 (Teorema 1): event hanya jalan bila B + Theta_l < c.
        # B adalah PENGHITUNG (bukan pengukuran): isi awal V0(t0) + jumlah tagihan Theta_l yang sudah dibayar.
        self.budget_gate = bool(budget_gate)
        self.c_level = float(c_level)
        self.budget_used = 0.0
        # Join paralel: banyak robot pendatang boleh staging & diadmisi bersamaan (tanpa antre satu-satu)
        self.parallel_joins = bool(parallel_joins)
        self.held_joins: set[int] = set()
        self.waiting_leaves: set[int] = set()
        self._mrho_cache: dict[tuple[float, float], float] = {}

        self._started_joins: set[int] = set()
        self._started_leaves: set[int] = set()
        self._pending_kind: Literal["join", "join_wait", "leave"] | None = None
        self._pending_robot: int | None = None
        self._pending_target_desired: np.ndarray | None = None
        self.last_switch_time: float = -np.inf

    @property
    def controlled_mask(self) -> np.ndarray:
        """Mask robot yang sedang dikendalikan oleh hukum kontrol formasi."""
        return self.active | self.staging

    @property
    def waiting_mask(self) -> np.ndarray:
        """Mask robot yang sedang staging menunggu admisi (di luar tim dan di luar V0)."""
        mask = np.zeros(self.num_robots, dtype=bool)
        for r in self.waiting:
            mask[r] = True
        return mask

    def staging_target(self, robot: int, positions: np.ndarray) -> np.ndarray:
        """Slot tujuan robot pendatang relatif terhadap posisi tetangga sekarang (rata-rata)."""
        edges = self.waiting[robot]
        pts = []
        for e in edges:
            j = e[0] if e[1] == robot else e[1]
            pts.append(positions[j] + (self.desired_positions[robot] - self.desired_positions[j]))
        return np.mean(np.array(pts), axis=0)

    def admission_check(
        self, robot: int, positions: np.ndarray, omegas: np.ndarray | None
    ) -> tuple[bool, float, float]:
        """Syarat admisi A4 bebas kecepatan: max W_k(e_k; d_max) <= w_eps dan |omega_r| <= ambang.

        omega_r adalah keluaran filter pasif robot pendatang (dihitung dari posisinya sendiri);
        untuk gerak lambat omega_r ~ (beta/alpha) v_r, sehingga ambang eta*(beta/alpha)*v_join memberi
        |v_r| <= eta*v_join < v_join (margin untuk keterlambatan filter).
        """
        w_max = 0.0
        for e in self.waiting[robot]:
            i, j = e
            delta = positions[i] - positions[j]
            d_k = float(np.linalg.norm(delta))
            if not (self.d_min < d_k < self.d_max):
                return False, np.inf, np.inf
            w_k, _ = edge_blf_value_grad(delta - self._desired_rel(e), self._desired_rel(e), self.d_min, self.d_max)
            w_max = max(w_max, float(w_k))
        speed = 0.0 if omegas is None else float(np.linalg.norm(omegas[robot]))
        thr = 0.5 * self.v_join if self.omega_ratio is None else self.omega_margin * self.omega_ratio * self.v_join
        return (w_max <= self.w_eps and speed <= thr), w_max, speed

    def _can_switch(self, t: float, dt: float) -> bool:
        return (t - self.last_switch_time) >= (self.min_switch_dwell_time - 0.5 * dt)

    def _fence_cost(self, b_len: float, rho0: float) -> float:
        """Batas kerja pagar M_rho * rho0 (Lema 2(b)); rho0 dibulatkan ke atas (konservatif) agar bisa di-cache."""
        if rho0 <= 0.0:
            return 0.0
        rho_c = float(np.ceil(rho0 / 0.0025) * 0.0025)
        key = (round(float(b_len), 4), rho_c)
        if key not in self._mrho_cache:
            try:
                m_rho = edge_budget_constants(
                    b_len, self.d_min, self.d_max, self.c_level, rho_max=rho_c, n_r=41, n_d=1201
                ).m_rho
                self._mrho_cache[key] = float(m_rho) * rho_c
            except ValueError:
                # Sublevel {W<=c} menyentuh dinding: tagihan tak terbatas (event tidak boleh jalan)
                self._mrho_cache[key] = float("inf")
        return self._mrho_cache[key]

    def _budget_allows(self, theta: float) -> bool:
        """Gerbang anggaran: B + Theta < c (selalu True bila gerbang dimatikan)."""
        return (not self.budget_gate) or (self.budget_used + theta < self.c_level)

    def _desired_rel(self, edge: Edge, desired: np.ndarray | None = None) -> np.ndarray:
        des = self.desired_positions if desired is None else desired
        i, j = edge
        return des[i] - des[j]

    def _target_feasible(self, edge: Edge, desired: np.ndarray) -> bool:
        dist = float(np.linalg.norm(self._desired_rel(edge, desired)))
        return (self.d_min + self.activation_margin) < dist < (self.d_max - self.activation_margin)

    def _project_bridge_vector(self, desired_rel: np.ndarray, physical_rel: np.ndarray) -> np.ndarray:
        """Proyeksikan panjang vektor target jembatan ke bagian dalam anulus aman (d_min, d_max)."""
        margin = self.activation_margin
        available = max(self.d_max - self.d_min - 2.0 * margin, 0.0)
        extra = min(3.0 * margin, 0.45 * available)
        lower = self.d_min + margin + extra
        upper = self.d_max - margin - extra
        if not lower < upper:
            lower = self.d_min + margin
            upper = self.d_max - margin

        norm = float(np.linalg.norm(desired_rel))
        if norm > 1e-12:
            direction = desired_rel / norm
        else:
            pnorm = float(np.linalg.norm(physical_rel))
            direction = physical_rel / pnorm if pnorm > 1e-12 else np.array([1.0, 0.0, 0.0][: desired_rel.size])
        return direction * float(np.clip(norm, lower, upper))

    def _build_minimal_bridge_plan(
        self,
        departing_robot: int,
        positions: np.ndarray,
    ) -> tuple[np.ndarray, list[Edge]]:
        """Bangun rencana jembatan dengan translasi kaku komponen (mempertahankan semua edge lama)."""
        remaining = sorted(set(np.flatnonzero(self.active).tolist()) - {departing_robot})
        retained = [e for e in self.established_edges if departing_robot not in e]
        comps = connected_components(remaining, retained)
        if len(comps) <= 1:
            return self.desired_positions.copy(), []

        target = self.desired_positions.copy()
        groups: list[set[int]] = [{idx} for idx in range(len(comps))]
        bridges: list[Edge] = []

        def _verts(group: set[int]) -> list[int]:
            out: list[int] = []
            for idx in group:
                out.extend(comps[idx])
            return sorted(out)

        while len(groups) > 1:
            best = None
            for ga in range(len(groups)):
                va = _verts(groups[ga])
                for gb in range(ga + 1, len(groups)):
                    vb = _verts(groups[gb])
                    na, nb = len(va), len(vb)
                    for i in va:
                        for j in vb:
                            edge = canonical_edge(i, j)
                            des_rel = target[i] - target[j]
                            phys_rel = positions[i] - positions[j]
                            bridge_rel = self._project_bridge_vector(des_rel, phys_rel)
                            corr = bridge_rel - des_rel
                            cost = ((na * nb) / float(na + nb)) * float(corr @ corr)
                            pdist = float(np.linalg.norm(phys_rel))
                            cand = (cost, max(0.0, pdist - self.d_max), pdist, edge, ga, gb, corr)
                            if best is None or cand[:4] < best[:4]:
                                best = cand
            assert best is not None
            _, _, _, edge, ga, gb, corr = best
            va = _verts(groups[ga])
            vb = _verts(groups[gb])
            na, nb = len(va), len(vb)
            # Distribusikan koreksi translasi secara minimum-norm ke seluruh simpul di kedua komponen
            target[va] += (nb / float(na + nb)) * corr
            target[vb] -= (na / float(na + nb)) * corr
            bridges.append(edge)
            merged = groups[ga] | groups[gb]
            groups = [g for idx, g in enumerate(groups) if idx not in (ga, gb)]
            groups.append(merged)

        return target, bridges

    def _select_bridges_for_given_target(
        self,
        departing_robot: int,
        target_desired: np.ndarray,
        positions: np.ndarray,
    ) -> list[Edge]:
        """Pilih jembatan minimum yang menyatukan komponen tersisa pada target_desired yang diberikan."""
        remaining = sorted(set(np.flatnonzero(self.active).tolist()) - {departing_robot})
        retained = [e for e in self.established_edges if departing_robot not in e]
        comps = connected_components(remaining, retained)
        if len(comps) <= 1:
            return []

        comp_of = {v: c_idx for c_idx, comp in enumerate(comps) for v in comp}
        cands: list[tuple[float, float, Edge, int, int]] = []
        for idx_a, i in enumerate(remaining):
            for j in remaining[idx_a + 1 :]:
                ci, cj = comp_of[i], comp_of[j]
                if ci == cj:
                    continue
                edge = canonical_edge(i, j)
                if not self._target_feasible(edge, target_desired):
                    continue
                pdist = float(np.linalg.norm(positions[i] - positions[j]))
                if pdist <= self.d_min:
                    continue
                cands.append((max(0.0, pdist - self.d_max), pdist, edge, ci, cj))
        cands.sort(key=lambda x: (x[0], x[1], x[2]))

        parent = list(range(len(comps)))

        def _find(a: int) -> int:
            while parent[a] != a:
                parent[a] = parent[parent[a]]
                a = parent[a]
            return a

        bridges: list[Edge] = []
        for _, _, edge, ci, cj in cands:
            ri, rj = _find(ci), _find(cj)
            if ri != rj:
                parent[ri] = rj
                bridges.append(edge)
                if len(bridges) == len(comps) - 1:
                    break
        if len(bridges) < len(comps) - 1:
            raise RuntimeError(
                f"Tidak cukup kandidat jembatan layak saat robot {departing_robot} keluar."
            )
        return bridges

    def _assign_prospective_edge(
        self,
        edge: Edge,
        desired_positions: np.ndarray,
        positions: np.ndarray,
        t: float,
        purpose: Literal["join", "bridge"],
        candidate_robot: int | None = None,
    ) -> None:
        edge = canonical_edge(*edge)
        if edge in self.established_edges or edge in self.prospective:
            return
        i, j = edge
        d_k = float(np.linalg.norm(positions[i] - positions[j]))
        if d_k <= self.d_min:
            raise RuntimeError(
                f"Prospective edge {edge} tidak dapat dipasang pada t={t:.3f} s karena d={d_k:.3f} <= d_min={self.d_min}."
            )
        # Inisialisasi v1 Bab 3.1: rho_k(t_a) = max(0, d_k(t_a) - d_max + eps_rho)
        rho0 = max(0.0, d_k - self.d_max + self.eps_rho)
        self.prospective[edge] = ProspectiveEdgeState(
            edge=edge,
            desired_relative=self._desired_rel(edge, desired_positions).copy(),
            rho=float(rho0),
            assigned_at=float(t),
            purpose=purpose,
            candidate_robot=candidate_robot,
        )

    def process_events(
        self,
        t: float,
        positions: np.ndarray,
        dt: float,
        omegas: np.ndarray | None = None,
    ) -> list[ManagerEvent]:
        """Proses aktivasi prospective edge yang telah siap dan permintaan join/leave baru.

        `omegas` (keluaran filter pasif, dihitung dari posisi) hanya dipakai untuk syarat admisi A4;
        manajer tetap 100% bebas kecepatan.
        """
        events: list[ManagerEvent] = []

        # 0) Admisi join (Asumsi A4) + gerbang anggaran: robot pendatang resmi masuk bila dekat slot,
        #    pelan, DAN tagihannya muat di sisa anggaran (B + Theta_join < c). Jika tidak muat: ditahan.
        if self.parallel_joins:
            cand_robots = sorted(self.waiting)
        elif self._pending_kind == "join_wait" and self._pending_robot is not None:
            cand_robots = [self._pending_robot]
        else:
            cand_robots = []
        for robot in cand_robots:
            if robot not in self.waiting:
                continue
            ok, _, _ = self.admission_check(robot, positions, omegas)
            if not (ok and self._can_switch(t, dt)):
                continue
            edges = self.waiting[robot]
            rho0s = {}
            for e in edges:
                i, j = e
                d_k = float(np.linalg.norm(positions[i] - positions[j]))
                rho0s[e] = max(0.0, d_k - self.d_max + self.eps_rho)
            needs_fence = any(r > 0.0 for r in rho0s.values())
            if needs_fence and self._pending_kind not in (None, "join_wait"):
                continue  # pagar join hanya satu per satu
            theta = len(edges) * self.w_eps + 0.5 * self.v_join**2 + sum(
                self._fence_cost(float(np.linalg.norm(self._desired_rel(e))), r) for e, r in rho0s.items()
            )
            if not self._budget_allows(theta):
                if robot not in self.held_joins:
                    self.held_joins.add(robot)
                    events.append(ManagerEvent(time=float(t), kind="join_held", robot=robot))
                continue
            self.budget_used += theta
            self.held_joins.discard(robot)
            self.waiting.pop(robot)
            added: list[Edge] = []
            for e in edges:
                if rho0s[e] > 0.0:
                    self._assign_prospective_edge(e, self.desired_positions, positions, t, "join", robot)
                else:
                    self.established_edges.add(e)
                added.append(e)
            self.active[robot] = True
            self.last_switch_time = float(t)
            if needs_fence:
                self._pending_kind = "join"
                self._pending_robot = robot
                self.staging[robot] = False
            elif not self.parallel_joins:
                self._pending_kind = None
                self._pending_robot = None
            events.append(
                ManagerEvent(time=float(t), kind="join_admit", robot=robot, edges_added=tuple(sorted(added)))
            )

        # 1) Cek apakah rekonfigurasi yang sedang berjalan sudah selesai (semua rho_k == 0)
        if self._pending_kind == "join" and self._pending_robot is not None:
            robot = self._pending_robot
            join_edges = [e for e, st in self.prospective.items() if st.purpose == "join" and robot in e]
            all_ready = bool(join_edges) and all(
                self.prospective[e].rho <= 1e-12
                and self.d_min < float(np.linalg.norm(positions[e[0]] - positions[e[1]])) < self.d_max
                for e in join_edges
            )
            if all_ready and self._can_switch(t, dt):
                for e in join_edges:
                    self.prospective.pop(e)
                    self.established_edges.add(e)
                self.active[robot] = True
                self.staging[robot] = False
                self._pending_kind = None
                self._pending_robot = None
                self.last_switch_time = float(t)
                events.append(
                    ManagerEvent(
                        time=float(t),
                        kind="join_activate",
                        robot=robot,
                        edges_added=tuple(sorted(join_edges)),
                    )
                )

        elif self._pending_kind == "leave" and self._pending_robot is not None:
            robot = self._pending_robot
            bridge_edges = [e for e, st in self.prospective.items() if st.purpose == "bridge"]
            all_ready = all(
                self.prospective[e].rho <= 1e-12
                and self.d_min < float(np.linalg.norm(positions[e[0]] - positions[e[1]])) < self.d_max
                for e in bridge_edges
            )
            if all_ready and self._can_switch(t, dt):
                # Aktivasi jembatan + pelepasan robot keluar serentak (v1 Bab 3.2 make-before-break)
                for e in bridge_edges:
                    self.prospective.pop(e)
                    self.established_edges.add(e)
                removed_edges = tuple(sorted(e for e in self.established_edges if robot in e))
                for e in removed_edges:
                    self.established_edges.remove(e)
                self.active[robot] = False
                self.staging[robot] = False
                if self._pending_target_desired is not None:
                    self.desired_positions = self._pending_target_desired.copy()
                self._pending_kind = None
                self._pending_robot = None
                self._pending_target_desired = None
                self.last_switch_time = float(t)
                events.append(
                    ManagerEvent(
                        time=float(t),
                        kind="leave_complete",
                        robot=robot,
                        edges_added=tuple(sorted(bridge_edges)),
                        edges_removed=removed_edges,
                    )
                )

        # 2a) Join paralel: semua permintaan join yang jatuh tempo langsung masuk staging bersamaan
        if self.parallel_joins and self.admission:
            for req in self.join_requests:
                if req.robot not in self._started_joins and t >= req.time - 0.5 * dt:
                    ev = self._start_join(req, positions, t)
                    if ev is not None:
                        events.append(ev)

        # 2) Jika tidak ada rekonfigurasi tertunda, cek permintaan baru yang jatuh tempo
        if self._pending_kind is None:
            # Gabungkan kandidat join & leave yang jatuh tempo dan ambil yang waktunya paling awal
            due: list[tuple[float, int, str, JoinRequest | LeaveRequest]] = []
            for req in self.join_requests:
                if req.robot not in self._started_joins and t >= req.time - 0.5 * dt:
                    due.append((req.time, 0, "join", req))
            for req in self.leave_requests:
                if req.robot not in self._started_leaves and t >= req.time - 0.5 * dt:
                    due.append((req.time, 1, "leave", req))
            due.sort(key=lambda item: (item[0], item[1]))

            if due:
                _, _, kind, req_obj = due[0]
                if kind == "join":
                    req_j = req_obj
                    assert isinstance(req_j, JoinRequest)
                    ev = self._start_join(req_j, positions, t)
                    if ev is not None:
                        events.append(ev)
                else:
                    req_l = req_obj
                    assert isinstance(req_l, LeaveRequest)
                    ev = self._start_leave(req_l, positions, t, dt)
                    if ev is not None:
                        events.append(ev)

        return events

    def _start_join(self, req: JoinRequest, positions: np.ndarray, t: float) -> ManagerEvent:
        robot = req.robot
        if self.active[robot]:
            raise RuntimeError(f"Robot {robot} sudah aktif, tidak bisa join lagi.")
        active_ids = np.flatnonzero(self.active).tolist()
        cands: list[tuple[float, int]] = []
        for j in active_ids:
            edge = canonical_edge(robot, int(j))
            if not self._target_feasible(edge, self.desired_positions):
                continue
            pdist = float(np.linalg.norm(positions[robot] - positions[int(j)]))
            if pdist > self.d_min or self.admission:
                cands.append((pdist, int(j)))
        if len(cands) < req.num_edges:
            raise RuntimeError(
                f"Robot {robot} hanya punya {len(cands)} kandidat tetangga layak, butuh {req.num_edges}."
            )
        if self.admission:
            # v2 (Asumsi A4): pilih tetangga dengan target terdekat, robot staging dulu di luar tim
            cands_t = sorted(
                (float(np.linalg.norm(self._desired_rel(canonical_edge(robot, j)))), j) for _, j in cands
            )
            chosen_w = tuple(sorted(canonical_edge(robot, j) for _, j in cands_t[: req.num_edges]))
            self.waiting[robot] = chosen_w
            if not self.parallel_joins:
                self._pending_kind = "join_wait"
                self._pending_robot = robot
            self._started_joins.add(robot)
            return ManagerEvent(time=float(t), kind="join_request", robot=robot, edges_added=())
        cands.sort()
        chosen: list[Edge] = []
        for _, j in cands[: req.num_edges]:
            edge = canonical_edge(robot, j)
            self._assign_prospective_edge(
                edge=edge,
                desired_positions=self.desired_positions,
                positions=positions,
                t=t,
                purpose="join",
                candidate_robot=robot,
            )
            chosen.append(edge)
        self.staging[robot] = True
        self._pending_kind = "join"
        self._pending_robot = robot
        self._started_joins.add(robot)
        return ManagerEvent(
            time=float(t),
            kind="join_start",
            robot=robot,
            edges_added=tuple(sorted(chosen)),
        )

    def _start_leave(
        self, req: LeaveRequest, positions: np.ndarray, t: float, dt: float
    ) -> ManagerEvent | None:
        robot = req.robot
        if not self.active[robot]:
            raise RuntimeError(f"Robot {robot} tidak aktif, tidak bisa leave.")
        remaining = sorted(set(np.flatnonzero(self.active).tolist()) - {robot})
        retained = [e for e in self.established_edges if robot not in e]
        comps = connected_components(remaining, retained)

        if len(comps) <= 1:
            # Bukan articulation vertex: langsung lepas bila memenuhi dwell
            if not self._can_switch(t, dt):
                return None
            removed = tuple(sorted(e for e in self.established_edges if robot in e))
            for e in removed:
                self.established_edges.remove(e)
            self.active[robot] = False
            self._started_leaves.add(robot)
            self.last_switch_time = float(t)
            if req.target_desired_positions is not None:
                self.desired_positions = np.asarray(req.target_desired_positions, dtype=float).copy()
            return ManagerEvent(
                time=float(t),
                kind="leave_complete",
                robot=robot,
                edges_removed=removed,
            )

        # Articulation vertex: tahan robot r, bangun jembatan make-before-break.
        # Prioritaskan minimal rigid component translation (menjaga seluruh edge bertahan tetap eksak
        # agar Akibat 6.1 berlaku), dengan req.target_desired_positions sebagai fallback.
        try:
            if self.bridge_target_mode == "formation":
                # v2 (Asumsi A5): target jembatan langsung dari x^d, target edge bertahan tidak diubah
                target = self.desired_positions.copy()
                bridges = self._select_bridges_for_given_target(robot, target, positions)
            else:
                target, bridges = self._build_minimal_bridge_plan(robot, positions)
        except RuntimeError:
            if req.target_desired_positions is None:
                raise
            target = np.asarray(req.target_desired_positions, dtype=float).copy()
            bridges = self._select_bridges_for_given_target(robot, target, positions)

        if self.budget_gate:
            # Admisi jembatan (v2): pasang jembatan hanya bila tiap jembatan sudah "dekat" (W_k <= W_eps pada
            # dinding sementara d_max + rho0) dan tagihan n*W_eps + sum M_rho*rho0 muat di sisa anggaran.
            # Jika belum: robot r tetap di formasi, tim terus meredam energi; cek ulang di langkah berikutnya.
            w_max, theta = 0.0, len(bridges) * self.w_eps
            for edge in bridges:
                i, j = edge
                delta = positions[i] - positions[j]
                d_k = float(np.linalg.norm(delta))
                rho0 = max(0.0, d_k - self.d_max + self.eps_rho)
                rel = target[i] - target[j]
                if d_k <= self.d_min:
                    w_max = float("inf")
                    break
                w_k, _ = edge_blf_value_grad(delta - rel, rel, self.d_min, self.d_max + rho0)
                w_max = max(w_max, float(w_k))
                theta += self._fence_cost(float(np.linalg.norm(rel)), rho0)
            if w_max > self.w_eps or not self._budget_allows(theta):
                if robot not in self.waiting_leaves:
                    self.waiting_leaves.add(robot)
                    return ManagerEvent(time=float(t), kind="leave_wait", robot=robot)
                return None
            self.budget_used += theta
            self.waiting_leaves.discard(robot)

        for edge in bridges:
            self._assign_prospective_edge(
                edge=edge,
                desired_positions=target,
                positions=positions,
                t=t,
                purpose="bridge",
            )
        self._pending_kind = "leave"
        self._pending_robot = robot
        self._pending_target_desired = target
        self._started_leaves.add(robot)
        return ManagerEvent(
            time=float(t),
            kind="bridge_start",
            robot=robot,
            edges_added=tuple(sorted(bridges)),
        )

    def compute_rho_dots(self, positions: np.ndarray, rhos: dict[Edge, float]) -> dict[Edge, float]:
        """Hitung drho_k/dt untuk semua prospective edge menggunakan Hukum kontrol 3.1 (bebas v)."""
        out: dict[Edge, float] = {}
        for edge, st in self.prospective.items():
            i, j = edge
            d_k = float(np.linalg.norm(positions[i] - positions[j]))
            rho_val = max(float(rhos.get(edge, st.rho)), 0.0)
            out[edge] = prospective_rho_dot(
                rho_k=rho_val,
                d_k=d_k,
                d_max=self.d_max,
                c_rho=self.c_rho,
                v_bar_c=self.v_bar_c,
                lambda_rho=self.lambda_rho,
            )
        return out

    def active_interactions(
        self, rhos_override: dict[Edge, float] | None = None
    ) -> list[InteractionSpec]:
        """Susun daftar interaksi BLF (established + prospective) saat ini."""
        specs: list[InteractionSpec] = []
        for edge in sorted(self.established_edges):
            specs.append(
                InteractionSpec(
                    edge=edge,
                    desired_relative=self._desired_rel(edge),
                    r_upper=self.d_max,
                    is_prospective=False,
                    purpose="established",
                    one_sided_robot=None,
                )
            )
        for edge in sorted(self.prospective.keys()):
            st = self.prospective[edge]
            rho_val = (
                max(float(rhos_override[edge]), 0.0)
                if (rhos_override is not None and edge in rhos_override)
                else max(st.rho, 0.0)
            )
            one_sided = (
                st.candidate_robot
                if (self.asymmetric_join_staging and st.purpose == "join")
                else None
            )
            specs.append(
                InteractionSpec(
                    edge=edge,
                    desired_relative=st.desired_relative,
                    r_upper=self.d_max + rho_val,
                    is_prospective=True,
                    purpose=st.purpose,
                    one_sided_robot=one_sided,
                )
            )
        return specs

    def is_active_graph_connected(self) -> bool:
        """Periksa apakah graf tim aktif (tanpa menghitung prospective edge) terhubung tunggal."""
        nodes = np.flatnonzero(self.active).tolist()
        return is_connected(nodes, list(self.established_edges))
