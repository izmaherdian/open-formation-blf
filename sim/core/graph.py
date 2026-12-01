"""Utilitas graf tak berarah dan spanning-tree edge-Laplacian (v1 Bab 4.1)."""

from __future__ import annotations

from collections import deque
from collections.abc import Sequence

import numpy as np

Edge = tuple[int, int]


def canonical_edge(i: int, j: int) -> Edge:
    """Normalisasi indeks edge tak berarah agar selalu i < j."""
    if i == j:
        raise ValueError("Self-loop tidak diperbolehkan pada graf formasi.")
    return (i, j) if i < j else (j, i)


def connected_components(
    nodes: Sequence[int],
    edges: Sequence[Edge],
) -> list[list[int]]:
    """Cari seluruh komponen terhubung pada himpunan simpul `nodes` dan `edges`."""
    node_set = set(nodes)
    adj: dict[int, list[int]] = {u: [] for u in node_set}
    for i, j in edges:
        if i in node_set and j in node_set:
            adj[i].append(j)
            adj[j].append(i)

    visited: set[int] = set()
    comps: list[list[int]] = []
    for start in sorted(node_set):
        if start in visited:
            continue
        comp: list[int] = []
        queue = deque([start])
        visited.add(start)
        while queue:
            u = queue.popleft()
            comp.append(u)
            for v in sorted(adj[u]):
                if v not in visited:
                    visited.add(v)
                    queue.append(v)
        comps.append(sorted(comp))
    return comps


def is_connected(nodes: Sequence[int], edges: Sequence[Edge]) -> bool:
    """Kembalikan True jika graf pada `nodes` terhubung tunggal."""
    if len(nodes) <= 1:
        return True
    return len(connected_components(nodes, edges)) == 1


def incidence_matrix(
    n_robots: int,
    edges: Sequence[Edge],
) -> np.ndarray:
    """Bangun matriks insidensi berorientasi E_phi berukuran (N, M).

    Untuk edge k = (i, j): E[i, k] = +1 dan E[j, k] = -1,
    sehingga (E^T kron I_d) x menghasilkan x_i - x_j.
    """
    e_mat = np.zeros((n_robots, len(edges)), dtype=float)
    for col, (i, j) in enumerate(edges):
        e_mat[i, col] = 1.0
        e_mat[j, col] = -1.0
    return e_mat


def spanning_tree_decomposition(
    n_robots: int,
    edges: Sequence[Edge],
) -> tuple[np.ndarray, np.ndarray, np.ndarray, list[int], list[int]]:
    """Dekomposisi E_phi = [E_t, E_c] dengan E_c = E_t @ T_phi (v1 Bab 4.1).

    Mengembalikan:
      (E_t, E_c, T_phi, tree_indices, cycle_indices)
    """
    if not is_connected(list(range(n_robots)), edges):
        raise ValueError("Graf harus terhubung untuk membentuk spanning tree.")

    # Gunakan BFS/DSU sederhana untuk memilih N-1 edge spanning tree
    parent = list(range(n_robots))

    def _find(a: int) -> int:
        while parent[a] != a:
            parent[a] = parent[parent[a]]
            a = parent[a]
        return a

    tree_idx: list[int] = []
    cycle_idx: list[int] = []
    for idx, (i, j) in enumerate(edges):
        ri, rj = _find(i), _find(j)
        if ri != rj:
            parent[ri] = rj
            tree_idx.append(idx)
        else:
            cycle_idx.append(idx)

    e_full = incidence_matrix(n_robots, edges)
    e_t = e_full[:, tree_idx]
    e_c = e_full[:, cycle_idx] if cycle_idx else np.zeros((n_robots, 0), dtype=float)

    if cycle_idx:
        # E_t^T E_t positif definit, sehingga T_phi = (E_t^T E_t)^{-1} E_t^T E_c eksak
        t_phi = np.linalg.solve(e_t.T @ e_t, e_t.T @ e_c)
    else:
        t_phi = np.zeros((len(tree_idx), 0), dtype=float)

    return e_t, e_c, t_phi, tree_idx, cycle_idx


def spanning_tree_edge_laplacian(
    n_robots: int,
    edges: Sequence[Edge],
) -> tuple[np.ndarray, float, float]:
    """Hitung spanning-tree edge-Laplacian L_{e,t} = E_t^T E_t > 0 dan (lambda_min, lambda_max)."""
    e_t, _, _, _, _ = spanning_tree_decomposition(n_robots, edges)
    l_et = e_t.T @ e_t
    eigvals = np.linalg.eigvalsh(l_et)
    return l_et, float(eigvals[0]), float(eigvals[-1])
