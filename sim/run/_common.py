"""Utilitas gaya gambar IEEE, penyimpanan PNG+PDF, dan tabel log.md untuk semua skenario run/."""

from __future__ import annotations

from collections.abc import Sequence
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402

# Lebar standar kolom jurnal/prosiding IEEE (inci)
COL1 = 3.50
COL2 = 7.16

# Palet muted (sedikit variasi, aman cetak hitam-putih bila dibantu gaya garis/marker).
# Kunci lama dipertahankan agar skrip lama tetap jalan, tetapi nadanya diredam.
PALETTE = {
    "dark": "#262626",   # garis utama
    "blue": "#4a6a8a",   # aksen utama (biru keabu-abuan)
    "red": "#9c5a52",    # batas/dinding (bata redup)
    "gray": "#9aa0a6",   # pembanding / garis bantu
    "light": "#d9dde1",  # isian pita
    "green": "#5e7d68",
    "orange": "#a98552",
    "purple": "#6f6a86",
}

SIM_ROOT = Path(__file__).resolve().parents[1]
RESULTS_ROOT = SIM_ROOT / "results"


def setup_ieee_style() -> None:
    """Gaya IEEE minimal: serif 8 pt, tanpa judul (keterangan di caption), tick ke dalam, tanpa grid tebal."""
    plt.rcParams.update(
        {
            "font.family": "serif",
            "font.serif": ["Times New Roman", "STIXGeneral", "DejaVu Serif"],
            "mathtext.fontset": "stix",
            "font.size": 8.0,
            "axes.titlesize": 8.0,
            "axes.labelsize": 8.0,
            "xtick.labelsize": 7.0,
            "ytick.labelsize": 7.0,
            "legend.fontsize": 7.0,
            "legend.frameon": False,
            "axes.linewidth": 0.6,
            "lines.linewidth": 1.0,
            "lines.markersize": 3.0,
            "xtick.direction": "in",
            "ytick.direction": "in",
            "xtick.major.width": 0.6,
            "ytick.major.width": 0.6,
            "axes.grid": False,
            "axes.prop_cycle": matplotlib.cycler(color=["#262626", "#4a6a8a", "#9aa0a6", "#9c5a52"]),
            "savefig.bbox": "tight",
            "savefig.pad_inches": 0.02,
            "pdf.fonttype": 42,
            "ps.fonttype": 42,
        }
    )


def panel_label(ax, text: str) -> None:
    """Label sub-gambar gaya IEEE, mis. '(a)', diletakkan di bawah sumbu."""
    ax.text(0.5, -0.36, text, transform=ax.transAxes, ha="center", va="top", fontsize=8)


def out_dir(name: str) -> Path:
    """Kembalikan dan pastikan folder output `sim/results/<name>` tersedia."""
    path = RESULTS_ROOT / name
    path.mkdir(parents=True, exist_ok=True)
    return path


def save_figure(fig: plt.Figure, folder: Path, stem: str, dpi: int = 200) -> tuple[Path, Path]:
    """Simpan gambar dalam format PNG (pratinjau cepat) dan PDF vektor (untuk paper)."""
    png_path = folder / f"{stem}.png"
    pdf_path = folder / f"{stem}.pdf"
    fig.savefig(png_path, dpi=dpi)
    fig.savefig(pdf_path)
    plt.close(fig)
    return png_path, pdf_path


def write_log(
    folder: Path,
    title: str,
    summary_lines: Sequence[str],
    headers: Sequence[str],
    rows: Sequence[Sequence[str]],
    extra_sections: Sequence[tuple[str, Sequence[str], Sequence[Sequence[str]]]] | None = None,
) -> Path:
    """Cetak tabel 'rumus vs numerik' ke stdout dan simpan sebagai `log.md`."""
    md_lines: list[str] = [f"# {title}", ""]
    for line in summary_lines:
        md_lines.append(line)
    md_lines.append("")

    def _append_table(hdrs: Sequence[str], rws: Sequence[Sequence[str]]) -> None:
        md_lines.append("| " + " | ".join(hdrs) + " |")
        md_lines.append("| " + " | ".join(["---"] * len(hdrs)) + " |")
        for row in rws:
            md_lines.append("| " + " | ".join(str(x) for x in row) + " |")
        md_lines.append("")

    _append_table(headers, rows)

    if extra_sections:
        for sec_title, sec_headers, sec_rows in extra_sections:
            md_lines.append(f"## {sec_title}")
            md_lines.append("")
            _append_table(sec_headers, sec_rows)

    text = "\n".join(md_lines)
    log_path = folder / "log.md"
    log_path.write_text(text, encoding="utf-8")
    print(text)
    return log_path
