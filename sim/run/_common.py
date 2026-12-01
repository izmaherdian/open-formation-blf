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

# Palet warna ramah cetak & konsisten lintas gambar
PALETTE = {
    "blue": "#1f5a99",
    "red": "#c0392b",
    "green": "#1e7a46",
    "orange": "#d97706",
    "purple": "#6d28d9",
    "gray": "#5b6470",
    "dark": "#1f2937",
}

SIM_ROOT = Path(__file__).resolve().parents[1]
RESULTS_ROOT = SIM_ROOT / "results"


def setup_ieee_style() -> None:
    """Setel gaya Matplotlib bergaya IEEE (font serif, garis tipis rapi, grid halus)."""
    plt.rcParams.update(
        {
            "font.family": "serif",
            "font.serif": ["Times New Roman", "STIXGeneral", "DejaVu Serif"],
            "mathtext.fontset": "stix",
            "font.size": 8.5,
            "axes.titlesize": 9.0,
            "axes.labelsize": 8.5,
            "xtick.labelsize": 7.5,
            "ytick.labelsize": 7.5,
            "legend.fontsize": 7.5,
            "axes.linewidth": 0.7,
            "lines.linewidth": 1.25,
            "grid.linewidth": 0.45,
            "grid.alpha": 0.35,
            "axes.grid": True,
            "savefig.bbox": "tight",
            "savefig.pad_inches": 0.04,
            "pdf.fonttype": 42,
            "ps.fonttype": 42,
        }
    )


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
