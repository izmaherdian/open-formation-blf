# Referensi

PDF disimpan lokal dan **tidak** di-commit (hak cipta, lihat `.gitignore`). Entri BibTeX ada di `../refs.bib`. Nomor folder = urutan topik; nomor file di dalam tiap folder = peringkat relevansi di topik itu (`01` paling relevan).

Semua PDF di bawah disalin dari arsip `../open-formation-safety-dwellfree` dan `../open-formation-safety` (kedua repo arsip tetap utuh / *read-only*).

## 01-main-references/

1. **Şekercioğlu, De Carli, Dimarogonas (KTH), arXiv:2609.29939, 2026** (`01_Sekercioglu2026_Safe_Formation_Open_MultiRobot.pdf`): *Safe Formation Control of Open Multi-Robot Systems with Connectivity-Preserving Reconfiguration*. **Acuan utama paper ini** (double integrator, weighted recentered BLF, *Formation Manager* berbasis *prospective* & *bridging edges*, kestabilan TDADT). Kode asli ada di `../sim/baselines/sekercioglu`.
2. **Restrepo, Loría, Sarras, Marzat, IEEE CDC 2022** (`02_Restrepo2022_CDC_Open_MAS_Consensus_BLF.pdf`): *Consensus of Open Multi-agent Systems over Dynamic Undirected Graphs with Preserved Connectivity and Collision Avoidance*. **Induk langsung KTH** (BLF + Open MAS orde-1 berbasis *edge-agreement*).

Paper induk KTH lain yang dirujuk di `../refs.bib` (belum ada PDF lokal):
- Xue, Tang, Ren, Qian, Automatica 2022 (`xue2022multidimensional`): *multi-dimensional switched systems* & TDADT.
- Panagou, Stipanović, Voulgaris, IEEE CDC 2013 (`panagou2013multiobjective`): *Lyapunov-like barrier functions* untuk multi-agen.
- Feller & Ebenbauer, ACC 2015 (`feller2015weight`): *weight recentered barrier functions*.
- Zelazo, Rahmani, Mesbahi, IEEE CDC 2007 (`zelazo2007agreement`): *edge-Laplacian* berbasis *spanning tree*.

## 02-blf/ (fondasi dan aplikasi BLF)

1. **Tee, Ge, Tay, Automatica 2009** (`01_Tee_Ge_Tay2009_Automatica_Barrier_Lyapunov_Output_Constrained.pdf`): *Barrier Lyapunov Functions for the Control of Output-Constrained Nonlinear Systems*. Fondasi klasik BLF.
2. **Zhao, Zhu, Zhang, Sensors 2022** (`02_Zhao_Zhu_Zhang2022_Sensors_Enclosing_Quadrotor_BLF_Delay.pdf`): *Target Enclosing and Coverage Control for Quadrotors with Constraints and Time-Varying Delays*. Aplikasi BLF pada formasi quadrotor.

## 03-open-mas-baselines/ (Open MAS & pembanding terkait)

1. **Bodmer, Saccani, Zeilinger, Carron (ETH), arXiv:2607.04215, 2026** (`01_Bodmer_Saccani_Zeilinger_Carron2026_arXiv_Contract_Based_DMPC_PlugPlay.pdf`): *Anytime Plug-and-Play Control with Contract-Based Distributed MPC*. Pembanding utama Open MAS berbasis kontrak DMPC (tanpa dwell time, tetapi membutuhkan optimisasi online).
2. **Hendrickx & Martin, IEEE CDC 2017** (`02_Hendrickx_Martin2017_CDC_Open_MAS_Gossiping_Arrivals_Departures.pdf`): Definisi dasar sistem multi-agen terbuka (*open multi-agent systems*).
3. **Franceschelli & Frasca, IEEE TAC 2021** (`03_Franceschelli_Frasca2021_TAC_Stability_Open_MAS_Dynamic_Consensus.pdf`): Definisi kestabilan untuk sistem multi-agen terbuka.
4. **Jia, Chi, Liu, IFAC-PapersOnLine 2025** (`04_Jia_Chi_Liu2025_IFAC_PrescribedTime_NonDisruptive_Formation_OpenMAS.pdf`): *Prescribed-Time Non-Disruptive Formation Control in Open Multi-Agent Systems* (versi jurnal: TIE 2026 di `../refs.bib`).
5. **He & Jing, arXiv:2607.16709, 2026** (`05_He_Jing2026_Laplacian_Spectral_Shaping_OpenMAS.pdf`): *Laplacian Spectral Shaping for Non-Uniform Scaling Formation Control of Open Multi-Agent Systems*.
6. **He & Jing, arXiv:2605.29191 / IFAC 2026** (`06_He_Jing2026_IFAC_NonUniform_Scaling_Agent_Joining.pdf`): *Distributed Non-Uniform Scaling Control of Multi-Agent Formation with Dynamic Agent Joining*.
