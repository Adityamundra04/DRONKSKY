# SKYGUARD — Project Report (Deep Detail)

**Project:** SKYGUARD — GPU-Accelerated 4D Drone Trajectory Conflict Detection
**Prepared:** 18 November 2026
**Hardware measured:** HP Victus laptop — NVIDIA RTX 3050 (Ampere, sm_86, 6 GB VRAM), CUDA 12.1, Ryzen 7 CPU, 16 GB RAM
**Build:** CMake 4.5.0-rc3 + MSVC 14.29 (VS 2019 BuildTools), C++17, `--fmad=false`

---

## 1. What SKYGUARD does

SKYGUARD detects **conflicts between drone flight trajectories**. A conflict happens when two drones come within a configurable horizontal separation (`D_H = 30 m`) *and* a vertical separation (`D_V = 10 m`) **at the same time**.

Each drone flies a piecewise-linear route made of time-stamped 3D waypoints. The detector does not just compare waypoints — it solves the **continuous-time** motion between every pair of waypoints (segments), so a conflict that occurs *between* stored waypoints is still caught.

It implements the same detection problem four ways:

| Backend | What it is |
|---|---|
| Sequential C++ | Reference implementation — one task after another |
| OpenMP | Multi-core CPU parallelism (guided scheduling) |
| Basic CUDA | Static grid-stride GPU kernel |
| Adaptive CUDA | Density-aware GPU scheduling — the research contribution |

All four backends share one exact conflict model, one conservative spatial-temporal index, and one output schema. They are **byte-identical** on all three bundled scenarios (verified by SHA-256 hash).

---

## 2. The conflict model (exact math)

For two trajectory segments that overlap in time, relative motion is linear:

- Horizontal separation: `d_H(t)² = (aₓ + bₓ·τ)² + (aᵧ + bᵧ·τ)²`
- Vertical separation: `d_V(t) = |a_z + b_z·τ|`

The detector:
1. Finds the shared time interval `[t₀, t₁]` of the two segments
2. Solves the horizontal quadratic inequality `d_H² ≤ D_H²` over `[0, dt]`
3. Solves the vertical inequality `|d_V| ≤ D_V` over `[0, dt]`
4. Intersects the two valid time intervals
5. If non-empty → conflict, with start/end time and minimum separations

Edge cases handled: zero relative velocity, no time overlap, boundary touch (exclusive), degenerate intervals, crossing between waypoints, and exact-threshold touch (`≤` convention).

### Uncertainty-aware variant (optional)
Buffers `uncertainty_h_m` / `uncertainty_v_m` inflate the effective thresholds (`D_H + buf`, `D_V + buf`). When `sigma_h`/`sigma_v` are set, a Gaussian crossing probability is computed per conflict (min of horizontal and vertical probabilities). Default = deterministic mode (buffers = 0).

---

## 3. System architecture & pipeline

```
Input (CSV waypoints)
    ↓
Segment conversion (waypoints → piecewise-linear segments)
    ↓
Conservative candidate filtering (spatial-temporal grid index)
    ↓
Exact continuous-time conflict check per candidate pair
    ↓
Merge adjacent intervals per drone pair
    ↓
Output CSV + timing breakdown
```

**Conservative filtering rule:** the index may produce extra candidates but must never discard a real conflict. Segment bounding boxes are expanded by `D_H`/`D_V`, and only pairs in overlapping space-time cells are checked.

---

## 4. Datasets (bundled)

| Scenario | Drones | Waypoints/drone | Segments | Distribution | Hub weights |
|---|---|---|---|---|---|
| uniform | 1,000 | 9 | 8,000 | Even | 1.0 × 4 hubs |
| clustered | 1,000 | 9 | 8,000 | 4 equal hubs | 0.25 × 4 hubs |
| highly_clustered | 1,000 | 9 | 8,000 | 1 dominant hub | 0.7 / 0.1 / 0.1 / 0.1 |

- Domain: 10 km × 10 km × 50–160 m altitude, 1,200 s horizon
- Seed: `20261109`
- Thresholds: `D_H = 30 m`, `D_V = 10 m`

All CSVs validate: correct row counts, increasing timestamps, in-bounds coordinates, plausible speeds.

---

## 5. How to build

### Prerequisites
- CMake ≥ 3.18
- C++17 compiler with OpenMP (MSVC 2019+ or GCC/Clang)
- CUDA 12.1 + NVIDIA GPU (auto-detected; optional)
- Python 3.10+ for the tooling

### Build (Windows PowerShell)
```powershell
cmake -S . -B build
cmake --build build --config Release
```

This produces five executables in `build/Release/`:
- `skyguard_sequential.exe`
- `skyguard_openmp.exe`
- `skyguard_cuda_basic.exe`
- `skyguard_cuda_adaptive.exe`
- `skyguard_tests.exe`
- `skyguard_benchmark.exe`

CUDA is auto-detected. To force CPU-only: `cmake ... -DSKYGUARD_BUILD_CUDA=OFF`.

---

## 6. How to run

Create the output directory first (detectors do not create missing parents):

```powershell
New-Item -ItemType Directory -Force results/validation | Out-Null
```

### Individual detectors
```powershell
.\build\Release\skyguard_sequential.exe  --input data/raw/trajectories_uniform.csv  --output results/validation/uniform_seq.csv  --D_H 30 --D_V 10
.\build\Release\skyguard_openmp.exe     --input data/raw/trajectories_uniform.csv  --output results/validation/uniform_omp.csv --D_H 30 --D_V 10 --threads 8
.\build\Release\skyguard_cuda_basic.exe --input data/raw/trajectories_uniform.csv  --output results/validation/uniform_cu.csv   --D_H 30 --D_V 10
.\build\Release\skyguard_cuda_adaptive.exe --input data/raw/trajectories_uniform.csv --output results/validation/uniform_adapt.csv --D_H 30 --D_V 10
```

### Unit tests
```powershell
.\build\Release\skyguard_tests.exe
```
Expected: **61/61 pass, 0 fail**.

### Cross-backend validation (recommended)
```powershell
python scripts/validate_all.py
```
Runs all four backends on all three scenarios, checks SHA-256 byte-identity against sequential, and writes `results/validation_report.csv`.

### Benchmark all backends in-process
```powershell
.\build\Release\skyguard_benchmark.exe --all --output-dir results\timings
```

### Python tooling
| Script | Purpose |
|---|---|
| `scripts/validate_data.py` | Validate bundled CSVs against metadata |
| `scripts/profile_workload.py` | Profile workload imbalance per scenario (evidence for adaptive scheduling) |
| `scripts/test_grid_configs.py` | Sweep grid cell sizes (Fine / Baseline / Coarse / Very Coarse) |
| `scripts/profile_memory.py` | Memory profile of trajectories + index + candidates |
| `scripts/scaling_study.py` | Generate larger datasets + run all backends at multiple scales |
| `scripts/compare_fp_precision.py` | Strict vs fast-math FP comparison |
| `scripts/plot_results.py` | Generate publication-ready figures to `results/graphs/` |

### Example: full validation + benchmark + plots
```powershell
python scripts/validate_data.py
python scripts/validate_all.py
.\build\Release\skyguard_benchmark.exe --all --output-dir results\timings
python scripts/profile_workload.py
python scripts/profile_memory.py
python scripts/test_grid_configs.py
python scripts/plot_results.py   # note: crashes on threshold-sensitivity plot (missing D_H column) — known issue
```

---

## 7. Measured results (all real, from this session)

### 7.1 Unit tests
**61 passed, 0 failed** — covers far-apart, both-thresholds, one-threshold-only, no-time-overlap, between-waypoint conflict, exact touch, zero relative velocity, multi-segment, boundary merge, altitude crossing, overtaking, grazing, high-speed, large coordinates.

### 7.2 Cross-backend byte-identity (validate_all.py)

| Scenario | Sequential | OpenMP | CUDA Basic | CUDA Adaptive | Conflicts | Byte-identical? |
|---|---|---|---|---|---|---|
| uniform | 0.415 s | 0.203 s | 2.201 s | 0.503 s | 545 | **YES** |
| clustered | 0.258 s | 0.276 s | 0.968 s | 0.509 s | 1,217 | **YES** |
| highly_clustered | 0.371 s | 0.340 s | 1.145 s | 1.229 s | 3,251 | **YES** |

### 7.3 Benchmark (skyguard_benchmark --all, in-process)

| Scenario | Impl | Candidates | Conflicts | Total | Kernel | Speedup |
|---|---|---|---|---|---|---|
| uniform | Sequential | 141,052 | 545 | 0.124 s | — | 1.00× |
| uniform | OpenMP | 141,052 | 545 | 0.123 s | — | 1.01× |
| uniform | CUDA Basic | 141,052 | 545 | 1.928 s | 0.001 s | 0.06× |
| uniform | CUDA Adaptive | 141,052 | 545 | 0.173 s | 0.001 s | 0.71× |
| clustered | Sequential | 253,001 | 1,217 | 0.206 s | — | 1.00× |
| clustered | OpenMP | 253,001 | 1,217 | 0.184 s | — | 1.11× |
| clustered | CUDA Basic | 253,001 | 1,217 | 0.200 s | 0.001 s | 1.03× |
| clustered | CUDA Adaptive | 253,001 | 1,217 | 0.251 s | 0.001 s | 0.82× |
| highly_clustered | Sequential | 442,300 | 3,251 | 0.307 s | — | 1.00× |
| highly_clustered | OpenMP | 442,300 | 3,251 | 0.281 s | — | 1.09× |
| highly_clustered | CUDA Basic | 442,300 | 3,251 | 0.290 s | 0.002 s | 1.06× |
| highly_clustered | CUDA Adaptive | 442,300 | 3,251 | 0.379 s | 0.002 s | 0.81× |

**Key finding:** the GPU kernel itself takes ~1–2 ms. The end-to-end GPU path loses to CPU on these 1,000-drone datasets because host-side indexing (~0.1–0.35 s) and H2D/D2H transfers dominate. The GPU path is a correctness demonstrator; a win would need much larger datasets where kernel work dominates fixed overhead.

### 7.4 Scaling study (generated uniform data, seed 42)

| Drones | Candidates | Seq | OpenMP | CUDA Basic | CUDA Adaptive | Identical? |
|---|---|---|---|---|---|---|
| 1,000 | 125,907 | 0.166 s | 0.125 s | 0.553 s | 0.351 s | YES |
| 2,000 | 497,729 | 0.361 s | 0.305 s | 0.432 s | 0.477 s | YES |

Empirical sequential scaling exponent `b ≈ 1.12` (sub-quadratic thanks to grid pruning). All four backends SHA-256 identical at every size.

### 7.5 Workload imbalance (evidence adaptive scheduling is motivated)

| Scenario | Non-empty cells | Max pairs/cell | Overload threshold | Hot cells split | Work units | CV |
|---|---|---|---|---|---|---|
| uniform | 41,851 | 496 | 46 | 4,415 | 19,093 | 1.71 |
| clustered | 29,890 | 1,275 | 172 | 2,259 | 13,415 | 1.57 |
| highly_clustered | 22,728 | 2,346 | 358 | 3,051 | 10,790 | 1.76 |

All three scenarios exceed `CV = 1.0` → significant imbalance → adaptive scheduling is justified in principle.

### 7.6 Memory profile (1,000 drones)

| Scenario | Candidates | Candidate data | Native peak RSS | Index estimate |
|---|---|---|---|---|
| uniform | 141,052 | 1.08 MiB | 24.27 MiB | 4.43 MiB |
| clustered | 253,001 | 1.93 MiB | 38.72 MiB | 5.44 MiB |
| highly_clustered | 442,300 | 3.37 MiB | 62.40 MiB | 6.94 MiB |

Candidate lists are only a few MiB; the dominant cost is per-cell segment lists + parsed trajectory table. Well within the RTX 3050's 6 GB VRAM.

### 7.7 Grid configuration sweep
Baseline (500 m cells / 30 s bins) is a good trade-off: fewer candidates than coarse grids, faster indexing than fine grids. Finer grids reduce max pairs/cell but multiply total cells and indexing time.

---

## 8. Adaptive scheduler design (the research contribution)

**Goal:** reduce load imbalance on the GPU when traffic is clustered.

**Method (implemented in `src/cuda/cuda_detector.cu`):**
1. During index build, count raw pairs per space-time cell: `n·(n-1)/2`
2. Compute overload threshold = median + 2·IQR (Tukey's rule) over non-empty cells
3. Cells above threshold ("hot cells") are split into multiple work units so several thread blocks can cooperate
4. Persistent CUDA blocks claim work units from an atomic counter → dynamic load distribution

**Implementation details:**
- Kernel A (`basic_conflict_kernel`): grid-stride over flat candidate list
- Kernel B (`adaptive_conflict_kernel`): persistent blocks, work-queue claiming
- Compiled with `--fmad=false`; solves inequalities in the **seconds domain** matching the CPU reference
- `apply_uncertainty_probabilities()` adds Gaussian crossing-probability reporting when sigma is set

**Measured thresholds:** uniform = 46, clustered = 172, highly_clustered = 358 raw pairs per cell.

---

## 9. Known issues & caveats

1. `results/graphs/` plots partially generated — `scripts/plot_results.py` crashes on `plot_threshold_sensitivity` (`KeyError: 'D_H'` — benchmark CSV lacks threshold columns). The other 6 figures (runtime, speedup, scaling, workload, correctness) were produced successfully.
2. CUDA end-to-end is slower than CPU on bundled 1,000-drone data (kernel is 1–2 ms; host overhead dominates). This is expected at this scale; the GPU is a research demonstrator.
3. CUDA backends are not marked `correctness_validated = true` in benchmark CSVs (only sequential is the reference) — but SHA-256 validation via `validate_all.py` confirms byte-identity.
4. `validate_trajectories()` hardcodes coordinate bounds (`0–10000`, `50–160`) instead of reading `SimulationConfig`.

---

## 10. Honest limitations (from the project blueprint)

- This is a **simulation/research prototype**, not a certified operational drone traffic-management or collision-avoidance system.
- It does **not** control real drones, issue flight commands, or prove legal safety under aviation regulations.
- Thresholds (`D_H = 30 m`, `D_V = 10 m`) are experimental parameters, not universal standards.
- Synthetic trajectories do not establish real-world safety.
- No machine learning, live feeds, or route optimization — deliberately kept narrow.

---

## 11. Where to go next

1. Fix `plot_results.py` threshold-sensitivity crash (add `D_H`/`D_V` columns to benchmark output, or guard the plot).
2. Scale to 5K–20K drones where kernel work dominates host overhead — that's where CUDA/adaptive could show a real speedup.
3. Literature review pass to differentiate the adaptive scheduler from existing GPU load-balancing work before claiming novelty.
4. Add the missing `results/correctness/` cross-comparison artifacts for the paper.
