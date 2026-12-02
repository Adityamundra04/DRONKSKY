# SKYGUARD — 3-Person Presentation Script

**Use:** Project demo / thesis defense / class presentation  
**Speakers:** Alice (intro & system), Bob (GPU & adaptive scheduler), Carol (results & honesty)  
**Total time:** ~10 minutes  
**Props:** Laptop running SKYGUARD, optional screen showing `results/graphs/` figures

---

## [0:00–0:05] OPENING — Alice

**Alice:**  
"Hi everyone. I'm Alice, and with me are Bob and Carol. We're here to talk about SKYGUARD — a research project that answers one question: *Can we use a GPU to detect drone conflicts faster than a CPU, without missing any real conflicts?*

SKYGUARD stands for **GPU-Accelerated 4D Drone Trajectory Conflict Detection**. Imagine hundreds of delivery drones sharing the same city airspace. A traffic manager needs to know which pairs will violate safety separation — 30 meters horizontally and 10 meters vertically — at the same time. Naively you compare every drone with every other drone, which grows quadratically: 10,000 drones means nearly 50 million pairs. That's a lot of distance calculations.

SKYGUARD solves exactly that — in continuous time, not just at stored waypoints — across four parallel backends: sequential C++, OpenMP on the CPU, and two CUDA implementations on an NVIDIA GPU. The newest one, an adaptive GPU scheduler, is the research contribution.

We measured it on a real laptop — an HP Victus with an RTX 3050 — and we'll show you the numbers."

---

## [0:05–1:30] THE SYSTEM — Alice

**Alice:**  
"Let me walk through how it works. Each drone flies a piecewise-linear route — a series of timestamped 3D waypoints. The detector turns consecutive waypoints into segments, then for every pair of segments it solves the exact continuous-time math: does the horizontal distance ever drop below 30 meters *while* the vertical distance is below 10 meters *at the same instant*?

It solves a quadratic for the horizontal condition, a linear inequality for vertical, intersects the two time intervals, and if they overlap — conflict. This catches conflicts that happen *between* stored waypoints, which a simple waypoint sampler would miss.

To keep it fast, it uses a conservative spatial-temporal grid index: it only generates candidate pairs for segments that share a cell in space and time. Conservative means it may produce extra candidates, but it never throws away a real one. The exact checker then removes false positives.

All four backends — sequential, OpenMP, basic CUDA, and adaptive CUDA — share the same conflict model and output format. And we verified they are **byte-identical** on all three test scenarios."

**Alice gestures to the screen:**  
"If you want to try it yourself: build with CMake, then run the four executables on `data/raw/trajectories_uniform.csv` with `--D_H 30 --D_V 10`. All four will print '545 conflicts' and produce identical CSVs. The unit suite — 61 tests — passes clean."

---

## [1:30–3:00] THE GPU & ADAPTIVE SCHEDULER — Bob

**Bob:**  
"I built the GPU side. We have two CUDA kernels.

The **basic CUDA** kernel uses a static grid-stride schedule: every thread walks the flat candidate list with a fixed stride. Simple, but rigid — if one region of the candidate list is dense, whichever block reaches it gets stuck with all the work.

The **adaptive CUDA** kernel is the research contribution. Here's the idea: during index construction we count how many candidate pairs each space-time cell creates. In clustered traffic, a few cells are massively overloaded while most are empty. We compute an overload threshold — median plus twice the interquartile range — and any cell above it gets *split* into several work units. Persistent thread blocks then claim work units from an atomic counter, so the dense work gets spread across the GPU dynamically instead of monopolizing one block.

Let me give you the measured numbers from the highly clustered scenario:
- 22,728 non-empty cells
- The busiest cell alone holds 2,346 candidate pairs
- Overload threshold: 358 pairs per cell
- 3,051 hot cells split into 10,790 work units

So the imbalance is real, and the scheduler does address it structurally."

**Bob:**  
"One honest note: on these 1,000-drone datasets the GPU kernel itself takes only 1–2 milliseconds. The end-to-end GPU path pays for host-side indexing and CPU–GPU transfers, so it's actually slower than OpenMP here. The adaptive scheduler shaves host-side scheduling cost but adds its own grouping overhead. The GPU is a correctness demonstrator at this scale — the win would appear on much larger datasets where the kernel work dominates fixed overhead. That's exactly what our scaling study is set up to measure next."

---

## [3:00–4:30] THE RESULTS — Carol

**Carol:**  
"Here's what we actually measured. First, correctness: all four backends produce **byte-identical** conflict files on uniform, clustered, and highly clustered scenarios — verified by SHA-256 hash. The adaptive scheduler preserves exact results; it changes *how* work is scheduled, not *what* is detected.

Now the timing, from our benchmark run:

| Scenario | Sequential | OpenMP | CUDA Basic | CUDA Adaptive | Conflicts |
|---|---|---|---|---|---|
| Uniform | 0.124 s | 0.123 s | 1.928 s | 0.173 s | 545 |
| Clustered | 0.206 s | 0.184 s | 0.200 s | 0.251 s | 1,217 |
| Highly clustered | 0.307 s | 0.281 s | 0.290 s | 0.379 s | 3,251 |

OpenMP is the fastest backend on every scenario. CUDA Basic is competitive on clustered traffic but pays transfer overhead. CUDA Adaptive is between them. Again — kernel time is ~1 ms; host overhead dominates at this scale."

**Carol:**  
"We also ran a scaling study generating datasets from 1,000 to 2,000 drones. All four backends stayed byte-identical (same SHA-256) at every size, and conflict counts grew roughly as expected. The sequential version scales sub-quadratically — about N^1.12 — because the grid index prunes most pairs."

**Carol points to the graphs:**  
"The figures in `results/graphs/` show runtime by scenario, speedup vs sequential, scaling with drone count, and workload distribution. The workload profile confirms the motivation: in every scenario the coefficient of variation exceeds 1.0, meaning significant imbalance — which is exactly what the adaptive scheduler is designed to smooth."

---

## [4:30–5:30] HONEST LIMITS — Carol

**Carol:**  
"Before we close, some honest limitations, straight from the project's own blueprint:

First, this is a **research prototype**, not a certified drone traffic system. It does not control real drones, issue flight commands, or prove legal safety under aviation rules.

Second, the thresholds — 30 m horizontal, 10 m vertical — are experimental parameters, not universal standards.

Third, everything here runs on synthetic, deterministic trajectories. That's fine for controlled experiments, but it does not establish real-world safety.

And fourth: we have not yet done the full literature search required to claim novelty for the adaptive scheduler. GPU collision detection and load balancing already exist, so any novelty claim must be backed by a systematic review of IEEE Xplore, ACM, and Scopus.

The project's guiding principle is worth quoting: *correctness first, then efficiency, then prove it with repeatable experiments.* We've done the first two; the third is the next milestone."

---

## [5:30–6:30] DEMO — Alice

**Alice:**  
"Let me show it live. I'll run the sequential and OpenMP detectors on the uniform dataset, then `validate_all.py` to confirm all four backends match, and we'll look at the conflict CSV it produces."

**[Live demo — ~45 seconds]**
1. `.\build\Release\skyguard_tests.exe` → "61 passed, 0 failed"
2. `python scripts/validate_all.py` → "ALL BYTE-IDENTICAL" on all 3 scenarios
3. Open `results/validation/conflicts_uniform_sequential.csv` → show a few rows: drone pair, conflict start/end, min separation under 30 m / 10 m

**Alice:**  
"See that? Drone 5 and 988 came within 26.9 meters horizontally and 7.8 meters vertically, at the same time, starting at 556.9 seconds. That's a real, continuous-time conflict caught between waypoints."

---

## [6:30–7:00] HOW TO USE IT — Alice

**Alice:**  
"If you want to run SKYGUARD yourself:

**Build:** `cmake -S . -B build`, then `cmake --build build --config Release`.

**Run a detector:** `.\build\Release\skyguard_sequential.exe --input data/raw/trajectories_uniform.csv --output results/out.csv --D_H 30 --D_V 10`. Same command works for OpenMP (`--threads 8`), CUDA Basic, and CUDA Adaptive.

**Run everything:** `python scripts/validate_all.py` for cross-backend validation, `.\build\Release\skyguard_benchmark.exe --all` for the full timing table, `python scripts/plot_results.py` for figures.

All source is under `src/`, Python tooling under `scripts/`, and docs under `docs/`."

---

## [7:00–7:30] CLOSING — All

**Bob:**  
"To summarize: SKYGUARD proves you can do exact, continuous-time 4D drone conflict detection across CPU and GPU backends with byte-identical results."

**Carol:**  
"And the adaptive GPU scheduler is a real, implemented research contribution — but at this dataset size the CPU still wins on wall time. The GPU advantage awaits larger scales."

**Alice:**  
"Thank you. We're happy to take questions — about the math, the CUDA implementation, or the experimental method."

**[End — invite questions]**

---

## Speaker cues & timing notes

| Speaker | Segments | Approx. time |
|---|---|---|
| Alice | Opening, System, Demo, How-to-use, Closing | ~4 min |
| Bob | GPU & adaptive scheduler | ~1.5 min |
| Carol | Results, honest limits | ~1.5 min |

**Backup answers for Q&A:**
- *Why not just compare waypoints?* Because a conflict can occur between two stored waypoints; continuous-time solves the segments.
- *Why is CUDA slower?* Kernel is ~1 ms; host indexing + transfers dominate at 1,000 drones. Needed larger N for GPU to win.
- *Is the adaptive scheduler proven faster?* Not yet on these datasets — it structurally reduces imbalance, but host-side grouping cost eats the gain. That's an open, honest result.
- *What does 'byte-identical' mean?* Same conflict pairs, same intervals, same min separations — verified by SHA-256 hash, not just by count.
