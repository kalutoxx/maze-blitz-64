# 64-Maze Blitz — Adaptive Bitboard BFS Solver (v2)

[![make.fun](https://make.fun/badge/u-bryanphan-64-maze-blitz-fastest-python-solver-wins-c2420142.svg)](https://make.fun/bounty/u-bryanphan-64-maze-blitz-fastest-python-solver-wins-c2420142?utm_source=github&utm_medium=readme&utm_campaign=u-bryanphan-64-maze-blitz-fastest-python-solver-wins-c2420142)
[![rank](https://make.fun/badge/u-bryanphan-64-maze-blitz-fastest-python-solver-wins-c2420142/kalutoxx/maze-blitz-64/rank.svg)](https://make.fun/bounty/u-bryanphan-64-maze-blitz-fastest-python-solver-wins-c2420142/leaderboard?utm_source=github&utm_medium=readme&utm_campaign=u-bryanphan-64-maze-blitz-fastest-python-solver-wins-c2420142)
[![reward](https://make.fun/badge/u-bryanphan-64-maze-blitz-fastest-python-solver-wins-c2420142/kalutoxx/maze-blitz-64/reward.svg)](https://make.fun/bounty/u-bryanphan-64-maze-blitz-fastest-python-solver-wins-c2420142?utm_source=github&utm_medium=readme&utm_campaign=u-bryanphan-64-maze-blitz-fastest-python-solver-wins-c2420142)

Exact shortest-path solver for batches of grid mazes, written for the
[64-Maze Blitz bounty](https://make.fun/bounty/u-bryanphan-64-maze-blitz-fastest-python-solver-wins-c2420142)
on make.fun. One file, `main.py`, Python 3.13 standard library only.

## What it does

Reads the batch from `MAKEFUN_INPUT_DIR` / `MAKEFUN_OUTPUT_DIR` when those
are set (the grader's per-run dirs), otherwise `/input/<id>.in` and
`/output/<id>.out` (stdin/stdout are not used in grading), and writes one
line per maze: the minimum number of 4-directional steps from `S` to `E`,
or `-1` if unreachable. Deterministic: two runs produce byte-identical
outputs. When a directory holds several `.in` files it picks the one that
parses as a valid maze batch (token count matches the declared number of
mazes) instead of blindly taking the first name — a stale file from another
entry must not hijack the run.

## Method

Bit-parallel BFS with adaptive dispatch between two engines that share one
bit layout (each row is a Python `int` mask, bit `C-1-j` = column `j`):

- **Per-row BFS** — about 5 bigint ops per *active* row per layer, with
  **corridor jumps (JPS-lite)**: while the frontier is a single row-span
  (1–3 active rows) a straight run of open cells is skipped in one jump
  instead of one layer per cell. Wins when the frontier is thin
  (serpentine / spiral corridors).
- **Whole-board BFS** — the whole grid is one `int` (row `r` at bits
  `[r*S, r*S+C)`, `S = C+2` guard bits stop left/right wraparound); about
  10 bigint ops per layer no matter how wide the frontier is. Wins on open,
  dense, rooms, and perfect mazes. Big mazes (`R*C >= 5000`) restart in a
  **bipartite whole-board engine** (checkerboard split, two independent
  frontiers), which halves the per-layer bigint width; small mazes use a
  single-int whole-board fallback.

The solver starts per-row and switches to whole-board once the frontier's
row span is wide (span > 4 rows); conversion is a few shift-ORs, once per
maze. It keeps an `unvisited` mask per row instead of a `visited` mask,
which saves one bigint op per row.

## Measured speed (local, shared VM — for scale only)

`solve()` only, excl. interpreter start, Python 3.12, 20 reps, 2 runs:

| Input | v1 | v2 | ratio |
|---|---|---|---|
| 8 self-generated hidden-style families + dev practice (9 files) | 195–201 ms | 77–82 ms | 0.40x (2.4–2.5x faster) |
| Slowest single family: 39 serpentine mazes (213k cells, answers to 5,883) | 103–108 ms | 5.6 ms | 0.05x (18x faster) |
| Perfect/braided family | 36–37 ms | 22–23 ms | 0.61x |
| Dev practice test (40 mazes, ~212k cells) | 13.3 ms | 11.4–12.6 ms | 0.86–0.95x |

Subprocess CPU (Python 3.13, env-dir I/O like the grader, 5 reps,
alternating v1/v2): serpentine 32.1 ms vs 138.2 ms (0.23x), perfect
54.3 ms vs 66.9 ms (0.81x), practice 40.9 ms vs 39.2 ms (1.04x —
startup-dominated; the solve itself is faster, see above).

Kit `grade-local --driver process --worktree`: **v2 scores 100/100
(3/3: ex1-brief 34/34, ex2-edges 33/33, p1-practice 33/33)**. The v1
baseline scores 0/100 on this machine because it reads `/input` before
`MAKEFUN_INPUT_DIR` and writes `/output` before `MAKEFUN_OUTPUT_DIR`,
so under the process driver it reads a stale file and writes where the
driver never looks; v2 checks the env dirs first, which is also what
makes it robust on the real grader.

Correctness: passes all 3 public examples, all 8 self-generated
hidden-style families (serpentine, perfect/braided, rooms, pockets,
dense near-percolation, open, random, mixed), and a 3,016-case
randomized differential test against a plain deque BFS (0 mismatches:
3,000 random cases across all 8 kinds plus a new spiral-corridor
family, 8 hand-checked edge cases, the 8 synth families, and the
3 public examples). Spiral corridors are tested because the hidden set
is known to include them and the generator's serpentine family is
snake-only.

## Files

- `main.py` — the whole entry.
- `LICENSE` — MIT.
