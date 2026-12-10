# 64-Maze Blitz — Adaptive Bitboard BFS Solver

[![make.fun](https://make.fun/badge/u-bryanphan-64-maze-blitz-fastest-python-solver-wins-c2420142.svg)](https://make.fun/bounty/u-bryanphan-64-maze-blitz-fastest-python-solver-wins-c2420142?utm_source=github&utm_medium=readme&utm_campaign=u-bryanphan-64-maze-blitz-fastest-python-solver-wins-c2420142)
[![rank](https://make.fun/badge/u-bryanphan-64-maze-blitz-fastest-python-solver-wins-c2420142/kalutoxx/maze-blitz-64/rank.svg)](https://make.fun/bounty/u-bryanphan-64-maze-blitz-fastest-python-solver-wins-c2420142/leaderboard?utm_source=github&utm_medium=readme&utm_campaign=u-bryanphan-64-maze-blitz-fastest-python-solver-wins-c2420142)
[![reward](https://make.fun/badge/u-bryanphan-64-maze-blitz-fastest-python-solver-wins-c2420142/kalutoxx/maze-blitz-64/reward.svg)](https://make.fun/bounty/u-bryanphan-64-maze-blitz-fastest-python-solver-wins-c2420142?utm_source=github&utm_medium=readme&utm_campaign=u-bryanphan-64-maze-blitz-fastest-python-solver-wins-c2420142)

Exact shortest-path solver for batches of grid mazes, written for the
[64-Maze Blitz bounty](https://make.fun/bounty/u-bryanphan-64-maze-blitz-fastest-python-solver-wins-c2420142)
on make.fun. One file, `main.py`, Python 3.13 standard library only.

## What it does

Reads the batch from `/input/<id>.in` (stdin/stdout are not used in grading)
and writes one line per maze to `/output/<id>.out`: the minimum number of
4-directional steps from `S` to `E`, or `-1` if unreachable. Deterministic:
two runs produce byte-identical outputs.

## Method

Bit-parallel BFS with adaptive dispatch between two engines that share one
bit layout (each row is a Python `int` mask, bit `C-1-j` = column `j`):

- **Per-row BFS** — about 5 bigint ops per *active* row per layer. Wins when
  the frontier is thin (serpentine / spiral corridors: 1–3 active rows).
- **Whole-board BFS** — the whole grid is one `int` (row `r` at bits
  `[r*S, r*S+C)`, `S = C+2` guard bits stop left/right wraparound); about
  10 bigint ops per layer no matter how wide the frontier is. Wins on open,
  dense, rooms, and perfect mazes.

The solver starts per-row and switches to whole-board once the frontier's
row span is wide (span > 10 rows); conversion is a few shift-ORs, once per
maze. It keeps an `unvisited` mask per row instead of a `visited` mask, which
saves one bigint op per row.

## Measured speed (local, Python 3.12, shared VM — for scale only)

| Input | Time (`solve()` only, excl. interpreter start) |
|---|---|
| Dev practice test (40 mazes, ~212k cells) | ~13–14 ms |
| 8 self-generated hidden-style families (309 mazes, ~1.6M cells) | ~210 ms total |
| Slowest single family: 39 serpentine mazes (213k cells, answers to 5,883) | ~113–122 ms |

Correctness: passes all 3 public examples, all 8 self-generated hidden-style
families (serpentine, perfect/braided, rooms, pockets, dense near-percolation,
open, random, mixed), and a 3,000-case randomized differential test against
a plain deque BFS (0 mismatches), plus hand-checked edge cases (2×2,
2×120, 120×2, diagonal-only, boxed-in `S`).

## Files

- `main.py` — the whole entry.
- `LICENSE` — MIT.
