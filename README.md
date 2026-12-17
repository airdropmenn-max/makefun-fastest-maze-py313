# Fastest Python 3.13 Maze Shortest-Path Solver

![make.fun bounty](https://make.fun/badge/u-anhtan7d123-fastest-python-3-13-maze-shortest-path-8cffe447.svg)
![rank](https://make.fun/badge/u-anhtan7d123-fastest-python-3-13-maze-shortest-path-8cffe447/airdropmenn-max/makefun-fastest-maze-py313/rank.svg)
![reward](https://make.fun/badge/u-anhtan7d123-fastest-python-3-13-maze-shortest-path-8cffe447/airdropmenn-max/makefun-fastest-maze-py313/reward.svg)

Entry for the make.fun bounty [Fastest Python 3.13 Maze Shortest-Path Solver](https://make.fun/bounty/u-anhtan7d123-fastest-python-3-13-maze-shortest-path-8cffe447).

`main.py` (Python 3.13, standard library only) reads the single `.in` file from
`MAKEFUN_INPUT_DIR` (or `/input`), solves every maze in it in order, and writes
one integer per line to the matching `.out` file in `MAKEFUN_OUTPUT_DIR`
(or `/output`): the fewest 4-directional moves from `S` to `E`, or `-1` when
no path exists.

## Algorithm

Each maze is routed by shape, because no single search wins everywhere:

- No walls at all: the answer is the Manhattan distance.
- Sparse walls (or a pillar lattice): A* with a Manhattan heuristic and heap
  items packed into single ints, under a pop budget. If the budget runs out
  (a barrier / no-path grid where A* would flood the reachable side), it
  falls back to a whole-grid bitset BFS under a level cap, then to
  bidirectional BFS. A complete wall row or column between `S` and `E` is
  detected up front and answered `-1` immediately.
- Dense walls: bidirectional BFS expanding the smaller frontier one level at
  a time over wall-padded byte grids (the row newline and padded rows are
  walls, so neighbours need no bounds checks and never wrap), with exact
  meeting costs from a distance array. If both frontiers stay tiny after a
  short probe (corridor / perfect-maze shape), it restarts as plain
  unidirectional BFS, which is cheaper per cell there.
- Small mazes: plain level BFS.

Correctness was fuzzed against an independent reference BFS on thousands of
random and structured mazes (all densities, 1×N / N×1, edge `S`/`E`,
wrap-around traps, no-path cases), and the public examples pass byte for byte.
