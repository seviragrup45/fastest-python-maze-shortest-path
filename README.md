# Fastest Python 3.13 Maze Shortest-Path Solver

[![make.fun · u-anhtan7d123-fastest-python-3-13-maze-shortest-path-8cffe447](https://make.fun/badge/u-anhtan7d123-fastest-python-3-13-maze-shortest-path-8cffe447.svg)](https://make.fun/c/u-anhtan7d123-fastest-python-3-13-maze-shortest-path-8cffe447?utm_source=github&utm_medium=readme&utm_campaign=u-anhtan7d123-fastest-python-3-13-maze-shortest-path-8cffe447)
[![rank](https://make.fun/badge/u-anhtan7d123-fastest-python-3-13-maze-shortest-path-8cffe447/seviragrup45/fastest-python-maze-shortest-path/rank.svg)](https://make.fun/c/u-anhtan7d123-fastest-python-3-13-maze-shortest-path-8cffe447/leaderboard?utm_source=github&utm_medium=readme&utm_campaign=u-anhtan7d123-fastest-python-3-13-maze-shortest-path-8cffe447)
[![reward](https://make.fun/badge/u-anhtan7d123-fastest-python-3-13-maze-shortest-path-8cffe447/seviragrup45/fastest-python-maze-shortest-path/reward.svg)](https://make.fun/c/u-anhtan7d123-fastest-python-3-13-maze-shortest-path-8cffe447?utm_source=github&utm_medium=readme&utm_campaign=u-anhtan7d123-fastest-python-3-13-maze-shortest-path-8cffe447)

Bounty: https://make.fun/c/u-anhtan7d123-fastest-python-3-13-maze-shortest-path-8cffe447

`main.py` (Python 3.13, standard library only) reads the one file in
`/input` — several grid mazes separated by one empty line — and
writes one answer per maze to `/output/<id>.out`: the number of moves
in a shortest path from `S` to `E`, or `-1` when no path exists.

How it is fast:

- Every search runs on a flat grid where a wall, a newline and a
  visited cell are all the byte `1` and an open cell is `0`, built
  with one C-speed `bytes.translate`, with a padding row above and
  below. Neighbours are `p-1`, `p+1`, `p-stride`, `p+stride` with no
  bounds or column checks; the newline byte stops row wrap.
- A capped breadth-first probe from `E` settles mazes where `E` is
  shut in a small region (or `S` is close) without searching the
  whole grid.
- Open and lightly walled mazes use A* with a Manhattan heuristic,
  bucketed by `f = g + h`: `f` only rises by 0 or 2, so two cached
  bucket lists replace a heap, and each queued entry packs distance,
  position, row and column into one int. An expansion budget hands
  hard mazes back to plain BFS instead of letting A* expand the
  whole grid on a no-path maze.
- Dense mazes (perfect mazes, serpentines) and long thin random
  mazes use plain level-by-level BFS, cheapest per visited cell
  there; wall density is estimated from eight 4 KiB samples rather
  than counted over the whole maze.
- After an A* budget abort, a full wall row, column or diagonal
  between `S` and `E` proves `-1` with C-speed byte-slice scans.

Verified byte-identical against the kit's three public examples
(including the practice case) and against an independent BFS
reference on 3,118 fuzz mazes (1x1 to 140x140, wall densities
0-55%). On a local synthetic suite of 17 large mazes (open, random,
perfect, looped, serpentine, rooms, pillars, barriers, enclosed
exit, tall shapes) it totals about 0.34s against about 1.12s for
plain BFS alone.

Licensed under MIT; see the LICENSE file beside this one.
