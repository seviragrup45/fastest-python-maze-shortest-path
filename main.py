"""Fastest Python 3.13 maze shortest-path solver.

Reads the one file in the input directory (several grid mazes separated
by one empty line) and writes one answer per maze: the number of moves
in a shortest path from S to E, or -1 when E cannot be reached.

Strategy, chosen per maze from its size, wall density and shape:

* A short breadth-first probe from E (capped expansions) settles mazes
  where E is shut in a small region, or S is close to E.
* Open and lightly walled mazes go to A* with a Manhattan heuristic,
  bucketed by f = g + h (f only ever rises by 0 or 2, so two cached
  bucket lists replace a heap). An expansion budget guards it: past
  the budget the maze is handed to plain BFS instead.
* Dense mazes (perfect mazes, serpentines) and long thin random
  mazes go straight to plain level-by-level BFS, which is cheapest
  per visited cell there.
* After an A* budget abort, a full wall row, column or diagonal
  between S and E proves -1 without searching either side.

Every search works on a flat grid where a wall, a newline and a
visited cell are all the byte 1 and an open cell is 0, with one
padding row of 1s above and below, so neighbours are p-1, p+1,
p-stride and p+stride with no bounds or column checks: the newline
byte at each row end stops any wrap to the next row.
"""

import os

# '#' (35), '\n' (10) and 'S' (83) become 1 (blocked / already
# visited); '.' and 'E' become 0 (open).
TABLE = bytes(1 if c in b"#\nS" else 0 for c in range(256))


def plain_bfs(base, stride, start, target, use_list):
    """Level-by-level BFS from start; returns distance or -1."""
    pad = b"\x01" * stride
    raw = pad + base + pad
    grid = list(raw) if use_list else bytearray(raw)
    queue = [start]
    append = queue.append
    head = 0
    dist = 0
    while head < len(queue):
        end = len(queue)
        dist += 1
        while head < end:
            p = queue[head]
            head += 1
            n = p + 1
            if not grid[n]:
                if n == target:
                    return dist
                grid[n] = 1
                append(n)
            n = p + stride
            if not grid[n]:
                if n == target:
                    return dist
                grid[n] = 1
                append(n)
            n = p - 1
            if not grid[n]:
                if n == target:
                    return dist
                grid[n] = 1
                append(n)
            n = p - stride
            if not grid[n]:
                if n == target:
                    return dist
                grid[n] = 1
                append(n)
    return -1


def probe_from_exit(base, stride, start, target, cap):
    """BFS from E, at most cap expansions.

    Returns the distance when S is reached, -1 when E's whole region
    is exhausted (no path), or None when the cap is hit first.
    """
    pad = b"\x01" * stride
    grid = bytearray(pad + base + pad)
    grid[target] = 1
    queue = [target]
    append = queue.append
    head = 0
    dist = 0
    expanded = 0
    while head < len(queue):
        end = len(queue)
        dist += 1
        while head < end:
            p = queue[head]
            head += 1
            expanded += 1
            if expanded > cap:
                return None
            n = p + 1
            if n == start:
                return dist
            if not grid[n]:
                grid[n] = 1
                append(n)
            n = p + stride
            if n == start:
                return dist
            if not grid[n]:
                grid[n] = 1
                append(n)
            n = p - 1
            if n == start:
                return dist
            if not grid[n]:
                grid[n] = 1
                append(n)
            n = p - stride
            if n == start:
                return dist
            if not grid[n]:
                grid[n] = 1
                append(n)
    return -1


def astar(base, stride, start, target, budget):
    """Bucketed A* with a Manhattan heuristic.

    Returns the distance, -1 when no path exists, or -2 when the
    expansion budget is exceeded (the caller falls back to BFS).
    A queued entry packs distance, position, row and column into one
    int: d<<44 | p<<22 | r<<11 | c (rows/cols < 2048, p < 2**22).
    Moving to a neighbour adds a fixed offset to that int.
    """
    pad = b"\x01" * stride
    grid = bytearray(pad + base + pad)
    s_row, s_col = divmod(start, stride)
    t_row, t_col = divmod(target, stride)
    dist = [1000000000] * len(grid)
    dist[start] = 0
    f = abs(s_row - t_row) + abs(s_col - t_col)
    buckets = {f: [(s_row << 11) | s_col | (start << 22)]}
    bucket = buckets[f]
    next_bucket = None
    off_left = -(1 << 22) - 1
    off_right = (1 << 22) + 1
    off_up = -(stride << 22) - (1 << 11)
    off_down = (stride << 22) + (1 << 11)
    expanded = 0
    while bucket:
        while bucket:
            entry = bucket.pop()
            d = entry >> 44
            p = (entry >> 22) & 4194303
            if d != dist[p]:
                continue
            if p == target:
                return d
            expanded += 1
            if expanded > budget:
                return -2
            r = (entry >> 11) & 2047
            c = entry & 2047
            nd = d + 1
            base_entry = entry + (1 << 44)
            n = p - 1
            if not grid[n] and nd < dist[n]:
                dist[n] = nd
                if c > t_col:
                    bucket.append(base_entry + off_left)
                else:
                    if next_bucket is None:
                        next_bucket = buckets[f + 2] = []
                    next_bucket.append(base_entry + off_left)
            n = p + 1
            if not grid[n] and nd < dist[n]:
                dist[n] = nd
                if c < t_col:
                    bucket.append(base_entry + off_right)
                else:
                    if next_bucket is None:
                        next_bucket = buckets[f + 2] = []
                    next_bucket.append(base_entry + off_right)
            n = p - stride
            if not grid[n] and nd < dist[n]:
                dist[n] = nd
                if r > t_row:
                    bucket.append(base_entry + off_up)
                else:
                    if next_bucket is None:
                        next_bucket = buckets[f + 2] = []
                    next_bucket.append(base_entry + off_up)
            n = p + stride
            if not grid[n] and nd < dist[n]:
                dist[n] = nd
                if r < t_row:
                    bucket.append(base_entry + off_down)
                else:
                    if next_bucket is None:
                        next_bucket = buckets[f + 2] = []
                    next_bucket.append(base_entry + off_down)
        del buckets[f]
        f += 2
        bucket = next_bucket
        next_bucket = buckets.get(f + 2)
        while bucket is None and buckets:
            f += 2
            bucket = buckets.get(f)
            next_bucket = buckets.get(f + 2)
    return -1


def has_wall_barrier(maze, width, rows, s_pos, t_pos, density):
    """True when a full wall row, column or diagonal separates S/E.

    Any path must step on every row between S and E, every column
    between them, and every anti-diagonal / main diagonal between
    them, so one such line made only of walls proves no path.
    Diagonal slices of the raw bytes are taken with a stride, which
    keeps the whole scan in C.
    """
    stride = width + 1
    s_row, s_col = divmod(s_pos, stride)
    t_row, t_col = divmod(t_pos, stride)
    lo, hi = (s_row, t_row) if s_row < t_row else (t_row, s_row)
    for r in range(lo + 1, hi):
        if maze[r * stride:r * stride + width].count(35) == width:
            return True
    lo, hi = (s_col, t_col) if s_col < t_col else (t_col, s_col)
    for c in range(lo + 1, hi):
        if maze[c:c + rows * stride:stride].count(35) == rows:
            return True
    if density >= 0.03:
        # A whole diagonal of walls is not a plausible barrier in a
        # maze this dense; the row/column scan above already ran.
        return False
    s_sum, t_sum = s_row + s_col, t_row + t_col
    lo, hi = (s_sum, t_sum) if s_sum < t_sum else (t_sum, s_sum)
    for k in range(lo + 1, hi):
        r0 = max(0, k - width + 1)
        r1 = min(rows - 1, k)
        if r1 < r0:
            continue
        diag = maze[r0 * (stride - 1) + k:r1 * (stride - 1) + k + 1:stride - 1]
        if len(diag) == r1 - r0 + 1 and diag.count(35) == len(diag):
            return True
    s_diff, t_diff = s_row - s_col, t_row - t_col
    lo, hi = (s_diff, t_diff) if s_diff < t_diff else (t_diff, s_diff)
    for dd in range(lo + 1, hi):
        r0 = max(0, dd)
        r1 = min(rows - 1, dd + width - 1)
        if r1 < r0:
            continue
        diag = maze[r0 * (stride + 1) - dd:r1 * (stride + 1) - dd + 1:stride + 1]
        if len(diag) == r1 - r0 + 1 and diag.count(35) == len(diag):
            return True
    return False


def solve_maze(maze):
    width = maze.find(b"\n")
    if width < 0:
        width = len(maze)
        rows = 1
    else:
        rows = maze.count(b"\n") + 1
    stride = width + 1
    cells = rows * width
    base = maze.translate(TABLE)
    s_pos = maze.find(b"S")
    t_pos = maze.find(b"E")
    start = s_pos + stride
    target = t_pos + stride
    if cells <= 4000:
        return plain_bfs(base, stride, start, target, False)
    probe = probe_from_exit(base, stride, start, target, 500)
    if probe is not None:
        return probe
    # Wall density from eight spread-out 4 KiB samples: counting the
    # whole maze costs over a millisecond on a large maze, and the
    # thresholds below only need an estimate.
    if len(maze) > 32768:
        step = len(maze) // 8
        sample = b"".join(maze[i:i + 4096] for i in range(0, len(maze), step))
    else:
        sample = maze
    walls = sample.count(35)
    density = walls / max(1, len(sample) - sample.count(10))
    if density >= 0.40:
        return plain_bfs(base, stride, start, target, True)
    # Long thin random mazes make A* expand nearly every cell;
    # regular lattices (no two walls side by side) stay fast.
    aspect = max(rows, width) / min(rows, width)
    if aspect > 3 and density > 0.05 and walls and sample.count(b"##") > walls // 50:
        return plain_bfs(base, stride, start, target, True)
    s_row, s_col = divmod(s_pos, stride)
    t_row, t_col = divmod(t_pos, stride)
    manhattan = abs(s_row - t_row) + abs(s_col - t_col)
    if density < 0.03:
        budget = 6 * manhattan + 2000
    else:
        budget = 24 * manhattan + 6000
    answer = astar(base, stride, start, target, budget)
    if answer != -2:
        return answer
    if has_wall_barrier(maze, width, rows, s_pos, t_pos, density):
        return -1
    return plain_bfs(base, stride, start, target, True)


def main():
    input_dir = os.environ.get("MAKEFUN_INPUT_DIR") or "/input"
    output_dir = os.environ.get("MAKEFUN_OUTPUT_DIR") or "/output"
    names = os.listdir(input_dir)
    name = next((n for n in names if n.endswith(".in")), names[0])
    with open(os.path.join(input_dir, name), "rb") as handle:
        data = handle.read()
    answers = [str(solve_maze(maze)) for maze in data.rstrip(b"\n").split(b"\n\n")]
    out_name = name[:-3] + ".out" if name.endswith(".in") else name + ".out"
    with open(os.path.join(output_dir, out_name), "w") as handle:
        handle.write("\n".join(answers) + "\n")


if __name__ == "__main__":
    main()
