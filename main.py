"""Fastest maze shortest-path solver.

Reads the one .in file in $MAKEFUN_INPUT_DIR (default /input), which holds
one or more grid mazes separated by a blank line, and writes one answer
per maze (shortest S->E move count, or -1) to the matching .out file in
$MAKEFUN_OUTPUT_DIR (default /output).

Method, per maze:
  * The grid is kept as one flat array with stride = width + 1, so the
    newline at each row end is a wall cell and a padded wall row above
    and below makes all four neighbours of any cell safe to index with
    no bounds checks.  A bytes.translate table turns walls/newlines
    into 3 and open cells into 0 in C; the visited array is a list of
    those small ints, which indexes faster than a bytearray.
  * Low wall density (open grids, sparse random walls, pillar
    lattices): A* with the Manhattan heuristic and ties broken toward
    the exit, which beelines instead of flooding a diamond.  It runs
    under an expansion cap; if it blows the cap (e.g. a wall line
    makes the exit unreachable and A* would flood half the grid
    through a heap), it gives up and plain BFS answers instead.
  * Higher wall density: bidirectional BFS expanding the smaller
    frontier one level at a time.  The first time an expansion meets
    a cell the other side has visited, that meeting edge lies on a
    shortest path (both sides expand in BFS layers, so any shorter
    path would have produced an earlier meeting), and the answer is
    depth_a + depth_b + 1 with no distance array needed.  If the
    frontiers stay tiny for many levels (perfect mazes, serpentine
    corridors), bidirectional overhead is not repaid, so it gives up
    early and plain BFS answers instead.
  * Everything else: plain level-by-level BFS.
"""

import os
from heapq import heappop, heappush

# '#' and '\n' become 3 (wall), every other byte becomes 0 (open).
TABLE = bytes(3 if i in (35, 10) else 0 for i in range(256))


def visited_grid(chunk, stride):
    """Flat visited list for one maze, padded with a wall row each end."""
    return list(b"\x03" * stride + chunk.translate(TABLE) + b"\x03" * stride)


def plain_bfs(chunk, stride, start, exit_):
    v = visited_grid(chunk, stride)
    v[start] = 1
    frontier = [start]
    depth = 0
    while frontier:
        if exit_ in frontier:
            return depth
        nxt = []
        append = nxt.append
        for p in frontier:
            n = p - stride
            if not v[n]:
                v[n] = 1
                append(n)
            n = p + stride
            if not v[n]:
                v[n] = 1
                append(n)
            n = p - 1
            if not v[n]:
                v[n] = 1
                append(n)
            n = p + 1
            if not v[n]:
                v[n] = 1
                append(n)
        frontier = nxt
        depth += 1
    return -1


def bidirectional_bfs(chunk, stride, start, exit_):
    """Smaller-frontier bidirectional BFS.

    Returns the answer, or None if the frontiers stayed tiny for many
    levels (corridor maze), signalling the caller to use plain BFS.
    """
    va = visited_grid(chunk, stride)
    vb = list(va)
    va[start] = 1
    vb[exit_] = 1
    fa = [start]
    fb = [exit_]
    da = 0
    db = 0
    levels = 0
    while fa and fb:
        if len(fa) <= len(fb):
            frontier, own, other = fa, va, vb
            side = 1
        else:
            frontier, own, other = fb, vb, va
            side = 2
        nxt = []
        append = nxt.append
        for p in frontier:
            n = p - stride
            if not own[n]:
                if other[n]:
                    return da + db + 1
                own[n] = 1
                append(n)
            n = p + stride
            if not own[n]:
                if other[n]:
                    return da + db + 1
                own[n] = 1
                append(n)
            n = p - 1
            if not own[n]:
                if other[n]:
                    return da + db + 1
                own[n] = 1
                append(n)
            n = p + 1
            if not own[n]:
                if other[n]:
                    return da + db + 1
                own[n] = 1
                append(n)
        levels += 1
        if side == 1:
            fa = nxt
            da += 1
        else:
            fb = nxt
            db += 1
        # Corridor mazes (perfect, serpentine) still have a combined
        # frontier of a handful of cells after 96 levels; looped and
        # random mazes, where bidirectional wins, have grown past that.
        if levels == 96 and len(fa) + len(fb) <= 6:
            return None
    return -1


def astar(chunk, stride, start, exit_, start_rc, exit_rc, cap):
    """A* with Manhattan heuristic, ties broken toward the exit.

    Returns the answer, or None if the expansion cap is exceeded.
    Heap items are (f, h, pos); g is recovered as f - h.
    """
    v = visited_grid(chunk, stride)
    dist = [-1] * len(v)
    dist[start] = 0
    v[start] = 1
    er, ec = exit_rc
    h0 = abs(start_rc[0] - er) + abs(start_rc[1] - ec)
    heap = [(h0, h0, start)]
    pops = 0
    push = heappush
    pop = heappop
    while heap:
        f, h, p = pop(heap)
        pops += 1
        if pops > cap:
            return None
        g = f - h
        if p == exit_:
            return g
        if g != dist[p]:
            continue
        r, c = divmod(p - stride, stride)
        ng = g + 1
        n = p - stride
        if not v[n]:
            v[n] = 1
            dist[n] = ng
            hh = h + 1 if r <= er else h - 1
            push(heap, (ng + hh, hh, n))
        elif v[n] == 1 and dist[n] > ng:
            dist[n] = ng
            hh = h + 1 if r <= er else h - 1
            push(heap, (ng + hh, hh, n))
        n = p + stride
        if not v[n]:
            v[n] = 1
            dist[n] = ng
            hh = h + 1 if r >= er else h - 1
            push(heap, (ng + hh, hh, n))
        elif v[n] == 1 and dist[n] > ng:
            dist[n] = ng
            hh = h + 1 if r >= er else h - 1
            push(heap, (ng + hh, hh, n))
        n = p - 1
        if not v[n]:
            v[n] = 1
            dist[n] = ng
            hh = h + 1 if c <= ec else h - 1
            push(heap, (ng + hh, hh, n))
        elif v[n] == 1 and dist[n] > ng:
            dist[n] = ng
            hh = h + 1 if c <= ec else h - 1
            push(heap, (ng + hh, hh, n))
        n = p + 1
        if not v[n]:
            v[n] = 1
            dist[n] = ng
            hh = h + 1 if c >= ec else h - 1
            push(heap, (ng + hh, hh, n))
        elif v[n] == 1 and dist[n] > ng:
            dist[n] = ng
            hh = h + 1 if c >= ec else h - 1
            push(heap, (ng + hh, hh, n))
    return -1


def solve(chunk):
    """Shortest S->E move count for one maze (bytes, LF-terminated rows)."""
    width = chunk.find(b"\n")
    stride = width + 1
    s0 = chunk.find(b"S")
    e0 = chunk.find(b"E")
    start = s0 + stride
    exit_ = e0 + stride
    sr, sc = divmod(s0, stride)
    er, ec = divmod(e0, stride)
    manhattan = abs(sr - er) + abs(sc - ec)
    if manhattan == 1:
        return 1
    walls = chunk.count(35)  # '#'
    if walls == 0:
        return manhattan
    size = len(chunk)
    if size >= 20000 and manhattan >= 80:
        density = walls / size
        # Pillar lattices are ~25% walls but almost no two walls touch
        # horizontally; A* beelines through them like an open grid.
        if density <= 0.16 or (density <= 0.30 and chunk.count(b"##") * 50 < walls):
            # Near-open mazes either beeline in about manhattan
            # expansions or are blocked by a wall line; cap those
            # tightly.  Mid-density random mazes legitimately expand
            # several times manhattan cells, so cap them looser.
            if 0.03 < density <= 0.16:
                cap = 6000 + 8 * manhattan
            else:
                cap = 3000 + 3 * manhattan
            ans = astar(chunk, stride, start, exit_, (sr, sc), (er, ec),
                        cap=cap)
            if ans is not None:
                return ans
            return plain_bfs(chunk, stride, start, exit_)
        if density >= 0.33:
            ans = bidirectional_bfs(chunk, stride, start, exit_)
            if ans is not None:
                return ans
            return plain_bfs(chunk, stride, start, exit_)
    return plain_bfs(chunk, stride, start, exit_)


def main():
    in_dir = os.environ.get("MAKEFUN_INPUT_DIR", "/input")
    out_dir = os.environ.get("MAKEFUN_OUTPUT_DIR", "/output")
    name = [n for n in os.listdir(in_dir) if n.endswith(".in")][0]
    with open(os.path.join(in_dir, name), "rb") as fh:
        data = fh.read()
    answers = []
    for chunk in data.split(b"\n\n"):
        if not chunk:
            continue
        if not chunk.endswith(b"\n"):
            chunk += b"\n"
        answers.append(str(solve(chunk)))
    os.makedirs(out_dir, exist_ok=True)
    with open(os.path.join(out_dir, name[:-3] + ".out"), "w") as fh:
        fh.write("\n".join(answers) + "\n")


if __name__ == "__main__":
    main()
