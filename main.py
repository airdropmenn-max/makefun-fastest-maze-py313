import os

# Byte codes after translation: 0 = open (., S, E), 2 = wall or visited.
_TAB = bytes(0 if i in (46, 83, 69) else 2 for i in range(256))
_TAB_E = bytes(0 if i in (46, 83) else 1 if i == 69 else 2 for i in range(256))
_TAB01 = bytes(49 if i in (46, 83, 69) else 48 for i in range(256))


def _uni(maze, W, s, e):
    # Plain level BFS on a wall-padded byte grid. The newline at the end of
    # each row and the padded rows above/below are walls, so neighbours are
    # always s-1, s+1, s-W, s+W with no bounds checks and no wrap-around.
    g = bytearray(b"\x02" * W + maze.translate(_TAB) + b"\x02" + b"\x02" * W)
    g[s] = 2
    q = [s]
    app = q.append
    head = 0
    end = 1
    d = 0
    while head < end:
        d += 1
        while head < end:
            u = q[head]
            head += 1
            v = u - 1
            if not g[v]:
                if v == e:
                    return d
                g[v] = 2
                app(v)
            v = u + 1
            if not g[v]:
                if v == e:
                    return d
                g[v] = 2
                app(v)
            v = u - W
            if not g[v]:
                if v == e:
                    return d
                g[v] = 2
                app(v)
            v = u + W
            if not g[v]:
                if v == e:
                    return d
                g[v] = 2
                app(v)
        end = len(q)
    return -1


def _bidir(maze, W, s, e, probe=False):
    # Bidirectional BFS, expanding the smaller frontier one level at a time.
    # Each side has its own copy of the padded grid (wall and own-visited
    # share code 2), so a neighbour is tested against the other side only
    # when it is newly reached. dist[] records the reaching side's distance
    # for an exact meeting cost; the search stops once the two frontier
    # depths can no longer beat the best meeting found.
    base = bytearray(b"\x02" * W + maze.translate(_TAB) + b"\x02" + b"\x02" * W)
    ga = base
    gb = bytearray(base)
    dist = [0] * len(base)
    ga[s] = 2
    gb[e] = 2
    qa = [s]
    qb = [e]
    appa = qa.append
    appb = qb.append
    ha = hb = 0
    ea = eb = 1
    da = db = 0
    best = 1 << 30
    probed = False
    while ha < ea and hb < eb:
        if da + db + 1 >= best:
            return best
        if probe and not probed and ha + hb >= 2000:
            # Corridor / perfect-maze shape: both frontiers stay tiny while
            # depths grow, so plain BFS (cheaper per cell, one grid) wins.
            # Hand back to the caller to restart unidirectional; the probe
            # waste is bounded by the 2000 cells already processed. A side
            # whose component is small and enclosed dies before this point,
            # and a wide frontier (looped / random walls) keeps bidir.
            probed = True
            if best >= (1 << 30) and ea - ha <= 16 and eb - hb <= 16:
                return None
        # Smaller frontier first; on a tie the shallower side, so a long
        # dead-end chain cannot starve the other side forever.
        if ea - ha < eb - hb or (ea - ha == eb - hb and da <= db):
            steps = 0
            while ha < ea:
                if ea - ha == 1 and steps < 1024:
                    # Chain walk: a lone frontier cell (corridor) is followed
                    # directly without per-level queue bookkeeping.
                    u = qa[ha]
                    ha += 1
                    nd = da + 1
                    nxt = -1
                    branch = False
                    for v in (u - 1, u + 1, u - W, u + W):
                        if not ga[v]:
                            if gb[v] == 2:
                                cand = nd + dist[v]
                                if cand < best:
                                    best = cand
                            elif nxt < 0:
                                nxt = v
                            else:
                                if not branch:
                                    ga[nxt] = 2
                                    dist[nxt] = nd
                                    appa(nxt)
                                    branch = True
                                ga[v] = 2
                                dist[v] = nd
                                appa(v)
                    if branch:
                        da = nd
                        ea = len(qa)
                        break
                    if nxt < 0:
                        ea = ha
                        break
                    ga[nxt] = 2
                    dist[nxt] = nd
                    appa(nxt)
                    da = nd
                    ea = ha + 1
                    steps += 1
                    if da + db + 1 >= best:
                        return best
                    continue
                nd = da + 1
                while ha < ea:
                    u = qa[ha]
                    ha += 1
                    v = u - 1
                    if not ga[v]:
                        if gb[v] == 2:
                            cand = nd + dist[v]
                            if cand < best:
                                best = cand
                        else:
                            ga[v] = 2
                            dist[v] = nd
                            appa(v)
                    v = u + 1
                    if not ga[v]:
                        if gb[v] == 2:
                            cand = nd + dist[v]
                            if cand < best:
                                best = cand
                        else:
                            ga[v] = 2
                            dist[v] = nd
                            appa(v)
                    v = u - W
                    if not ga[v]:
                        if gb[v] == 2:
                            cand = nd + dist[v]
                            if cand < best:
                                best = cand
                        else:
                            ga[v] = 2
                            dist[v] = nd
                            appa(v)
                    v = u + W
                    if not ga[v]:
                        if gb[v] == 2:
                            cand = nd + dist[v]
                            if cand < best:
                                best = cand
                        else:
                            ga[v] = 2
                            dist[v] = nd
                            appa(v)
                da = nd
                ea = len(qa)
                steps += 1
                if da + db + 1 >= best:
                    return best
                if ea - ha > eb - hb and ea - ha > 32:
                    break
                if steps > 64:
                    break
        else:
            steps = 0
            while hb < eb:
                if eb - hb == 1 and steps < 1024:
                    u = qb[hb]
                    hb += 1
                    nd = db + 1
                    nxt = -1
                    branch = False
                    for v in (u - 1, u + 1, u - W, u + W):
                        if not gb[v]:
                            if ga[v] == 2:
                                cand = nd + dist[v]
                                if cand < best:
                                    best = cand
                            elif nxt < 0:
                                nxt = v
                            else:
                                if not branch:
                                    gb[nxt] = 2
                                    dist[nxt] = nd
                                    appb(nxt)
                                    branch = True
                                gb[v] = 2
                                dist[v] = nd
                                appb(v)
                    if branch:
                        db = nd
                        eb = len(qb)
                        break
                    if nxt < 0:
                        eb = hb
                        break
                    gb[nxt] = 2
                    dist[nxt] = nd
                    appb(nxt)
                    db = nd
                    eb = hb + 1
                    steps += 1
                    if da + db + 1 >= best:
                        return best
                    continue
                nd = db + 1
                while hb < eb:
                    u = qb[hb]
                    hb += 1
                    v = u - 1
                    if not gb[v]:
                        if ga[v] == 2:
                            cand = nd + dist[v]
                            if cand < best:
                                best = cand
                        else:
                            gb[v] = 2
                            dist[v] = nd
                            appb(v)
                    v = u + 1
                    if not gb[v]:
                        if ga[v] == 2:
                            cand = nd + dist[v]
                            if cand < best:
                                best = cand
                        else:
                            gb[v] = 2
                            dist[v] = nd
                            appb(v)
                    v = u - W
                    if not gb[v]:
                        if ga[v] == 2:
                            cand = nd + dist[v]
                            if cand < best:
                                best = cand
                        else:
                            gb[v] = 2
                            dist[v] = nd
                            appb(v)
                    v = u + W
                    if not gb[v]:
                        if ga[v] == 2:
                            cand = nd + dist[v]
                            if cand < best:
                                best = cand
                        else:
                            gb[v] = 2
                            dist[v] = nd
                            appb(v)
                db = nd
                eb = len(qb)
                steps += 1
                if da + db + 1 >= best:
                    return best
                if eb - hb > ea - ha and eb - hb > 32:
                    break
                if steps > 64:
                    break
    return best if best < (1 << 30) else -1


def _astar(maze, W, s, e, budget):
    # A* with Manhattan heuristic, heap items packed into single ints
    # (f, then larger g first, then position). A cell may be re-pushed with
    # a better g; stale heap entries are skipped by the dist check.
    # Returns None when the pop budget is exhausted, so the caller can fall
    # back to a search that is safer on barrier / no-path grids.
    from heapq import heappop, heappush

    g = bytearray(b"\x02" * W + maze.translate(_TAB_E) + b"\x02" + b"\x02" * W)
    er, ec = divmod(e, W)
    sr, sc = divmod(s, W)
    dist = [0] * len(g)
    top = 524287
    heap = [((abs(sr - er) + abs(sc - ec)) << 38) | (top << 19) | s]
    g[s] = 3
    pops = 0
    while heap:
        it = heappop(heap)
        pops += 1
        if pops > budget:
            return None
        u = it & top
        gu = top - ((it >> 19) & top)
        if gu != dist[u]:
            continue
        if u == e:
            return gu
        ur, uc = divmod(u, W)
        hu = (it >> 38) - gu
        ng = gu + 1
        v = u - 1
        c = g[v]
        if c < 2 or (c == 3 and ng < dist[v]):
            g[v] = 3
            dist[v] = ng
            f = ng + hu + (1 if uc <= ec else -1)
            heappush(heap, (f << 38) | ((top - ng) << 19) | v)
        v = u + 1
        c = g[v]
        if c < 2 or (c == 3 and ng < dist[v]):
            g[v] = 3
            dist[v] = ng
            f = ng + hu + (1 if uc >= ec else -1)
            heappush(heap, (f << 38) | ((top - ng) << 19) | v)
        v = u - W
        c = g[v]
        if c < 2 or (c == 3 and ng < dist[v]):
            g[v] = 3
            dist[v] = ng
            f = ng + hu + (1 if ur <= er else -1)
            heappush(heap, (f << 38) | ((top - ng) << 19) | v)
        v = u + W
        c = g[v]
        if c < 2 or (c == 3 and ng < dist[v]):
            g[v] = 3
            dist[v] = ng
            f = ng + hu + (1 if ur >= er else -1)
            heappush(heap, (f << 38) | ((top - ng) << 19) | v)
    return -1


def _bitset(maze, W, C, s, e, cap):
    # Whole-grid bitset BFS: one Python int per grid, frontier expanded by
    # shifts. Fast in C when the path is short relative to the grid, fatal
    # on long corridors, so it runs only under a level cap and returns None
    # past it.
    open_mask = 0
    for r, row in enumerate(maze.split(b"\n")):
        b = row.translate(_TAB01)
        if b.strip(b"0"):
            open_mask |= int(b[::-1], 2) << ((r + 1) * W)
    frontier = 1 << s
    notvis = open_mask & ~frontier
    target = 1 << e
    d = 0
    while frontier:
        if frontier & target:
            return d
        if d >= cap:
            return None
        frontier = (
            (frontier << 1) | (frontier >> 1) | (frontier << W) | (frontier >> W)
        ) & notvis
        notvis &= ~frontier
        d += 1
    return -1


def _full_line(maze, W, C, R, sr, sc, er, ec):
    # A complete wall row or column between S and E proves there is no path.
    if C >= 3 and sr != er:
        pat = b"#" * C
        i = maze.find(pat)
        lo, hi = (sr, er) if sr < er else (er, sr)
        while i >= 0:
            if i % W == 0 and lo < i // W < hi:
                return True
            i = maze.find(pat, i + 1)
    if R >= 3 and sc != ec:
        lo, hi = (sc, ec) if sc < ec else (ec, sc)
        for c in range(lo + 1, hi):
            if maze[c::W].count(b"#") == R:
                return True
    return False


def solve(maze):
    nl = maze.find(b"\n")
    C = nl if nl >= 0 else len(maze)
    W = C + 1
    R = (len(maze) + 1) // W
    s_raw = maze.find(b"S")
    e_raw = maze.find(b"E")
    sr, sc = divmod(s_raw, W)
    er, ec = divmod(e_raw, W)
    man = abs(sr - er) + abs(sc - ec)
    if man == 1:
        return 1
    if b"#" not in maze:
        return man
    cells = R * C
    s = s_raw + W
    e = e_raw + W
    if cells < 2500:
        return _uni(maze, W, s, e)
    # Wall density only steers algorithm choice, and a full count() scan is
    # surprisingly slow, so estimate it from three slices on large mazes.
    if len(maze) <= 24576:
        density = maze.count(b"#") / cells
    else:
        n = len(maze)
        sample = maze[:4096] + maze[n // 2 - 2048 : n // 2 + 2048] + maze[-4096:]
        density = sample.count(b"#") * W / (len(sample) * C)
    if cells >= 2500 and (
        density <= 0.17 or (density <= 0.32 and b"##" not in maze)
    ):
        if density < 0.05 and _full_line(maze, W, C, R, sr, sc, er, ec):
            return -1
        if density < 0.035:
            budget = 3 * man + 3000
        elif density > 0.17:
            budget = 6 * man + 3000
        else:
            budget = int(man * (2 + 220 * density)) + 4000
            if budget > 80000:
                budget = 80000
        ans = _astar(maze, W, s, e, budget)
        if ans is not None:
            return ans
        if density < 0.05 and man * cells <= 700000000:
            ans = _bitset(maze, W, C, s, e, man + min(R, C) + 64)
            if ans is not None:
                return ans
        ans = _bidir(maze, W, s, e, probe=True)
        return ans if ans is not None else _uni(maze, W, s, e)
    ans = _bidir(maze, W, s, e, probe=True)
    return ans if ans is not None else _uni(maze, W, s, e)


def main():
    in_dir = os.environ.get("MAKEFUN_INPUT_DIR") or "/input"
    out_dir = os.environ.get("MAKEFUN_OUTPUT_DIR") or "/output"
    name = None
    for entry in sorted(os.listdir(in_dir)):
        if entry.endswith(".in"):
            name = entry
            break
        if name is None:
            name = entry
    with open(os.path.join(in_dir, name), "rb") as fh:
        data = fh.read()
    answers = [str(solve(m)) for m in data.rstrip(b"\n").split(b"\n\n")]
    os.makedirs(out_dir, exist_ok=True)
    out_name = name[:-3] + ".out" if name.endswith(".in") else name + ".out"
    with open(os.path.join(out_dir, out_name), "wb") as fh:
        fh.write(("\n".join(answers) + "\n").encode())


if __name__ == "__main__":
    main()
