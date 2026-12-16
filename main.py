"""Fastest multi-source Dijkstra over up to 32 directed road networks.

Input (the only file in the input directory): T maps; each map is
'N M S', a line of S hub nodes, then M lines 'u v w'.  For each map we
write '<reachable count> <sum of shortest distances from nearest hub>'.

Speed notes (CPU time is the score, Python 3.13, stdlib only):
- Parsing dominates, so the whole input is turned into one JSON array
  (separators translated to commas) and read by the C scanner behind
  json.loads (_json.make_scanner) instead of importing json.py, whose
  compile time would be paid on every run.  That parses roughly twice
  as fast as map(int, data.split()); the latter stays as a fallback.
- Roads are packed into single ints (w << 13 | v; N <= 5000 < 8192) in
  per-node lists, built with zip over strided slices of the flat int
  list.  Heap entries are packed too (distance << 13 | node) and pushed
  with the C _heapq functions, avoiding heapq.py's compile cost.
- All hubs start settled at distance 0 on a stack.  A node reached by a
  zero-length road from a settled node is itself settled at that same
  distance (nothing in the heap can beat it), so zero roads never touch
  the heap -- a big win on the mostly-zero maps.
- Dense maps with many parallel roads (sampled: under 62% unique
  (u, v) pairs among the first roads, and M > 12*N) keep only the
  shortest road per pair, so Dijkstra relaxes far fewer edges.
"""

from os import environ, listdir
from _heapq import heappush, heappop

try:
    from _json import make_scanner

    class _Ctx:
        pass

    _ctx = _Ctx()
    _ctx.object_hook = None
    _ctx.parse_float = float
    _ctx.parse_int = int
    _ctx.parse_constant = lambda x: None
    _ctx.strict = True
    _ctx.object_pairs_hook = None
    _ctx.memo = {}
    _scan = make_scanner(_ctx)
except Exception:  # pragma: no cover - _json is part of CPython
    _scan = None

_TAB = bytes.maketrans(b"\n ", b",,")
_INF = 1 << 62


def parse(data):
    """All integers of the input as one flat list."""
    if _scan is not None:
        try:
            if data[-1:] == b"\n":
                data = data[:-1]
            return _scan((b"[" + data.translate(_TAB) + b"]").decode(), 0)[0]
        except Exception:
            pass
    return list(map(int, data.split()))


def solve(a):
    """Flat int list -> answer text, one line per map."""
    push = heappush
    pop = heappop
    inf = _INF
    t = a[0]
    i = 1
    out = []
    for _ in range(t):
        n = a[i]
        m = a[i + 1]
        s = a[i + 2]
        i += 3
        if m == 0 or s == n:
            # No roads: only the hubs are reachable.  Every node a hub:
            # all reachable at distance 0.  Either way skip the roads.
            out.append(f"{s if m == 0 else n} 0")
            i += s + 3 * m
            continue
        adj = [[] for _ in range(n)]
        dist = [inf] * n
        stack = []
        for _ in range(s):
            h = a[i]
            i += 1
            dist[h] = 0
            stack.append(h)
        end = i + 3 * m
        if m > 12 * n:
            # Possibly dense with parallel roads: sample the first roads
            # and keep only the shortest per (u, v) pair if many repeat.
            k = m if m < 1500 else 1500
            uniq = len({(u << 13) | v
                        for u, v in zip(a[i:i + 3 * k:3],
                                        a[i + 1:i + 1 + 3 * k:3])})
            if uniq < 0.62 * k:
                best = {}
                for u, v, w in zip(a[i:end:3], a[i + 1:end:3],
                                   a[i + 2:end:3]):
                    if u != v:
                        key = (u << 13) | v
                        old = best.get(key)
                        if old is None or w < old:
                            best[key] = w
                for key, w in best.items():
                    adj[key >> 13].append((w << 13) | (key & 8191))
            else:
                for u, v, w in zip(a[i:end:3], a[i + 1:end:3],
                                   a[i + 2:end:3]):
                    adj[u].append((w << 13) | v)
        else:
            for u, v, w in zip(a[i:end:3], a[i + 1:end:3], a[i + 2:end:3]):
                adj[u].append((w << 13) | v)
        i = end

        heap = []
        cnt = 0
        tot = 0
        while stack or heap:
            if stack:
                u = stack.pop()
                d = dist[u]
            else:
                key = pop(heap)
                u = key & 8191
                d = key >> 13
                if d != dist[u]:  # outdated heap entry
                    continue
            cnt += 1
            tot += d
            if cnt == n:
                break
            for e in adj[u]:
                w = e >> 13
                nd = d + w
                v = e & 8191
                if nd < dist[v]:
                    dist[v] = nd
                    if w:
                        push(heap, (nd << 13) | v)
                    else:
                        stack.append(v)
        out.append(f"{cnt} {tot}")
    return "\n".join(out) + "\n"


def main():
    in_dir = environ.get("MAKEFUN_INPUT_DIR") or "/input"
    out_dir = environ.get("MAKEFUN_OUTPUT_DIR") or "/output"
    name = listdir(in_dir)[0]
    with open(in_dir + "/" + name, "rb") as f:
        data = f.read()
    answer = solve(parse(data))
    out_name = name[:-3] + ".out" if name.endswith(".in") else name + ".out"
    with open(out_dir + "/" + out_name, "w") as f:
        f.write(answer)


if __name__ == "__main__":
    main()
