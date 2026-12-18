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

_SEPARATORS = bytes.maketrans(b"\n ", b",,")
_UNREACHED = 1 << 62


def parse(raw):
    """Flatten every integer in the input into a single list."""
    if _scan is not None:
        try:
            body = raw[:-1] if raw[-1:] == b"\n" else raw
            array_text = (b"[" + body.translate(_SEPARATORS) + b"]").decode()
            return _scan(array_text, 0)[0]
        except Exception:
            pass
    return list(map(int, raw.split()))


def solve(nums):
    """Turn the flat integer list into one answer line per map."""
    heap_push = heappush
    heap_pop = heappop
    lines = []
    pos = 1
    for _map in range(nums[0]):
        nodes = nums[pos]
        roads = nums[pos + 1]
        hubs = nums[pos + 2]
        pos += 3
        if roads == 0 or hubs == nodes:
            # No roads leaves only the hubs reachable; if every node is
            # a hub, everything is reachable at distance 0.  Both cases
            # can skip straight past this map's roads.
            lines.append(f"{hubs if roads == 0 else nodes} 0")
            pos += hubs + 3 * roads
            continue

        adjacency = [[] for _ in range(nodes)]
        distance = [_UNREACHED] * nodes
        # Nodes already settled at their final distance, awaiting
        # relaxation: the hubs first, then anything a zero road reaches.
        ready = []
        for hub in nums[pos:pos + hubs]:
            distance[hub] = 0
            ready.append(hub)
        pos += hubs

        roads_end = pos + 3 * roads
        tails = nums[pos:roads_end:3]
        heads = nums[pos + 1:roads_end:3]
        weights = nums[pos + 2:roads_end:3]
        pos = roads_end

        # A dense map may repeat the same (tail, head) pair many times.
        # Sample its opening roads; when under 62% of the sampled pairs
        # are distinct, keep just the shortest road for each pair so
        # Dijkstra has far fewer edges to relax.
        sample = roads if roads < 1500 else 1500
        crowded = roads > 12 * nodes and len(
            {(tail << 13) | head
             for tail, head in zip(tails[:sample], heads[:sample])}
        ) < 0.62 * sample
        if crowded:
            shortest = {}
            for tail, head, weight in zip(tails, heads, weights):
                if tail != head:
                    pair = (tail << 13) | head
                    previous = shortest.get(pair)
                    if previous is None or weight < previous:
                        shortest[pair] = weight
            for pair, weight in shortest.items():
                adjacency[pair >> 13].append((weight << 13) | (pair & 8191))
        else:
            for tail, head, weight in zip(tails, heads, weights):
                adjacency[tail].append((weight << 13) | head)

        pending = []
        reached = 0
        distance_sum = 0
        while ready or pending:
            if ready:
                node = ready.pop()
                settled = distance[node]
            else:
                packed = heap_pop(pending)
                node = packed & 8191
                settled = packed >> 13
                if settled != distance[node]:  # superseded heap entry
                    continue
            reached += 1
            distance_sum += settled
            if reached == nodes:
                break
            for packed_road in adjacency[node]:
                weight = packed_road >> 13
                candidate = settled + weight
                neighbour = packed_road & 8191
                if candidate < distance[neighbour]:
                    distance[neighbour] = candidate
                    if weight:
                        heap_push(pending, (candidate << 13) | neighbour)
                    else:
                        ready.append(neighbour)
        lines.append(f"{reached} {distance_sum}")
    return "\n".join(lines) + "\n"


def main():
    input_dir = environ.get("MAKEFUN_INPUT_DIR") or "/input"
    output_dir = environ.get("MAKEFUN_OUTPUT_DIR") or "/output"
    input_name = listdir(input_dir)[0]
    with open(input_dir + "/" + input_name, "rb") as handle:
        raw = handle.read()
    result_text = solve(parse(raw))
    if input_name.endswith(".in"):
        output_name = input_name[:-3] + ".out"
    else:
        output_name = input_name + ".out"
    with open(output_dir + "/" + output_name, "w") as handle:
        handle.write(result_text)


if __name__ == "__main__":
    main()
