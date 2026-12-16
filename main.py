#!/usr/bin/env python3
"""Multi-source shortest paths on up to 32 directed road networks.

For each map, print "<reachable count> <sum of distances from the nearest
hub>".  Pure standard library; tuned for least CPU:

* Parsing: whitespace is translated to commas (C speed) and the result is
  parsed as a JSON array, whose C scanner converts integers far faster
  than ``map(int, data.split())``.  Any input the JSON path rejects
  (repeated/leading whitespace, ``+`` signs, ...) falls back to the
  classic split/int parse, so correctness never depends on formatting.
* Graph: chained forward star.  ``to``/``wt`` are plain list slices of the
  token array (C copies, no per-edge encoding loop); only the ``nxt``
  chain links need a Python loop over the sources.
* Search: multi-source Dijkstra with lazy deletion and a single-integer
  heap key ``(dist << 13) | node`` (N <= 5000 < 8192), avoiding tuple
  comparisons.  The answer is recovered with C-speed ``list.count`` /
  ``sum`` over the distance array instead of per-node counters.
* Small integer weights (max edge weight <= 128) use Dial's circular
  bucket queue (width C+1), which beats the heap there.  If empty-bucket
  scanning ever exceeds a budget (e.g. a long path graph), the pending
  buckets are converted to a heap and plain Dijkstra finishes the map,
  so the bucket path can never degenerate.
"""

import heapq
import json
import os
import sys

_INF = 1 << 62
_WS_TO_COMMA = bytes.maketrans(b" \n\r\t", b",,,,")


def _parse(data):
    """Return all integers in *data* as a list."""
    if data[:1].isspace():
        # A leading separator would become a leading comma; strip it so
        # such input still takes the fast path instead of the fallback.
        data = data.lstrip()
    try:
        return json.loads(b"[" + data.translate(_WS_TO_COMMA).rstrip(b",") + b"]")
    except ValueError:
        return list(map(int, data.split()))


def _heap_dijkstra(n, head, to, wt, nxt, dist, heap, settled):
    """Finish Dijkstra from the given distance labels / heap contents.

    ``dist`` entries already set must be real path lengths (hub seeds or
    labels produced by the bucket phase); every unsettled node with a
    finite label must be present in ``heap``.  Mutates ``dist``.
    """
    heappop = heapq.heappop
    heappush = heapq.heappush
    while heap:
        key = heappop(heap)
        d = key >> 13
        u = key & 8191
        if d != dist[u]:
            continue
        settled += 1
        if settled == n:
            break
        e = head[u]
        while e != -1:
            v = to[e]
            nd = d + wt[e]
            if nd < dist[v]:
                dist[v] = nd
                heappush(heap, (nd << 13) | v)
            e = nxt[e]


def _solve_map(n, m, hubs, tok, idx):
    """Solve one map whose edge triples start at tok[idx]; return (count, sum)."""
    end = idx + 3 * m
    head = [-1] * n
    to = tok[idx + 1 : end : 3]
    wt = tok[idx + 2 : end : 3]
    nxt = [0] * m
    e = 0
    for u in tok[idx:end:3]:
        nxt[e] = head[u]
        head[u] = e
        e += 1

    dist = [_INF] * n
    cmax = max(wt) if m else 0
    if cmax <= 128:
        # Dial's algorithm: pending distances always lie in [d, d + cmax],
        # so a circular array of cmax + 1 buckets suffices.
        width = cmax + 1
        buckets = [[] for _ in range(width)]
        pending = 0
        for h in hubs:
            if dist[h]:
                dist[h] = 0
                buckets[0].append(h)
                pending += 1
        d = 0
        cur = 0
        settled = 0
        empties = 0
        budget = 2 * n + 1024
        while pending:
            bucket = buckets[cur]
            if not bucket:
                empties += 1
                if empties > budget:
                    # Degenerate scan (long thin graph): hand the pending
                    # labels to the heap and finish with Dijkstra.
                    heap = []
                    for offset in range(width):
                        bd = d + offset
                        for v in buckets[(cur + offset) % width]:
                            if dist[v] == bd:
                                heap.append((bd << 13) | v)
                    heapq.heapify(heap)
                    _heap_dijkstra(n, head, to, wt, nxt, dist, heap, settled)
                    pending = 0
                    break
                cur += 1
                if cur == width:
                    cur = 0
                d += 1
                continue
            while bucket:
                u = bucket.pop()
                pending -= 1
                if dist[u] != d:
                    continue
                settled += 1
                e = head[u]
                while e != -1:
                    v = to[e]
                    w = wt[e]
                    nd = d + w
                    if nd < dist[v]:
                        dist[v] = nd
                        bi = cur + w
                        if bi >= width:
                            bi -= width
                        buckets[bi].append(v)
                        pending += 1
                    e = nxt[e]
            if settled == n:
                break
            cur += 1
            if cur == width:
                cur = 0
            d += 1
    else:
        heap = []
        for h in hubs:
            if dist[h]:
                dist[h] = 0
                heap.append(h)
        heapq.heapify(heap)
        _heap_dijkstra(n, head, to, wt, nxt, dist, heap, 0)

    unreachable = dist.count(_INF)
    return n - unreachable, sum(dist) - _INF * unreachable


def solve(data):
    """Solve the whole input (bytes) and return the output (bytes)."""
    tok = _parse(data)
    if not tok:
        return b""
    idx = 1
    lines = []
    for _ in range(tok[0]):
        n, m, s = tok[idx], tok[idx + 1], tok[idx + 2]
        idx += 3
        hubs = tok[idx : idx + s]
        idx += s
        count, total = _solve_map(n, m, hubs, tok, idx)
        idx += 3 * m
        lines.append("%d %d" % (count, total))
    return ("\n".join(lines) + "\n").encode()


def main():
    try:
        names = [name for name in os.listdir("/input") if name.endswith(".in")]
    except OSError:
        names = []
    if names:
        name = sorted(names)[0]
        with open("/input/" + name, "rb") as fh:
            data = fh.read()
        result = solve(data)
        os.makedirs("/output", exist_ok=True)
        with open("/output/" + name[:-3] + ".out", "wb") as fh:
            fh.write(result)
    else:
        sys.stdout.buffer.write(solve(sys.stdin.buffer.read()))


if __name__ == "__main__":
    main()
