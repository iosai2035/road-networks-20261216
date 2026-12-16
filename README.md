# Road Networks — Fastest Python Shortest Paths

[![make.fun](https://make.fun/badge/u-bryanphan-32-road-networks-fastest-python-shortest-38e299b5.svg)](https://make.fun/bounty/u-bryanphan-32-road-networks-fastest-python-shortest-38e299b5?utm_source=github&utm_medium=readme&utm_campaign=u-bryanphan-32-road-networks-fastest-python-shortest-38e299b5)
[![rank](https://make.fun/badge/u-bryanphan-32-road-networks-fastest-python-shortest-38e299b5/iosai2035/road-networks-20261216/rank.svg)](https://make.fun/bounty/u-bryanphan-32-road-networks-fastest-python-shortest-38e299b5/leaderboard?utm_source=github&utm_medium=readme&utm_campaign=u-bryanphan-32-road-networks-fastest-python-shortest-38e299b5)
[![reward](https://make.fun/badge/u-bryanphan-32-road-networks-fastest-python-shortest-38e299b5/iosai2035/road-networks-20261216/reward.svg)](https://make.fun/bounty/u-bryanphan-32-road-networks-fastest-python-shortest-38e299b5/leaderboard?utm_source=github&utm_medium=readme&utm_campaign=u-bryanphan-32-road-networks-fastest-python-shortest-38e299b5)

Multi-source shortest paths on up to 32 directed, non-negatively weighted
road networks (each up to 5,000 nodes and 25,000 roads, up to 10 start
hubs), in pure Python 3 (standard library only), as fast as possible.
Ranking is by least CPU among entries that pass every hidden test, so the
implementation is tuned around where the time actually goes: parsing up to
2.4M integers, building the graph, and the Dijkstra inner loop.

## Run

```sh
python3 -P -s main.py
```

The program reads the single `/input/<id>.in` file and writes
`/output/<id>.out`. If `/input` holds no `.in` file it falls back to
reading stdin and writing stdout.

Input: first integer `T`, then per map a line `N M S`, a line of `S` hub
indices, and `M` lines `u v w` (directed road `u -> v` with weight `w`).
Output: one line per map, `<reachable count> <sum of shortest distances
from the nearest hub>`.

Example: `1 / 5 6 2 / 0 3 / 0 1 4 / 1 2 2 / 3 2 1 / 2 4 5 / 0 4 10 /
3 1 10` prints `5 11`.

## Algorithm

* **Parsing.** Whitespace is translated to commas with `bytes.translate`
  (C speed) and the result is parsed as a JSON array, whose C scanner
  converts integers much faster than `map(int, data.split())`. Input the
  JSON path rejects (repeated or leading whitespace, `+` signs, …) falls
  back to the classic split/int parse, so correctness never depends on
  formatting.
* **Graph.** Chained forward star: `to`/`wt` are plain list slices of the
  token array (C copies — no per-edge encoding loop), and only the `nxt`
  chain links need a Python loop over the edge sources. This beat
  list-of-tuples adjacency, encoded-integer adjacency, CSR-by-sorting,
  and packed single-array forward star in benchmarks (below).
* **Search.** Multi-source Dijkstra with lazy deletion. Heap entries are
  single integers `(dist << 13) | node` (N ≤ 5000 < 8192), avoiding tuple
  comparisons. The answer comes from C-speed `list.count`/`sum` over the
  distance array instead of per-node counters, and the search stops as
  soon as every node is settled.
* **Small weights.** When the maximum edge weight C ≤ 128, Dial's
  circular bucket queue (width C+1; pending distances always lie in
  `[d, d+C]`) replaces the heap. If empty-bucket scanning ever exceeds a
  budget — the degenerate case is a long thin graph — the pending labels
  are converted to a heap and Dijkstra finishes the map, so the bucket
  path is never asymptotically worse than the heap path.
* Zero-weight roads, duplicate hubs, self-loops, parallel roads,
  unreachable nodes, `M = 0` and `N = 1` are all handled; output is
  deterministic.

Complexity per map: `O((N + M) log N)` with the heap, `O(N + M + D)` with
Dial (D = largest shortest distance, bounded by the scan budget before
the heap fallback), `O(N + M)` memory.

## Benchmarks

Measured on the build machine (CPython 3.12, shared/throttled CPU, so
absolute numbers are pessimistic; variants were interleaved, best of
several runs). Worst-case shape: T=32, N=5000, M=25000 per map, all nodes
reachable.

| Variant (build + search, tokens pre-parsed) | Time |
| --- | ---: |
| **forward star, `to`/`wt` slices (shipped)** | **0.40 s** |
| forward star, encoded `code`/`nxt` arrays | 0.58 s |
| integer-encoded adjacency lists | 0.63 s |
| tuple adjacency + integer heap keys | 0.83 s |
| tuple adjacency + tuple heap keys | 0.93 s |
| CSR built by sorting encoded edges | 0.69 s |
| SPFA / SLF label-correcting | 0.73 s / 0.65 s |

Parsing the same 13 MB / 2.4M-token input: JSON-translate 0.24–0.30 s vs
`map(int, data.split())` 0.40–0.45 s. Small-weight maps (weights 0..10):
Dial 0.54 s vs heap 0.62 s; weights 0..100: Dial 0.48 s vs heap 0.54 s;
weights 0..1000: tie, so the bucket path is capped at C ≤ 128.

End-to-end `solve()` on the shipped code (parsing included, same
worst-case shape): weights 0..10^6 **0.67 s**, weights 0..1000 0.63 s,
weights 0..100 0.49 s, weights 0..10 0.46 s. Correctness was verified
against a Bellman–Ford reference on 600 random inputs (1,497 maps)
covering zero weights, duplicate hubs, self-loops, parallel roads,
unreachable nodes, `M = 0` and `N = 1`, plus formatting variants
(CRLF, tabs, repeated/leading whitespace) for the parser fallback.

## License

MIT — see `LICENSE`.
