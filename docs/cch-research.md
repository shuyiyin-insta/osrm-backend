# CCH research: make the routing artifact and memory part of the decision

For **fresh builds without a traffic CSV**, see [the vanilla CH/CCH comparison](cch-vanilla.md).

This page records the early design experiments, before directed leaf
refinement. The selected native exporter and order, revised cold-build
results, and the separate historical-traffic run are documented in the
[current benchmark report](cch-vanilla.md).

The review model is the [isochrone roadmap, #7751](https://github.com/Project-OSRM/osrm-backend/issues/7751#issuecomment-7173483926): keep the standard data contract for the reader, validate a narrowly scoped stage at a time, and give each stage its own correctness and performance evidence. In CCH's case an order file is optional builder input; the serving artifact is ordinary `.osrm.hsgr`. No new server backend or artifact reader is required by this candidate.

## Research questions and decisions

| Question | Evidence | Decision |
| --- | --- | --- |
| Is the memory cost inherent to CCH? | With the **same Bay Area order**, recording the BASIC witness during relaxation and merging equal payloads across variants as they are emitted produced a **byte-identical** archive. Peak RSS fell from **8.10 GB to 2.58 GB**. A bounded exporter without those two changes measured 4.56 GB. | Keep the byte-preserving exporter optimizations. They are independently reviewable from the order experiment. |
| Why is the routing archive large? | The initial Bay BASIC archive has **22.44M** ordinary 20-byte graph records (448.87 MB); CH has **7.33M** (146.55 MB). The BASIC edge array is 95% of its archive. The node array and turn/penalty blocks match the stock structure; reducing ancillary metadata does not address the gap. | Reduce fill and finite edge records before designing another writer format. |
| Does the literature's turn-aware order help this graph? | With the same one-thread bisection tree, cut-edge lift and directional grouping help, but only modestly at 128-node leaves. Reducing the terminal size from 128 to 32, 16, and 8 has a larger effect on both maps. | Prefer **cut-grouped/8 as a measured candidate**, not as a universal optimum or a change to the default. |
| Can we apply perfect-witness pruning? | Strict graph-node pruning measured **331 MB / 3.63 GB / 22.82 s** on Bay, but the shortest graph-node-path proof doesn't cover OSRM's phantom offsets and forced-step roots. The review found small endpoint models in which a lower-weight witness is rejected while the retained BASIC direction still produces a valid route. These are proof gaps/counterexamples to the abstract meeting rule, not reproduced production failures. | **Do not emit pruned snapshots by default.** The measured branch retains all finite BASIC directions, including the children needed to unpack same-segment loops. Do not enable equal-weight pruning by analogy to ordinary graph-node queries. |
| Would compression solve the serving cost? | Lossless offline archive test: zstd `-3` makes Bay BASIC **239.92 MB** and CH **93.21 MB** (`472.78/162.90 MB` raw). The current mmap reader needs the ordinary archive blocks; decompression only helps transport/storage. A tested lossless 16-byte scratch edge layout would save 20% of the edge-array bytes, not the number of edges. | Don't count compressed transport bytes as a smaller serving graph. A new packed decoder needs a separate compatibility and latency experiment on *both* CH and CCH. |
| Do we need a new CCH query backend now? | Maintaining native CH output let us compare the same server without touching snapping, route/table, guidance, or datastore format. A direct CCH reader would not automatically inherit those semantics. | Not part of the initial design. Revisit only if an existing-reader export cannot meet a justified workload target. |

### Why cutting at road edges is different

The cut-edge experiment applies the approach of [Buchhold, Wagner, Zeitz and Zündorf, *Customizable Contraction Hierarchies with Turn Costs*, §3 and Fig. 4](https://doi.org/10.4230/OASIcs.ATMOS.2020.9). The lifted baseline assigns an edge-based state to the partition of its tail and promotes one endpoint of each crossing **turn**. Instead, cut-edge lift places each oriented **road state** at the first split separating its physical endpoints, including via-way restriction copies. The cut variant checks that each actual turn joins the physical endpoints expected by that proof. Direction grouping changes order within the separator, not legality or weights. No finite shortcut is dropped to gain these savings.

Their Europe benchmark used 414.6M fill edges for a tail-derived order, 311.2M for direct edge-based nested dissection, and 331.8M for cut-edge lift. The cut-edge method prepared the order much faster than direct edge-based nested dissection in that benchmark. That's evidence to try it, not a claim about OSRM `.hsgr` exports: the paper used a dominant strongly connected component, synthetic U-turn costs for Europe, a different reader, and graph-edge queries with simplified offsets. The [CCH survey, §§3–5](https://arxiv.org/abs/2502.10519) also separates ordering, fill, BASIC customization, perfect pruning, and unpacking; it does not establish equivalence for OSRM phantom queries. The [original paper](https://arxiv.org/abs/1402.0402) is the source for the graph-node perfect-witness result, not a substitute for the OSRM endpoint contract.

## Measurement setup

Apple M3 Pro, Release/Clang 22. Stock `car.lua` with the default metric and all
three exclusion alternatives. Independent synthetic speed-CSV windows from
pristine extracts. Native `osrm-contract` and `osrm-customize` timings include
traffic changes and routing writes, but not extraction, copying unchanged
sidecars, or server startup. The thread cap was six; CCH's updater is serialized.
A single worker prepared each ordering variant to make the tree reproducible.
At leaf size 128, all three order variants shared the recorded bisection identity
on each map. At different leaf sizes the tree is intentionally different.

| Map | Edge-based nodes | Directed turns | Synthetic speed rows |
| --- | ---: | ---: | ---: |
| Buffered San Francisco Bay Area, same PBF as isochrone | 1,491,465 | 2,816,131 | 21,186 |
| Hawaiʻi, Geofabrik snapshot `2026-07-29T20:20:57Z` | 267,487 (414 restriction duplicates) | 503,705 | 4,414 |

Hawaiʻi PBF SHA-256: `336649ef52f5131f37523dcd96f40d727d92bfcd0d54c9b14a2cc66473caf98f`.
Hawaiʻi speed CSV SHA-256: `492aa7172d98e4310c22c29b71074951067363286764fbaf210863803b18d378`.
The Bay provenance and common synthetic CSV recipe are in [the command notes](cch-prototype.md#end-to-end-measurement). Both inputs use synthetic speed updates. Hawaiʻi adds multiple disconnected islands and a different road structure, but is smaller than Bay and is not a second country-scale load test.

### Ordering sensitivity (unpruned BASIC graph)

`.hsgr` and RSS are decimal MB and GB. Runs are cached-order builds, not order
preparation. The last row per map was repeated and emitted identical artifacts.

| Map | Order / terminal size | Upward fill pairs | Native CH records | `.hsgr` MB | Peak build GB | Window s |
| --- | --- | ---: | ---: | ---: | ---: | ---: |
| Bay | Lifted / 128 | 26.03M | 22.44M | 472.8 | 2.58 | 11.24 |
| Bay | Cut / 128 | 24.87M | 20.82M | 439.4 | 2.45 | 10.32 |
| Bay | Cut-grouped / 128 | 24.87M | 20.58M | 434.6 | 2.43 | 10.24 |
| Bay | Cut-grouped / 32 | 15.62M | 13.44M | 288.2 | 1.72 | 7.17 |
| Bay | Cut-grouped / 16 | 13.05M | 11.50M | 248.5 | 1.52 | 6.25 |
| Bay | Cut-grouped / 8 | 11.29M | 10.25M | 222.8 | 1.39 | 5.55–5.72 |
| Hawaiʻi | Lifted / 128 | 4.08M | 3.52M | 75.3 | 0.43 | 1.67 |
| Hawaiʻi | Cut / 128 | 4.02M | 3.43M | 73.5 | 0.42 | 1.58 |
| Hawaiʻi | Cut-grouped / 128 | 4.02M | 3.41M | 73.2 | 0.42 | 1.59 |
| Hawaiʻi | Cut-grouped / 32 | 2.60M | 2.28M | 50.0 | 0.31 | 1.12 |
| Hawaiʻi | Cut-grouped / 16 | 2.18M | 1.95M | 43.2 | 0.27 | 0.98 |
| Hawaiʻi | Cut-grouped / 8 | 1.86M | 1.72M | 38.4 | 0.24 | 0.89–0.90 |

The impact of terminal-cell size is larger than direction grouping on these
extracts. Eight was the smallest tested value, not an asserted optimum. The
one-worker `cut-grouped / 8` order preparation took **23.94 s on Bay** and
**2.35 s on Hawaiʻi**. Don't add those values to the cached per-window timings.

### Pipeline controls and warm server probe

| Map / pipeline | Window s | Peak build GB | Algorithm routing files MB | Warm server RSS MB | Route p95 ms |
| --- | ---: | ---: | ---: | ---: | ---: |
| Bay CH | 138.66 | 0.87 | 162.9 | 263.8 | 0.90 |
| Bay native CCH, selected experiment | 5.55–5.72 | 1.39 | 222.8 | 323.6 | 1.36 |
| Bay MLD | 2.51 | 0.74 | 104.5 | 207.1 | 1.90 |
| Hawaiʻi CH | 15.52 | 0.23 | 27.8 | 56.7 | 0.69 |
| Hawaiʻi native CCH, selected experiment | 0.89–0.90 | 0.24 | 38.4 | 67.9 | 0.52 |
| Hawaiʻi MLD | 0.36 | 0.14 | 16.0 | 45.4 | 0.67 |

CH/CCH bytes are `.hsgr`. MLD bytes are the sum of its partition, cells,
`mldgr`, and `cell_metrics`; common extract/geometry files are excluded from all
three. Separately, MLD partition preparation took 6.80 s on Bay and 0.56 s on
Hawaiʻi. The CCH window includes rebuilding the fixed fill from its saved order.

Server figures are a local, warmed, direct-load probe: one worker, one
keep-alive client, one warm-up pass over each corpus, then a measured pass;
route steps/overview disabled. Bay used 100 requests (96 reachable), Hawaiʻi
112 (100 reachable), including exclusion queries and cross-island pairs.
CCH matched both CH and MLD for reachability and routing weight on **all 212**
requests. Latency is for successful responses and includes loopback HTTP;
RSS is the process snapshot after the measured pass. This is not a production
latency distribution or a Dijkstra-rank benchmark. Notice the Bay tradeoff:
CCH is faster than MLD in this small serving sample, but slower than stock CH
and more expensive than MLD to build and retain. Hawaiʻi alone would not show
that regression.

## Validation and proposed review sequence

- **Kernel/encoding:** randomized directed all-pairs and per-shortcut weights
  against independent wide Floyd–Warshall; parallel arcs, closed/reopened arcs,
  and invalid orders. Compare the byte-preserving change against the previous
  export with one identical order, not different separator trees.
- **Server semantics:** stock CH reader, direct and mmap, route and table,
  unpacked steps, reversed points on a one-way segment, exclusions, turn
  updates, closure and reopening, stale-order rejection, and a nontrivial
  via-way restriction on an OSM grid with cut-grouped separators. Test
  restricted approach and legal direct entry to the via way separately.
- **Before a public proposal:** isolate the exporter change first, then the
  order change. On representative deployment extracts and traffic windows, compare end-to-end
  batch wall time and peak build RSS at production concurrency against both CH
  and MLD. Measure serving artifact size, startup, retained RSS, and p50/p95
  by Dijkstra rank and endpoint type. Require differential snapped-route/table
  tests on discounted-turn and forced-step cases, and cover alternative routes,
  match/trip, tiles, and shared-memory load/reload for any compatibility claim.
- **Decision gate:** agree service resource and latency budgets first. For
  example, a provisional target of ≤1.5× CH peak build RSS, ≤1.25× CH graph
  bytes, and no material CH p95 regression is **not met** by the Bay result.
  Optimize further only where it addresses a measured miss. Break down fill
  and lower triangles by the owners of the lowest-ranked vertex (leaf versus
  separator) before choosing minimum degree or a different cut tree. Evaluate
  any lossless edge codec on both CH and CCH, with a direct/mmap latency check.
  Don't trade
  away endpoint correctness to meet a size target. Don't switch a traffic
  pipeline from MLD on these numbers.

To reproduce the selected cached-order build:

```sh
osrm-contract -a CCH -t 1 --cch-prepare-only --cch-order-strategy cut-grouped \
  --cch-order-leaf-size 8 --cch-order-file ORDER BASE.osrm
mkdir -p results/selected
/usr/bin/time -p osrm-contract -a CCH -t 6 --cch-order-file ORDER \
  --segment-speed-file speeds.csv --output results/selected/region.osrm BASE.osrm
```

[The benchmark runner](../scripts/bench_cch.py)
captures stock CH and one-shot CCH, raw logs, RSS and output bytes (use
`--include-order-reuse` for the order-only and cached measurements)
for explicit inputs; the ordering matrix above used the explicit prepare-only
switches. `scripts/test_cch_pipeline.py` checks the compatibility contract
independently of benchmark success.
