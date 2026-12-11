# Experimental native CCH preprocessing

`osrm-contract --algorithm CCH` builds a Customizable Contraction Hierarchy in
OSRM. It reuses OSRM's recursive bisection on the node-based road graph, derives
an edge-based separator order, builds the metric-independent fill graph, and
customizes directed shortcut weights for each configured metric variant. It
uses OSRM's traffic updater and writes an ordinary `.osrm.hsgr`, including native
shortcut witnesses, duration/distance, turn metadata, and same-segment loops.
There is no additional build or runtime dependency. See the [benchmark
results](cch-vanilla.md) for cold builds and traffic refreshes, and the
[research notes](cch-research.md) for the earlier design experiments.

## Run it

Build the normal `osrm-contract` target. There is no extra CMake option. Existing
`osrm-contract` invocations still use CH. Both preparation algorithms produce
native CH routing data for `osrm-routed -a CH`; this is not a new server mode.

```sh
# After osrm-extract. Cold CCH computes the order and builds the metric together.
osrm-contract --algorithm CCH region.osrm
osrm-routed --algorithm CH region.osrm

# Or save an order once, before applying any traffic updates.
osrm-contract --algorithm CCH --cch-prepare-only region.osrm
# Use a fresh copy of the original extract for each traffic window.
osrm-contract --algorithm CCH --cch-order-file region.osrm.cch \
  --segment-speed-file hour-01.csv hour-01/region.osrm
osrm-routed --algorithm CH hour-01/region.osrm
```

`--cch-prepare-only` writes `region.osrm.cch` by default and does not write a
routing snapshot. Use `--cch-order-file` to select a different output file in
that mode, or to reuse a saved order for contraction. On a fresh build,
`--cch-order-strategy` and `--cch-order-leaf-size` default to
`cut-grouped-directed` and 16. The saved order is tied to the numbered directed
topology. It does not contain metrics or the fill graph;
CCH rebuilds the fixed fill from it in each process. Run every window against
the pristine extract or a fresh copy of it. As with CH, `--output PREFIX.osrm`
writes changed files only; put them alongside the matching unchanged extract
files before serving that prefix. In-place preparation produces a directly
loadable dataset on the fresh copy.

## Scope and limitations

- CCH keeps finite shortcuts and their unpacking witnesses. It does not apply
  perfect-witness pruning. The resulting graph can be larger than stock CH.
- CCH uses a serial traffic updater to avoid concurrent writes to the same
  node-weight cache entries. Changing speeds or turn penalties does not
  require a new order, but adding roads or turns requires a new extract/order.
- `--parse-conditionals-from-now` is not supported in CCH mode. Existing CH
  and MLD behavior is unchanged.
- Route and table queries, exclusions, direct loading, and mmap are exercised.
  Shared-memory hot reload, alternative-route parity, and tile parity have
  not been validated.

## Validate

```sh
cmake --build build --target osrm-contract osrm-extract osrm-partition \
  osrm-customize osrm-routed contractor-tests -j "$(nproc --ignore=2)"
build/unit_tests/contractor-tests
python3 scripts/test_cch_pipeline.py --build-dir build
```

The topology tests compare randomized directed graphs with an independent
all-pairs oracle. The server fixture covers cold and cached contraction,
closures and reopening, turn penalties, configured exclusions, same-segment
cycles, and unpacking. It serves relocated snapshots after hiding the input
extract and verifies that a stale order does not update an incompatible graph.

## End-to-end measurement

Use the same unpartitioned extract, original traffic CSV, profile, build type,
thread cap, and output filesystem for both algorithms. Use different fresh
output directories. Compare process wall time including the native graph and
traffic sidecar writes, not only metric customization. Capture cold CCH and
cached CCH separately:

```sh
mkdir -p results/ch results/cch-cold results/cch-cached
/usr/bin/time -p osrm-contract -t 6 --algorithm CH region.osrm \
  --segment-speed-file speeds.csv --output results/ch/region.osrm
/usr/bin/time -p osrm-contract -t 6 --algorithm CCH region.osrm \
  --segment-speed-file speeds.csv --output results/cch-cold/region.osrm
/usr/bin/time -p osrm-contract -t 6 --algorithm CCH --cch-prepare-only region.osrm
/usr/bin/time -p osrm-contract -t 6 --algorithm CCH region.osrm \
  --cch-order-file region.osrm.cch --segment-speed-file speeds.csv \
  --output results/cch-cached/region.osrm
```

This measures `osrm-contract`, not extraction, copying immutable sidecars, or
server startup. The CCH updater is kept serial to avoid concurrent writes to
its node-weight cache; both commands receive the same thread cap for the rest
of their work.

The regional pilot is the buffered San Francisco Bay Area extract used for
the isochrone experiments (184,548,509-byte PBF, bbox
`-123.05,37.25,-121.75,38.35`, SHA-256
`ee83217f83141539dc9df23d82c675a3ffa8556af887c9d549015a8205b333ca`).
It has 1,491,465 edge-based nodes and 2,816,131 input arcs. The pilot window
uses 21,186 synthetic speed rows, CSV SHA-256
`27c2a79a416da115646821276e3d4fa1fb24ed21907d1dd77c98a0c1704c3cf6`.
To reproduce it, take adjacent node pairs from `osmium tags-filter
--omit-referenced -f opl bay-area.osm.pbf w/highway=motorway,trunk,primary`.
Hash sorted numeric IDs as the ASCII string `a,b` using SHA-256, select pairs
whose first digest byte is less than 25, and set both directions to
`15 + (second byte mod 36)` km/h. Deduplicate and sort by directed pair.
