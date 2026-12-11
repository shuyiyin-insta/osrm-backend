# Experimental CUDA contraction

This prototype accelerates CH **preprocessing** (`osrm-contract`), not extraction,
MLD, or route serving. It is opt-in and not ready for production. Leave
`OSRM_CONTRACT_GPU_LIBRARY` unset to use the stock CPU contractor. When explicitly
requested, a missing/incompatible library, CUDA error, or resource-limit failure
stops contraction; there is no CPU search fallback.

The CUDA backend selects independent batches, estimates shortcut fill to order
nodes, and searches for witnesses of at most three arcs. A shortcut is omitted
only when the device revalidates a witness on the immutable pre-batch graph. An
inconclusive search retains the shortcut. Candidate tiles bound working storage,
not the number of pairs searched. Host code stages graph data, orchestrates the
shared and exclusion-specific contractions, and merges and writes the native CH
archive. Extraction and `osrm-routed` do not need CUDA.

## Build and try it

Build `osrm-contract` normally from this branch. On Linux with a CUDA toolkit and
compatible host compiler, build the separate plugin (defaults to compute
capability 8.6):

```sh
CUDAHOSTCXX=g++-13 ./scripts/build-gpu-contractor.sh
```

`CUDAHOSTCXX` is optional; use a compiler supported by your toolkit. Set
`OSRM_CUDA_ARCH` to another numeric compute capability if needed. Use a trusted
plugin at an absolute path; OSRM loads it into the contractor process. Extract
with `osrm-extract` and the desired profile first. Use a disposable copy of the
extracted dataset, since contraction writes or replaces its CH output and can
rewrite metadata sidecars.

```sh
OSRM_CONTRACT_GPU_LIBRARY="$PWD/build/libosrm_gpu_contractor.so" \
    ./build/osrm-contract --threads 16 data.osrm
./build/osrm-routed --algorithm CH data.osrm
```

Use extraction, contraction, and serving binaries from compatible OSRM builds.
The measurements below were **not** rerun on this port to newer OSRM source.

## Archived benchmark — October 28, 2026

The reference was unmodified OSRM **v26.10.0** (`26a73bd16dd0fba18dc4adc92b5c022bcc40cabe`),
built in Release mode with GCC 15.2.0 and LTO. The GPU contractor was based on the
same OSRM revision, and its CUDA library was built with CUDA 12.4 (`nvcc` 12.4.131),
GCC 13, `-O3`, and compute capability 8.6. The host was Linux x86-64 with an AMD
EPYC 7R32 (8 cores, 16 logical CPUs, 16 contraction threads), approximately
62 GiB RAM, and one NVIDIA A10G (23,028 MiB visible VRAM, driver 580.178.04).

Both paths used the same stock-extracted graph and `car.lua` profile without
external traffic updates. California used `california-261024.osm.pbf` (SHA-256
`74dd4c0e3547668cfd38cfc73b5595f7054af2accc37d67f9ddf852a9c330061`). US West
used Geofabrik's `us-west-261027.osm.pbf` (SHA-256
`615a978b7145bc7c2920d35eaddc04d352c73151417df67871b425725b1846e0`).

| Dataset | Stock CPU | GPU-enabled | CPU time / GPU time | Stock vs. GPU peak host RSS (KiB) | Stock vs. GPU `.osrm.hsgr` (bytes) |
| --- | ---: | ---: | ---: | ---: | ---: |
| Monaco | 0.12 s | 0.22 s | 0.55× | — | 334,336 → 433,152 |
| California | 815.36 s | 126.94 s | 6.42× | 4,433,536 → 9,022,484 | 1,150,409,728 → 1,507,862,016 |
| US West | 1,988.84 s | 347.33 s | 5.73× | 11,505,892 → 24,112,196 | 3,067,734,016 → 3,930,206,720 |

These are individual GNU `time` observations of the full command, including
startup, transfers, all exclusions, merging, and native output writing. They
exclude extracting the PBF, preparing input copies, hashing, and offline serving
checks. Epoch profiling was off. The California and US West runs used the settings
below, which **differ from the plugin's defaults**. With these settings, there is
no practical candidate or round count cap. Use external time and memory guards
for large runs; the library's device budget covers only tracked allocations.

```sh
export CUDA_DEVICE_MAX_CONNECTIONS=1
export OSRM_CONTRACT_GPU_HOPS=3
export OSRM_CONTRACT_GPU_CAPACITY=128
export OSRM_CONTRACT_GPU_SCAN_BUDGET=4096
export OSRM_CONTRACT_GPU_MAX_CANDIDATES=18446744073709551615
export OSRM_CONTRACT_GPU_MAX_LIVE_EDGES=4294967294
export OSRM_CONTRACT_GPU_MAX_OUTPUT_EDGES=4294967294
export OSRM_CONTRACT_GPU_MAX_ROUNDS=18446744073709551615
export OSRM_GPU_TILED_TILE_CAPACITY=4194304
export OSRM_GPU_TILED_DEVICE_BUDGET_BYTES=19327352832  # 18 GiB
```

The US West run initially hit that device budget. Releasing obsolete epoch and
export buffers before the next large allocation let it finish without raising
the budget. Its highest tracked allocation total was 15,299,673,173 bytes; that
is not a measurement of total peak VRAM. Its CH archive was about 28% larger than
the CPU archive. The California rerun produced the same archive as the earlier
126.02 s run; that small timing difference is not evidence of a regression.

## Routing checks and open questions

The measured artifacts were tested with the same **unmodified v26.10.0 CPU**
server as the reference. Using the same native format does not imply identical
routing results.

- **Monaco:** Native shortcut audit and serving checks passed.
- **California:** 110 of 143 strict checks passed; 33 needed review. A separate
  440-route landmark check matched every weight and duration, but 72 route
  distances differed (maximum 9.3 m).
- **US West:** Twelve hand-selected landmarks, every ordered distinct pair,
  and four exclusion settings (none, toll, motorway, ferry). All 528 routes
  matched on weight, duration, reachability, and snapped endpoints. All 576 table
  cells matched on duration and reachability. Distances differed on 58 routes
  (maximum 48.2 m) and 238 table cells (maximum 48.3 m). This sample did not test
  geometry or guidance, and is not representative production traffic.

The cause of the distance differences was not established. Equal-weight paths
are one hypothesis, not an acceptance criterion. Before considering production
use, establish path legality and shortcut decomposition/coverage on large graphs,
check the differing results against an independent shortest-path reference, and
measure serving performance with the larger archives.
