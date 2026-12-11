#!/usr/bin/env python3
"""Measure native CH/CCH preprocessing; this is not a routing correctness test."""

import argparse
from datetime import datetime, timezone
import hashlib
import json
from pathlib import Path
import platform
import re
import shutil
import subprocess
import sys
import time


NUMBER = r"([0-9]+(?:\.[0-9]+)?(?:[eE][+-]?[0-9]+)?)"
PHASES = {
    "preprocessing": rf"Preprocessing\s*:\s*{NUMBER}\s+seconds",
    "ch_contraction": rf"Contraction took {NUMBER}\s+sec",
    "cch_order_preparation": rf"CCH order preparation took {NUMBER}\s+seconds",
    "cch_input": rf"CCH loading topology input took {NUMBER}\s+seconds",
    "cch_order_build": rf"CCH building order took {NUMBER}\s+seconds",
    "cch_order_read": rf"CCH reading order took {NUMBER}\s+seconds",
    "cch_topology": rf"CCH topology took {NUMBER}\s+seconds",
    "cch_updates": rf"CCH load and traffic updates took {NUMBER}\s+seconds",
    "cch_metadata": rf"CCH loading query metadata took {NUMBER}\s+seconds",
    "cch_customize": rf"CCH customizing \d+ metric variant\(s\) took {NUMBER}\s+seconds",
    "cch_perfect": rf"CCH perfect customization and pruning took {NUMBER}\s+seconds",
    "cch_witnesses": rf"CCH resolving CH witnesses and loops took {NUMBER}\s+seconds",
    "cch_packing": rf"CCH packing native CH graph took {NUMBER}\s+seconds",
    "cch_write": rf"CCH writing \.osrm.hsgr took {NUMBER}\s+seconds",
}
COUNTS = {
    "metric_variants": r"CCH customizing (\d+) metric variant",
    "upward_arcs": r"CCH topology took .*?\((\d+) upward arcs\)",
    "ch_edges": r"Contracted graph has (\d+) edges",
}


def positive(value):
    result = int(value)
    if result < 1:
        raise argparse.ArgumentTypeError("must be positive")
    return result


def metadata(path):
    stat = path.stat()
    return {"path": str(path), "bytes": stat.st_size, "mtime_ns": stat.st_mtime_ns}


def inventory(base):
    # Stat only: do not read or hash multi-GB extract artifacts.
    paths = sorted(base.parent.glob(base.name + ".*"))
    if base.is_file():
        paths.insert(0, base)
    return [metadata(path) for path in paths if path.is_file()]


def parse_log(path):
    result = {
        "peak_rss_bytes": None,
        "phases_seconds": dict.fromkeys(PHASES),
        "counts": dict.fromkeys(COUNTS),
    }
    with path.open(errors="replace") as log:
        for line in log:
            match = re.search(r"RAM: peak bytes used: (\d+)", line)
            if match:
                result["peak_rss_bytes"] = int(match[1])
            for name, pattern in PHASES.items():
                match = re.search(pattern, line)
                if match:
                    result["phases_seconds"][name] = float(match[1])
            for name, pattern in COUNTS.items():
                match = re.search(pattern, line)
                if match:
                    result["counts"][name] = int(match[1])
    return result


def run(command, log_path):
    started = datetime.now(timezone.utc).isoformat()
    error = None
    returncode = None
    with log_path.open("w") as log:
        start = time.perf_counter()
        try:
            returncode = subprocess.run(
                command, stdout=log, stderr=subprocess.STDOUT, check=False
            ).returncode
        except OSError as exc:
            error = str(exc)
            log.write(error + "\n")
        elapsed = time.perf_counter() - start
    return {
        "command": command,
        "started_utc": started,
        "wall_seconds": elapsed,
        "returncode": returncode,
        "error": error,
        "log": str(log_path),
        **parse_log(log_path),
    }


def main():
    parser = argparse.ArgumentParser(
        description=__doc__,
        epilog=(
            "Example: --build-dir build/cch --case bay /data/bay.osrm "
            "--threads 1 --repetitions 3 --out /tmp/cch-bench-new. "
            "Runs stock CH and one-shot CCH serially per case. "
            "Wall time covers the subprocess including output writes, not deletion. "
            "RSS and phases come only from OSRM logs; missing values are null. "
            "No downloads, link staging, cache flushing, or routing-equivalence checks. "
            "Sources must be pristine local extracts and must not be modified concurrently."
        ),
    )
    parser.add_argument(
        "--case",
        nargs="+",
        action="append",
        required=True,
        metavar="FIELD",
        help="NAME BASE.osrm [SPEEDS_CSV]; omit the CSV for a vanilla build",
    )
    parser.add_argument("--build-dir", required=True, type=Path)
    parser.add_argument("--threads", type=positive, default=1)
    parser.add_argument(
        "--cch-order-strategy",
        choices=["lifted", "cut", "cut-grouped", "cut-grouped-directed"],
        default=None,
    )
    parser.add_argument("--cch-order-leaf-size", type=positive)
    parser.add_argument(
        "--include-order-reuse",
        action="store_true",
        help="also measure a separate order preparation and cached-order CCH builds",
    )
    parser.add_argument("--repetitions", type=positive, default=1)
    parser.add_argument("--out", required=True, type=Path, help="must not already exist")
    parser.add_argument(
        "--keep-outputs",
        action="store_true",
        help="retain generated metric artifacts (potentially very large)",
    )
    parser.add_argument(
        "--pbf",
        nargs=2,
        action="append",
        default=[],
        metavar=("NAME", "PATH"),
        help="optional local input PBF provenance for a named case; stat only",
    )
    args = parser.parse_args()
    for case in args.case:
        if len(case) == 2:
            case.append("-")
        elif len(case) != 3:
            parser.error("--case requires NAME BASE.osrm [SPEEDS_CSV]")
    if args.cch_order_leaf_size is not None and not 4 <= args.cch_order_leaf_size <= 512:
        parser.error("CCH order leaf size must be in 4-512")
    binary = (args.build_dir / "osrm-contract").resolve()
    if not binary.is_file():
        parser.error(f"missing binary: {binary}")
    out = args.out.resolve()
    if out.exists():
        parser.error(f"output directory already exists: {out}")
    names = [case[0] for case in args.case]
    if len(set(names)) != len(names) or any(
        not re.fullmatch(r"[A-Za-z0-9][A-Za-z0-9_-]*", name) for name in names
    ):
        parser.error("case names must be unique safe names: letters, digits, '_' and '-'")
    pbfs = {}
    for name, value in args.pbf:
        if name not in names or name in pbfs:
            parser.error(f"unknown or duplicate PBF case: {name}")
        path = Path(value).resolve()
        if not path.is_file():
            parser.error(f"missing PBF: {path}")
        pbfs[name] = metadata(path)
    cases = []
    for name, value, traffic in args.case:
        base = Path(value).resolve()
        speeds = None if traffic == "-" else Path(traffic).resolve()
        if base.suffix != ".osrm" or not Path(str(base) + ".ebg").is_file():
            parser.error(f"expected extracted .osrm prefix with .ebg: {base}")
        if speeds is not None and not speeds.is_file():
            parser.error(f"missing traffic CSV: {speeds}")
        cases.append((name, base, speeds))
    out.mkdir(parents=True)
    with binary.open("rb") as stream:
        digest = hashlib.sha256()
        for chunk in iter(lambda: stream.read(1024 * 1024), b""):
            digest.update(chunk)
        binary_hash = digest.hexdigest()
    report = {
        "schema_version": 1,
        "platform": platform.platform(),
        "python": sys.version,
        "binary": metadata(binary),
        "binary_sha256": binary_hash,
        "threads": args.threads,
        "repetitions": args.repetitions,
        "case_count": len(cases),
        "include_order_reuse": args.include_order_reuse,
        "cch_order_strategy": args.cch_order_strategy,
        "cch_order_leaf_size": args.cch_order_leaf_size,
        "keep_outputs": args.keep_outputs,
        "scheduling": "serial, fixed mode order; OS caches uncontrolled",
        "equivalence": "not tested; successful preprocessing is not routing equivalence",
        "cases": [],
        "runs": [],
    }

    def save():
        temporary = out / "results.json.tmp"
        temporary.write_text(json.dumps(report, indent=2) + "\n")
        temporary.replace(out / "results.json")

    save()
    failed = False
    for name, base, speeds in cases:
        directory = out / name
        directory.mkdir()
        before = inventory(base)
        traffic_before = metadata(speeds) if speeds else None
        case = {
            "name": name,
            "base": str(base),
            "source_artifacts": before,
            "traffic": traffic_before,
            "pbf_provenance": pbfs.get(name),
            "source_unchanged": None,
            "traffic_unchanged": None,
        }
        report["cases"].append(case)
        order = directory / "order.cch"
        common = [str(binary), str(base), "--threads", str(args.threads)]
        order_ok = False
        for mode, count in [
            ("ch", args.repetitions),
            ("cch_cold", args.repetitions),
            ("cch_order_only", 1 if args.include_order_reuse else 0),
            ("cch_cached", args.repetitions if args.include_order_reuse else 0),
        ]:
            for repetition in range(1, count + 1):
                label = f"{mode}-{repetition:03d}"
                if mode == "cch_cached" and not order_ok:
                    report["runs"].append(
                        {
                            "case": name,
                            "mode": mode,
                            "repetition": repetition,
                            "status": "skipped",
                            "error": "reusable order preparation failed",
                        }
                    )
                    failed = True
                    save()
                    continue
                command = common + ["--algorithm", "CH" if mode == "ch" else "CCH"]
                if mode in ("cch_cold", "cch_order_only"):
                    if args.cch_order_strategy is not None:
                        command += ["--cch-order-strategy", args.cch_order_strategy]
                    if args.cch_order_leaf_size is not None:
                        command += ["--cch-order-leaf-size", str(args.cch_order_leaf_size)]
                raw = directory / label
                if mode == "cch_order_only":
                    command += ["--cch-prepare-only", "--cch-order-file", str(order)]
                else:
                    raw.mkdir()
                    prefix = raw / "map.osrm"
                    command += ["--output", str(prefix)]
                    if speeds:
                        command += ["--segment-speed-file", str(speeds)]
                    if mode == "cch_cached":
                        command += ["--cch-order-file", str(order)]
                result = run(command, directory / f"{label}.log")
                artifact = order if mode == "cch_order_only" else Path(str(prefix) + ".hsgr")
                ok = result["returncode"] == 0 and artifact.is_file() and artifact.stat().st_size > 0
                if mode == "cch_order_only":
                    order_ok = ok
                result.update(
                    {
                        "case": name,
                        "mode": mode,
                        "repetition": repetition,
                        "status": "ok" if ok else "failed",
                        "hsgr_bytes": artifact.stat().st_size
                        if ok and mode != "cch_order_only"
                        else None,
                        "order_bytes": order.stat().st_size if order.is_file() else None,
                        "outputs_retained": args.keep_outputs if mode != "cch_order_only" else True,
                    }
                )
                if not ok and result["error"] is None:
                    result["error"] = "command failed or expected nonempty artifact missing"
                report["runs"].append(result)
                failed |= not ok
                save()
                if mode != "cch_order_only" and not args.keep_outputs:
                    shutil.rmtree(raw)
                print(
                    f"{name} {label}: {result['status']}, {result['wall_seconds']:.3f}s, "
                    f"RSS={result['peak_rss_bytes']}, hsgr={result['hsgr_bytes']}",
                    flush=True,
                )
        case["source_unchanged"] = inventory(base) == before
        case["traffic_unchanged"] = speeds is None or metadata(speeds) == traffic_before
        failed |= not case["source_unchanged"] or not case["traffic_unchanged"]
        save()
    report["status"] = "incomplete_or_failed" if failed else "completed_not_correctness_validated"
    save()
    print(f"Results: {out / 'results.json'}")
    return 1 if failed else 0


if __name__ == "__main__":
    sys.exit(main())
