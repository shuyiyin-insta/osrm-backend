#!/usr/bin/env python3
"""Smoke-test CCH snapshots with unmodified CH and MLD HTTP servers.

Run: python3 scripts/test_cch_pipeline.py --build-dir build/cch
Requires osrm-extract, osrm-contract, osrm-partition, osrm-customize,
and osrm-routed. All datasets, CSVs, and server logs live in a temporary directory.
This tests compatibility and correctness, not representative performance. Each
window starts from the same pristine extract, including exclusion metrics.
"""

import argparse
import hashlib
from contextlib import contextmanager
import json
import math
from pathlib import Path
import re
import shutil
import socket
import subprocess
import sys
import tempfile
import time
from urllib.error import HTTPError, URLError
from urllib.parse import urlencode
from urllib.request import ProxyHandler, build_opener
import xml.etree.ElementTree as ET

REPO = Path(__file__).resolve().parents[1]


# Interior points avoid junction snapping. Both points on road 101 have only
# eastbound travel: reversing their order MUST traverse a nontrivial directed cycle.
WEST = (7.0005, 43.000)
EAST = (7.0015, 43.000)
SOUTH = (7.002, 42.999)
NORTHWEST = (7.000, 43.001)
NORTHEAST = (7.004, 43.0005)
ROUTES = {
    "forward": (WEST, EAST),
    "same_segment_reverse_cycle": (EAST, WEST),
    "updated_turn": (WEST, NORTHEAST),
    "exclusion_detour": (SOUTH, NORTHWEST),
}
TABLE_POINTS = (WEST, EAST, SOUTH, NORTHWEST, NORTHEAST)
OPENER = build_opener(ProxyHandler({}))


def write_fixture(directory):
    # The direct west-east road is one-way. The northern loop is a legal detour.
    # All three turn-target nodes survive compression: node 2 is a junction.
    coordinates = {
        1: (7.000, 43.000),
        2: (7.002, 43.000),
        3: (7.004, 43.000),
        4: (7.002, 43.002),
        5: (7.000, 43.002),
        6: (7.004, 43.002),
        7: (7.002, 42.998),
    }
    osm = ET.Element("osm", version="0.6", generator="cch-smoke")
    for node_id, (lon, lat) in coordinates.items():
        ET.SubElement(osm, "node", id=str(node_id), version="1", lon=str(lon), lat=str(lat))
    for way_id, nodes, oneway in [
        (101, (1, 2), True),
        (102, (2, 3), True),
        (103, (2, 4), False),
        (104, (1, 5, 4), False),
        (105, (4, 6, 3), False),
        (106, (2, 7), False),
    ]:
        way = ET.SubElement(osm, "way", id=str(way_id), version="1")
        for node_id in nodes:
            ET.SubElement(way, "nd", ref=str(node_id))
        for key, value in [("highway", "residential"), ("name", f"road-{way_id}")]:
            ET.SubElement(way, "tag", k=key, v=value)
        if oneway:
            ET.SubElement(way, "tag", k="oneway", v="yes")
    restriction = ET.SubElement(osm, "relation", id="201", version="1")
    for member_type, ref, role in [("way", 101, "from"), ("node", 2, "via"), ("way", 103, "to")]:
        ET.SubElement(restriction, "member", type=member_type, ref=str(ref), role=role)
    ET.SubElement(restriction, "tag", k="type", v="restriction")
    ET.SubElement(restriction, "tag", k="restriction", v="no_left_turn")
    source = directory / "smoke.osm"
    ET.ElementTree(osm).write(source, encoding="utf-8", xml_declaration=True)
    speeds = directory / "closure.csv"
    speeds.write_text("2,3,0\n", encoding="utf-8")
    turns = directory / "turn.csv"
    # Explicit duration AND weight: the standard car profile uses routability.
    # This is the legal straight-on turn, not the prohibited 1 -> 2 -> 4 turn.
    turns.write_text("1,2,3,120,120\n", encoding="utf-8")
    return source, speeds, turns


def snapshot(directory):
    result = {}
    for path in sorted(directory.iterdir()):
        if path.is_file():
            digest = hashlib.sha256()
            with path.open("rb") as stream:
                for chunk in iter(lambda: stream.read(1024 * 1024), b""):
                    digest.update(chunk)
            stat = path.stat()
            result[path.name] = (stat.st_size, stat.st_mtime_ns, digest.hexdigest())
    return result


def require(condition, message):
    if not condition:
        raise RuntimeError(message)


def execute(command, timeout):
    print("+ " + " ".join(map(str, command)), file=sys.stderr)
    started = time.monotonic()
    result = subprocess.run(
        list(map(str, command)), capture_output=True, text=True, timeout=timeout, check=False
    )
    require(
        result.returncode == 0,
        f"Command failed ({result.returncode}): {command}\n{result.stdout}\n{result.stderr}",
    )
    print(f"  process wall time: {time.monotonic() - started:.3f}s", file=sys.stderr)
    return result.stdout


def copy_extract(base, directory):
    directory.mkdir()
    files = sorted(base.parent.glob(base.name + ".*"))
    if base.is_file():
        files.append(base)
    require(bool(files), "No extract artifacts found")
    for path in files:
        shutil.copy2(path, directory / path.name)
    return directory / base.name


def request(port, service, points, **options):
    coordinates = ";".join(f"{lon},{lat}" for lon, lat in points)
    options["radiuses"] = ";".join("15" for _ in points)
    url = f"http://127.0.0.1:{port}/{service}/v1/driving/{coordinates}?{urlencode(options)}"
    try:
        with OPENER.open(url, timeout=5) as response:
            result = json.load(response)
    except HTTPError as error:
        raise RuntimeError(f"HTTP failure for {url}: {error.read().decode()}") from error
    require(result.get("code") == "Ok", f"Request failed: {url}: {result}")
    return result


@contextmanager
def routed(binary, base, timeout, algorithm="CH", mmap=False):
    with socket.socket() as listener:
        listener.bind(("127.0.0.1", 0))
        port = listener.getsockname()[1]
    log_path = base.parent / "routed.log"
    with log_path.open("w+", encoding="utf-8") as log:
        command = [str(binary), "-a", algorithm, "--ip", "127.0.0.1", "--port", str(port)]
        if mmap:
            command.append("--mmap=true")
        process = subprocess.Popen(
            [*command, str(base)],
            cwd=base.parent,
            stdout=log,
            stderr=subprocess.STDOUT,
        )
        try:
            deadline = time.monotonic() + min(timeout, 30)
            while True:
                require(process.poll() is None, f"osrm-routed exited with {process.returncode}")
                try:
                    request(port, "nearest", (WEST,))
                    break
                except (URLError, TimeoutError, ConnectionError):
                    require(time.monotonic() < deadline, "Timed out waiting for osrm-routed")
                    time.sleep(0.1)
            yield port
        except Exception:
            log.flush()
            log.seek(0)
            print(log.read(), file=sys.stderr)
            raise
        finally:
            if process.poll() is None:
                process.terminate()
                try:
                    process.wait(timeout=5)
                except subprocess.TimeoutExpired:
                    process.kill()
                    process.wait()


def close_number(actual, expected, label, tolerance=0.11):
    require(
        isinstance(actual, (int, float))
        and isinstance(expected, (int, float))
        and math.isfinite(actual)
        and math.isfinite(expected)
        and abs(actual - expected) <= tolerance,
        f"{label}: {actual!r} != {expected!r} (tolerance {tolerance})",
    )


def compact_coordinates(coordinates):
    result = []
    for coordinate in coordinates:
        if not result or coordinate != result[-1]:
            result.append(coordinate)
    return result


def collect(port):
    routes = {}
    for name, points in ROUTES.items():
        for excluded in (False, True) if name == "exclusion_detour" else (False,):
            options = {"exclude": "toll"} if excluded else {}
            route = request(
                port,
                "route",
                points,
                steps="true",
                overview="full",
                geometries="geojson",
                alternatives="false",
                **options,
            )["routes"][0]
            key = name + ("_exclude_toll" if excluded else "")
            coordinates = route["geometry"]["coordinates"]
            require(len(coordinates) >= 2, f"{key}: missing unpacked overview geometry")
            steps = [step for leg in route["legs"] for step in leg["steps"]]
            require(bool(steps), f"{key}: missing route steps")
            unpacked = [point for step in steps for point in step["geometry"]["coordinates"]]
            require(
                compact_coordinates(unpacked) == compact_coordinates(coordinates),
                f"{key}: step geometry disagrees with unpacked overview",
            )
            close_number(sum(step["duration"] for step in steps), route["duration"], key)
            close_number(sum(step["distance"] for step in steps), route["distance"], key, 0.5)
            for endpoint, expected in zip((coordinates[0], coordinates[-1]), points):
                for actual, wanted in zip(endpoint, expected):
                    close_number(actual, wanted, f"{key}: snapped endpoint", 0.0001)
            if name == "same_segment_reverse_cycle":
                require(
                    route["distance"] > 500
                    and len(coordinates) >= 5
                    and max(point[1] for point in coordinates) > 43.001,
                    "Reverse one-way query must exercise a nontrivial northern cycle",
                )
            routes[key] = {field: route[field] for field in ("weight", "duration", "distance")}
            routes[key]["weight_name"] = route["weight_name"]
    tables = {}
    for excluded in (False, True):
        options = {"exclude": "toll"} if excluded else {}
        result = request(port, "table", TABLE_POINTS, annotations="duration,distance", **options)
        tables["exclude_toll" if excluded else "default"] = {
            field: result[field] for field in ("durations", "distances")
        }
    require(
        routes["exclusion_detour_exclude_toll"]["distance"]
        > routes["exclusion_detour"]["distance"] + 50,
        "Excluding toll must remain reachable and force a genuine detour",
    )
    return {"routes": routes, "tables": tables}


def compare(actual, expected, label):
    if isinstance(expected, dict):
        require(actual.keys() == expected.keys(), f"{label}: mismatched fields")
        for key in expected:
            compare(actual[key], expected[key], f"{label}.{key}")
    elif isinstance(expected, list):
        require(len(actual) == len(expected), f"{label}: mismatched matrix shape")
        for index, (left, right) in enumerate(zip(actual, expected)):
            compare(left, right, f"{label}[{index}]")
    elif isinstance(expected, (int, float)):
        close_number(actual, expected, label, 0.5 if "distance" in label else 0.11)
    else:
        require(actual == expected, f"{label}: {actual!r} != {expected!r}")


def write_via_way_grid(directory, restricted):
    # 35 x 35 nodes leave 33 x 33 (>1000) degree-four interior junctions.
    size = 35
    row = size // 2
    osm = ET.Element("osm", version="0.6", generator="cch-via-way-grid")

    def node(x, y):
        return 1 + y * size + x

    def way(way_id, nodes, name):
        element = ET.SubElement(osm, "way", id=str(way_id), version="1")
        for ref in nodes:
            ET.SubElement(element, "nd", ref=str(ref))
        for key, value in (("highway", "residential"), ("name", name), ("maxspeed", "30")):
            ET.SubElement(element, "tag", k=key, v=value)

    for y in range(size):
        for x in range(size):
            ET.SubElement(
                osm,
                "node",
                id=str(node(x, y)),
                version="1",
                lon=f"{7 + x * 0.001:.6f}",
                lat=f"{43 + y * 0.001:.6f}",
            )
    way_id = 10000
    from_way, via_way, to_way = 90001, 90002, 90003
    for y in range(size):
        for x in range(size - 1):
            if y == row and 15 <= x <= 18:
                continue
            way(way_id, (node(x, y), node(x + 1, y)), f"horizontal-{y}")
            way_id += 1
    # The via way spans TWO graph edges, with a real junction in its middle.
    way(from_way, (node(15, row), node(16, row)), f"horizontal-{row}")
    way(via_way, (node(16, row), node(17, row), node(18, row)), f"horizontal-{row}")
    way(to_way, (node(18, row), node(19, row)), f"horizontal-{row}")
    for x in range(size):
        for y in range(size - 1):
            way(way_id, (node(x, y), node(x, y + 1)), f"vertical-{x}")
            way_id += 1
    if restricted:
        relation = ET.SubElement(osm, "relation", id="99001", version="1")
        for ref, role in ((from_way, "from"), (via_way, "via"), (to_way, "to")):
            ET.SubElement(relation, "member", type="way", ref=str(ref), role=role)
        ET.SubElement(relation, "tag", k="type", v="restriction")
        ET.SubElement(relation, "tag", k="restriction", v="no_straight_on")
    source = directory / "grid.osm"
    ET.ElementTree(osm).write(source, encoding="utf-8", xml_declaration=True)
    return source


def collect_via_way_grid(port, detour):
    latitude = 43.017
    results = {}
    for name, start in (("restricted_history", 7.0155), ("enter_on_via", 7.0165)):
        route = request(
            port,
            "route",
            ((start, latitude), (7.0185, latitude)),
            bearings="90,10;90,10",
            overview="full",
            geometries="geojson",
            alternatives="false",
            steps="true",
        )["routes"][0]
        coordinates = route["geometry"]["coordinates"]
        leaves_row = any(abs(point[1] - latitude) > 0.0005 for point in coordinates)
        require(
            leaves_row == (detour and name == "restricted_history"),
            f"{name}: expected {'detour' if detour else 'straight control'} geometry: {coordinates}",
        )
        for endpoint, longitude in ((coordinates[0], start), (coordinates[-1], 7.0185)):
            close_number(endpoint[0], longitude, f"{name}.snap.longitude", 0.00001)
            close_number(endpoint[1], latitude, f"{name}.snap.latitude", 0.00001)
        steps = [step for leg in route["legs"] for step in leg["steps"]]
        require(
            compact_coordinates([point for step in steps for point in step["geometry"]["coordinates"]])
            == compact_coordinates(coordinates),
            f"{name}: unpacked step geometry disagrees with overview",
        )
        results[name] = {key: route[key] for key in ("weight", "duration", "distance", "weight_name")}
    return results


def test_cut_grouped_via_way(build, timeout, root):
    timeout = min(timeout, 30)
    root.mkdir()
    restricted = root / "restricted"
    control = root / "control"
    for directory, active in ((restricted, True), (control, False)):
        directory.mkdir()
        source = write_via_way_grid(directory, active)
        extract_log = execute(
            [build / "osrm-extract", "-t", "1", "-p", REPO / "profiles/car.lua", source], timeout
        )
        if active:
            duplicated = re.search(r"(\d+) of which are duplicates", extract_log)
            require(
                duplicated is not None and int(duplicated[1]) > 0,
                "Via-way fixture must generate duplicated restriction states",
            )
    base = restricted / "grid.osrm"
    native = copy_extract(base, root / "native-mld")
    unrestricted = control / "grid.osrm"
    for dataset in (native, unrestricted):
        execute([build / "osrm-partition", "-t", "1", dataset], timeout)
        execute([build / "osrm-customize", "-t", "1", dataset], timeout)
    with routed(build / "osrm-routed", unrestricted, timeout, algorithm="MLD") as port:
        straight = collect_via_way_grid(port, detour=False)
    with routed(build / "osrm-routed", native, timeout, algorithm="MLD") as port:
        expected = collect_via_way_grid(port, detour=True)
    require(
        expected["restricted_history"]["distance"] > straight["restricted_history"]["distance"] + 100,
        "Via-way restriction did not force the designed detour relative to unrestricted MLD",
    )
    compare(expected["enter_on_via"], straight["enter_on_via"], "via-way.allowed-entry")
    print("PASS: grid via-way restriction active; direct entry on via remains legal", flush=True)

    preparation = execute(
        [
            build / "osrm-contract",
            "-a",
            "CCH",
            "-t",
            "1",
            "--cch-prepare-only",
            "--cch-order-strategy",
            "cut-grouped-directed",
            "--cch-order-leaf-size",
            "16",
            base,
        ],
        timeout,
    )
    separators = re.search(
        r"CCH order CutGroupedDirected: (\d+) separators, (\d+) separator states, maximum separator (\d+)",
        preparation,
    )
    require(
        separators is not None and all(int(value) > 1 for value in separators.groups()),
        "Cut-grouped grid order must report multiple nontrivial separators",
    )
    candidate = copy_extract(base, root / "candidate-cch")
    execute(
        [
            build / "osrm-contract",
            "-a",
            "CCH",
            "-t",
            "1",
            "--cch-order-file",
            Path(str(base) + ".cch"),
            candidate,
        ],
        timeout,
    )
    with routed(build / "osrm-routed", candidate, timeout) as port:
        actual = collect_via_way_grid(port, detour=True)
    compare(actual, expected, "cut-grouped.via-way.MLD")
    print(f"PASS: cut-grouped via-way grid matches stock MLD; separators={separators.groups()}")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--build-dir", type=Path, default=REPO / "build/cch")
    parser.add_argument("--timeout", type=float, default=120, help="Command timeout in seconds")
    parser.add_argument(
        "--via-way-grid-only",
        action="store_true",
        help="Run only the small cut-grouped via-way grid regression",
    )
    args = parser.parse_args()
    require(args.timeout > 0, "--timeout must be positive")
    build = args.build_dir.resolve()
    for name in ("extract", "contract", "partition", "customize", "routed"):
        require((build / f"osrm-{name}").is_file(), f"Missing binary: {build / f'osrm-{name}'}")
    with tempfile.TemporaryDirectory(prefix="osrm-cch-pipeline-") as temporary:
        root = Path(temporary)
        if args.via_way_grid_only:
            test_cut_grouped_via_way(build, args.timeout, root / "via-way-grid")
            return
        inputs = root / "inputs"
        inputs.mkdir()
        source, closure, turn = write_fixture(inputs)
        tree = ET.parse(source)
        # Keep the standard car profile and its real excludable class handling.
        toll_way = tree.getroot().find("way[@id='103']")
        require(toll_way is not None, "Missing toll fixture way")
        ET.SubElement(toll_way, "tag", k="toll", v="yes")
        # An untolled, deliberately long bypass keeps exclusion queries reachable
        # even when road 102 closes. It must not win in the unmodified metric.
        osm = tree.getroot()
        osm.insert(0, ET.Element("node", id="8", version="1", lon="7.008", lat="43.001"))
        bypass = ET.Element("way", id="107", version="1")
        osm.insert(list(osm).index(osm.find("relation")), bypass)
        for node in (2, 8, 4):
            ET.SubElement(bypass, "nd", ref=str(node))
        for key, value in (("highway", "residential"), ("name", "long-bypass")):
            ET.SubElement(bypass, "tag", k=key, v=value)
        tree.write(source, encoding="utf-8", xml_declaration=True)
        speed = inputs / "slow.csv"
        speed.write_text("2,3,10\n", encoding="utf-8")
        execute([build / "osrm-extract", "-p", REPO / "profiles/car.lua", source], args.timeout)
        base = source.with_suffix(".osrm")
        pristine = snapshot(inputs)
        windows = [
            ("base", []),
            ("speed", ["--segment-speed-file", speed]),
            ("closure", ["--segment-speed-file", closure]),
            ("reopen", []),
            ("turn", ["--turn-penalty-file", turn]),
            ("final", []),
        ]
        # Native CH copies must not inherit the prepared .cch artifact.
        native = {name: copy_extract(base, root / f"native-{name}") for name, _ in windows}
        mld = {name: copy_extract(base, root / f"mld-{name}") for name, _ in windows}
        contract = [build / "osrm-contract", "-a", "CCH", "-t", "1"]
        output = execute([*contract, base, "--cch-prepare-only"], args.timeout)
        require("CCH order preparation took" in output, "Missing preparation timing")
        order = Path(str(base) + ".cch")
        require(Path(str(base) + ".cch").is_file(), "Preparation did not create BASE.osrm.cch")
        prepared = snapshot(inputs)
        require(
            {key: value for key, value in prepared.items() if key != base.name + ".cch"} == pristine,
            "Preparation modified the pristine extract",
        )
        candidates = {}
        for name, updates in windows:
            output_dir = root / f"fresh-{name}"
            if name == "final":
                # The standard in-place command must produce a ready-to-route copy, too.
                output = copy_extract(base, output_dir)
                Path(str(output) + ".cch").unlink()
                timings = execute([*contract, output, "--cch-order-file", order], args.timeout)
            else:
                output_dir.mkdir()
                output = output_dir / "snapshot.osrm"
                cache = [] if name == "base" else ["--cch-order-file", order]
                timings = execute([*contract, base, *cache, "--output", output, *updates], args.timeout)
                # Like stock CH, --output emits only the changed artifacts. Stage unchanged files.
                for path in inputs.glob(base.name + ".*"):
                    suffix = path.name[len(base.name) :]
                    target = Path(str(output) + suffix)
                    if suffix != ".cch" and not target.exists():
                        shutil.copy2(path, target)
            for stage in ("topology took", "customizing", "writing .osrm.hsgr"):
                require(f"CCH {stage}" in timings, f"Missing customization timing: {stage}")
            require(Path(str(output) + ".hsgr").is_file(), "Missing standard CH .hsgr output")
            require(snapshot(inputs) == prepared, f"{name}: customization mutated its input")
            execute([build / "osrm-contract", "-t", "1", native[name], *updates], args.timeout)
            execute([build / "osrm-partition", "-t", "1", mld[name]], args.timeout)
            execute([build / "osrm-customize", "-t", "1", mld[name], *updates], args.timeout)
            # Rename the whole snapshot; the server cannot depend on its original location.
            relocated = root / f"served-{name}"
            output.parent.rename(relocated)
            candidates[name] = relocated / output.name
        # A same-size but differently connected extract must not accept the cached order.
        unrelated = root / "unrelated"
        unrelated.mkdir()
        osm.remove(osm.find("relation"))
        unrelated_source = unrelated / source.name
        tree.write(unrelated_source, encoding="utf-8", xml_declaration=True)
        execute(
            [build / "osrm-extract", "-p", REPO / "profiles/car.lua", unrelated_source], args.timeout
        )
        unrelated_base = unrelated_source.with_suffix(".osrm")
        stale_before = snapshot(unrelated)
        rejected = subprocess.run(
            [str(arg) for arg in [*contract, unrelated_base, "--cch-order-file", order]],
            capture_output=True,
            text=True,
            timeout=args.timeout,
            check=False,
        )
        require(rejected.returncode != 0 and "graph identity" in rejected.stderr, "Wrong order accepted")
        require(snapshot(unrelated) == stale_before, "Failed customization modified its input")
        # Also make the original extract path unavailable while serving every snapshot.
        inputs.rename(root / "hidden-inputs")
        observations = {}
        for name, _ in windows:
            with routed(build / "osrm-routed", native[name], args.timeout) as port:
                expected = collect(port)
            with routed(build / "osrm-routed", candidates[name], args.timeout) as port:
                actual = collect(port)
            with routed(build / "osrm-routed", mld[name], args.timeout, algorithm="MLD") as port:
                reference = collect(port)
            # Native CH and MLD disagree on one toll-excluded fixture cell: MLD and CCH
            # find the shorter legal road-104 -> road-101 detour. Use MLD for exclusions.
            compare(actual["tables"]["default"], expected["tables"]["default"], f"{name}.CH.table")
            compare(actual, reference, f"{name}.MLD")
            observations[name] = actual
            print(f"PASS: {name}: routes, unpacking, reverse cycle, exclusions, tables")
        with routed(build / "osrm-routed", candidates["base"], args.timeout, mmap=True) as port:
            compare(collect(port), observations["base"], "mmap")
        for name in ("reopen", "final"):
            compare(observations[name], observations["base"], f"restoration.{name}")
        for name in ("speed", "closure", "turn"):
            require(
                observations[name] != observations["base"],
                f"{name}: update did not affect any observed result",
            )
        print("PASS: native CH compatibility across six isolated snapshots; input unchanged")
        test_cut_grouped_via_way(build, args.timeout, root / "via-way-grid")


if __name__ == "__main__":
    try:
        main()
    except (OSError, RuntimeError, ValueError, KeyError, subprocess.TimeoutExpired) as error:
        print(f"FAIL: {error}", file=sys.stderr)
        sys.exit(1)
