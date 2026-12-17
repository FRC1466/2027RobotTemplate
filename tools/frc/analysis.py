"""Read-only analyses of exact WPILOG signals and documented hardware assignments."""

import math
from glob import escape
from itertools import groupby
from statistics import fmean, median

from wpilog import LogError, inspect_log


def add_commands(commands):
    for name, function, help_text in (
        ("events", events, "List transitions in discrete signals"),
        ("replay", replay, "Compare selected RealOutputs and ReplayOutputs in one replay file"),
        ("cycles", cycles, "Pair rising edges of attempt and success signals"),
        ("response", response, "Measure a fixed-target step over a selected interval"),
    ):
        item = commands.add_parser(name, help=help_text)
        item.set_defaults(analyze=function)
        item.add_argument("file")
        for bound in ("--start", "--end"):
            item.add_argument(bound, type=float, required=name == "response",
                              help="Inclusive absolute log time in seconds")
        if name in ("events", "replay"):
            item.add_argument("--signal", action="append", required=True,
                              help="Exact name, repeatable. For replay omit /RealOutputs/")
        if name == "cycles":
            item.add_argument("--attempt", required=True)
            item.add_argument("--success", required=True)
        if name == "response":
            item.add_argument("--signal", required=True, help="Measured position or velocity")
            item.add_argument("--target", type=float, required=True)
            item.add_argument("--dwell", type=float, required=True, help="Minimum observed in-band seconds")
        if name in ("replay", "response"):
            item.add_argument("--tolerance", type=float, default=0, required=name == "response",
                              help="Absolute tolerance in signal units")


def window(args, names):
    """Reject partial or ambiguous data instead of computing a plausible-looking result."""
    if len(set(names)) != len(names):
        raise LogError("Select distinct signals")
    data = inspect_log(args.file, patterns=[escape(n) for n in names],
                       start=args.start, end=args.end, limit=100000)
    if data["truncated"]:
        raise LogError("Over 100000 selected samples. Narrow the time range or signal list")
    types = {entry["name"]: entry["type"] for entry in data["selected_entries"]}
    if set(names) != types.keys() or len(data["selected_entries"]) != len(names):
        raise LogError(f"Missing or repeated signal lifetime. Requested {names}, found {list(types)}")
    initial = {row["name"]: row["value"] for row in data["initial_values"]}
    missing = set(names) - initial.keys() - {row["name"] for row in data["samples"]}
    if missing:
        raise LogError(f"No observed value through the selected window for {sorted(missing)}")
    for rows in (data["initial_values"], data["samples"]):
        for row in rows:
            if row["value"] is None or isinstance(row["value"], (dict, list)):
                raise LogError(f"Expected finite scalar data for {row['name']}")
    info = {"path": data["path"], "window": data["window"], "signals": types}
    if args.start is not None and args.start > data["log_last_timestamp"]:
        raise LogError("Window starts after the end of the log")
    return info, initial, data["samples"]


def transitions(initial, rows):
    state = initial.copy()
    for row in rows:
        name, value = row["name"], row["value"]
        if name in state and state[name] != value:
            yield {"time": row["timestamp"], "signal": name, "from": state[name], "to": value}
        state[name] = value


def events(args):
    info, initial, rows = window(args, args.signal)
    if any(t not in ("boolean", "string", "int64") for t in info["signals"].values()):
        raise LogError("Use boolean, string or integer state signals for events")
    if not rows:
        raise LogError("No samples in this window")
    return dict(info, initial=initial, events=list(transitions(initial, rows)))


def cycles(args):
    info, initial, rows = window(args, [args.attempt, args.success])
    if set(info["signals"].values()) != {"boolean"}:
        raise LogError("Cycle markers must both be boolean")
    attempts, outcomes, durations = 0, [], []
    pending = None
    rising = (edge for edge in transitions(initial, rows) if edge["to"])
    for time, group in groupby(rising, key=lambda edge: edge["time"]):
        markers = list(group)
        if len(markers) != 1:
            raise LogError(f"Ambiguous simultaneous rising edges at {time}")
        if markers[0]["signal"] == args.attempt:
            if pending is not None:
                outcomes.append({"start": pending, "status": "restarted"})
            attempts += 1
            pending = time
        elif pending is None:
            outcomes.append({"end": time, "status": "unpaired_success"})
        else:
            duration = round(time - pending, 6)
            durations.append(duration)
            outcomes.append({"start": pending, "end": time, "status": "completed", "seconds": duration})
            pending = None
    if pending is not None:
        outcomes.append({"start": pending, "status": "incomplete"})
    return dict(info, attempts=attempts, completed=len(durations), outcomes=outcomes,
                median_s=median(durations) if durations else None, slowest_s=max(durations, default=None))


def response(args):
    if not all(map(math.isfinite, (args.target, args.tolerance, args.dwell))) or min(args.tolerance, args.dwell) < 0:
        raise LogError("Use a finite target and finite nonnegative tolerance and dwell")
    info, initial, rows = window(args, [args.signal])
    if info["signals"][args.signal] not in ("double", "float", "int64") or len(rows) < 2:
        raise LogError("Select at least two numeric measurements")
    baseline = initial.get(args.signal, rows[0]["value"])
    if baseline == args.target:
        raise LogError("No step direction. Select a window starting at the target change")
    direction = 1 if args.target > baseline else -1
    errors = [row["value"] - args.target for row in rows]
    last_out = max((i for i, error in enumerate(errors) if abs(error) > args.tolerance), default=-1)
    settled = None
    if last_out + 1 < len(rows):
        since = rows[last_out + 1]["timestamp"]
        if round(rows[-1]["timestamp"] - since, 6) >= args.dwell:
            settled = round(since - args.start, 6)
    return dict(info, target=args.target, baseline=baseline, tolerance=args.tolerance, dwell_s=args.dwell,
                samples=len(rows), first_time=rows[0]["timestamp"], last_time=rows[-1]["timestamp"],
                mean_absolute_error=fmean(map(abs, errors)), final_error=errors[-1],
                overshoot=max(0, max(direction * error for error in errors)), settling_s=settled)


def replay(args):
    if not math.isfinite(args.tolerance) or args.tolerance < 0:
        raise LogError("Use a finite nonnegative tolerance")
    pairs = [("/RealOutputs/" + n.lstrip("/"), "/ReplayOutputs/" + n.lstrip("/")) for n in args.signal]
    info, state, rows = window(args, [name for pair in pairs for name in pair])
    # AdvantageKit records changes only. Apply both writes at a timestamp before comparing.
    results = {}
    for real, recomputed in pairs:
        if info["signals"][real] != info["signals"][recomputed]:
            raise LogError(f"Signal types differ for {real}")
        results[real] = {"compared": 0, "differences": 0, "first_difference": None}
    def frames():
        if args.start is not None and (not rows or rows[0]["timestamp"] > args.start):
            yield args.start, state.copy()
        for time, group in groupby(rows, key=lambda row: row["timestamp"]):
            updates = {}
            for row in group:
                name, value = row["name"], row["value"]
                if name in updates and updates[name] != value:
                    raise LogError(f"Ambiguous values for {name} at {time}")
                updates[name] = value
            if time == args.start:
                updates = {**state, **updates}
            yield time, updates

    for time, updates in frames():
        state.update(updates)
        for real, recomputed in pairs:
            if real not in updates and recomputed not in updates:
                continue
            item = results[real]
            item["compared"] += 1
            a, b = state.get(real), state.get(recomputed)
            equal = a == b
            if type(a) in (int, float) and b is not None:
                equal = abs(a - b) <= args.tolerance
            if not equal:
                item["differences"] += 1
                if item["first_difference"] is None:
                    item["first_difference"] = {"time": time, "original": a, "replay": b}
    if any(not item["compared"] for item in results.values()):
        raise LogError("No updates for a selected pair in the window")
    return dict(info, tolerance=args.tolerance, comparisons=results,
                matches=all(not item["differences"] for item in results.values()))


def hardware(profile):
    devices = profile.get("can_devices") if isinstance(profile, dict) else None
    if not isinstance(devices, list) or not devices:
        raise ValueError("Provide a nonempty can_devices list for one hardware revision")
    seen, names, issues = {}, set(), []
    for index, device in enumerate(devices):
        fields = ("name", "bus", "namespace")
        if not isinstance(device, dict) or not all(isinstance(device.get(k), str) and device[k].strip() for k in fields):
            raise ValueError(f"can_devices[{index}] needs name, bus and namespace")
        name, bus, namespace = (device[k].strip().casefold() for k in fields)
        if name in names:
            issues.append(f"Repeated device name: {name}")
        names.add(name)
        number = device.get("id")
        minimum = 1 if namespace == "rev-spark" else 0
        if type(number) is not int or not minimum <= number <= 62:
            issues.append(f"{name}: expected a confirmed integer ID in {minimum}..62")
            continue
        key = (bus, namespace, number)
        if key in seen:
            issues.append(f"{seen[key]} and {name} share {bus}/{namespace}/{number}")
        seen[key] = name
    return {"revision": profile.get("revision"), "devices": len(devices), "issues": issues}
