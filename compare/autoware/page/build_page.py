#!/usr/bin/env python3
"""Builds the comparison page (one self-contained HTML file) from a series directory of scripts/compare-autoware.sh.
usage: build_page.py <series dir> <out.html>"""
import html
import json
import statistics
import sys
from pathlib import Path

REPO = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(REPO / "compare/autoware"))
import bags  # noqa: E402

ORDER = ["hypha", "composable", "multiprocess"]
NAME = {"hypha": "Hypha", "composable": "ROS 2 composable", "multiprocess": "ROS 2 multiprocess"}
SHORT = {"hypha": "Hypha", "composable": "Composable", "multiprocess": "Multiprocess"}
PERCEPTION = ["crop_box_filter", "ground_filter", "voxel_grid_based_euclidean_cluster", "shape_estimation", "detected_object_feature_remover",
              "multi_object_tracker"]
LOCALIZATION = ["map_projection_loader", "lvx_client", "gnss_poser", "gyro_odometer", "ekf_localizer", "isuzu_initializer"]
NODE_LABEL = {"crop_box_filter": "crop box filter", "ground_filter": "ground filter", "voxel_grid_based_euclidean_cluster": "euclidean cluster",
              "shape_estimation": "shape estimation", "detected_object_feature_remover": "feature remover", "multi_object_tracker": "object tracker",
              "map_projection_loader": "map projection", "lvx_client": "LVX client", "gnss_poser": "GNSS poser", "gyro_odometer": "gyro odometer",
              "ekf_localizer": "EKF localizer", "isuzu_initializer": "initializer", "perception_container": "perception container (6 nodes)"}

esc = html.escape


def get(tree, path):
    for part in path.split("."):
        if not isinstance(tree, dict) or part not in tree:
            return None
        tree = tree[part]
    return tree


def f(v, d=1):
    if v is None:
        return "–"
    if abs(v) >= 1000:
        return f"{v:,.0f}"
    return f"{v:.{d}f}"


def ekf_rows(e):
    if not e:
        return ""
    def mm(v):
        return "–" if v is None else (f"{v * 100:.1f} cm" if v >= 0.01 else f"{v * 1000:.1f} mm" if v >= 0.0001 else f"{v * 1000:.2f} mm")
    rows = [
        ("ROS 2 against Hypha, as recorded", e["raw"]),
        (f"ROS 2 against Hypha, shifted by its best lag ({e['lag_min']:g}–{e['lag_max']:g} ms, {e['n']} runs)", (e["shifted_med"], e["shifted_p95"])),
        ("ROS 2 run against ROS 2 run (multiprocess)", e["ros_rr"]),
        ("ROS 2 composable against multiprocess", e["ros_cm"]),
        ("Hypha run against Hypha run", e["hy_rr"]),
    ]
    return "".join(f"<tr><td>{esc(label)}</td><td>{mm(a)}</td><td>{mm(b)}</td></tr>" for label, (a, b) in rows)


def main(series: Path, out: Path):
    r = json.loads((series / "results.json").read_text())
    L = r["layouts"]
    env = r["meta"]["env"]
    clk = r["meta"]["clk_tck"] or 100

    used = {l: [run for run in L[l]["runs"] if run["dir"] in L[l]["used"]] for l in ORDER}
    med = {l: L[l]["median"] for l in ORDER}

    def m(l, path):
        return get(med[l], path)

    def per_run(l, path):
        return [get(run["metrics"], path) for run in used[l] if get(run["metrics"], path) is not None]

    def ratio(path, other="composable"):
        a, b = m("hypha", path), m(other, path)
        return None if not a or b is None else b / a

    def less(path, other="composable"):
        a, b = m("hypha", path), m(other, path)
        if not a or not b:
            return "–"
        if b / a >= 2:
            return f"{b / a:.1f}× fewer"
        return f"{(1 - a / b) * 100:.0f} % less"

    # ---------------------------------------------------------------- strips: every run as a dot, the median as a bar
    METRICS = [
        ("cpu", "stack.cpu_s", "CPU time of the 12 nodes", "s", 1, "user + system time, summed over every node process, from just before the drive to 3 s after it"),
        ("pss", "stack.pss_mean_mib", "Memory of the 12 nodes (PSS)", "MiB", 0, "proportional set size, mean over the window: shared pages split between the processes that map them, so nothing is counted twice"),
        ("ctx", "stack.ctx_per_s", "Context switches", "per s", 0, "voluntary + involuntary, summed over every thread of every node process"),
        ("thr", "stack.threads_max", "Threads", "", 0, "the most threads the node processes held at once"),
    ]

    def strip(key, path, title, unit, digits, note):
        vals = {l: per_run(l, path) for l in ORDER}
        top = max([v for l in ORDER for v in vals[l]] + [m(l, path) or 0 for l in ORDER]) or 1
        rows = []
        for l in ORDER:
            mv = m(l, path)
            dots = "".join(f'<i class="dot" style="left:{v / top * 100:.2f}%" data-tip="{esc(NAME[l])}, round {run["round"]}: {f(v, digits)} {esc(unit)}"></i>'
                           for v, run in zip(vals[l], used[l]))
            lo, hi = (min(vals[l]), max(vals[l])) if vals[l] else (None, None)
            rows.append(f'<div class="srow {l}"><span class="sl">{SHORT[l]}</span><div class="track">'
                        f'<b class="bar" style="width:{(mv or 0) / top * 100:.2f}%" data-tip="{esc(NAME[l])}: median {f(mv, digits)} {esc(unit)}, '
                        f'range {f(lo, digits)} to {f(hi, digits)} over {len(vals[l])} runs"></b>{dots}</div>'
                        f'<span class="sv">{f(mv, digits)}<small> {esc(unit)}</small></span></div>')
        rx = ratio(path)
        rm = ratio(path, "multiprocess")
        lead = (f'Hypha: <strong>{less(path)}</strong> than ROS 2 composable, {less(path, "multiprocess")} than multiprocess.'
                if rx and rx >= 1 else f'Hypha: {f(m("hypha", path), digits)} against {f(m("composable", path), digits)}.')
        return (f'<figure class="strip" id="strip-{key}"><figcaption><h3>{esc(title)}</h3><p>{lead}</p></figcaption>{"".join(rows)}'
                f'<p class="note">{esc(note)}. Bar: median. Dot: one run.</p></figure>')

    strips = "".join(strip(*x) for x in METRICS)

    # ---------------------------------------------------------------- hero columns
    hero_vals = {l: m(l, "stack.cpu_s") for l in ORDER}
    htop = max(v or 0 for v in hero_vals.values()) or 1
    hero_cols = "".join(f'<div class="hcol {l}"><b style="height:{(hero_vals[l] or 0) / htop * 100:.1f}%" data-tip="{NAME[l]}: {f(hero_vals[l])} s of CPU">'
                        f'<span>{f(hero_vals[l])} s</span></b><em>{NAME[l]}</em></div>' for l in ORDER)

    def tile(title, path, unit, digits):
        return (f'<div class="tile"><h4>{esc(title)}</h4><p class="big">{f(m("hypha", path), digits)}<small> {esc(unit)}</small></p>'
                f'<p class="vs">against {f(m("composable", path), digits)} on ROS 2 composable, {f(m("multiprocess", path), digits)} on multiprocess</p>'
                f'<p class="x">{less(path)}</p></div>')

    tiles = (tile("CPU time", "stack.cpu_s", "s", 1) + tile("Memory, PSS", "stack.pss_mean_mib", "MiB", 0)
             + tile("Context switches", "stack.ctx_per_s", "/s", 0) + tile("Threads", "stack.threads_max", "", 0))

    # ---------------------------------------------------------------- CPU over time (median per second over the runs)
    def timeline(run_dir: Path):
        ev = {}
        for line in (run_dir / "events.env").read_text().splitlines():
            if "=" in line:
                k, v = line.split("=", 1)
                ev[k] = v
        t0 = float(ev["t_play_start"])
        pts = []
        for line in (run_dir / "samples.jsonl").read_text().splitlines():
            d = json.loads(line)
            ticks = sum(p["utime"] + p["stime"] for p in d["processes"].values() if p.get("role") == "node" and p.get("utime") is not None)
            pts.append((d["t"] - t0, ticks))
        series_ = []
        for (ta, a), (tb, b) in zip(pts, pts[1:]):
            if tb > ta and b >= a:
                series_.append(((ta + tb) / 2, (b - a) / clk / (tb - ta) * 100))
        return series_, float(ev["t_play_end"]) - t0

    tl, drive_s = {}, []
    DRIVE_MAX = max(timeline(series / run["dir"])[1] for l in ORDER for run in used[l])
    for l in ORDER:
        bins = {}
        for run in used[l]:
            s, dur = timeline(series / run["dir"])
            drive_s.append(dur)
            for t, v in s:
                bins.setdefault(round(t), []).append(v)
        tl[l] = [[t, round(statistics.median(v), 1)] for t, v in sorted(bins.items()) if len(v) >= max(1, len(used[l]) // 2) and -2 <= t <= DRIVE_MAX + 4]
    drive = statistics.median(drive_s) if drive_s else None

    # ---------------------------------------------------------------- EKF distance to Hypha over the drive (first used run of each layout)
    import bisect
    kin = {}
    for l in ORDER:
        if used[l]:
            try:
                kin[l] = sorted(bags.read_outputs(series / used[l][0]["dir"], l)["kinematic"])
            except bags.BagError:
                pass
    dev = {}
    if "hypha" in kin and kin["hypha"]:
        ref = kin["hypha"]
        stamps = [q[0] for q in ref]
        t0 = stamps[0]
        for l in ("composable", "multiprocess"):
            bins = {}
            for stamp, x, y in kin.get(l, []):
                i = bisect.bisect_left(stamps, stamp)
                if i == 0 or i >= len(ref):
                    continue
                (s0, x0, y0), (s1, x1, y1) = ref[i - 1], ref[i]
                if s1 - s0 > 0.2e9:
                    continue
                fr = (stamp - s0) / (s1 - s0)
                d = ((x - (x0 + fr * (x1 - x0))) ** 2 + (y - (y0 + fr * (y1 - y0))) ** 2) ** 0.5 * 100
                bins.setdefault(round((stamp - t0) / 1e9 * 2) / 2, []).append(d)
            dev[l] = [[t, round(statistics.median(v), 2)] for t, v in sorted(bins.items())]
    # ---------------------------------------------------------------- the EKF gap explained: a time lag, and run-to-run scatter
    def gap(ref, other, lag_ns=0.0):
        st = [q[0] for q in ref]
        out = []
        for t, x, y in other:
            tt = t + lag_ns
            i = bisect.bisect_left(st, tt)
            if i == 0 or i >= len(ref):
                continue
            (s0, x0, y0), (s1, x1, y1) = ref[i - 1], ref[i]
            if s1 - s0 > 0.2e9:
                continue
            fr = (tt - s0) / (s1 - s0)
            out.append(((x - (x0 + fr * (x1 - x0))) ** 2 + (y - (y0 + fr * (y1 - y0))) ** 2) ** 0.5)
        out.sort()
        return (statistics.median(out), out[int(0.95 * len(out))]) if out else (None, None)

    def tracks(l, n):
        res = []
        for run in used[l][:n]:
            try:
                res.append(sorted(bags.read_outputs(series / run["dir"], l)["kinematic"]))
            except bags.BagError:
                pass
        return res

    ekf = {}
    ht = tracks("hypha", 2)
    rt = {l: tracks(l, 3) for l in ("composable", "multiprocess")}
    if ht and all(rt.values()):
        lags, shifted = [], []
        for l in rt:
            for tr in rt[l]:
                best = min((gap(ht[0], tr, ms * 1e6)[0], ms) for ms in [x / 2 for x in range(0, 41)])
                lags.append(best[1])
                shifted.append(gap(ht[0], tr, best[1] * 1e6))
        ekf = {
            "raw": gap(ht[0], rt["multiprocess"][0]),
            "lag_min": min(lags), "lag_max": max(lags),
            "shifted_med": statistics.median(m for m, _ in shifted), "shifted_p95": statistics.median(p for _, p in shifted),
            "ros_rr": gap(rt["multiprocess"][0], rt["multiprocess"][1]) if len(rt["multiprocess"]) > 1 else (None, None),
            "ros_cm": gap(rt["multiprocess"][0], rt["composable"][0]),
            "hy_rr": gap(ht[0], ht[1]) if len(ht) > 1 else (None, None),
            "n": len(lags),
        }

    hk = kin.get("hypha") or []
    drive_m = sum(((b[1] - a[1]) ** 2 + (b[2] - a[2]) ** 2) ** 0.5 for a, b in zip(hk, hk[1:]))

    # ---------------------------------------------------------------- perception / localization and per node
    def group(l, names, field):
        nodes = m(l, "nodes") or {}
        if l == "composable" and names is PERCEPTION:
            return get(nodes, f"perception_container.{field}")
        vals = [get(nodes, f"{n}.{field}") for n in names]
        return None if any(v is None for v in vals) else sum(vals)

    def split_rows(field, unit, digits):
        out = []
        for gname, names in (("Perception, 6 nodes", PERCEPTION), ("Localization, 6 nodes", LOCALIZATION)):
            vals = {l: group(l, names, field) for l in ORDER}
            top = max(v or 0 for v in vals.values()) or 1
            rows = "".join(f'<div class="srow {l}"><span class="sl">{SHORT[l]}</span><div class="track"><b class="bar" style="width:{(vals[l] or 0) / top * 100:.2f}%" '
                           f'data-tip="{esc(NAME[l])}, {esc(gname.lower())}: {f(vals[l], digits)} {unit}"></b></div><span class="sv">{f(vals[l], digits)}<small> {unit}</small></span></div>'
                           for l in ORDER)
            out.append(f'<div class="grp"><h4>{esc(gname)}</h4>{rows}</div>')
        return "".join(out)

    split_cpu = split_rows("cpu_s", "s", 1)
    split_pss = split_rows("pss_mean_mib", "MiB", 1)
    split_ctx = split_rows("ctx_per_s", "/s", 0)

    def node_table():
        head = "<tr><th>Node</th>" + "".join(f"<th>{SHORT[l]}<br><small>CPU s · PSS MiB · switches/s</small></th>" for l in ORDER) + "</tr>"
        body = []
        for names in (PERCEPTION, LOCALIZATION):
            for n in names:
                cells = []
                for l in ORDER:
                    nd = get(m(l, "nodes") or {}, n)
                    if nd is None and l == "composable" and n in PERCEPTION:
                        cells.append('<td class="muted">in the container</td>')
                    else:
                        cells.append(f'<td>{f(get(nd, "cpu_s"), 2)} · {f(get(nd, "pss_mean_mib"), 1)} · {f(get(nd, "ctx_per_s"), 0)}</td>')
                body.append(f"<tr><td>{esc(NODE_LABEL[n])}</td>{''.join(cells)}</tr>")
        pc = get(m("composable", "nodes") or {}, "perception_container")
        if pc:
            body.insert(6, f'<tr class="sum"><td>{esc(NODE_LABEL["perception_container"])}</td><td class="muted">–</td><td>{f(pc["cpu_s"], 2)} · {f(pc["pss_mean_mib"], 1)} · {f(pc["ctx_per_s"], 0)}</td><td class="muted">–</td></tr>')
        return f'<div class="scroll"><table class="nodes">{head}{"".join(body)}</table></div>'

    # per node CPU bars: hypha vs multiprocess (one process per node on both)
    def node_bars(field, unit, digits):
        rows = []
        vals = {n: {l: get(m(l, "nodes") or {}, f"{n}.{field}") for l in ("hypha", "multiprocess")} for n in PERCEPTION + LOCALIZATION}
        top = max((v or 0) for d in vals.values() for v in d.values()) or 1
        for n in PERCEPTION + LOCALIZATION:
            pair = "".join(f'<div class="nb {l}"><b style="width:{(vals[n][l] or 0) / top * 100:.2f}%" data-tip="{esc(NAME[l])}, {esc(NODE_LABEL[n])}: {f(vals[n][l], digits)} {unit}"></b>'
                           f'<span>{f(vals[n][l], digits)}</span></div>' for l in ("hypha", "multiprocess"))
            rows.append(f'<div class="nrow"><span class="nl">{esc(NODE_LABEL[n])}</span><div class="pair">{pair}</div></div>')
        return "".join(rows)

    nodes_cpu = node_bars("cpu_s", "s", 2)
    nodes_ctx = node_bars("ctx_per_s", "/s", 0)

    # ---------------------------------------------------------------- whole system
    SYS = [
        ("Container CPU, everything", "container.cpu_s", "s", 1, "cgroup cpu.stat: the nodes, the player, the recorder, the launcher, the kernel work charged to them"),
        ("of it in the kernel", "container.cpu_system_s", "s", 1, "cgroup system time"),
        ("VM-wide context switches", "container.ctxt_per_s", "/s", 0, "/proc/stat ctxt of the whole Linux VM over the window"),
        ("Container memory, anon + shmem", "container.anon_shmem_tail_mib", "MiB", 0, "cgroup memory.stat at the end; shared memory pools count here, once"),
        ("Container memory peak", "container.memory_peak_tail_mib", "MiB", 0, "cgroup memory.peak, page cache included"),
        ("Processes in the stack", "stack.processes", "", 0, "node processes; the ROS 2 launcher is extra"),
        ("Everything, PSS", "everything.pss_mean_mib", "MiB", 0, "the nodes plus the player, the recorder and the ROS 2 launcher"),
        ("Everything, CPU", "everything.cpu_s", "s", 1, "the nodes plus the player, the recorder and the ROS 2 launcher"),
        ("Time to ready", "startup.time_to_ready_s", "s", 2, "launch until every node and topic is seen"),
        ("Memory at ready, PSS", "startup.pss_at_ready_mib", "MiB", 0, "node PSS when the stack is up and idle"),
        ("Launcher PSS", "launcher.pss_mean_mib", "MiB", 0, "ros2 launch (Python); Hypha starts its processes from a shell script"),
    ]
    sys_rows = "".join(f'<tr><td>{esc(t)}<br><small>{esc(n)}</small></td>' + "".join(f"<td>{f(m(l, p), d)}{(' ' + u) if u and m(l, p) is not None else ''}</td>" for l in ORDER) + "</tr>"
                       for t, p, u, d, n in SYS)

    # ---------------------------------------------------------------- equal work
    ew = r["equal_work"]
    work_rows = []
    for key, label in (("tracking", "Tracked-object messages"), ("kinematic", "EKF odometry messages")):
        work_rows.append(f"<tr><td>{label}</td>" + "".join(f'<td>{f(get(ew, f"counts.{l}.{key}.median"), 0)} <small>({f(get(ew, f"counts.{l}.{key}.min"), 0)}–{f(get(ew, f"counts.{l}.{key}.max"), 0)})</small></td>' for l in ORDER) + "</tr>")
    work_rows.append("<tr><td>Tracks per frame, median</td>" + "".join(f'<td>{f(get(ew, f"tracks_per_frame_median.{l}"), 1)}</td>' for l in ORDER) + "</tr>")
    work_rows.append("<tr><td>EKF position against Hypha, median · p95</td><td class=\"muted\">reference</td>" + "".join(
        f'<td>{f((get(ew, f"ekf_vs_hypha.{l}.median_m") or 0) * 100, 1)} cm · {f((get(ew, f"ekf_vs_hypha.{l}.p95_m") or 0) * 100, 1)} cm</td>' for l in ("composable", "multiprocess")) + "</tr>")
    inputs = ew.get("inputs") or {}
    in_rows = "".join(f"<tr><td><code>{esc(t)}</code></td><td>{c}</td><td>{(inputs.get('ros2_bag_holds') or {}).get(t, '–')}</td></tr>" for t, c in (inputs.get("hypha_played") or {}).items())

    # ---------------------------------------------------------------- startup reliability of the EKF (all runs, valid or not)
    def llt(run_dir, l):
        logs = [run_dir / "node-logs" / ("ekf_localizer.log" if l == "hypha" else "launch.log")]
        return sum(p.read_text(errors="replace").count("LLT decomposition failed") for p in logs if p.is_file())
    rel = {}
    for l in ORDER:
        runs = L[l]["runs"]
        counts = [llt(series / run["dir"], l) for run in runs]
        empty = sum(1 for run in runs if any(x["code"] == "empty_output" for x in run.get("reasons") or []))
        rel[l] = (len(runs), sum(1 for c in counts if c), min(counts) if counts else 0, max(counts) if counts else 0, empty)
    ros_runs = rel["composable"][0] + rel["multiprocess"][0]
    ros_empty = rel["composable"][4] + rel["multiprocess"][4]
    ros_llt = rel["composable"][1] + rel["multiprocess"][1]
    reliability = (f"The EKF's Kalman update failed its Cholesky step (\u201cLLT decomposition failed\u201d) at startup in {ros_llt} of {ros_runs} ROS 2 runs, "
                   f"{min(rel['composable'][2], rel['multiprocess'][2])} to {max(rel['composable'][3], rel['multiprocess'][3])} times each. "
                   f"In {ros_empty} of them its pose turned NaN, every transform failed, and the tracker published nothing: those runs are excluded. "
                   f"The same filter code on Hypha logged that failure in {rel['hypha'][1]} of {rel['hypha'][0]} runs, with stderr captured the same way. "
                   f"The cause has not been investigated.")

    # ---------------------------------------------------------------- validity
    meta = r["meta"]
    invalid = r.get("invalid") or []
    WHY = {"empty_output": "no tracker output: the EKF turned NaN (see “One difference in behaviour”)",
           "dropped_input": "the EKF dropped one twist before it was activated, which empties that queue anyway; the rule was set before the series",
           "count": "output counts more than 1 % short"}
    groups = {}
    for i in invalid:
        code = i["reasons"][0]["code"]
        groups.setdefault(code, []).append(i["dir"])
    inv_text = "; ".join(f'{", ".join(sorted(d))}: {WHY.get(c, c)}' for c, d in groups.items()) or "none"
    n_used = {l: L[l]["n_used"] for l in ORDER}
    nc = meta.get("noise_control") or {}
    steal = meta.get("steal") or {}
    flagged = meta.get("flagged") or []

    hx = ratio("stack.cpu_s")
    hm = ratio("stack.pss_mean_mib")
    hc = ratio("stack.ctx_per_s")
    title = (f"The same Autoware stack on Hypha: {less('stack.pss_mean_mib')} memory, {less('stack.cpu_s')} CPU, "
             f"{less('stack.ctx_per_s')} context switches than ROS 2")

    data_js = json.dumps({"tl": tl, "dev": dev, "drive": drive, "names": NAME}, separators=(",", ":"))

    rounds = max(len(used[l]) for l in ORDER)
    toolchains = [(k[len("toolchain_hypha_"):], env.get(k), env.get("toolchain_ros2_" + k[len("toolchain_hypha_"):])) for k in env if k.startswith("toolchain_hypha_")]
    tc_rows = "".join(f"<tr><td>{esc(k)}</td><td>{esc(a or '–')}</td><td>{esc(b or '–')}</td></tr>" for k, a, b in toolchains)

    page = TEMPLATE
    for k, v in {
        "BANNER": (f'<p class="banner">{esc(BANNER)}</p>' if BANNER else ""),
        "DRIVE_M": f"{drive_m:.0f}",
        "EKF_ROWS": ekf_rows(ekf),
        "EKF_LAG": (f"{ekf['lag_min']:g} to {ekf['lag_max']:g} ms" if ekf else "–"),
        "RELIABILITY": esc(reliability).replace("\\u201c", "\u201c").replace("\\u201d", "\u201d"),
        "TITLE": esc(title),
        "SUB": esc(f"Twelve Autoware nodes built from the same pinned upstream code, fed the same {drive:.0f} s Isuzu drive, both open loop. "
                   f"{max(run['round'] for l in ORDER for run in L[l]['runs'])} rounds; medians of the {min(len(used[l]) for l in ORDER)} valid runs of each layout, on an Apple M1 Pro in a Linux VM.") if drive else "",
        "HERO": hero_cols,
        "TILES": tiles,
        "STRIPS": strips,
        "SPLIT_CPU": split_cpu, "SPLIT_PSS": split_pss, "SPLIT_CTX": split_ctx,
        "NODES_CPU": nodes_cpu, "NODES_CTX": nodes_ctx,
        "NODE_TABLE": node_table(),
        "SYS_ROWS": sys_rows,
        "WORK_ROWS": "".join(work_rows),
        "IN_ROWS": in_rows,
        "INPUTS_EQUAL": "equal" if inputs.get("equal") else "NOT equal",
        "RATIO_MEM": f"{hm:.1f}" if hm else "–", "RATIO_CTX": f"{hc:.1f}" if hc else "–", "RATIO_CPU": f"{hx:.1f}" if hx else "–",
        "RATIO_CPU_MP": f"{ratio('stack.cpu_s', 'multiprocess'):.1f}" if ratio('stack.cpu_s', 'multiprocess') else "–",
        "N_TOTAL": str(meta.get("runs_total")), "N_INVALID": str(meta.get("runs_invalid")), "N_FLAGGED": str(meta.get("runs_flagged")),
        "N_USED": ", ".join(f"{NAME[l]} {n_used[l]}" for l in ORDER),
        "INVALID": esc(inv_text),
        "BASIS": esc(" · ".join(f"{SHORT[l]}: {L[l]['basis']}" for l in ORDER)),
        "NOISE": esc(f"the six localization processes, identical in both ROS 2 layouts, cost {f(nc.get('composable_cpu_s'), 2)} s and {f(nc.get('multiprocess_cpu_s'), 2)} s of CPU: "
                     f"{f(nc.get('difference_pct'), 1)} % apart (warning above {f(nc.get('threshold_pct'), 0)} %)") if nc else "not computed",
        "STEAL": esc(f"{f(steal.get('max_s'), 2)} s at most, in {steal.get('runs_read')} runs read"),
        "SERIES": esc(meta.get("series") or ""),
        "REPO_COMMIT": esc((env.get("repo_commit") or "")[:10]), "HYPHA_COMMIT": esc((env.get("hypha_commit") or "")[:10]),
        "HOST": esc(f'{env.get("host_cpu")}, {env.get("host_cpus")} cores, {int(env.get("host_memory_bytes", 0)) // 2**30} GiB, {env.get("host_os")}'),
        "VM": esc(f'{env.get("container_runtime")}, kernel {env.get("container_vm_kernel")}, {env.get("docker_arch")}'),
        "CPUSETS": esc(f'stack on CPUs {env.get("stack_cpus")}, player and recorder on {env.get("player_cpus")}, container memory {env.get("container_memory")}'),
        "CLOCK": esc(f'{env.get("clock_hz")} Hz'),
        "TOOLCHAINS": tc_rows,
        "DATA": data_js.replace("</", "<\\/"),
    }.items():
        page = page.replace("{{" + k + "}}", v)
    out.write_text(page)


import os
BANNER = os.environ.get("BANNER", "")
TEMPLATE = (Path(__file__).parent / "template.html").read_text()

if __name__ == "__main__":
    main(Path(sys.argv[1]), Path(sys.argv[2]))
