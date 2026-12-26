"""Writes the results as one self-contained HTML page."""
import json
from bisect import bisect_right
from html import escape

from .link import DOWN, UP
from .plan import length, quality_name

W, LEFT, RIGHT = 860, 92, 16
PLOT_TOP, PLOT_H, LINK_Y, BEAT_Y, H = 34, 170, 236, 268, 312
ICON = {"PASS": "✓", "FAIL": "✕", "ERROR": "!", "OBSERVED": "–"}
STEPS_S = (5, 10, 20, 30, 60, 120, 300, 600, 1800, 3600, 7200, 21600, 43200, 86400, 172800)
ORDER = {"home": "return home", "start": "start", "goto": "new target"}


def cause(r):
    """What made the drone return home by itself."""
    text = r.facts["trigger"] or "an unknown reason"
    if text.startswith("Link check:"):
        return f"the smarter check heard only {text.split()[2].replace('/', ' of ')} heartbeats"
    if text.startswith("GCS Failsafe"):
        return f"the built-in timer heard nothing for {length(r.params['FS_GCS_TIMEOUT'])}"
    if text.startswith("Radio Failsafe"):
        return f"it had no stick signal for {length(r.params['RC_FS_TIMEOUT'])}"
    return text


def quality(r):
    link = r.facts["link"]
    if link["quality"] >= 0.995:
        return "Average data link to the drone: Ideal, nothing was lost."
    text = f"Average data link to the drone: {quality_name(link['quality'])}, {link['quality']:.0%} of the messages could get through"
    if link["longest_silence_s"]:
        text += f". Longest silence {length(link['longest_silence_s'])}, reconnected {link['connections']} time{'s' * (link['connections'] != 1)}"
    return text + "."


def sticks(r):
    """The pilot's link, and how long the drone followed old sticks."""
    s, pilot = r.facts["sticks"], r.test.pilot
    out = f"Stick link: connected {s['connected']:.0%} of the time, longest silence {length(s['longest_silence_s'])}."
    if s["by_hand_s"] and s["old_s"] >= 0.1:
        out += (f" The pilot flew by hand for {length(s['by_hand_s'])}; for {length(s['old_s'])} of that the drone followed "
                f"stick positions older than 0.2 s, the oldest {length(s['oldest_s'])}.")
    if r.facts["home_alone_s"] is None and s["connected"] < 1:
        if pilot["receiver"] == "holds":
            out += " The receiver repeats the last sticks when the signal is gone, so the drone cannot notice the loss."
        elif pilot["reaction"] == "none":
            out += " The drone's reaction to lost sticks is switched off (FS_THR_ENABLE = 0)."
        elif pilot["route_goes_on"] and not r.test.by_hand:
            out += " The drone is set to carry on with its route when the sticks are gone (FS_OPTIONS)."
        elif s["longest_silence_s"] < pilot["timeout"]:
            out += f" No silence reached the {length(pilot['timeout'])} its radio failsafe needs, and every packet restarts it."
    return out


def why(r):
    """What happened, in a few plain sentences."""
    f, out = r.facts, [quality(r)]
    changed = ["you stopped this flight early"] * bool(r.stopped) + ["the link was changed by hand"] * bool(r.by_hand)
    if changed:
        out.append(f"There is no pass or fail, because {' and '.join(changed)}.")
    silence = f"The longest silence between operator heartbeats was {length(f['gap_before_return_s'])}"
    if f["home_alone_s"] is not None:
        more = f" It did so {f['home_alone_count']} times in all." if f["home_alone_count"] > 1 else ""
        out.append(f"The drone went home by itself after {length(f['home_alone_s'])}, because {cause(r)}.{more}")
    elif r.test.by_hand:
        out.append("The drone never went home by itself.")
    elif not r.params["FS_GCS_ENABLE"]:
        out.append("The drone's built-in reaction to a lost link is switched off (FS_GCS_ENABLE = 0).")
    elif f["modes"]:
        out.append(f"The drone never went home by itself. {silence}; the built-in timer needs "
                   f"{length(r.params['FS_GCS_TIMEOUT'])}, and every heartbeat restarts it.")
    if f["sticks"]:
        out.append(sticks(r))
    given = [o for o in f["orders"] if o["at_s"] is not None]
    if len(given) > 3:
        worked = [o["works_s"] for o in given if o["works_s"] is not None]
        out.append(f"{len(worked)} of {len(given)} orders worked" + (f", the slowest after {length(max(worked))}" if worked else "")
                   + ".")
        replaced = sum(o["replaced"] and o["works_s"] is None for o in given)
        if replaced:
            out.append(f"{replaced} did not get through before a newer order replaced {'it' if replaced == 1 else 'them'}.")
    for o in f["orders"] if len(given) <= 3 else []:
        name = f'The order "{ORDER[o["what"]]}"'
        if o["at_s"] is None:
            out.append(f"{name} was never given, because the test ended first.")
        elif o["already"]:
            out.append(f"{name} changed nothing: the drone was already doing it.")
        elif o["works_s"] is None:
            out.append(f"{name} never worked.")
        else:
            seen = (f"the operator saw the confirmation after {length(o['confirm_s'])}" if o["confirm_s"] is not None
                    else "the operator never saw a confirmation")
            out.append(f"{name} worked after {length(o['works_s'])}, and {seen}.")
    if f["landed_s"] is not None:
        out.append(f"It landed {f['final_distance_m']:.1f} m from home.")
    elif f["modes"]:
        out.append(f"At the end it was {f['final_distance_m']:.0f} m from home.")
    else:
        out.append("It never started its motors.")
    return " ".join(out)


def spans(samples, end):
    """[(t, value)] -> [(from, to, value)] with equal neighbours joined."""
    out = []
    for t, value in samples:
        if out and out[-1][2] == value:
            continue
        if out:
            out[-1][1] = t
        out.append([max(t, 0), end, value])
    return out


def nice_step(top, steps):
    return next((s for s in steps if top / s <= 7), steps[-1])


def shares(bands, end, columns):
    """The link per column of the chart: the share of that time (0..1) it was up."""
    out, i = [], 0
    for c in range(columns):
        a, b, up, seconds = end * c / columns, end * (c + 1) / columns, 0.0, 0.0
        while i > 0 and bands[i][0] > a:
            i -= 1
        while i < len(bands) and bands[i][0] < b:
            t, long, up_s = bands[i]
            part = min(b, t + long) - max(a, t)
            if part > 0:
                seconds, up = seconds + part, up + part * up_s / long
            i += 1
        i = min(i, len(bands) - 1)
        out.append((c, up / seconds if seconds else 0.0))
    return out


def chart(r):
    f, tl = r.facts, r.timeline
    end = f["watched_s"]
    top = max(50, max(p[1] for p in tl["positions"])) * 1.08
    x = lambda t: LEFT + (W - LEFT - RIGHT) * min(max(t / end, 0), 1)
    y = lambda d: PLOT_TOP + PLOT_H * (1 - d / top)
    s = [f'<svg viewBox="0 0 {W} {H}" role="img" aria-label="Distance from home over time, '
         f'link state and operator heartbeats">']
    for d in range(0, int(top) + 1, nice_step(top, (10, 50, 100, 200, 500))):
        s.append(f'<line class="grid" x1="{LEFT}" x2="{W - RIGHT}" y1="{y(d):.1f}" y2="{y(d):.1f}"/>'
                 f'<text class="axis" x="{LEFT - 8}" y="{y(d) + 4:.1f}" text-anchor="end">{d} m</text>')
    for t in range(0, int(end) + 1, nice_step(end, STEPS_S)):
        s.append(f'<text class="axis" x="{x(t):.1f}" y="{H - 8}" text-anchor="middle">{length(t)}</text>')
    pts = " ".join(f"{x(p[0]):.1f},{y(p[1]):.1f}" for p in tl["positions"])
    s.append(f'<polyline class="line" points="{pts}"/>')

    events = [(o["at_s"], f'Order "{ORDER[o["what"]]}"') for o in f["orders"] if o["at_s"] is not None][:6]
    if f["home_alone_s"] is not None:
        events.append((f["home_alone_s"], "Goes home by itself"))
    if f["landed_s"] is not None:
        events.append((f["landed_s"], "Landed"))
    edge, row = -99, 0
    for t, label in sorted(events):
        row = (row + 1) % 3 if x(t) < edge else 0
        edge = x(t) + 170
        right = x(t) > W - 180
        s.append(f'<line class="event" x1="{x(t):.1f}" x2="{x(t):.1f}" y1="{2 + 13 * row}" y2="{PLOT_TOP + PLOT_H}"/>'
                 f'<text class="label" x="{x(t) + (-5 if right else 5):.1f}" y="{12 + 13 * row}" '
                 f'text-anchor="{"end" if right else "start"}">{escape(label)} {length(t)}</text>')

    columns = W - LEFT - RIGHT
    rows = [("Link", LINK_Y, tl["link"])] + ([("Sticks", LINK_Y - 18, tl["sticks"])] if tl["sticks"] else [])
    for name, row_y, bands in rows:
        s.append(f'<text class="axis" x="{LEFT - 8}" y="{row_y + 4}" text-anchor="end">{name}</text>')
        levels = [(c, round(up * 4) / 4) for c, up in shares(bands, end, columns)]
        for a, b, up in spans(levels, columns):
            box = f'x="{LEFT + a}" y="{row_y - 6}" width="{b - a}" height="12"'
            s.append(f'<rect class="down" {box}/>' + (f'<rect class="up" {box} opacity="{up}"/>' if up else ""))
    s.append(f'<text class="axis" x="{LEFT - 8}" y="{BEAT_Y + 4}" text-anchor="end">Heartbeats</text>')
    grouped = any(n > 1 for _, n, _ in tl["heartbeats"]) or len(tl["heartbeats"]) > 200
    for i, (t, sent, lost) in enumerate(tl["heartbeats"]):
        if grouped:
            until = tl["heartbeats"][i + 1][0] if i + 1 < len(tl["heartbeats"]) else end
            box = f'x="{x(t):.1f}" y="{BEAT_Y - 6}" width="{max(x(until) - x(t), .8):.1f}" height="12"'
            s.append(f'<rect class="missed" {box}/><rect class="up" {box} opacity="{1 - lost / sent:.2f}"/>')
        elif lost:
            s.append(f'<path class="lost" d="M{x(t) - 3:.1f} {BEAT_Y - 3}l6 6m0 -6l-6 6"/>')
        else:
            s.append(f'<circle class="got" cx="{x(t):.1f}" cy="{BEAT_Y}" r="4"/>')
    s.append(f'<line class="cross" y1="{PLOT_TOP}" y2="{BEAT_Y + 10}" x1="0" x2="0" hidden/></svg>')

    modes = spans(tl["modes"], end)
    starts = [m[0] for m in modes]
    rows = []
    for t, d, a in tl["positions"]:
        rows.append([round(t, 1), length(round(t, 1)), round(d), round(a), modes[max(bisect_right(starts, t) - 1, 0)][2]])
    data = json.dumps({"end": end, "left": LEFT, "right": W - RIGHT, "w": W, "rows": rows})
    every = max(1, len(rows) // 40)
    table = "".join("<tr>" + "".join(f"<td>{escape(str(c))}</td>" for c in row[1:]) + "</tr>" for row in rows[::every])
    beats = ('<span><i class="k up"></i>Heartbeats passed</span><span><i class="k missed"></i>Heartbeats lost</span>' if grouped
             else '<span><i class="k got"></i>Heartbeat passed</span><span><b class="x">✕</b>Heartbeat lost</span>')
    return (f'<h3>Distance from home</h3><div class="chart" data-chart="{escape(data)}">{"".join(s)}'
            f'<div class="tip" hidden></div></div>'
            f'<p class="legend"><span><i class="k up"></i>Link up</span><span><i class="k down"></i>Link down</span>{beats}</p>'
            '<details><summary>Data table</summary><table><tr><th>Time</th><th>From home, m</th>'
            f'<th>Height, m</th><th>Mode</th></tr>{table}</table></details>')


def way_text(w):
    if w.cut:
        return "cut"
    if w.quality is not None:
        extra = ([f"up to {w.loss:.0%} lost"] if w.loss else []) + ([f"up to {length(w.delay)} late"] if w.delay else [])
        return ", ".join([f"random, {quality_name(w.quality)}: connected {w.quality:.0%} of the time",
                          f"conditions change about every {length(w.swing)}", *extra])
    parts = ([f"down {length(w.down)}, up {length(w.up)}"] if w.down else []) + \
            ([f"{w.loss:.0%} lost"] if w.loss else []) + ([f"{length(w.delay)} late"] if w.delay else [])
    return ", ".join(parts) or "perfect"


def setup_table(r):
    test = r.test
    rows = "".join(f"<tr><td>{i}</td><td>{length(s.seconds)}</td><td>{way_text(s.to_drone)}</td><td>{way_text(s.to_operator)}</td>{f"<td>{way_text(s.sticks)}</td>" if test.pilot else ""}</tr>"
                   for i, s in enumerate(test.timeline.steps, 1))
    repeat = f" The steps repeat until {length(test.total)}." if test.total > test.timeline.cycle else ""
    begin = "waiting on the ground" if test.start == "ground" else "in the air, flown by the pilot" if test.by_hand else "in the air, on its route"
    settings = ", ".join(f"{k} = {v:g}" for k, v in r.params.items())
    d = test.drone
    check = f"on, needs {d['min_heard']} heartbeats in {length(d['window'])}" if r.params["SCR_ENABLE"] else "off"
    return (f"<details><summary>How this test was set up</summary><p>The drone began {begin}.{repeat} Smarter link check: {check}. "
            f"Random seed: {test.seed}.</p><table><tr><th>Step</th><th>Time</th><th>Operator to drone</th>"
            f'<th>Drone to operator</th>{"<th>Sticks</th>" if test.pilot else ""}</tr>{rows}</table><p class="small">ArduPilot settings: {escape(settings)}</p></details>')


def section(r):
    head = (f'<section><h2><span class="badge {r.status}">{ICON[r.status]} {r.status}</span> {escape(r.test.title)}</h2>'
            f'<p><b>Rule:</b> {escape(r.test.rule_text)}</p>')
    if r.error:
        return head + f'<p>The test could not finish, so there is no result.</p><pre>{escape(r.error)}</pre></section>'
    checks = "".join(f'<tr><td>{escape(c.name)}</td><td>{escape(c.limit)}</td><td>{escape(c.measured)}</td>'
                     f'<td>{"✓ pass" if c.ok else "✕ fail"}</td></tr>' for c in r.checks)
    m = r.facts["messages"]
    share = lambda d: f'{m[d]["lost"]} of {m[d]["sent"]} lost'
    texts = "; ".join(f"{length(t)}: {s}" for t, s in r.facts["texts"][:40]) or "none"
    return (f'{head}<p><b>What happened:</b> {escape(why(r))}</p>'
            f'{setup_table(r)}<table><tr><th>Check</th><th>Limit</th><th>Measured</th><th>Result</th></tr>{checks}</table>'
            f'{chart(r)}<p class="small">Messages to the drone: {share(UP)}. To the operator: {share(DOWN)}. '
            f'Longest time without an operator heartbeat: {length(r.facts["longest_heartbeat_gap_s"])}.<br>'
            f"The drone's own messages: {escape(texts)}</p></section>")


CSS = """
:root{color-scheme:light;--bg:#fff;--ink:#191919;--ink2:#666;--grid:#e6e6e6;--line:#257de0;--down:#c9c9c9;--good:#0aac23;--bad:#dc3c3d}
@media(prefers-color-scheme:dark){:root{color-scheme:dark;--bg:#191919;--ink:#efefef;--ink2:#9c9c9c;--grid:#333;--line:#338ced;--down:#555}}
body{background:var(--bg);color:var(--ink);font:16px/1.5 system-ui,sans-serif;max-width:900px;margin:0 auto;padding:24px 16px}
section{border-top:1px solid var(--grid);margin-top:32px;padding-top:8px}h2{font-size:21px}h3{font-size:15px;margin:20px 0 4px}
table{border-collapse:collapse;width:100%;font-size:14px}th,td{text-align:left;padding:6px 10px 6px 0;border-bottom:1px solid var(--grid)}
.badge{font-size:14px;border:2px solid;border-radius:6px;padding:2px 8px;margin-right:6px;white-space:nowrap}
.OBSERVED{border-color:var(--ink2)}.PASS{border-color:var(--good)}.FAIL,.ERROR{border-color:var(--bad)}
.small,.legend,summary{color:var(--ink2);font-size:13px}.legend span{margin-right:16px;white-space:nowrap}
.k{display:inline-block;width:14px;height:10px;border-radius:2px;margin-right:5px}.k.got{width:9px;height:9px;border-radius:50%}
.k.up,.k.got{background:var(--line)}.k.down{background:var(--down)}.x{color:var(--bad);margin-right:5px}
.chart{position:relative;overflow-x:auto}svg{width:100%;min-width:620px;display:block}
.grid{stroke:var(--grid)}.axis{fill:var(--ink2);font-size:12px}.label{fill:var(--ink);font-size:12px}
.line{fill:none;stroke:var(--line);stroke-width:2;stroke-linejoin:round}.event{stroke:var(--ink2);stroke-dasharray:3 3}
.up,.got{fill:var(--line)}.down{fill:var(--down)}.missed{fill:var(--bad)}.k.missed{background:var(--bad)}.lost{stroke:var(--bad);stroke-width:2;fill:none}.cross{stroke:var(--ink2)}.cross[hidden]{display:none}.now{white-space:nowrap}
.tip{position:absolute;top:36px;background:var(--bg);border:1px solid var(--grid);border-radius:6px;padding:4px 8px;font-size:12px;pointer-events:none;white-space:nowrap}
pre{overflow-x:auto;font-size:12px}
"""
JS = """
document.querySelectorAll('.chart').forEach(c=>{const d=JSON.parse(c.dataset.chart),s=c.querySelector('svg'),l=c.querySelector('.cross'),t=c.querySelector('.tip');
c.onmousemove=e=>{const b=s.getBoundingClientRect(),k=b.width/d.w,px=(e.clientX-b.left)/k,time=(px-d.left)/(d.right-d.left)*d.end;
if(time<0||time>d.end)return c.onmouseleave();
const r=d.rows.reduce((a,b)=>Math.abs(b[0]-time)<Math.abs(a[0]-time)?b:a),x=d.left+(d.right-d.left)*r[0]/d.end;
l.setAttribute('x1',x);l.setAttribute('x2',x);l.removeAttribute('hidden');t.hidden=false;
t.textContent=`${r[1]} · ${r[2]} m from home · ${r[3]} m high · ${r[4]}`;
t.style.left=Math.max(0,Math.min(x*k+10,b.width-t.offsetWidth))+'px'};
c.onmouseleave=()=>{l.setAttribute('hidden','');t.hidden=true}});
"""


def write(results, path, started):
    passed = sum(r.status == "PASS" for r in results)
    rows = "".join(f'<tr><td>{escape(r.test.title)}</td><td class="now">{ICON[r.status]} {r.status}</td>'
                   f'<td>{escape(why(r)) if not r.error else "The test could not finish."}</td></tr>' for r in results)
    judged = sum(r.status != "OBSERVED" for r in results)
    path.write_text(f"""<!doctype html><html lang="en"><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1"><title>Bad link test report</title><style>{CSS}</style>
<h1>Bad link test report</h1><p>{passed} of {judged} tests with a pass rule passed. Run on {started:%Y-%m-%d %H:%M}.
Simulated ArduPilot Copter 4.7.3, no real hardware.</p>
<table><tr><th>Test</th><th>Result</th><th>What happened</th></tr>{rows}</table>
<p class="small">ArduPilot's own default for FS_GCS_ENABLE is 0: the drone does not react to a lost operator link at all.</p>
{"".join(section(r) for r in results)}<script>{JS}</script></html>""", encoding="utf-8")
