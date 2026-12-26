"""Writes the results as one self-contained HTML page."""
import json
from html import escape

from .link import DOWN, UP
from .rules import seconds

W, LEFT, RIGHT = 860, 92, 16
PLOT_TOP, PLOT_H, LINK_Y, BEAT_Y, H = 34, 170, 236, 268, 312
ICON = {"PASS": "✓", "FAIL": "✕", "ERROR": "!"}


def cause(r):
    """What made the drone return home by itself."""
    text = r.facts["trigger"] or "an unknown reason"
    if text.startswith("Link check:"):
        return f"the new link check heard only {text.split()[2].replace('/', ' of ')} heartbeats"
    if text.startswith("GCS Failsafe"):
        return f"the built-in timer heard nothing for {r.params['FS_GCS_TIMEOUT']:g} s"
    return text


def why(r):
    """One plain sentence on what happened."""
    f, key = r.facts, r.scenario.key
    gap = f["gap_before_return_s"]
    timeout = r.params["FS_GCS_TIMEOUT"]
    if key == "full_loss":
        if f["rtl_s"] is None:
            return ("The drone kept flying its mission with no link at all"
                    + ("." if r.params["FS_GCS_ENABLE"] else ", because its reaction is switched off (FS_GCS_ENABLE = 0)."))
        end = (f"It landed {f['final_distance_m']:.1f} m from home." if f["disarmed_s"]
               else "It had not landed by the end of the test.")
        return f"The drone noticed the silence and turned back {seconds(f['rtl_s'])} after the link was cut. {end}"
    if key == "loss_50":
        if f["rtl_before_command"]:
            return (f"The drone returned home by itself after {seconds(f['rtl_s'])}, because {cause(r)}. "
                    "The order was therefore not tested.")
        return (f"Before the order, the longest silence between operator heartbeats was {gap:.1f} s, too short to "
                f"make the drone return by itself. The order took effect after {seconds(f['command_s'])}.")
    if key == "delay_3s":
        if f["rtl_before_command"]:
            return f"The drone took the delay for a lost link and returned home after {seconds(f['rtl_s'])}: {cause(r)}."
        return (f"The order took effect after {seconds(f['command_s'])}, and the operator saw the confirmation after "
                f"{seconds(f['confirm_s'])}. Until then the operator is looking at old data.")
    if f["rtl_s"] is None and not r.params["FS_GCS_ENABLE"]:
        return "The drone never reacted, because its reaction to a lost operator link is switched off (FS_GCS_ENABLE = 0)."
    if f["rtl_s"] is None:
        return (f"The drone never reacted. One heartbeat slipped through in each short window, so the longest silence "
                f"was {gap:.1f} s, below the drone's {timeout:g} s limit. Every heartbeat restarts that timer, so the "
                f"drone kept flying away: {f['max_distance_m']:.0f} m from home by the end.")
    return (f"The drone returned home after {seconds(f['rtl_s'])}, because {cause(r)}. "
            f"The longest silence was {gap:.1f} s.")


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
    return next((s for s in steps if top / s <= 5), steps[-1])


def chart(r):
    f, tl = r.facts, r.timeline
    end = f["watched_s"]
    top = max(d for _, d, _ in tl["positions"]) * 1.08
    x = lambda t: LEFT + (W - LEFT - RIGHT) * min(max(t / end, 0), 1)
    y = lambda d: PLOT_TOP + PLOT_H * (1 - d / top)
    s = [f'<svg viewBox="0 0 {W} {H}" role="img" aria-label="Distance from home over time, '
         f'link state and operator heartbeats">']
    step = nice_step(top, (50, 100, 200, 500))
    for d in range(0, int(top) + 1, step):
        s.append(f'<line class="grid" x1="{LEFT}" x2="{W - RIGHT}" y1="{y(d):.1f}" y2="{y(d):.1f}"/>'
                 f'<text class="axis" x="{LEFT - 8}" y="{y(d) + 4:.1f}" text-anchor="end">{d} m</text>')
    tstep = nice_step(end, (10, 20, 30, 60))
    for t in range(0, int(end) + 1, tstep):
        s.append(f'<text class="axis" x="{x(t):.1f}" y="{H - 8}" text-anchor="middle">{t} s</text>')
    pts = " ".join(f"{x(t):.1f},{y(d):.1f}" for t, d, _ in tl["positions"])
    s.append(f'<polyline class="line" points="{pts}"/>')

    events = []
    if f["order_at_s"] is not None:
        events.append((f["order_at_s"], "Order sent"))
    if f["rtl_s"] is not None:
        events.append((f["rtl_s"], "Returns home"))
    if f["disarmed_s"] is not None:
        events.append((f["disarmed_s"], "Landed"))
    for i, (t, label) in enumerate(sorted(events)):
        close = i and x(t) - x(sorted(events)[i - 1][0]) < 90
        right = x(t) > W - 110
        s.append(f'<line class="event" x1="{x(t):.1f}" x2="{x(t):.1f}" y1="{26 if close else 12}" y2="{PLOT_TOP + PLOT_H}"/>'
                 f'<text class="label" x="{x(t) + (-5 if right else 5):.1f}" y="{30 if close else 14}" '
                 f'text-anchor="{"end" if right else "start"}">{label} {t:.1f} s</text>')

    p = r.scenario.profile
    s.append(f'<text class="axis" x="{LEFT - 8}" y="{LINK_Y + 4}" text-anchor="end">Link</text>')
    ticks = [(i * 0.05, p.is_up(i * 0.05)) for i in range(int(end / 0.05) + 1)]
    for a, b, up in spans(ticks, end):
        width = max(x(b) - x(a) - 1, 1)
        s.append(f'<rect class="{"up" if up else "down"}" x="{x(a):.1f}" y="{LINK_Y - 6}" width="{width:.1f}" height="12" rx="2"/>')
    s.append(f'<text class="axis" x="{LEFT - 8}" y="{BEAT_Y + 4}" text-anchor="end">Heartbeats</text>')
    for t, ok in tl["heartbeats"]:
        if t > end:
            continue
        cx = x(t)
        s.append(f'<circle class="got" cx="{cx:.1f}" cy="{BEAT_Y}" r="4"/>' if ok else
                 f'<path class="lost" d="M{cx - 3:.1f} {BEAT_Y - 3}l6 6m0 -6l-6 6"/>')
    s.append(f'<line class="cross" y1="{PLOT_TOP}" y2="{BEAT_Y + 10}" x1="0" x2="0" hidden/></svg>')

    modes = spans([(t, m) for t, m in tl["modes"]], end)
    rows = []
    for t, d, a in tl["positions"]:
        mode = next((m for lo, hi, m in reversed(modes) if t >= lo), modes[0][2])
        rows.append([round(t, 1), round(d), round(a), mode, "up" if p.is_up(t) else "down"])
    data = json.dumps({"end": end, "left": LEFT, "right": W - RIGHT, "w": W, "rows": rows})
    table = "".join("<tr>" + "".join(f"<td>{escape(str(c))}</td>" for c in row) + "</tr>" for row in rows[::25])
    return (f'<h3>Distance from home after the link went bad</h3><div class="chart" data-chart="{escape(data)}">{"".join(s)}'
            f'<div class="tip" hidden></div></div>'
            '<p class="legend"><span><i class="k up"></i>Link up</span><span><i class="k down"></i>Link down</span>'
            '<span><i class="k got"></i>Operator heartbeat passed</span><span><b class="x">✕</b>Heartbeat lost</span></p>'
            '<details><summary>Data table, every 5 s</summary><table><tr><th>Time, s</th><th>From home, m</th>'
            f'<th>Altitude, m</th><th>Mode</th><th>Link</th></tr>{table}</table></details>')


def section(r):
    sc = r.scenario
    head = (f'<section><h2><span class="badge {r.status}">{ICON[r.status]} {r.status}</span> {escape(sc.title)}</h2>'
            f'<p><b>Rule:</b> {escape(sc.rule)}</p>')
    if r.error:
        return head + f'<p>The test could not finish, so there is no result.</p><pre>{escape(r.error)}</pre></section>'
    checks = "".join(f'<tr><td>{escape(c.name)}</td><td>{escape(c.limit)}</td><td>{escape(c.measured)}</td>'
                     f'<td>{"✓ pass" if c.ok else "✕ fail"}</td></tr>' for c in r.checks)
    m = r.facts["messages"]
    share = lambda d: f'{m[d]["lost"]} of {m[d]["sent"]} lost'
    texts = "; ".join(f"{t:.1f} s: {s}" for t, s in r.facts["texts"]) or "none"
    return (f'{head}<p><b>What happened:</b> {escape(why(r))}</p>'
            f'<table><tr><th>Check</th><th>Limit</th><th>Measured</th><th>Result</th></tr>{checks}</table>'
            f'{chart(r)}<p class="small">Messages to the drone: {share(UP)}. To the operator: {share(DOWN)}. '
            f'Longest time without an operator heartbeat: {r.facts["longest_heartbeat_gap_s"]:.1f} s.<br>'
            f"The drone's own messages: {escape(texts)}</p></section>")


CSS = """
:root{color-scheme:light;--bg:#fff;--ink:#191919;--ink2:#666;--grid:#e6e6e6;--line:#257de0;--down:#c9c9c9;--good:#0aac23;--bad:#dc3c3d}
@media(prefers-color-scheme:dark){:root{color-scheme:dark;--bg:#191919;--ink:#efefef;--ink2:#9c9c9c;--grid:#333;--line:#338ced;--down:#555}}
body{background:var(--bg);color:var(--ink);font:16px/1.5 system-ui,sans-serif;max-width:900px;margin:0 auto;padding:24px 16px}
section{border-top:1px solid var(--grid);margin-top:32px;padding-top:8px}h2{font-size:21px}h3{font-size:15px;margin:20px 0 4px}
table{border-collapse:collapse;width:100%;font-size:14px}th,td{text-align:left;padding:6px 10px 6px 0;border-bottom:1px solid var(--grid)}
.badge{font-size:14px;border:2px solid;border-radius:6px;padding:2px 8px;margin-right:6px;white-space:nowrap}
.PASS{border-color:var(--good)}.FAIL,.ERROR{border-color:var(--bad)}
.small,.legend,summary{color:var(--ink2);font-size:13px}.legend span{margin-right:16px;white-space:nowrap}
.k{display:inline-block;width:14px;height:10px;border-radius:2px;margin-right:5px}.k.got{width:9px;height:9px;border-radius:50%}
.k.up,.k.got{background:var(--line)}.k.down{background:var(--down)}.x{color:var(--bad);margin-right:5px}
.chart{position:relative;overflow-x:auto}svg{width:100%;min-width:620px;display:block}
.grid{stroke:var(--grid)}.axis{fill:var(--ink2);font-size:12px}.label{fill:var(--ink);font-size:12px}
.line{fill:none;stroke:var(--line);stroke-width:2;stroke-linejoin:round}.event{stroke:var(--ink2);stroke-dasharray:3 3}
.up,.got{fill:var(--line)}.down{fill:var(--down)}.lost{stroke:var(--bad);stroke-width:2;fill:none}.cross{stroke:var(--ink2)}.cross[hidden]{display:none}.now{white-space:nowrap}
.tip{position:absolute;top:36px;background:var(--bg);border:1px solid var(--grid);border-radius:6px;padding:4px 8px;font-size:12px;pointer-events:none;white-space:nowrap}
pre{overflow-x:auto;font-size:12px}
"""
JS = """
document.querySelectorAll('.chart').forEach(c=>{const d=JSON.parse(c.dataset.chart),s=c.querySelector('svg'),l=c.querySelector('.cross'),t=c.querySelector('.tip');
c.onmousemove=e=>{const b=s.getBoundingClientRect(),k=b.width/d.w,px=(e.clientX-b.left)/k,time=(px-d.left)/(d.right-d.left)*d.end;
if(time<0||time>d.end)return c.onmouseleave();
const r=d.rows.reduce((a,b)=>Math.abs(b[0]-time)<Math.abs(a[0]-time)?b:a),x=d.left+(d.right-d.left)*r[0]/d.end;
l.setAttribute('x1',x);l.setAttribute('x2',x);l.removeAttribute('hidden');t.hidden=false;
t.textContent=`${r[0]} s · ${r[1]} m from home · ${r[2]} m high · ${r[3]} · link ${r[4]}`;
t.style.left=Math.max(0,Math.min(x*k+10,b.width-t.offsetWidth))+'px'};
c.onmouseleave=()=>{l.setAttribute('hidden','');t.hidden=true}});
"""


def write(results, path, started):
    passed = sum(r.status == "PASS" for r in results)
    rows = "".join(f'<tr><td>{escape(r.scenario.title)}</td><td class="now">{ICON[r.status]} {r.status}</td>'
                   f'<td>{escape(why(r)) if not r.error else "The test could not finish."}</td></tr>' for r in results)
    params = ", ".join(f"{k} = {v:g}" for k, v in results[0].params.items())
    path.write_text(f"""<!doctype html><html lang="en"><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1"><title>Bad link test report</title><style>{CSS}</style>
<h1>Bad link test report</h1><p>{passed} of {len(results)} scenarios passed. Run on {started:%Y-%m-%d %H:%M}.
Simulated ArduPilot Copter 4.7.3, no real hardware.
Smarter link check on the drone: <b>{"on" if results[0].link_check else "off"}</b>.</p>
<table><tr><th>Scenario</th><th>Result</th><th>What happened</th></tr>{rows}</table>
<p class="small">Drone settings changed for this run: {escape(params)}. ArduPilot's own default for FS_GCS_ENABLE is 0:
the drone does not react to a lost operator link at all.</p>
{"".join(section(r) for r in results)}<script>{JS}</script></html>""", encoding="utf-8")
