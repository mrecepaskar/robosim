"""The page that `robosim test` leaves: what passed, the numbers, and each flight from above and from the side. One file without anything from outside."""
import csv
import html
import math

STYLE = """
:root{color-scheme:light;--page:#f6f6f4;--card:#fff;--ink:#191919;--soft:#666;--line:#e4e4e0;--way:#a9a9a4;--track:#257de0;--good:#0b7a24;--bad:#c22f30}
@media (prefers-color-scheme:dark){:root{color-scheme:dark;--page:#111;--card:#191919;--ink:#efefef;--soft:#9c9c9c;--line:#333;--way:#6d6d6a;--track:#338ced;--good:#3cc457;--bad:#f07f80}}
body{margin:0;background:var(--page);color:var(--ink);font:15px/1.5 system-ui,sans-serif}
main{max-width:1080px;margin:0 auto;padding:32px 16px 64px}
h1{font-size:26px;margin:0}h2{font-size:17px;margin:0}p{margin:4px 0;color:var(--soft)}
.scroll{overflow-x:auto}table{border-collapse:collapse;width:100%;margin:20px 0 28px;font-variant-numeric:tabular-nums}
th,td{padding:6px 10px;text-align:right;border-bottom:1px solid var(--line);white-space:nowrap}th{font-weight:500;color:var(--soft)}
th:first-child,td:first-child,th:nth-child(2),td:nth-child(2){text-align:left}
.good{color:var(--good);font-weight:600}.bad{color:var(--bad);font-weight:600}
section{background:var(--card);border:1px solid var(--line);border-radius:10px;padding:16px;margin:0 0 16px}
.views{display:grid;grid-template-columns:repeat(auto-fit,minmax(300px,1fr));gap:16px;margin-top:10px}
svg{width:100%;height:auto;display:block}svg text{fill:var(--soft);font-size:11px}
.way{fill:none;stroke:var(--way);stroke-width:1.5;stroke-dasharray:4 4}.dot{fill:var(--card);stroke:var(--way);stroke-width:1.5}
.track{fill:none;stroke:var(--track);stroke-width:2;stroke-linejoin:round}.track:hover{stroke-width:4}.grid{stroke:var(--line);stroke-width:1}
ul{margin:8px 0 0;padding-left:20px}details{margin-top:10px;color:var(--soft)}
"""
W, H, M = 480, 270, 30


def nice(span, parts=4):
    raw = max(span, 1e-6) / parts
    ten = 10 ** math.floor(math.log10(raw))
    return next(k * ten for k in (1, 2, 5, 10) if k * ten >= raw)


def scale(low, high, begin, end):
    k = (end - begin) / max(high - low, 1e-6)
    return lambda v: begin + (v - low) * k


def path(points):
    return "M" + "L".join(f"{x:.1f} {y:.1f}" for x, y in points)


def thin(rows, most=400):
    return rows[::max(1, len(rows) // most)] + rows[-1:]


def above(tracks, vehicles):
    xs = [r[1] for t in tracks.values() for r in t] + [p[0] for v in vehicles for p in v["points"]]
    ys = [r[2] for t in tracks.values() for r in t] + [p[1] for v in vehicles for p in v["points"]]
    if not xs:
        return ""
    # The same metres both ways.
    k = min((W - 2 * M) / max(max(xs) - min(xs), 5), (H - 2 * M) / max(max(ys) - min(ys), 5))
    cx, cy = (max(xs) + min(xs)) / 2, (max(ys) + min(ys)) / 2
    at = lambda x, y: (W / 2 + (x - cx) * k, H / 2 - (y - cy) * k)
    out = []
    for v in vehicles:
        way = [at(*p[:2]) for p in v["points"]]
        out.append(f'<path class="way" d="{path(way)}"/>')
    for v in vehicles:
        if tracks.get(v["name"]):
            out.append(f'<path class="track" d="{path([at(r[1], r[2]) for r in thin(tracks[v["name"]])])}"><title>{html.escape(v["name"])}</title></path>')
    for v in vehicles:
        out += [f'<circle class="dot" cx="{x:.1f}" cy="{y:.1f}" r="4"><title>{html.escape(v["name"])}, point {i + 1}</title></circle>' for i, (x, y) in enumerate(at(*p[:2]) for p in v["points"])]
    step = nice(W / k, 5)
    out.append(f'<path class="track" style="stroke:var(--soft)" d="M{M} {H - 10}h{step * k:.1f}"/><text x="{M + step * k + 6:.1f}" y="{H - 6}">{step:g} m</text>')
    return f'<svg viewBox="0 0 {W} {H}" role="img" aria-label="The flight from above"><text x="0" y="12">From above, north up; dashed: the way asked for</text>{"".join(out)}</svg>'


def aside(tracks):
    rows = [r for t in tracks.values() for r in t]
    if not rows:
        return ""
    end, top, low = max(r[0] for r in rows), max(max(r[3] for r in rows), 1), min(min(r[3] for r in rows), 0)
    first = min(r[0] for r in rows)
    x, y = scale(first, end, M + 6, W - 8), scale(low, top, H - M, 24)
    out, step = [], nice(top - low)
    k = 0
    while k * step <= top:
        out.append(f'<path class="grid" d="M{M + 6} {y(k * step):.1f}H{W - 8}"/><text x="{M}" y="{y(k * step) + 4:.1f}" text-anchor="end">{k * step:g}</text>')
        k += 1
    step, k = nice(end - first, 5), 0
    while k * step <= end - first:
        out.append(f'<text x="{x(first + k * step):.1f}" y="{H - 12}" text-anchor="middle">{k * step:g}</text>')
        k += 1
    for name, t in tracks.items():
        if t:
            out.append(f'<path class="track" d="{path([(x(r[0]), y(r[3])) for r in thin(t)])}"><title>{html.escape(name)}</title></path>')
    return f'<svg viewBox="0 0 {W} {H}" role="img" aria-label="Height over time"><text x="0" y="12">Height in metres, over seconds</text>{"".join(out)}</svg>'


def about(r):
    words = []
    if r.get("sky"):
        words.append(str(r["sky"]))
    if r.get("wind"):
        words.append("wind " + ", ".join(f"{k} {v}" for k, v in r["wind"].items()))
    if r.get("temperature") is not None:
        words.append(f"{r['temperature']} °C" if not isinstance(r["temperature"], dict) else f"temperature {r['temperature']}")
    return "; ".join(words)


def page(scenario, rows, out):
    e = html.escape
    good = sum(r["pass"] for r in rows)
    body = [f"<h1>{e(scenario['name'])}</h1><p>{e(scenario.get('about', ''))}</p><p>World {e(scenario['world'])}. "
            f"<span class=\"{'good' if good == len(rows) else 'bad'}\">{'✓' if good == len(rows) else '✗'} {good} of {len(rows)} cases passed.</span></p>",
            '<div class="scroll"><table><tr><th>Case</th><th>Vehicle</th><th>Result</th><th>Points</th><th>Beside the way (m)</th><th>Highest tilt (°)</th><th>Touches down (m/s)</th><th>Lands beside (m)</th><th>Way (m)</th><th>Battery (%)</th></tr>']
    for r in rows:
        for v in r["vehicles"] or [{}]:
            bad = v.get("wrong") if v else r["wrong"]
            cell = lambda k: "–" if v.get(k) is None else f"{v[k]:g}"
            body.append(f"<tr><td>{e(r['case'])}</td><td>{e(v.get('vehicle', '–'))}</td><td class=\"{'bad' if bad else 'good'}\">{'✗ failed' if bad else '✓ passed'}</td><td>{f"{v['reached']}/{v['points']}" if v.get('points') else '–'}</td>"
                        + "".join(f"<td>{cell(k)}</td>" for k in ("off_route", "tilt", "touchdown", "landing", "metres", "battery")) + "</tr>")
    body.append("</table></div>")
    for r in rows:
        tracks = {}
        for v in scenario["vehicle"]:
            try:
                with open(f"{out}/{r['folder']}/{v['name']}.csv") as f:
                    tracks[v["name"]] = [[float(x) for x in line] for line in list(csv.reader(f))[1:]]
            except OSError:
                pass
        try:
            with open(f"{out}/{r['folder']}/events.txt") as f:
                told = f.read()
        except OSError:
            told = ""
        body.append(f"<section><h2><span class=\"{'good' if r['pass'] else 'bad'}\">{'✓' if r['pass'] else '✗'}</span> {e(r['case'])}</h2><p>{e(about(r))}</p>"
                    + (f"<ul>{''.join(f'<li>{e(w)}</li>' for w in r['wrong'])}</ul>" if r["wrong"] else "")
                    + f'<div class="views">{above(tracks, scenario["vehicle"])}{aside(tracks)}</div>'
                    + f"<details><summary>What happened</summary><pre class=\"scroll\">{e(told)}</pre></details></section>")
    return f'<!DOCTYPE html><html lang="en"><head><meta charset="utf-8"><meta name="viewport" content="width=device-width"><title>{e(scenario["name"])}</title><style>{STYLE}</style></head><body><main>{"".join(body)}</main></body></html>\n'
