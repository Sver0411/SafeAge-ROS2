#!/usr/bin/env python3
"""Render the analytical illustrations and the archived measurements as SVG."""
import argparse
import csv
import json
import math
from pathlib import Path
from xml.sax.saxutils import escape

from reportlab.graphics import renderSVG
from reportlab.graphics.shapes import Circle, Drawing, Line, Polygon, PolyLine, Rect, String
from reportlab.lib.colors import HexColor

ROOT = Path(__file__).resolve().parents[1]
INK = "#142f42"
BLUE = "#006b75"
RUST = "#ac481f"
MUTED = "#526676"
GRID = "#cdd9dc"
PALE = "#edf4f4"
WHITE = "#ffffff"
METHODS = ("SafeAge-ROS2", "Vanilla-CBF+FIFO", "Vanilla-CBF+EDF", "Vanilla-CBF+MaxWeight-AoI",
           "Static-WorstCase-CBF", "SafeAge-NoConf", "SafeAge-NoSched", "Oracle-ZeroDelay")
LABELS = ("SafeAge-ROS2", "Vanilla · FIFO", "Vanilla · EDF", "Vanilla · MaxWeight-AoI",
          "Static worst case", "SafeAge · no conformal", "SafeAge · FIFO", "Zero-delay oracle")


def rows(path):
    with (ROOT/path).open(newline="") as f:
        return list(csv.DictReader(f))


class Figure:
    """Draw in page coordinates, measured from the top left."""
    def __init__(self, width, height, title, detail):
        self.height = height
        self.drawing = Drawing(width, height)
        self.title, self.detail = title, detail
        self.box(0, 0, width, height, WHITE)
        self.text(24, 35, title, 25, bold=True)
        self.text(24, 61, detail, 14, color=MUTED)

    def box(self, x, y, w, h, color):
        self.drawing.add(Rect(x, self.height-y-h, w, h, fillColor=HexColor(color), strokeColor=None))

    def line(self, x, y, xx, yy, color=GRID, width=1, dash=None):
        self.drawing.add(Line(x, self.height-y, xx, self.height-yy, strokeColor=HexColor(color),
                              strokeWidth=width, strokeDashArray=dash))

    def curve(self, coords, color, width=2.7):
        xy = [z for x,y in coords for z in (x,self.height-y)]
        self.drawing.add(PolyLine(xy, strokeColor=HexColor(color), strokeWidth=width))

    def dot(self, x, y, radius=4, color=BLUE):
        self.drawing.add(Circle(x, self.height-y, radius, fillColor=HexColor(color), strokeColor=None))

    def text(self, x, y, value, size=13, *, color=INK, anchor="start", bold=False):
        self.drawing.add(String(x, self.height-y, str(value), fontSize=size,
                                fontName="Helvetica-Bold" if bold else "Helvetica",
                                fillColor=HexColor(color), textAnchor=anchor))

    def save(self, path):
        data = renderSVG.drawToString(self.drawing)
        data = data.replace("<title>...</title>", "<title>"+escape(self.title)+"</title>")
        data = data.replace("<desc>...</desc>", "<desc>"+escape(self.detail)+"</desc>")
        path.write_text(data, encoding="utf-8")


def outcome_plot(out):
    data = {(r["method"], r["metric"]): r for r in rows("results/statistics/estimates.csv")
            if r["scene"] == r["regime"] == "ALL"}
    f = Figure(960, 440, "Historical synchronous controller · shared radio",
               "Means across the three scenes and four radio regimes. Whiskers show seed-cluster bootstrap 95% intervals.")
    f.box(18, 114, 921, 32, PALE)
    panels = (("violation", "Clearance violation (%)", 16, (0,4,8,12,16)),
              ("deadlock", "Deadlock (%)", 100, (0,25,50,75,100)),
              ("throughput_agents_min", "Throughput (robots/min)", 25, (0,5,10,15,20,25)))
    for j,(metric,label,limit,ticks) in enumerate(panels):
        x0, w = 218+249*j, 213
        f.text(x0, 96, label, 15, bold=True)
        for value in ticks:
            x = x0+w*value/limit
            f.line(x, 114, x, 397)
            f.text(x, 419, value, 12, color=MUTED, anchor="middle")
        for i,method in enumerate(METHODS):
            row, y = data[method,metric], 131+36*i
            lo,mean,hi = [x0+w*float(row[k])/limit for k in ("ci_low","mean","ci_high")]
            c = BLUE if i == 0 else INK
            f.line(lo,y,hi,y,c,2)
            for at in (lo,hi): f.line(at,y-4,at,y+4,c,1.4)
            f.dot(mean,y,4.6 if i==0 else 3.6,c)
            if j == 0: f.text(28, y+5, LABELS[i], 14, bold=i==0)
    f.save(out/"outcomes.svg")


def boundary_plot(out):
    main = {(r["scene"],r["regime"]):float(r["mean"]) for r in rows("results/statistics/estimates.csv")
            if r["method"] == METHODS[0] and r["metric"] == "all_completed"}
    stress = {(float(r["opening_m"]),float(r["blackout_s"])):float(r["mean"])
              for r in rows("results/boundary/estimates.csv") if r["metric"] == "deadlock"}
    f = Figure(960, 582, "Historical synchronous controller · failure boundaries",
               "Each cell contains 20 paired seeds. Completion requires all four robots to reach their goals within 24 s.")
    def grid(x, y, widths, title, row_headers, column_headers, values, base):
        f.text(x,y,title,16,bold=True)
        for j,h in enumerate(column_headers):
            f.text(x+103+widths*(j+.5),y+31,h,12,anchor="middle",color=MUTED)
        for i,h in enumerate(row_headers):
            top = y+41+42*i
            f.text(x,top+24,h,14)
            for j,val in enumerate(values[i]):
                frac = val/100
                rgb = tuple(round(240*(1-frac)+v*frac) for v in base)
                fill = "#%02x%02x%02x" % rgb
                left = x+103+widths*j
                f.box(left,top,widths-2,40,fill)
                f.text(left+widths/2,top+26,f"{val:.0f}%",15,anchor="middle",bold=True,
                       color=WHITE if frac>.58 else INK)
    scenes = ("crossing","corridor","bottleneck")
    channels = ("light","bursty","outage","shifted-multipath")
    grid(24,99,82,"Fleet completion by radio regime",("Crossing","Corridor","Bottleneck"),
         ("Light","Bursty","Outage","Shifted"),[[main[s,c] for c in channels] for s in scenes],(0,101,108))
    widths, bursts = (1.22,.95,.72),(0.,.4,1.2)
    grid(503,99,102,"Deadlock by bottleneck opening and blackout",tuple(f"{w:.2f} m" for w in widths),
         tuple(f"{b:g} s" for b in bursts),[[stress[w,b] for b in bursts] for w in widths],(144,55,30))
    f.line(24,282,934,282)
    f.text(24,306,"Shifted adds correlated two-tap multipath fading.",13,color=MUTED)
    f.text(503,306,"Injected outages start at 3.5 s on the bursty trace.",13,color=MUTED)
    extra = [r for r in rows("results/boundary/corridor/estimates.csv") if r["metric"]=="all_completed"]
    f.text(24,356,"Corridor completion under a longer outage",16,bold=True)
    f.text(457,356,"Bursty channel · mean and 95% seed-bootstrap interval",13,color=MUTED)
    cy = lambda val: 498-val*1.02
    for v in (0,50,100):
        f.line(99,cy(v),916,cy(v))
        f.text(85,cy(v)+4,f"{v}%",12,anchor="end",color=MUTED)
    for j,r in enumerate(sorted(extra,key=lambda q:float(q["blackout_s"]))):
        x=120+153*j
        lo,mid,hi = [float(r[k]) for k in ("ci_low","mean","ci_high")]
        f.line(x,cy(lo),x,cy(hi),BLUE,2)
        for v in (lo,hi):
            f.line(x-5,cy(v),x+5,cy(v),BLUE,1.5)
        f.dot(x,cy(mid),4.5)
        f.text(x,522,f"{float(r['blackout_s']):g}",13,anchor="middle")
    f.text(500,553,"Additional blackout duration at tested levels (s)",14,anchor="middle")
    f.save(out/"failure-boundary.svg")


def runtime_plot(out):
    data = rows("results/native/benchmark.csv")
    loaded = rows("results/native/contended/benchmark.csv")
    reps = int(data[0]["iterations"])
    f = Figure(870,398,"Historical synchronous controller · native latency",
               f"Primary run, {reps:,} steps per size. Concurrent-load run, {int(loaded[0]['iterations']):,}. Both measure the native step before transport.")
    x = lambda n: 78+181*math.log2(n/4)
    top = max(1000,10**math.ceil(math.log10(max(float(r["max_us"]) for r in [*data,*loaded]))))
    y = lambda us: 314-200*math.log10(us)/math.log10(top)
    for power in range(round(math.log10(top))+1):
        u=10**power
        f.line(78,y(u),802,y(u),RUST if u==1000 else GRID,1.1,(4,3) if u==1000 else None)
        f.text(66,y(u)+4,f"{u:,}",12,anchor="end",color=MUTED)
    f.text(25,94,"Latency (µs)",13,color=MUTED)
    coords = [(x(int(r["n"])), y(float(r["p50_us"]))) for r in data]
    f.curve(coords,BLUE)
    for r,(xx,yy) in zip(data,coords):
        p99,peak = y(float(r["p99_us"])),y(float(r["max_us"]))
        f.line(xx,yy,xx,peak,MUTED,1)
        f.line(xx-4,peak,xx+4,peak,MUTED,1)
        f.box(xx-3,p99-3,6,6,RUST)
        f.dot(xx,yy)
        f.text(xx,339,r["n"],13,anchor="middle")
    f.text(440,374,"Robots in one control step",14,anchor="middle")
    for i,r in enumerate(loaded):
        xx,yy=x(int(r["n"])),y(float(r["p99_us"]))
        if i:
            prev=loaded[i-1]
            f.line(x(int(prev["n"])),y(float(prev["p99_us"])),xx,yy,"#843f72",1.7,(5,3))
        f.dot(xx,yy,3,"#843f72")
    f.dot(178,90,4); f.text(190,94,"Median",12)
    f.box(270,87,6,6,RUST); f.text(284,94,"p99",12)
    f.line(333,90,347,90,MUTED,1); f.text(356,94,"Maximum",12)
    f.line(442,90,465,90,"#843f72",1.7,(5,3)); f.text(474,94,"p99 under concurrent load",12)
    f.save(out/"historical-native-latency.svg")


def theory_plot(out):
    f = Figure(930,455,"Direction, age and the value of one refresh",
               "Analytical constructions for Theorems 1 and 2. The gate comparison assumes one successful refresh among four equal-age links.")
    f.text(30,102,"Historical position margin (m)",16,bold=True)
    f.text(484,102,"Worst-world violation probability",16,bold=True)
    xl, xr, yl, yr = 64, 422, 296, 122
    mx=lambda t: xl+(xr-xl)*t/1.2
    my=lambda v: yl-(yl-yr)*v/1.0
    for t in (0,.3,.6,.9,1.2):
        f.line(mx(t),yr,mx(t),yl); f.text(mx(t),316,f"{t:g}",12,anchor="middle")
    for v in (0,.25,.5,.75,1):
        f.line(xl,my(v),xr,my(v)); f.text(xl-8,my(v)+4,f"{v:g}",11,anchor="end")
    # Negative normal velocity leaves less room for adverse acceleration.
    A,V,q=1.35,.86,-.65
    def tightening(t):
        r=min(t,(V+q)/A)
        return .5*A*r*r + (V+q)*(t-r)
    for curve,color in ((lambda t:.5*A*t*t,RUST),(tightening,BLUE)):
        f.curve([(mx(t/100),my(curve(t/100))) for t in range(121)],color)
    f.text(85,148,"Acceleration-only radius",12,color=RUST)
    f.text(85,166,"Speed-capped projection",12,color=BLUE)
    f.text(245,345,"Known sample age (s)",14,anchor="middle")
    x=lambda loss: 533+353*loss
    y=lambda risk: 296-174*risk
    for prob in (0,.25,.5,.75,1):
        f.line(x(0),y(prob),x(1),y(prob)); f.text(x(0)-8,y(prob)+4,f"{prob:g}",11,anchor="end")
    for loss in (0,.25,.5,.75,1):
        f.line(x(loss),yr,x(loss),yl); f.text(x(loss),316,f"{loss:g}",12,anchor="middle")
    f.line(x(0),y(.75),x(.75),y(0),RUST,2.8)
    f.dot(x(0),y(0),5)
    f.text(x(.06),y(.025),"Critical link refreshed",12,color=BLUE)
    f.text(x(.31),y(.63),"Age-only frontier",12,color=RUST)
    f.text(710,345,"Worst-world expected lost advance / (2r)",14,anchor="middle")
    data = {(r["blackout_s"],r["arm"]):float(r["worst_lost_advance_mm"])
            for r in rows("results/final/native/minimax.csv")
            if r["n"]=="4" and r["k"]=="1" and r["sensor_error_mm"]=="0" and r["grant_success"]=="1.0"}
    f.line(24,367,905,367)
    f.text(28,394,"Paid perfect cue and delivery · native commitment fixture, k = 1, n = 4",14,bold=True)
    f.text(28,420,f"0.2 s fade: {data['0.2','critical']:g} mm worst lost advance with the cue.",13)
    f.text(468,420,f"0.4 s fade: {data['0.4','critical']:g} mm after overdue override, "
           f"{data['0.4','uniform-b0']:g} mm for uniform cautious.",13)
    f.save(out/"theory-frontier.svg")



def marker(f, x, y, index):
    color = (BLUE, RUST, INK, MUTED)[index]
    if index == 0:
        f.dot(x,y,4,color)
    elif index == 1:
        f.box(x-4,y-4,8,8,color)
    else:
        points = (x,y-5,x-5,y+4,x+5,y+4) if index == 2 else (x-5,y,x,y-5,x+5,y,x,y+5)
        f.drawing.add(Polygon([a if i%2==0 else f.height-a for i,a in enumerate(points)],
                              fillColor=HexColor(color), strokeColor=None))


def final_routes(out):
    subsets = [
        [r for r in rows("results/final/runs.csv") if r["policy"]=="B-Full"],
        rows("results/final/switch.csv"),
        [r for r in rows("results/final/direct.csv") if r["policy"]=="B-NoSched"],
    ]
    cells = [r for r in rows("results/final/frontier.csv") if r["budget_kind"]=="equal-observed"
             and r["scene"]!="ALL" and r["regime"]!="ALL"]
    f = Figure(960,610,"Four-robot routes on held-out radio tapes",
               "20 paired fleets per cell. All policy markers include late and stalled fleets in the denominator.")
    for index, (x, label) in enumerate(((30,"SafeAge-Full"),(170,"Locked scene switch"),(379,"Direct FIFO"),
                                      (538,"Best registered arm or mixture within each held-out cell"))):
        marker(f,x,89,index)
        f.text(x+11,94,label,13)
    f.text(24,126,"Scene / radio",14,bold=True)
    f.text(268,126,"Safe fleets by 24 s",14,bold=True)
    f.text(540,126,"Throughput at SafeAge-Full’s observed risk (agents/min)",14,bold=True)
    scale = 5*math.ceil(max(float(r["baseline_frontier"]) for r in cells)/5)
    sx,tx = lambda n: 270+10*n, lambda n: 544+365*n/scale
    for pos, ticks in ((sx,range(0,21,5)),(tx,range(0,scale+1,5))):
        for value in ticks:
            f.line(pos(value),141,pos(value),550)
            f.text(pos(value),578,value,13,anchor="middle")
    for i,r in enumerate(cells):
        scene,regime=r["scene"],r["regime"]
        y=155+34*i
        if i and i%4==0:
            f.line(24,y-17,919,y-17,width=1.5)
        f.text(24,y+5,scene+" / "+regime.replace("-multipath",""),14)
        for j,sub in enumerate(subsets):
            group=[x for x in sub if x["scene"]==scene and x["regime"]==regime]
            n=sum(int(x["safe_completed"]) for x in group)
            throughput=sum(float(x["throughput_agents_min"]) for x in group)/len(group)
            marker(f,sx(n),y+9*(j-1),j)
            marker(f,tx(throughput),y+7*(j-1),j)
        marker(f,tx(float(r["baseline_frontier"])),y+14,3)
    f.save(out/"final-routes.svg")


def final_effects(out):
    trials = [r for r in rows("results/final/runs.csv") if r["policy"]=="B-Full" and r["scene"]=="crossing"]
    control = [r for r in rows("results/final/direct.csv") if r["policy"]=="B-NoReservation" and r["scene"]=="crossing"]
    paired = {(r["comparator"],r["metric"]):r for r in rows("results/final/paired.csv")}
    f = Figure(960,536,"Compound reservations account for the crossing gain",
               "Direct crossing ablation above. Pooled service contrasts use separate axes below.")
    for i,(data,label) in enumerate(((trials,"Compound reservation"),(control,"Reservation disabled"))):
        y=104+37*i
        n=sum(int(r["safe_completed"]) for r in data)
        stalls=sum(int(r["deadlock"]) for r in data)
        f.text(26,y+15,label,15,bold=True)
        f.box(227,y,450,20,PALE)
        f.box(227,y,450*n/len(data),20,BLUE if i==0 else MUTED)
        f.text(691,y+15,f"{n}/{len(data)} safe fleets · {stalls} terminal stalls",14)
    f.line(24,185,936,185)
    f.text(24,215,"SafeAge-Full minus named service arm",16,bold=True)
    f.text(24,239,"240 fleets per arm · 20 paired seed bundles · 95% paired bootstrap intervals",14)
    methods=(("B-NoConf","No forecast"),("B-NoSched","Direct FIFO grants"),("R1-F1-Critical","No copies"),
             ("B-BlindCopy","Blind repair"),("Dev-SceneSwitch","Locked scene switch"))
    for j,(metric,title,factor) in enumerate((("safe_completed","Safe fleets (pp)",100),
                                               ("throughput_agents_min","Throughput (agents/min)",1))):
        panel=[paired[key,metric] for key,_ in methods]
        highest=max(abs(float(r[k]))*factor for r in panel for k in ("ci_low","ci_high"))
        step=1 if factor==100 else .1
        bound=step*math.ceil(highest/step)
        x=201+369*j
        at=lambda xval: x+114*(1+xval/bound)
        f.text(x,271,title,15,bold=True)
        for v in (-bound,0,bound):
            f.line(at(v),284,at(v),479,MUTED if v==0 else GRID)
            f.text(at(v),506,f"{v:g}",12,anchor="middle")
        for i,r in enumerate(panel):
            y=301+i*39
            if not j:
                f.text(24,y+5,methods[i][1],14)
            lo,mid,hi = (float(r[k])*factor for k in ("ci_low","delta","ci_high"))
            f.line(at(lo),y,at(hi),y,INK,1.5)
            for value in (lo,hi):
                f.line(at(value),y-4,at(value),y+4,INK,1.1)
            marker(f,at(mid),y,1 if i==4 else 0)
            digits=1 if factor==100 else 2
            def show(v):
                return f"{(0. if round(v,digits)==0 else v):+.{digits}f}"
            f.text(x+238,y+4,f"{show(mid)} [{show(lo)}, {show(hi)}]",12)
    f.save(out/"final-effects.svg")


def cutoff_plot(out):
    runs=rows("results/champion/late_replay.csv")
    late=[(r,i) for r in runs for i in range(4) if float(r[f"arrival_{i}_s"])>24]
    f=Figure(960,337,"Three missed fleet deadlines · motion through rest",
             "Loss replay, all radio stops at 24 s. Four late robots across three previously inspected seed bundles.")
    f.text(24,98,"Seed / robot",14,bold=True)
    f.text(155,98,"Gap at cap",14,bold=True)
    f.text(285,98,"Speed at cap",14,bold=True)
    f.text(456,98,"Arrival (circle) and final rest (square)",14,bold=True)
    x=lambda t: 458+(t-24)*560
    for i in range(5):
        v=24+i*.2
        f.line(x(v),114,x(v),268,INK if i==0 else GRID)
        f.text(x(v),293,f"{v:.1f}",12,anchor="middle")
    for j,(r,i) in enumerate(late):
        y=132+36*j
        arrival,rest=(float(r[f"{key}_{i}_s"]) for key in ("arrival","rest"))
        f.text(24,y+5,f"{r['seed']} / {i}",15)
        f.text(155,y+5,f"{float(r[f'cutoff_goal_gap_{i}_m'])*1000:.1f} mm",14)
        f.text(285,y+5,f"{float(r[f'cutoff_speed_{i}_m_s']):.3f} m/s",14)
        f.line(x(24),y,x(rest),y,MUTED,2)
        marker(f,x(arrival),y,0)
        marker(f,x(rest),y,1)
    f.text(710,318,"Time since mission start (s)",14,anchor="middle")
    f.save(out/"cutoff-rest.svg")


def runtime_release(out):
    record=json.loads((ROOT/"results/champion/route-release.json").read_text())
    n=next(iter(record["dense"].values()))["transactions"]
    f=Figure(960,457,"Commissioned route latency on the 64-robot host fixture",
             f"{n} slots per load profile. Preallocated host loop and drive model. Circle = p99, square = maximum.")
    x=lambda ns: 238+97*(math.log10(max(100,ns))-2)
    for ns in (100,1000,10000,100000,1000000,10000000,40000000):
        f.line(x(ns),123,x(ns),377,RUST if ns==40000000 else GRID)
        f.text(x(ns),403,f"{ns/1e6:g}",12,anchor="middle")
    f.text(x(40000000),108,"40 ms slot",13,anchor="middle",bold=True)
    keys=(("wake_ns","Scheduled wake"),("poll_ns","Poll / codec"),("report_ns","Report / actuator"),
          ("decision_ns","Gateway decision"),("commit_ns","Command / commit"),("scheduled_chain_ns","Full callback chain"))
    for i,(stage,label) in enumerate(keys):
        y=142+42*i
        f.text(26,y+5,label,15,bold=i==5)
        for j,(profile,color) in enumerate((("idle",BLUE),("loaded",RUST))):
            data=record["dense"][profile][stage]
            lo,hi=x(data["p99_ns"]),x(data["max_ns"])
            pin=y+(-7 if j==0 else 7)
            f.line(lo,pin,hi,pin,color,2,(4,2) if j else None)
            f.dot(lo,pin,4,color)
            f.box(hi-3,pin-3,6,6,color)
    f.text(26,435,"Upper row: idle · Lower dashed row: loaded",14)
    f.text(640,435,"Latency (ms, logarithmic)",14,anchor="middle")
    f.save(out/"native-latency.svg")


def route_diagram(out):
    f=Figure(960,356,"Compound occupancy and independent braking",
             "Schematic arclength view. A third entrant remains upstream of the occupied downstream exit.")
    for y, text in ((103,"Concurrent owner A"),(176,"Concurrent owner B"),(259,"Waiting entrant")):
        f.text(24,y+5,text,15,bold=True)
        f.line(216,y,917,y,MUTED,2)
    for y in (103,176):
        f.box(352,y-14,418,28,PALE)
        f.line(537,y,609,y,INK,5)
        f.line(609,y,680,y,BLUE,5,(6,4))
        marker(f,537,y,0)
        marker(f,680,y,1)
        f.line(770,y-18,770,y+18,INK)
    f.text(351,84,"Checked approach + throat",13)
    f.text(704,84,"Protected exit",13)
    f.text(533,142,"Retained hold",13)
    f.text(653,142,"Brake suffix",13)
    f.line(527,259,527,240,INK,2)
    f.line(527,240,747,196,INK,2,(5,3))
    f.text(546,284,"Blocked until two fresh downstream confirmations",14)
    f.text(26,326,"A released token leaves the current and reachable parked footprint in the map.",14)
    f.save(out/"route-occupancy.svg")


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--output-dir",type=Path,default=ROOT/"assets")
    out = p.parse_args().output_dir
    out.mkdir(parents=True,exist_ok=True)
    for chart in (outcome_plot,boundary_plot,runtime_plot,theory_plot,final_routes,final_effects,cutoff_plot,runtime_release,route_diagram):
        chart(out)


if __name__ == "__main__":
    main()
