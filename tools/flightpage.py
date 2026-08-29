# Build a one-page visualisation of a flight recording.
#
#   python tools/flightpage.py <recording.csv> [output.html]
#
# Written because the same page kept being rebuilt by hand for each new flight,
# and a page assembled by hand is a page whose axes and captions drift out of
# step with the data - which happened once already, with an axis labelled as
# reading right to left while it read left to right.
#
# Everything on the page comes from the recording. Nothing is typed in.

import csv
import io
import json
import os
import sys


def read(path):
    rows = list(csv.DictReader(open(path, newline="")))
    if not rows:
        raise SystemExit("empty recording: %s" % path)
    return rows


def num(row, key, default=0.0):
    try:
        return float(row[key] or default)
    except (KeyError, TypeError, ValueError):
        return default


def has(rows, key):
    return key in rows[0]


def downsample(rows, every=25):
    """Keep every Nth sample, and every phase and leg transition.

    A boundary lost to downsampling is a boundary that cannot be read off the
    page, and the boundaries are the whole point.
    """
    keep, phase, leg = [], None, None
    for i, r in enumerate(rows):
        p, l = r.get("phase"), r.get("leg")
        if p != phase or l != leg or i % every == 0 or i == len(rows) - 1:
            keep.append(r)
            phase, leg = p, l
    return keep


def series(rows):
    out = []
    for r in rows:
        out.append({
            "t": round(num(r, "t"), 1),
            "alt": round(num(r, "altitude"), 0),
            "agl": round(num(r, "h_agl"), 0),
            "href": round(num(r, "href"), 0),
            "v": round(num(r, "speed"), 1),
            "mach": round(num(r, "mach"), 2),
            "rng": round(num(r, "range_km"), 2),
            "cross": round(num(r, "cross_km"), 2),
            "drag": round(num(r, "drag"), 3),
            "g": round(num(r, "load_g"), 3),
            "q": round(num(r, "dynp"), 0),
            "aoa": round(num(r, "aoa_deg"), 1),
            "bank": round(num(r, "bank_deg"), 1),
            "fpa": round(num(r, "fpa_deg"), 1),
            "sb": round(num(r, "speedbrake"), 2),
            "lat": round(num(r, "lat_deg"), 4),
            "lon": round(num(r, "lon_deg"), 4),
            "ph": r.get("phase", ""),
            "leg": r.get("leg", ""),
            "lim": r.get("limiter", ""),
        })
    return out


def transitions(rows):
    marks, phase = [], None
    for r in rows:
        if r.get("phase") != phase:
            marks.append({
                "ph": r.get("phase", ""),
                "t": round(num(r, "t"), 0),
                "alt": round(num(r, "altitude") / 1000.0, 1),
                "v": round(num(r, "speed"), 0),
                "rng": round(num(r, "range_km"), 1),
                "lat": round(num(r, "lat_deg"), 4),
                "lon": round(num(r, "lon_deg"), 4),
            })
            phase = r.get("phase")
    return marks


def summary(rows):
    """The numbers this project has learned to look at first."""
    out = {}
    approach = [r for r in rows
                if 0.5 < num(r, "range_km") < 40.0 and num(r, "href") > 0.0
                and num(r, "h_agl") > 50.0]
    if approach:
        out["dive"] = min(num(r, "fpa_deg") for r in approach)
        out["below"] = min(num(r, "h_agl") - num(r, "href") for r in approach)
        out["above"] = max(num(r, "h_agl") - num(r, "href") for r in approach)
        out["peak_g"] = max(num(r, "load_g") for r in approach)

    touchdown = [r for r in rows if r.get("leg") == "ROLLOUT"]
    if touchdown:
        t = touchdown[0]
        out["td_speed"] = num(t, "speed")
        out["td_sink"] = abs(num(t, "speed") * __import__("math").sin(
            __import__("math").radians(num(t, "fpa_deg"))))
        if has(rows, "veh_x"):
            out["td_along"] = num(t, "veh_x")
            out["td_cross"] = num(t, "veh_y")

    stopped = [r for r in rows if r.get("leg") == "STOPPED"]
    if stopped and has(rows, "veh_x"):
        out["stop_along"] = num(stopped[0], "veh_x")

    handover = [r for r in rows if r.get("phase") == "TAEM"]
    if handover:
        h = handover[0]
        out["ho_range"] = num(h, "range_km")
        out["ho_height"] = num(h, "h_agl")
        out["ho_ref"] = num(h, "href")
        out["ho_speed"] = num(h, "speed")
    out["peak_g_all"] = max(num(r, "load_g") for r in rows)
    out["peak_q"] = max(num(r, "dynp") for r in rows)
    out["duration"] = num(rows[-1], "t")
    return out


TEMPLATE = r"""<!doctype html>
<html lang="uk"><head><meta charset="utf-8">
<title>__TITLE__</title>
<style>
  :root{--ink:#e8e6e1;--dim:#8a8681;--line:#252b34;--bg:#0e1116;--panel:#141922;--mark:#a06cd5}
  *{box-sizing:border-box}
  body{margin:0;background:var(--bg);color:var(--ink);font:14px/1.55 "Segoe UI",system-ui,sans-serif}
  header{padding:22px 28px 14px;border-bottom:1px solid var(--line)}
  h1{margin:0 0 6px;font-size:20px;font-weight:600}
  .sub{color:var(--dim);font-size:13px}
  .facts{display:flex;gap:24px;flex-wrap:wrap;padding:14px 28px 0;font-size:13px;color:var(--dim)}
  .facts b{color:var(--ink);font-variant-numeric:tabular-nums}
  .facts .bad b{color:#e0523a}
  .grid{display:grid;grid-template-columns:repeat(auto-fit,minmax(470px,1fr));gap:16px;padding:16px 28px 28px}
  .panel{background:var(--panel);border:1px solid var(--line);border-radius:6px;padding:13px 15px 10px}
  .panel h2{margin:0 0 2px;font-size:13px;font-weight:600;letter-spacing:.3px;text-transform:uppercase}
  .panel .note{color:var(--dim);font-size:12px;margin:0 0 9px}
  canvas{width:100%;height:auto;display:block}
  table{border-collapse:collapse;width:100%;font-variant-numeric:tabular-nums;font-size:12.5px}
  th,td{padding:5px 9px;text-align:right;border-bottom:1px solid var(--line)}
  th{color:var(--dim);font-weight:500}
  th:first-child,td:first-child{text-align:left}
  td.n{color:var(--mark)}
  .legend{display:flex;gap:18px;flex-wrap:wrap;color:var(--dim);font-size:12px;margin-top:9px}
  .legend i{display:inline-block;width:14px;height:3px;vertical-align:middle;margin-right:6px}
</style></head><body>
<header><h1>__TITLE__</h1><div class="sub">__SUB__</div></header>
<div class="facts" id="facts"></div>
<div class="grid">
  <div class="panel"><h2>Висота від дальності</h2>
    <p class="note">Час зліва направо. Пунктир - опорна висота, яку тримає керування</p>
    <canvas id="c1" width="900" height="380"></canvas>
    <div class="legend"><span><i style="background:#e8632a"></i>політ</span>
      <span><i style="background:#4aa3d8"></i>опорна</span>
      <span><i style="background:#a06cd5"></i>межі фаз</span></div></div>
  <div class="panel"><h2>Гальмування від швидкості</h2>
    <p class="note">Час зліва направо: вхід ліворуч, посадка праворуч</p>
    <canvas id="c2" width="900" height="380"></canvas></div>
  <div class="panel"><h2>Нахил траєкторії та кут атаки</h2>
    <p class="note">За дальністю. Пікірування крутіше за опорну глісаду видно одразу</p>
    <canvas id="c3" width="900" height="380"></canvas>
    <div class="legend"><span><i style="background:#e8632a"></i>нахил траєкторії</span>
      <span><i style="background:#5fb37a"></i>кут атаки</span></div></div>
  <div class="panel"><h2>Перевантаження і напір</h2>
    <p class="note">За часом. Червона лінія - межа 3 g</p>
    <canvas id="c4" width="900" height="380"></canvas>
    <div class="legend"><span><i style="background:#e8632a"></i>перевантаження</span>
      <span><i style="background:#4aa3d8"></i>напір, кПа</span></div></div>
  <div class="panel"><h2>Наземний слід</h2>
    <p class="note">Меркатор. Крапка - смуга</p>
    <canvas id="c5" width="900" height="380"></canvas></div>
  <div class="panel"><h2>Крен і гальмо</h2>
    <p class="note">За часом</p>
    <canvas id="c6" width="900" height="380"></canvas>
    <div class="legend"><span><i style="background:#e8632a"></i>крен</span>
      <span><i style="background:#e0b341"></i>гальмо, % ходу</span></div></div>
  <div class="panel" style="grid-column:1/-1"><h2>Межі фаз</h2>
    <table id="tbl"><thead><tr><th>фаза</th><th>t, с</th><th>висота, км</th>
      <th>швидкість, м/с</th><th>до смуги, км</th></tr></thead><tbody></tbody></table></div>
</div>
<script>
const P = __PTS__, M = __MARKS__, S = __SUM__;
const COL={'DEORBIT':'#4aa3d8','BURN':'#e8632a','PREENTRY':'#7f8c9b','TEMP CTRL':'#e8632a',
           'EQ GLIDE':'#e0b341','TRANSITION':'#5fb37a','TAEM':'#4aa3d8','APPROACH':'#a06cd5',
           'ROLLOUT':'#e8e6e1','COMPLETE':'#5a5f68','STANDBY':'#b03a3a'};

function draw(id, series, xlab, ylab, opt){
  const cv=document.getElementById(id); if(!cv) return;
  const g=cv.getContext('2d'), w=cv.width, h=cv.height, pad=58;
  let x0=Infinity,x1=-Infinity,y0=Infinity,y1=-Infinity;
  for(const s of series) for(const p of s.d){
    if(!isFinite(p[0])||!isFinite(p[1])) continue;
    if(p[0]<x0)x0=p[0]; if(p[0]>x1)x1=p[0];
    if(p[1]<y0)y0=p[1]; if(p[1]>y1)y1=p[1];
  }
  if(!isFinite(x0)) return;
  if(opt&&opt.y0!==undefined)y0=opt.y0;
  if(y1===y0)y1=y0+1; if(x1===x0)x1=x0+1;
  const fx=opt&&opt.flipX;
  const X=v=>pad+((fx?x1-v:v-x0)/(x1-x0))*(w-pad-16);
  const Y=v=>h-pad-((v-y0)/(y1-y0))*(h-pad-18);
  g.strokeStyle='#252b34'; g.fillStyle='#8a8681';
  g.font='11px ui-monospace,Consolas,monospace'; g.lineWidth=1;
  g.beginPath(); g.moveTo(pad,10); g.lineTo(pad,h-pad); g.lineTo(w-10,h-pad); g.stroke();
  const fmt=(v,r)=>Math.abs(r)<5?v.toFixed(2):(Math.abs(r)<200?v.toFixed(1):v.toFixed(0));
  for(let i=0;i<=5;i++){
    const v=x0+(x1-x0)*i/5, px=X(v);
    g.beginPath(); g.moveTo(px,h-pad); g.lineTo(px,h-pad+4); g.stroke();
    g.textAlign='center'; g.fillText(fmt(v,x1-x0),px,h-pad+16);
    const u=y0+(y1-y0)*i/5, py=Y(u);
    g.beginPath(); g.moveTo(pad,py); g.lineTo(pad-4,py); g.stroke();
    g.textAlign='right'; g.fillText(fmt(u,y1-y0),pad-7,py+4);
  }
  g.textAlign='left'; g.fillText(ylab,pad-46,16);
  g.textAlign='right'; g.fillText(xlab,w-12,h-pad-8);
  if(opt&&opt.hline!==undefined&&opt.hline>=y0&&opt.hline<=y1){
    g.strokeStyle='#e0523a'; g.setLineDash([5,4]);
    g.beginPath(); g.moveTo(pad,Y(opt.hline)); g.lineTo(w-10,Y(opt.hline)); g.stroke();
    g.setLineDash([]);
  }
  for(const s of series){
    g.lineWidth=s.w||1.9; g.lineJoin='round'; g.setLineDash(s.dash||[]);
    if(s.byPhase){
      for(let i=1;i<s.d.length;i++){
        if(!isFinite(s.d[i][1])||!isFinite(s.d[i-1][1]))continue;
        g.strokeStyle=COL[s.ph[i]]||'#888';
        g.beginPath(); g.moveTo(X(s.d[i-1][0]),Y(s.d[i-1][1])); g.lineTo(X(s.d[i][0]),Y(s.d[i][1])); g.stroke();
      }
    } else {
      g.strokeStyle=s.c; g.beginPath(); let started=false;
      for(const p of s.d){
        if(!isFinite(p[1])){started=false;continue;}
        if(!started){g.moveTo(X(p[0]),Y(p[1]));started=true;} else g.lineTo(X(p[0]),Y(p[1]));
      }
      g.stroke();
    }
    g.setLineDash([]);
  }
  if(opt&&opt.marks){
    g.fillStyle='#a06cd5'; g.strokeStyle='#0e1116'; g.lineWidth=1.4;
    for(const m of opt.marks){
      if(m[0]<Math.min(x0,x1)||m[0]>Math.max(x0,x1))continue;
      g.beginPath(); g.arc(X(m[0]),Y(m[1]),3.5,0,7); g.fill(); g.stroke();
    }
  }
}

const ap=P.filter(p=>p.rng>0&&p.rng<60&&p.href>0);
draw('c1',[{d:P.filter(p=>p.rng>0).map(p=>[p.rng,p.alt/1000]),byPhase:true,ph:P.filter(p=>p.rng>0).map(p=>p.ph)},
           {d:ap.map(p=>[p.rng,p.href/1000]),c:'#4aa3d8',dash:[5,4],w:1.5}],
     'до смуги, км','висота, км',{flipX:true,marks:M.map(m=>[m.rng,m.alt])});
draw('c2',[{d:P.map(p=>[p.v,p.drag]),byPhase:true,ph:P.map(p=>p.ph)}],
     'швидкість, м/с','опір, м/с²',{flipX:true,y0:0});
draw('c3',[{d:ap.map(p=>[p.rng,p.fpa]),c:'#e8632a'},{d:ap.map(p=>[p.rng,p.aoa]),c:'#5fb37a'}],
     'до смуги, км','градуси',{flipX:true});
draw('c4',[{d:P.map(p=>[p.t,p.g]),c:'#e8632a'},{d:P.map(p=>[p.t,p.q/1000]),c:'#4aa3d8'}],
     'час, с','g та кПа',{hline:3.0,y0:0});
draw('c5',[{d:P.map(p=>[p.lon,p.lat]),byPhase:true,ph:P.map(p=>p.ph)}],
     'довгота, °','широта, °',{marks:M.map(m=>[m.lon,m.lat])});
draw('c6',[{d:P.map(p=>[p.t,p.bank]),c:'#e8632a'},{d:P.map(p=>[p.t,p.sb*100]),c:'#e0b341'}],
     'час, с','градуси та %',{});

const F=document.getElementById('facts');
function fact(label,value,bad){
  const s=document.createElement('span'); if(bad)s.className='bad';
  s.innerHTML=label+' <b>'+value+'</b>'; F.appendChild(s);
}
if(S.duration!==undefined) fact('тривалість',(S.duration/60).toFixed(1)+' хв');
if(S.ho_range!==undefined) fact('передача керування',S.ho_range.toFixed(1)+' км, '+
  S.ho_height.toFixed(0)+' м проти опорних '+S.ho_ref.toFixed(0));
if(S.dive!==undefined) fact('найкрутіше пікірування',S.dive.toFixed(1)+'°');
if(S.below!==undefined) fact('проскакування під опорну',S.below.toFixed(0)+' м');
if(S.peak_g_all!==undefined) fact('пікове перевантаження',S.peak_g_all.toFixed(2)+' g',S.peak_g_all>3.0);
if(S.peak_q!==undefined) fact('піковий напір',(S.peak_q/1000).toFixed(1)+' кПа');
if(S.td_speed!==undefined) fact('торкання',S.td_speed.toFixed(0)+' м/с, '+S.td_sink.toFixed(2)+' м/с вниз');
if(S.td_along!==undefined) fact('за порогом',S.td_along.toFixed(0)+' м, від осі '+S.td_cross.toFixed(0)+' м');

const tb=document.querySelector('#tbl tbody');
for(const m of M){
  const tr=document.createElement('tr');
  tr.innerHTML='<td class="n">'+m.ph+'</td><td>'+m.t.toFixed(0)+'</td><td>'+m.alt.toFixed(1)+
    '</td><td>'+m.v.toFixed(0)+'</td><td>'+m.rng.toFixed(1)+'</td>';
  tb.appendChild(tr);
}
</script></body></html>"""


def main():
    if len(sys.argv) < 2:
        print("usage: flightpage.py <recording.csv> [output.html]")
        return 2
    path = sys.argv[1]
    out = sys.argv[2] if len(sys.argv) > 2 else os.path.splitext(path)[0] + ".html"

    rows = read(path)
    kept = downsample(rows)
    title = os.path.basename(path)
    sub = ("%d вибірок, %.0f секунд польоту. Усе на сторінці взято з запису, "
           "нічого не вписано вручну." % (len(rows), num(rows[-1], "t")))

    html = (TEMPLATE
            .replace("__TITLE__", title)
            .replace("__SUB__", sub)
            .replace("__PTS__", json.dumps(series(kept), separators=(",", ":")))
            .replace("__MARKS__", json.dumps(transitions(kept), separators=(",", ":")))
            .replace("__SUM__", json.dumps(summary(rows), separators=(",", ":"))))
    io.open(out, "w", encoding="utf-8").write(html)
    print("%s: %d samples, %d kept, %d phase marks" %
          (out, len(rows), len(kept), len(transitions(kept))))
    return 0


if __name__ == "__main__":
    sys.exit(main())
