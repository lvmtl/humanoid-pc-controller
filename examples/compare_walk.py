"""Create a self-contained comparison of two recorded portable walks."""

import argparse
import csv
import hashlib
import json
from pathlib import Path

from audit_endurance import audit


def read_trial(folder):
    summary = json.loads((folder / "summary.json").read_text())
    trace = folder / "trace.csv"
    digest = audit(trace, summary)
    telemetry = folder / "diagnostics.csv"
    if (
        hashlib.sha256(telemetry.read_bytes()).hexdigest()
        != summary["diagnostics"]["sha256"]
    ):
        raise ValueError("Diagnostic digest mismatch")
    samples = []
    with trace.open() as source, telemetry.open() as extra:
        for i, (row, detail) in enumerate(
            zip(csv.DictReader(source), csv.DictReader(extra), strict=True)
        ):
            if row["time_s"] != detail["time_s"]:
                raise ValueError("Unaligned measurements")
            if i % 10 == 0 or i == summary["samples"] - 1:
                samples.append(
                    [
                        round(float(row[name]), 5)
                        for name in ("time_s", "tilt_deg", "left_N", "right_N")
                    ]
                    + [round(float(detail["yaw_rad"]), 5)]
                )
    poses = None
    if "poses_sha256" in summary["diagnostics"]:
        content = (folder / "poses.json").read_bytes()
        if (
            hashlib.sha256(content).hexdigest()
            != summary["diagnostics"]["poses_sha256"]
        ):
            raise ValueError("Pose digest mismatch")
        poses = json.loads(content)
        parents = poses["parents"]
        frames = poses["frames"]
        if len(frames) != (summary["samples"] + 9) // 10 or any(
            time != samples[i][0] or len(points) != len(parents)
            for i, (time, points) in enumerate(frames)
        ):
            raise ValueError("Unaligned poses")
    return {
        "poses": poses,
        "samples": samples,
        "steps": [round(step[0], 3) for step in summary["steps"]],
        "failure": summary["first_failure_s"],
        "kp": summary["kp"],
        "kd": summary["kd"],
        "peak": round(summary["peak_tilt_deg"], 3),
        "requested": summary["requested_steps"],
        "digest": digest,
        "source": summary["source_sha256"],
        "backend": summary["backend"],
    }


PAGE = """<!doctype html>
<html lang="en"><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1">
<title>Walking comparison</title>
<style>
body{font:16px system-ui;color:#142c36;background:#eef3f4;max-width:1100px;margin:auto;padding:1.2rem}
canvas{width:100%;background:white;border-radius:10px}input{width:100%}
b{color:#ae451e}strong{color:#006c73}button{padding:.5rem 1rem}
</style>
<h1>Walking comparison</h1><p id="summary"></p>
<button id="play">Play</button> <output id="time"></output>
<input type="range" id="cursor" aria-label="Simulation time" min="0" step=".02" value="0">
<section id="view" hidden>
<label>View angle <input id="angle" type="range" min="-180" max="180" value="40"></label>
<canvas id="scene" width="1100" height="400"></canvas>
</section>
<canvas id="plot" width="1100" height="660"></canvas>
<p>Planned lifts are gray. Colored ticks mark measured steps. The red line marks the first failed check. Traces end at the last measurement.</p>
<script>
const trials=DATA, colors=['#ae451e','#006c73'], cursor=document.querySelector('#cursor'),
ctx=document.querySelector('#plot').getContext('2d'), end=Math.max(...trials.map(t=>t.samples.at(-1)[0]));
cursor.max=end;
document.querySelector('#summary').innerHTML=trials.map((t,i)=>{const tag=i?'strong':'b';return '<'+tag+'>'+(i?'Candidate':'Baseline')+' · KP '+t.kp+' · KD '+t.kd+' · '+t.steps.length+'/'+t.requested+' steps · peak '+t.peak+'°</'+tag+'>'}).join(' &nbsp; / &nbsp; ');
const x=t=>95+t/end*980;
function line(a,b,c,d,color){ctx.strokeStyle=color;ctx.beginPath();ctx.moveTo(a,b);ctx.lineTo(c,d);ctx.stroke()}
const view=document.querySelector('#view'), angle=document.querySelector('#angle');
view.hidden=!trials.every(t=>t.poses);
function scene(now){
if(view.hidden)return;
const c=document.querySelector('#scene').getContext('2d'), a=angle.value*Math.PI/180;
c.clearRect(0,0,1100,400);
trials.forEach((t,i)=>{
const center=275+550*i, frames=t.poses.frames;
c.fillStyle=colors[i];c.font='17px system-ui';
c.fillText(i?'Candidate':'Baseline',center-240,30);
if(now>t.samples.at(-1)[0]){c.fillText('Recording ended',center-60,200);return}
const points=frames[Math.min(frames.length-1,Math.max(0,Math.round((now-.002)*50)))][1];
const [ox,oy]=points[1], scale=290/frames[0][1][1][2];
function project([x,y,z]){
const u=x-ox,v=y-oy, depth=u*Math.sin(a)+v*Math.cos(a);
return [center+scale*(u*Math.cos(a)-v*Math.sin(a)),350-scale*(z-.32*depth),depth];
}
const joints=points.map(project);
const edges=t.poses.parents.map((parent,j)=>[j,parent]).filter(e=>e[1]>0);
edges.sort((a,b)=>joints[a[0]][2]-joints[b[0]][2]);
for(const [j,parent] of edges){
const [x,y]=joints[j], [u,v]=joints[parent];
c.strokeStyle=colors[i];c.lineWidth=8;c.lineCap='round';
c.beginPath();c.moveTo(u,v);c.lineTo(x,y);c.stroke();
c.fillStyle='#142c36';c.beginPath();c.arc(x,y,5,0,Math.PI*2);c.fill();
}
});
}
angle.oninput=draw;
function draw(){
ctx.clearRect(0,0,1100,660);ctx.fillStyle='#142c36';ctx.font='15px system-ui';
const now=+cursor.value;scene(now);
document.querySelector('#time').textContent=now.toFixed(2)+' s';
for(let i=0;i<trials[0].requested;i++) line(x(4.1+i*4.5),25,x(4.1+i*4.5),49,'#bac3c7');
trials.forEach((t,i)=>t.steps.forEach(s=>line(x(s),55+i*16,x(s),68+i*16,colors[i])));
ctx.fillText('Planned',10,40);ctx.fillText('Measured',10,72);
['Tilt °','Left N','Right N','Yaw rad'].forEach((label,k)=>{
const top=105+k*135, values=trials.flatMap(t=>t.samples.map(p=>p[k+1]));
const lo=Math.min(0,...values),hi=Math.max(.001,...values),y=v=>top+105-(v-lo)/(hi-lo)*105;
ctx.fillStyle='#142c36';ctx.fillText(label,10,top+42);ctx.fillText(hi.toFixed(2),10,top+10);ctx.fillText(lo.toFixed(2),10,top+105);
line(95,y(0),1075,y(0),'#d4dbdd');
trials.forEach((t,i)=>{
ctx.strokeStyle=colors[i];ctx.beginPath();
t.samples.forEach((p,j)=>{if(j)ctx.lineTo(x(p[0]),y(p[k+1]));else ctx.moveTo(x(p[0]),y(p[k+1]))});ctx.stroke();
const point=t.samples[Math.min(t.samples.length-1,Math.round(now*50))];
if(point&&now<=t.samples.at(-1)[0]){ctx.fillStyle=colors[i];ctx.fillText(point[k+1].toFixed(3),10,top+63+i*17)}
});
});
trials.forEach(t=>{if(t.failure!==null)line(x(t.failure),20,x(t.failure),640,'#ce223e')});
line(x(now),20,x(now),640,'#182433');
}
cursor.oninput=draw;draw();
let timer;const button=document.querySelector('#play');
button.onclick=()=>{if(timer){clearInterval(timer);timer=null;button.textContent='Play';return}
if(+cursor.value>=end)cursor.value=0;button.textContent='Pause';
timer=setInterval(()=>{cursor.value=+cursor.value+.2;draw();if(+cursor.value>=end)button.click()},50)};
</script></html>"""


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("baseline", type=Path)
    parser.add_argument("candidate", type=Path)
    parser.add_argument("--out", type=Path, required=True)
    args = parser.parse_args()
    a, b = read_trial(args.baseline), read_trial(args.candidate)
    if any(a[key] != b[key] for key in ("source", "backend", "requested")):
        raise ValueError("Expected matched model, backend and horizon")
    if a["poses"] and b["poses"] and a["poses"]["parents"] != b["poses"]["parents"]:
        raise ValueError("Expected matching body trees")
    with args.out.open("x") as stream:
        stream.write(PAGE.replace("DATA", json.dumps([a, b], allow_nan=False)))


if __name__ == "__main__":
    main()
