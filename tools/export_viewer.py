"""aether viewer: export the arm as an interactive 3D page (three.js) you can orbit, zoom and articulate.

Every mesh comes straight from the CAD (cad/arm.py) and every joint range from aether.yaml, so the page is
regenerated with the design. Output: out/viewer/index.html (self-contained apart from three.js from a CDN).
"""
from __future__ import annotations

import base64
import json
import sys
from collections import defaultdict
from pathlib import Path

import numpy as np
import yaml

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from cad import arm

STYLE = {  # name suffix/prefix -> (colour, metalness, roughness, trim)
    "wheel80": ("#b8bec6", 0.8, 0.35, False), "pinion40": ("#d9b04a", 0.85, 0.3, False),
    "gripper_pinion": ("#d9b04a", 0.85, 0.3, False), "servo": ("#1d2026", 0.2, 0.6, False),
    "bearing": ("#9aa0a8", 0.9, 0.3, False), "guard": ("#b8862f", 0.75, 0.35, True),
    "gauge": ("#d4af37", 0.85, 0.3, True), "medallion": ("#d4af37", 0.85, 0.3, True), "cover": ("#c9a23a", 0.7, 0.4, True),
    "base_deck": ("#8a5a32", 0.4, 0.55, False), "gripper": ("#3a3d44", 0.1, 0.7, False),
    "pod_lid": ("#2b2e34", 0.15, 0.75, False), "pod_crown": ("#c9a23a", 0.75, 0.35, True),
    "pod_duct": ("#2b2e34", 0.15, 0.75, False), "pod_fan": ("#1d2026", 0.2, 0.6, False), "pi_stack": ("#2e7d4f", 0.1, 0.6, False),
    "battery": ("#3a6ea5", 0.2, 0.5, False), "buck": ("#3a3a3a", 0.3, 0.6, False),
    "inlet": ("#c0c4ca", 0.9, 0.3, False), "estop": ("#c0392b", 0.1, 0.5, False), "ina219": ("#2b5fa8", 0.1, 0.6, False),
}
STRUCTURE = ("#2b2e34", 0.15, 0.75, False)
CHAIN = ["base", "pan", "upper", "fore", "wrist", "hand", "rack", "rack_b"]


def style(name: str):
    for key in sorted(STYLE, key=len, reverse=True):
        if name.endswith(key) or name.startswith(key):
            return STYLE[key]
    return STRUCTURE


def tris(part, tol=0.35):
    for t in (tol, tol * 0.6, tol * 1.6, tol * 0.3):        # the kernel sometimes leaves a face without triangles: retry
        try:
            verts, faces = part.tessellate(t, 0.35)
            break
        except AttributeError:
            continue
    return np.array([[v.X, v.Y, v.Z] for v in verts], np.float32), np.array(faces, np.uint32)


def b64(a: np.ndarray) -> str:
    return base64.b64encode(np.ascontiguousarray(a).tobytes()).decode()


def export() -> Path:
    asm = arm.assembly()
    kin = arm.kinematics()
    cfg = yaml.safe_load((ROOT / "aether.yaml").read_text())
    limits = {j["name"]: (j["min"], j["max"], j["ratio"]) for j in cfg["joints"]}
    link_of = {p: link for link, parts in arm.LINKS.items() for p in parts}

    groups: dict[tuple, list] = defaultdict(list)
    for name, part in asm.items():
        if name in arm.PINIONS:
            continue
        groups[(link_of[name], *style(name))].append(part)
    meshes = []
    for (link, color, metal, rough, trim), parts in groups.items():
        vs, fs, off = [], [], 0
        for part in parts:
            v, f = tris(part)
            vs.append(v)
            fs.append(f + off)
            off += len(v)
        meshes.append({"link": link, "color": color, "metal": metal, "rough": rough, "trim": trim,
                       "pos": b64(np.concatenate(vs)), "idx": b64(np.concatenate(fs))})
    for name, (link, joint, pivot, axis) in kin["pinions"].items():
        v, f = tris(asm[name])
        color, metal, rough, _ = style(name)
        meshes.append({"link": link, "color": color, "metal": metal, "rough": rough, "trim": False,
                       "pinion": {"joint": joint, "pivot": pivot, "axis": axis, "ratio": limits[joint][2]},
                       "pos": b64(v), "idx": b64(f)})

    joints = []
    for jname, (link, pivot, axis) in kin["joints"].items():
        lo, hi, _ = limits[jname]
        joints.append({"name": jname, "link": link, "pivot": pivot, "axis": axis, "min": lo, "max": hi})
    gdir = kin["gripper"][1]
    data = {"sim": sim_data(cfg, limits),
            "chain": CHAIN, "joints": joints, "meshes": meshes, "tip": kin["tip"], "cord": kin["cord"],
            "gripper": {"link": "rack", "dir": gdir, "zero": kin["gripper"][2], "min": 0, "max": 100},
            "platter_top": kin["platter_top"], "reach": cfg["arm"]["upper_arm"] + cfg["arm"]["forearm"]}
    html = TEMPLATE.replace("__DATA__", json.dumps(data, separators=(",", ":")))
    out = ROOT / "out" / "viewer" / "index.html"
    out.parent.mkdir(parents=True, exist_ok=True)
    out.write_text(html)
    # rung 4: the MuJoCo WebAssembly engine is published beside the page (the artifact sandbox blocks fetching it
    # from a CDN). Pinned @mujoco/mujoco 3.9.0, vendored from npm into tools/vendor/mujoco.
    import shutil
    mj = out.parent / "mj"
    mj.mkdir(exist_ok=True)
    for f in ("mujoco.js", "mujoco.wasm"):
        shutil.copy(ROOT / "tools" / "vendor" / "mujoco" / f, mj / f)
    tri_count = sum(len(base64.b64decode(m["idx"])) // 12 for m in meshes)
    print(f"viewer: {out} ({out.stat().st_size / 1e6:.1f} MB, {len(meshes)} meshes, {tri_count:,} triangles)")
    return out


def sim_data(cfg: dict, limits: dict) -> dict:
    """Rung 4: everything the in-browser MuJoCo needs. The same model XML, meshes and pick-and-place script as
    tools/sim_report.py, so the viewer and the gated tests run identical physics."""
    import gzip
    import sys

    sys.path.insert(0, str(ROOT / "tools"))
    import sim_report as S

    sim_dir = ROOT / "out" / "sim"
    box_at, seq, _ = S.pick_scenario()
    blob, index = bytearray(), []        # one gzip bundle: the browser unpacks it in one pass, not 200
    for p in sorted((sim_dir / "meshes").glob("*.stl")):
        b = p.read_bytes()
        index.append([p.name, len(blob), len(b)])
        blob += b
    meshes = {"index": index, "gz": base64.b64encode(gzip.compress(bytes(blob), 9)).decode()}
    ph, el = cfg["physics"], cfg["electrical"]
    eff = ph["gear_efficiency"]
    joints = list(S.JOINTS)
    ratio = {j: limits[j][2] for j in joints}
    to_kgcm = 100 / 9.80665
    rated = {j: ph["servo_rated_nm"] * to_kgcm * ratio[j] * (eff if ratio[j] > 1 else 1) for j in joints}
    stall = {j: ph["servo_stall_nm"] * to_kgcm * ratio[j] * (eff if ratio[j] > 1 else 1) for j in joints}
    return {"xml": {"base": S.xml_variant(), "payload": S.xml_variant(payload_on_tip=True), "box": S.xml_variant(box_at=box_at)},
            "meshes": meshes, "pick": [{"pose": p, "grip": g, "hold": h} for p, g, h in seq], "vmax": S.VMAX,
            "joints": joints, "ratio": ratio, "eff": eff, "rated": rated, "stall": stall, "margin": cfg["arm"]["torque_margin"],
            "kt": el["servo"]["kt_kgcm_per_amp"], "no_load": el["servo"]["no_load_amps"], "stall_a": el["servo"]["stall_amps"],
            "chains": el["chains"], "grip_r": cfg["gripper"]["pinion_module"] * cfg["gripper"]["pinion_teeth"] / 2000, "ina_max": el["current_sensor"]["max_amps"], "fuse": el["fuse_amps"]}


TEMPLATE = r"""<!DOCTYPE html>
<html lang="en"><head><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1">
<title>Aether Arm interactive model</title>
<meta name="claude:search" content="Interactive 3D model of a 3D-printed desktop robot arm, generated from its CAD. Orbit, pan and zoom the model, drag joint sliders to articulate the base, shoulder, elbow, wrist and gripper, or play a range-of-motion sweep and a pick-and-place demo. A digital twin and robot arm configurator with black and brass parts.">
<style>
:root{--ink:#1d1f23;--muted:#6b6f78;--line:#e3e1dc;--brass:#a8791f;--bg:#f6f4ef;--panel:#fffdf9}
*{box-sizing:border-box}html,body{margin:0;height:100%;font:14px/1.45 system-ui,-apple-system,"Segoe UI",sans-serif;color:var(--ink);background:var(--bg)}
#app{display:grid;grid-template-columns:1fr 320px;height:100vh}
#view{position:relative;min-height:0}#view canvas{display:block;width:100%;height:100%}
#hud{position:absolute;left:14px;bottom:12px;background:rgba(255,253,249,.88);border:1px solid var(--line);border-radius:8px;padding:8px 10px;font-variant-numeric:tabular-nums;font-size:13px}
#hint{position:absolute;left:14px;top:12px;color:var(--muted);font-size:12px}
aside{background:var(--panel);border-left:1px solid var(--line);padding:16px 16px 24px;overflow:auto}
h1{font-size:17px;font-weight:600;margin:0 0 2px}.sub{color:var(--muted);font-size:12px;margin-bottom:14px}
h2{font-size:12px;letter-spacing:.06em;text-transform:uppercase;color:var(--muted);margin:18px 0 8px;font-weight:600}
.j{margin:0 0 10px}.j label{display:flex;justify-content:space-between;font-size:13px}.j label b{font-weight:500}
.j span{font-variant-numeric:tabular-nums;color:var(--brass)}input[type=range]{width:100%;accent-color:var(--brass)}
.btns{display:flex;flex-wrap:wrap;gap:6px}button{font:inherit;font-size:13px;padding:6px 10px;border-radius:7px;border:1px solid var(--line);background:#fff;cursor:pointer}
button:hover{border-color:var(--brass)}button.on{background:var(--ink);color:#fff;border-color:var(--ink)}
.g{margin:5px 0;font-size:12px}.g .row{display:flex;justify-content:space-between;font-variant-numeric:tabular-nums}.g .bar{height:6px;background:#eeeae2;border-radius:3px;position:relative;overflow:hidden}.g .bar i{position:absolute;left:0;top:0;bottom:0;border-radius:3px}.g .bar b{position:absolute;top:-1px;bottom:-1px;width:2px;background:#1d1f23}
.warn{color:#c0392b;font-size:12px;margin-top:6px}.ok{color:#2e7d4f;font-size:12px;margin-top:6px}
.chk{display:flex;gap:8px;align-items:center;font-size:13px;margin:4px 0}.note{color:var(--muted);font-size:12px;margin-top:14px}
@media (max-width:760px){#app{grid-template-columns:1fr;grid-template-rows:58vh auto}aside{border-left:0;border-top:1px solid var(--line)}}
</style></head><body>
<div id="app"><div id="view"><div id="hint">Drag to orbit, right-drag to pan, scroll to zoom</div><div id="hud">Loading model...</div></div>
<aside>
<h1>Aether Arm v0.1</h1><div class="sub">Interactive model generated from the CAD, with live MuJoCo physics. Joint ranges from aether.yaml.</div>
<h2>Joints</h2><div id="joints"></div>
<div class="btns"><button id="home">Home</button><button id="sweep">Sweep range of motion</button><button id="demo">Pick-and-place demo</button></div>
<h2>Physics (MuJoCo, rung 4)</h2>
<div class="btns"><button id="phys">Physics mode</button></div>
<div id="physui" hidden>
<div class="sub" style="margin:8px 0">Sliders now command the servos. Gravity, the spring, servo torque limits, gears and contacts are simulated live with the same model as the gated tests.</div>
<div class="btns"><button id="p_pick">Pick and place 300 g box</button><button id="p_payload">300 g payload at tip</button><button id="p_spring" class="on">Spring</button><button id="p_cut">Power cut</button><button id="p_reset">Reset</button></div>
<div id="gauges" style="margin-top:10px"></div>
</div>
<h2>View</h2><div class="btns"><button data-v="iso">Iso</button><button data-v="front">Front</button><button data-v="side">Side</button><button data-v="top">Top</button></div>
<label class="chk"><input type="checkbox" id="trim" checked>Brass covers, guards and caps</label>
<label class="chk"><input type="checkbox" id="cord" checked>Spring cord</label>
<label class="chk"><input type="checkbox" id="grid" checked>Table grid (10 mm)</label>
<div class="note">Ranges are the planned joint limits. Self-collision is not checked here yet (simulation stage). The bring-up driver limits geared joints to about &plusmn;90&deg; until multi-turn mode is verified.</div>
</aside></div>
<script id="data" type="application/json">__DATA__</script>
<script src="https://cdn.jsdelivr.net/npm/three@0.128.0/build/three.min.js"></script>
<script src="https://cdn.jsdelivr.net/npm/three@0.128.0/examples/js/controls/OrbitControls.js"></script>
<script>
const D=JSON.parse(document.getElementById('data').textContent);
const V=document.getElementById('view'),HUD=document.getElementById('hud');
const renderer=new THREE.WebGLRenderer({antialias:true});renderer.setPixelRatio(Math.min(devicePixelRatio,2));
renderer.outputEncoding=THREE.sRGBEncoding;V.appendChild(renderer.domElement);
const scene=new THREE.Scene();scene.background=new THREE.Color('#f6f4ef');
const camera=new THREE.PerspectiveCamera(35,1,1,5000);camera.up.set(0,0,1);
const controls=new THREE.OrbitControls(camera,renderer.domElement);controls.enableDamping=true;
scene.add(new THREE.HemisphereLight(0xffffff,0x8a8070,0.75));
const sun=new THREE.DirectionalLight(0xffffff,0.85);sun.position.set(400,-500,800);scene.add(sun);
const fill=new THREE.DirectionalLight(0xffffff,0.35);fill.position.set(-500,400,300);scene.add(fill);
const grid=new THREE.GridHelper(800,80,0xc9c3b6,0xe2ddd2);grid.rotation.x=Math.PI/2;scene.add(grid);
const v3=a=>new THREE.Vector3(a[0],a[1],a[2]);
function dec(b,T){const s=atob(b),u=new Uint8Array(s.length);for(let i=0;i<s.length;i++)u[i]=s.charCodeAt(i);return new T(u.buffer)}
// kinematic chain: each link node sits at its joint pivot, children nest
const node={},pivot={base:new THREE.Vector3()},axis={},jmeta={};
node.base=new THREE.Group();scene.add(node.base);
let parent='base';
for(const j of D.joints){pivot[j.link]=v3(j.pivot);axis[j.link]=v3(j.axis).normalize();jmeta[j.name]=j;
  const g=new THREE.Group();g.position.copy(pivot[j.link]).sub(pivot[parent]);node[parent].add(g);node[j.link]=g;parent=j.link}
pivot.rack=pivot.hand.clone();node.rack=new THREE.Group();node.hand.add(node.rack);
pivot.rack_b=pivot.hand.clone();node.rack_b=new THREE.Group();node.hand.add(node.rack_b);
const trimMeshes=[],pinions=[];
for(const m of D.meshes){
  const geo=new THREE.BufferGeometry();geo.setAttribute('position',new THREE.BufferAttribute(dec(m.pos,Float32Array),3));
  geo.setIndex(new THREE.BufferAttribute(dec(m.idx,Uint32Array),1));
  const mat=new THREE.MeshStandardMaterial({color:new THREE.Color(m.color).convertSRGBToLinear(),metalness:m.metal,roughness:m.rough,flatShading:true});
  const mesh=new THREE.Mesh(geo,mat);
  if(m.pinion){const pg=new THREE.Group(),pv=v3(m.pinion.pivot);pg.position.copy(pv).sub(pivot[m.link]);mesh.position.copy(pv).negate();
    pg.add(mesh);node[m.link].add(pg);pinions.push({g:pg,joint:m.pinion.joint,axis:v3(m.pinion.axis).normalize(),ratio:m.pinion.ratio})}
  else{mesh.position.copy(pivot[m.link]).negate();node[m.link].add(mesh)}
  if(m.trim)trimMeshes.push(mesh)}
// spring cord and tip marker
const mk=(link,p)=>{const o=new THREE.Object3D();o.position.copy(v3(p)).sub(pivot[link]);node[link].add(o);return o};
const guide=mk('pan',D.cord.guide),eye=mk('upper',D.cord.eyelet),tip=mk('hand',D.tip),wristPt=mk('hand',D.joints[4].pivot);
const cordGeo=new THREE.BufferGeometry().setFromPoints([new THREE.Vector3(),new THREE.Vector3()]);
const cord=new THREE.Line(cordGeo,new THREE.LineBasicMaterial({color:0xc0392b}));scene.add(cord);
const tipDot=new THREE.Mesh(new THREE.SphereGeometry(3,16,12),new THREE.MeshBasicMaterial({color:0xc0392b}));scene.add(tipDot);
// state and UI
const state={},sliders={};
const all=[...D.joints.map(j=>({name:j.name,min:j.min,max:j.max,unit:'°'})),{name:'gripper',min:0,max:100,unit:' mm'}];
const label=n=>n.replace('_',' ').replace(/^./,c=>c.toUpperCase());
const J=document.getElementById('joints');
for(const j of all){state[j.name]=j.name==='gripper'?50:0;
  const d=document.createElement('div');d.className='j';
  d.innerHTML=`<label><b>${label(j.name)}</b><span id="v_${j.name}"></span></label><input type="range" min="${j.min}" max="${j.max}" step="0.5" value="${state[j.name]}">`;
  const r=d.querySelector('input');r.addEventListener('input',()=>{if(window.PHYS&&PHYS.on){PHYS.command(j.name,+r.value);return}stop();state[j.name]=+r.value;apply()});sliders[j.name]=r;J.appendChild(d)}
function apply(){
  for(const j of D.joints){node[j.link].quaternion.setFromAxisAngle(axis[j.link],state[j.name]*Math.PI/180)}
  node.rack.position.copy(v3(D.gripper.dir)).multiplyScalar((state.gripper-D.gripper.zero)/2);
  node.rack_b.position.copy(v3(D.gripper.dir)).multiplyScalar((D.gripper.zero-state.gripper)/2);
  for(const p of pinions)p.g.quaternion.setFromAxisAngle(p.axis,-p.ratio*state[p.joint]*Math.PI/180);
  const ph=window.PHYS&&PHYS.on;
  for(const j of all){if(!ph)sliders[j.name].value=state[j.name];document.getElementById('v_'+j.name).textContent=(ph?`cmd ${(+sliders[j.name].value).toFixed(0)}, actual `:'')+state[j.name].toFixed(1)+j.unit}
  scene.updateMatrixWorld(true);
  const a=guide.getWorldPosition(new THREE.Vector3()),b=eye.getWorldPosition(new THREE.Vector3());
  cordGeo.setFromPoints([a,b]);const t=tip.getWorldPosition(new THREE.Vector3());tipDot.position.copy(t);
  const r=Math.hypot(t.x,t.y),w=wristPt.getWorldPosition(new THREE.Vector3());
  const hit=!ph&&[t,w].some(p=>p.z<20||(Math.abs(p.x)<85&&Math.abs(p.y)<85&&p.z<100));   // physics mode reports real contacts instead
  tipDot.material.color.set(hit?0xe74c3c:0x2e86de);
  HUD.innerHTML=`Gripper tip: ${r.toFixed(0)} mm from the base axis, ${t.z.toFixed(0)} mm above the table<br>Spring cord ${a.distanceTo(b).toFixed(1)} mm`+
    (hit?`<br><b style="color:#c0392b">Tip or wrist would hit the table or base</b>`:'')}
// animation: queue of target poses, moved at a steady joint speed
let queue=[],active=null,loop=null;const SPEED=70;
function stop(){queue=[];active=null;loop=null;document.querySelectorAll('aside .btns button').forEach(b=>b.classList.remove('on'))}
function go(poses,btn,repeat){stop();queue=poses.map(p=>({...p}));if(btn)btn.classList.add('on');loop=repeat?{poses,btn}:null}
function step(dt){if(!active){if(!queue.length){if(loop){queue=loop.poses.map(p=>({...p}))}else return}active=queue.shift()}
  let done=true;for(const k in active){if(k==='hold')continue;const d=active[k]-state[k],s=SPEED*dt*(k==='gripper'?0.8:1);
    if(Math.abs(d)>s){state[k]+=Math.sign(d)*s;done=false}else state[k]=active[k]}
  if(done){if(active.hold>0){active.hold-=dt;}else{active=null}}apply()}
const HOME={base_pan:0,shoulder:0,elbow:0,wrist_pitch:0,wrist_roll:0,gripper:50};
document.getElementById('home').onclick=()=>go([HOME]);
// sweep each joint through its range from a pose where that sweep stays clear of the table and base (checked in tools/fk)
const SWEEP=[[{},'base_pan'],[{elbow:90,wrist_pitch:-90},'shoulder'],[{},'elbow'],[{},'wrist_pitch'],[{},'wrist_roll'],[{},'gripper']];
const LIM={shoulder:[-85,90]};
document.getElementById('sweep').onclick=e=>{const p=[HOME];for(const [ctx,n] of SWEEP){const j=all.find(a=>a.name===n),[lo,hi]=LIM[n]||[j.min,j.max];
  p.push({...HOME,...ctx});p.push({[n]:lo});p.push({[n]:hi});p.push({[n]:n==='gripper'?50:0});p.push({...HOME})}go(p,e.target)};
document.getElementById('demo').onclick=e=>go([
 {base_pan:-30,shoulder:-24,elbow:8,wrist_pitch:-74,gripper:90,hold:.2},{shoulder:-38,elbow:-6,wrist_pitch:-46,hold:.2},{gripper:40,hold:.4},
 {shoulder:-24,elbow:8,wrist_pitch:-74},{base_pan:35,wrist_roll:90,hold:.2},{shoulder:-38,elbow:-6,wrist_pitch:-46,hold:.2},{gripper:90,hold:.4},
 {shoulder:-24,elbow:8,wrist_pitch:-74,wrist_roll:0},{...HOME,hold:.6}],e.target,true);
// views
const T=new THREE.Vector3(70,-40,170);
function view(n){const d={iso:[620,-760,560],front:[60,-1050,200],side:[1050,-40,200],top:[40,-60,1150]}[n];
  camera.position.set(T.x+d[0],T.y+d[1],T.z+d[2]-170);controls.target.copy(T);controls.update()}
document.querySelectorAll('[data-v]').forEach(b=>b.onclick=()=>view(b.dataset.v));
document.getElementById('trim').onchange=e=>trimMeshes.forEach(m=>m.visible=e.target.checked);
document.getElementById('cord').onchange=e=>{cord.visible=tipDot.visible=e.target.checked};
document.getElementById('grid').onchange=e=>grid.visible=e.target.checked;
function resize(){const w=V.clientWidth,h=V.clientHeight;renderer.setSize(w,h,false);camera.aspect=w/h;camera.updateProjectionMatrix()}
addEventListener('resize',resize);resize();view('iso');apply();
let last=performance.now();(function tick(t){const dt=Math.min(.05,(t-last)/1000);last=t;if(window.PHYS&&PHYS.on)PHYS.tick(dt);else step(dt);controls.update();renderer.render(scene,camera);requestAnimationFrame(tick)})(last);
window.AE={D,state,apply,stop,all,sliders,scene,THREE,HUD,HOME};
</script>
<script type="module">
// ---- Rung 4: MuJoCo in the browser (official @mujoco/mujoco WebAssembly build) ----
const {D,state,apply,stop,all,sliders,scene,THREE,HUD,HOME}=window.AE;const S=D.sim;
const MJ_URL=new URL('./mj/',location.href).href;   // engine files ship with the artifact: the sandbox blocks fetching them from a CDN
const KGCM=100/9.80665;let mj=null,model=null,data=null,variant='base',ids={},q={},orig={},spring=true,cut=false,demo=null,lastUi=0;
const boxMesh=new THREE.Mesh(new THREE.BoxGeometry(60,40,40),new THREE.MeshStandardMaterial({color:0x4d8cc9,roughness:.6}));boxMesh.visible=false;scene.add(boxMesh);
const ball=new THREE.Mesh(new THREE.SphereGeometry(10,20,14),new THREE.MeshStandardMaterial({color:0xc9a23a,metalness:.7,roughness:.35}));ball.visible=false;scene.add(ball);
const target={};for(const j of all)target[j.name]=j.name==='gripper'?50:0;
async function gunzip(b64){const s=atob(b64),u=new Uint8Array(s.length);for(let i=0;i<s.length;i++)u[i]=s.charCodeAt(i);
  return new Uint8Array(await new Response(new Blob([u]).stream().pipeThrough(new DecompressionStream('gzip'))).arrayBuffer())}
async function boot(){HUD.innerHTML='Loading the MuJoCo physics engine (about 9 MB, once)...';
  const mod=await import(MJ_URL+'mujoco.js');mj=await mod.default({locateFile:p=>MJ_URL+p});
  mj.FS.mkdir('/w');mj.FS.mkdir('/w/meshes');const all8=await gunzip(S.meshes.gz);
  for(const [n,o,l] of S.meshes.index)mj.FS.writeFile('/w/meshes/'+n,all8.subarray(o,o+l));
  load('base')}
const OBJ=n=>mj.mjtObj[n].value;
function load(v,keep){const prev=data?Array.from(data.qpos.slice(0,6)):null;if(data){data.delete();model.delete()}
  mj.FS.writeFile('/w/m.xml',S.xml[v]);model=mj.MjModel.from_xml_path('/w/m.xml');data=new mj.MjData(model);variant=v;
  ids={};for(const j of S.joints.concat(['gripper'])){ids[j]={a:mj.mj_name2id(model,OBJ('mjOBJ_ACTUATOR'),'a_'+j),q:model.jnt_qposadr[mj.mj_name2id(model,OBJ('mjOBJ_JOINT'),j)]}}
  orig={gain:Array.from(model.actuator_gainprm),bias:Array.from(model.actuator_biasprm),k:model.tendon_stiffness[0]};
  if(keep&&prev)for(let i=0;i<6;i++)data.qpos[i]=prev[i];
  setSpring(spring);setCut(cut);mj.mj_forward(model,data);
  ball.visible=v==='payload';boxMesh.visible=v==='box';document.getElementById('p_payload').classList.toggle('on',v==='payload')}
function setSpring(on){spring=on;model.tendon_stiffness[0]=on?orig.k:0;document.getElementById('p_spring').classList.toggle('on',on)}
function setCut(on){cut=on;const g=model.actuator_gainprm,b=model.actuator_biasprm;for(let i=0;i<g.length;i++){g[i]=on?0:orig.gain[i];b[i]=on?0:orig.bias[i]}
  document.getElementById('p_cut').classList.toggle('on',on)}
function ctrlFrom(t){for(const j in ids){const v=t[j];data.ctrl[ids[j].a]=j==='gripper'?(v-50)/2000:v*Math.PI/180}}
const ease=s=>10*s**3-15*s**4+6*s**5;
function demoTarget(){ // same min-jerk, speed-limited waypoints as tools/sim_report.py T4
  if(!demo)return null;const t=data.time;let seg=demo.segs[demo.i];
  while(seg&&t>seg.t0+seg.dur+seg.hold){demo.i++;seg=demo.segs[demo.i]}
  if(!seg){demo=null;document.getElementById('p_pick').classList.remove('on');return null}
  const s=ease(Math.min(1,Math.max(0,(t-seg.t0)/seg.dur))),out={};for(const j in seg.a)out[j]=seg.a[j]+(seg.b[j]-seg.a[j])*s;return out}
function startDemo(){load('box');mj.mj_resetData(model,data);data.qpos[ids.gripper.q]=0;setCut(false);
  let cur={};for(const j of S.joints)cur[j]=0;cur.gripper=50;let t0=0;const segs=[];
  for(const w of S.pick){const tgt={};for(const j of S.joints)tgt[j]=w.pose[j]??0;tgt.gripper=w.grip;
    const dur=Math.max(...S.joints.map(j=>Math.abs(tgt[j]-cur[j])/S.vmax[j]),0.55)+0.05;segs.push({a:cur,b:tgt,t0,dur,hold:w.hold});t0+=dur+w.hold;cur=tgt}
  demo={segs,i:0};document.getElementById('p_pick').classList.add('on')}
const PHYS=window.PHYS={on:false,command(n,v){target[n]=v;demo=null;document.getElementById('p_pick').classList.remove('on')},
 tick(dt){if(!data)return;const t0=performance.now();const n=Math.min(40,Math.round(dt/model.opt.timestep));
  for(let i=0;i<n;i++){ctrlFrom(demoTarget()||target);mj.mj_step(model,data)}
  for(const j of S.joints)state[j]=data.qpos[ids[j].q]*180/Math.PI;state.gripper=data.qpos[ids.gripper.q]*2000+50;apply();
  if(variant==='box'){const b=mj.mj_name2id(model,OBJ('mjOBJ_BODY'),'box');boxMesh.position.set(data.xpos[3*b]*1000,data.xpos[3*b+1]*1000,data.xpos[3*b+2]*1000);
    boxMesh.quaternion.set(data.xquat[4*b+1],data.xquat[4*b+2],data.xquat[4*b+3],data.xquat[4*b])}
  if(variant==='payload'){const s=mj.mj_name2id(model,OBJ('mjOBJ_SITE'),'tip');ball.position.set(data.site_xpos[3*s]*1000,data.site_xpos[3*s+1]*1000,data.site_xpos[3*s+2]*1000)}
  if(t0-lastUi>100){lastUi=t0;ui(n*model.opt.timestep/dt)}}};
function bar(label,val,max,rated,unit,lim){const pct=Math.min(100,val/max*100),c=val>=rated?'#c0392b':val>=lim?'#d9a23a':'#4f9d69';
  return `<div class="g"><div class="row"><span>${label}</span><span>${val.toFixed(1)} / ${rated.toFixed(rated<10?1:0)} ${unit}</span></div><div class="bar"><i style="width:${pct}%;background:${c}"></i><b style="left:${rated/max*100}%"></b></div></div>`}
function ui(rt){let h='<div class="sub" style="margin:0 0 4px">Joint torque at the output (bar = stall, mark = rated)</div>';const amps={};
  for(const j of S.joints){const tq=Math.abs(data.actuator_force[ids[j].a])*KGCM;h+=bar(j.replace('_',' '),tq,S.stall[j],S.rated[j],'kg·cm',S.rated[j]*S.margin);
    const servo=tq/(S.ratio[j]*(S.ratio[j]>1?S.eff:1));amps[j]=cut?0:S.no_load+servo/S.kt}
  const gf=Math.abs(data.actuator_force[ids.gripper.a]);h+=bar('gripper force',gf,30,30,'N',25);amps.gripper=cut?0:S.no_load+gf*S.grip_r*KGCM/S.kt;
  const k=model.tendon_stiffness[0],L=data.ten_length[0];h+=`<div class="g"><div class="row"><span>Spring</span><span>${spring?(k*L).toFixed(1)+' N, stretch '+(L*1000).toFixed(0)+' mm':'off'}</span></div></div>`;
  let tot=0;h+='<div class="sub" style="margin:8px 0 4px">Estimated chain current (INA219 range, fuse)</div>';
  for(const [c,js] of Object.entries(S.chains)){const a=js.reduce((s,j)=>s+(amps[j]||0),0);tot+=a;h+=bar('chain '+c,a,S.fuse,S.ina_max,'A',S.ina_max*0.9)}
  h+=`<div class="g"><div class="row"><span>Total servo current</span><span>${tot.toFixed(2)} A of ${S.fuse} A fuse</span></div></div>`;
  const pairs=new Set();const nc=data.ncon;if(nc){const cs=data.contact;for(let i=0;i<nc;i++){const c=cs.get(i);
      const a=mj.mj_id2name(model,OBJ('mjOBJ_BODY'),model.geom_bodyid[c.geom1])||'table',b=mj.mj_id2name(model,OBJ('mjOBJ_BODY'),model.geom_bodyid[c.geom2])||'table';
      if(a.includes('box')&&b==='hand'||b.includes('box')&&a==='hand'||a.includes('box')&&b==='table'||b.includes('box')&&a==='table'||a.includes('box')&&b.startsWith('rack')||b.includes('box')&&a.startsWith('rack'))continue;pairs.add([a,b].sort().join(' ↔ '))}cs.delete&&cs.delete()}
  h+=pairs.size?`<div class="warn">Contact: ${[...pairs].join(', ')}</div>`:'<div class="ok">No unexpected contacts</div>';
  h+=`<div class="note" style="margin-top:8px">Sim time ${data.time.toFixed(1)} s, ${(rt*100).toFixed(0)}% of real time${cut?'. Power cut: servos limp (worst case, the real gearbox resists back-driving)':''}</div>`;
  document.getElementById('gauges').innerHTML=h}
document.getElementById('phys').onclick=async e=>{const on=!PHYS.on;stop();
  if(on&&!mj){e.target.textContent='Loading...';try{await boot()}catch(err){HUD.innerHTML='Could not load MuJoCo: '+err;e.target.textContent='Physics mode';return}}
  if(on){for(const j of all){target[j.name]=state[j.name];sliders[j.name].value=state[j.name]}if(data){for(const j of S.joints)data.qpos[ids[j].q]=state[j]*Math.PI/180;{const g=(state.gripper-50)/2000;data.qpos[ids.gripper.q]=g;data.qpos[model.jnt_qposadr[mj.mj_name2id(model,OBJ('mjOBJ_JOINT'),'gripper_b')]]=g}mj.mj_forward(model,data)}}
  PHYS.on=on;e.target.textContent=on?'Physics mode: on':'Physics mode';e.target.classList.toggle('on',on);document.getElementById('physui').hidden=!on;
  if(!on){boxMesh.visible=ball.visible=false;apply()}};
document.getElementById('p_pick').onclick=()=>startDemo();
document.getElementById('p_payload').onclick=()=>{demo=null;load(variant==='payload'?'base':'payload',true)};
document.getElementById('p_spring').onclick=()=>setSpring(!spring);
document.getElementById('p_cut').onclick=()=>{demo=null;setCut(!cut)};
document.getElementById('p_reset').onclick=()=>{demo=null;load('base');mj.mj_resetData(model,data);for(const j of all){target[j.name]=j.name==='gripper'?50:0;sliders[j.name].value=target[j.name]}setCut(false);setSpring(true)};
</script></body></html>
"""

if __name__ == "__main__":
    export()
