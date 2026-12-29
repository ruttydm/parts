#![forbid(unsafe_code)]

//! Offline hardware review. Only triangle geometry, semantic face names and review
//! data are embedded. User strings are inert JSON and rendered via DOM text nodes.

use parts_geom::{SceneMesh, SpatialDiffReport};
use rune::rune_json::{Value, json};

#[derive(Debug, Clone)]
pub struct PrCheckDelta {
    pub name: String,
    pub before_pass: bool,
    pub after_pass: bool,
}
#[derive(Debug, Clone)]
pub struct PrParamDelta {
    pub name: String,
    pub before: String,
    pub after: String,
}
#[derive(Debug, Clone)]
pub struct PrPackInput {
    pub title: String,
    pub base_ref: String,
    pub head_ref: String,
    pub base_mesh: SceneMesh,
    pub head_mesh: SceneMesh,
    pub diff: SpatialDiffReport,
    pub mass_before_g: f32,
    pub mass_after_g: f32,
    pub cost_before_eur: f32,
    pub cost_after_eur: f32,
    pub check_deltas: Vec<PrCheckDelta>,
    pub param_deltas: Vec<PrParamDelta>,
    /// Semantic face path and comment text.
    pub existing_pins: Vec<(String, String)>,
}
#[derive(Debug, Clone)]
pub struct PrPackReport {
    pub html_bytes: usize,
    pub base_triangles: usize,
    pub head_triangles: usize,
    pub mass_delta_g: f32,
    pub cost_delta_eur: f32,
    pub iou_percent: f32,
    pub regressions: usize,
    pub fixes: usize,
    pub pin_count: usize,
}

fn mesh_json(mesh: &SceneMesh) -> Value {
    let positions: Vec<_> = mesh.vertices.iter().map(|v| v.pos).collect();
    let faces: Vec<_> = mesh
        .faces
        .iter()
        .map(|f| json!([f.face_id, &f.path, f.color]))
        .collect();
    let ids: Vec<_> = mesh
        .indices
        .as_chunks::<3>()
        .0
        .iter()
        .map(|t| mesh.vertices.get(t[0] as usize).map(|v| v.face_id))
        .collect();
    json!({"vertices":positions,"indices":&mesh.indices,"faces":faces,"face_ids":ids})
}

pub fn generate_spatial_pr_html(input: &PrPackInput) -> (String, PrPackReport) {
    let d = &input.diff;
    let mut report = PrPackReport {
        html_bytes: 0,
        base_triangles: input.base_mesh.indices.len() / 3,
        head_triangles: input.head_mesh.indices.len() / 3,
        mass_delta_g: input.mass_after_g - input.mass_before_g,
        cost_delta_eur: input.cost_after_eur - input.cost_before_eur,
        iou_percent: d.volumetric_iou * 100.,
        regressions: input
            .check_deltas
            .iter()
            .filter(|c| c.before_pass && !c.after_pass)
            .count(),
        fixes: input
            .check_deltas
            .iter()
            .filter(|c| !c.before_pass && c.after_pass)
            .count(),
        pin_count: input.existing_pins.len(),
    };
    let pins: Vec<_> = input
        .existing_pins
        .iter()
        .map(|(f, t)| json!([f, t]))
        .collect();
    let checks: Vec<_> = input
        .check_deltas
        .iter()
        .map(|c| json!([&c.name, c.before_pass, c.after_pass]))
        .collect();
    let params: Vec<_> = input
        .param_deltas
        .iter()
        .map(|p| json!([&p.name, &p.before, &p.after]))
        .collect();
    let bores: Vec<_> = d
        .bore_drifts
        .iter()
        .map(|b| {
            json!([
                &b.face_path,
                b.old_diameter_mm,
                b.new_diameter_mm,
                b.center_shift_mm
            ])
        })
        .collect();
    let data = json!({
        "title":&input.title,"base_ref":&input.base_ref,"head_ref":&input.head_ref,
        "base_mesh":mesh_json(&input.base_mesh),"head_mesh":mesh_json(&input.head_mesh),
        "added":&d.added_faces,"removed":&d.removed_faces,"shifted":&d.shifted_faces,
        "mass":report.mass_delta_g,"cost":report.cost_delta_eur,"iou":report.iou_percent,
        "regressions":report.regressions,"fixes":report.fixes,
        "pins":pins,"params":params,"checks":checks,"bores":bores
    });
    let encoded = data.to_string().replace('<', "\\u003c");
    let html = format!("{PAGE}{encoded}{SCRIPT}");
    report.html_bytes = html.len();
    (html, report)
}

const PAGE: &str = r#"<!doctype html>
<html lang="en"><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1">
<meta http-equiv="Content-Security-Policy" content="default-src 'none'; script-src 'unsafe-inline'; style-src 'unsafe-inline'">
<title>Spatial hardware review</title>
<style>
*{box-sizing:border-box}body{margin:0 auto;padding:clamp(12px,3vw,48px);max-width:1520px;background:#101519;color:#e5ecee;font:15px/1.5 system-ui,sans-serif}
h1,h2,p{margin:0 0 .55rem}h1{font-size:clamp(24px,3vw,38px);letter-spacing:-.04em}h2{font-size:17px}
small,.hint,th{color:#a1b3bb}header small{font-weight:700;letter-spacing:.16em;color:#69d7bd}
code,output,.number{font:14px ui-monospace,monospace}header,section,aside,td,output,li{overflow-wrap:anywhere}
main{display:grid;grid-template-columns:minmax(0,1fr) minmax(270px,28%);gap:16px}
section,aside,#metrics>div{background:#192228;border:1px solid #2d3b43;border-radius:12px;padding:17px;min-width:0}
#metrics{display:grid;grid-template-columns:repeat(auto-fit,minmax(145px,1fr));gap:10px;margin:20px 0}
.number{display:block;font-size:20px;margin-top:5px;font-weight:600}
nav,.row{display:flex;gap:7px;flex-wrap:wrap;align-items:center}
button,select,textarea{font:inherit;background:#243139;color:#eaf1f3;border:1px solid #41545e;border-radius:7px;padding:7px 11px;max-width:100%}
button,select{cursor:pointer}button:hover,select:hover{border-color:#6adbc2}
#add{background:#7de0c2;color:#132b26;font-weight:650}button:disabled{opacity:.5;cursor:default}
textarea{width:100%;margin:12px 0;resize:vertical}output{color:#8debd0;display:block;padding:8px 0}
canvas{display:block;background:radial-gradient(#253741,#121a20);border-radius:8px;margin:14px 0;width:100%;height:clamp(300px,52vh,670px);touch-action:none;cursor:crosshair}
canvas:active{cursor:grabbing}.ok{color:#67e7ae}.bad{color:#ff818a}.shift{color:#ffc270}
table{width:100%;border-collapse:collapse;font-variant-numeric:tabular-nums}th,td{text-align:left;padding:8px;border-bottom:1px solid #35444d}
#tables{display:grid;grid-template-columns:repeat(auto-fit,minmax(min(345px,100%),1fr));gap:16px;margin-top:16px}
ol{padding-left:22px;max-height:230px;overflow:auto}li{margin:9px 0;white-space:pre-wrap}li button{padding:1px 5px}
@media(max-width:820px){main{grid-template-columns:1fr}}
</style></head>
<body><header><small>PARTS / SPATIAL REVIEW</small><h1 id="title"></h1><code id="refs"></code></header>
<div id="metrics"></div>
<main><section><nav aria-label="Viewport">
<select id="revision" aria-label="Revision"><option>Head</option><option>Base</option></select>
<select id="mode" aria-label="Rendering"><option>Shaded</option><option selected>Spatial Diff</option><option>Wireframe</option></select>
<button id="reset">Reset view</button></nav>
<canvas id="model" aria-label="3D assembly review"></canvas>
<div class="row" id="legend"><span class="ok">Green added</span> · <span class="bad">Red removed</span> · <span class="shift">Amber shifted</span></div>
<small>Drag to orbit · Scroll to zoom · Click a face to pin</small></section>
<aside><h2>Review pins</h2><output id="face">Select a named face</output>
<textarea id="comment" rows="3" placeholder="Describe the requested change" aria-label="Review comment"></textarea>
<button id="add" disabled>Add pin</button><ol id="pins"></ol>
<div class="row"><button id="toml">Copy .view.toml pins</button><button id="prompt">Copy parts agent prompt</button></div>
<output id="status" aria-live="polite"></output><textarea hidden readonly id="fallback" aria-label="Select and copy export"></textarea>
<small>Copy pins before closing. Changes stay in this tab.</small></aside></main>
<div id="tables"></div>
<script id="review-data" type="application/json">"#;

const SCRIPT: &str = r#"</script>
<script>
'use strict';
const $=id=>document.getElementById(id);
const data=JSON.parse($('review-data').textContent);
function append(parent,tag,text='',cls=''){
    const el=document.createElement(tag);
    el.textContent=text; el.className=cls; parent.append(el); return el;
}
document.title=$('title').textContent=data.title;
$('refs').textContent=data.base_ref+' → '+data.head_ref;
function metric(name,value){
    const card=append($('metrics'),'div');
    append(card,'small',name); append(card,'b',value,'number');
}
const fmt=(n,unit='',sign=false)=>Number.isFinite(n)?(sign&&n>0?'+':'')+n.toFixed(2)+unit:'Unknown';
metric('Mass Δ',fmt(data.mass,' g',true));
metric('Cost Δ',fmt(data.cost,' EUR',true));
metric('Volume IoU',fmt(data.iou,' %'));
metric('Bore drift',data.bores.length+' changed');
metric('Rule changes',data.regressions+' failed · '+data.fixes+' fixed');
function table(name,headers,rows){
    const box=append($('tables'),'section');append(box,'h2',name);
    if(!rows.length){append(box,'small','No changes reported');return;}
    const t=append(box,'table'),head=append(t,'tr');
    headers.forEach(h=>append(head,'th',h));
    for(const row of rows){
        const tr=append(t,'tr');
        for(const v of row){
            if(typeof v==='boolean')append(tr,'td',v?'Pass':'Fail',v?'ok':'bad');
            else append(tr,'td',v);
        }
    }
}
table('Rule checks',['Rule','Base','Head'],data.checks);
table('Parameter changes',['Parameter','Base','Head'],data.params);
table('Bore drift · mm',['Face','Base Ø','Head Ø','Shift'],data.bores.map(([f,a,b,c])=>[f,fmt(a),fmt(b),fmt(c)]));
const canvas=$('model'),ctx=canvas.getContext('2d'),mode=$('mode'),rev=$('revision');
const added=new Set(data.added),removed=new Set(data.removed),shifted=new Set(data.shifted);
const base=data.base_mesh,head=data.head_mesh;
const lo=[Infinity,Infinity,Infinity],hi=[-Infinity,-Infinity,-Infinity];
for(const m of [base,head]){
    m.names=new Map(m.faces.map(([id,path,col])=>[id,{path,col}]));
    for(const vertex of m.vertices)vertex.forEach((v,i)=>{lo[i]=Math.min(lo[i],v);hi[i]=Math.max(hi[i],v)});
}
const center=lo.map((x,i)=>(x+hi[i])/2),extent=Math.hypot(...lo.map((x,i)=>hi[i]-x))||1;
let yaw,pitch,zoom,selected='',picks=[],drag=null,queued=false;
function reset(){yaw=.56;pitch=.47;zoom=1;draw()}
function redraw(){if(!queued){queued=true;requestAnimationFrame(draw)}}
function draw(){
    queued=false;
    const dpr=Math.min(devicePixelRatio||1,2);
    const w=canvas.width=Math.max(1,Math.round(canvas.clientWidth*dpr));
    const h=canvas.height=Math.max(1,Math.round(canvas.clientHeight*dpr));
    const size=.92*Math.min(w,h)*zoom/extent;
    const cy=Math.cos(yaw),sy=Math.sin(yaw),cp=Math.cos(pitch),sp=Math.sin(pitch);
    function project(v){
        const x=v[0]-center[0],y=v[1]-center[1],z=v[2]-center[2],q=y*cy-x*sy;
        return [w/2+size*(x*cy+y*sy),h/2-size*(z*cp+q*sp),z*sp-q*cp];
    }
    const diff=mode.value==='Spatial Diff',wire=mode.value==='Wireframe';
    $('legend').style.display=diff?'flex':'none';
    const current=rev.value==='Base'?base:head;
    const image=ctx.createImageData(w,h),pixels=image.data;
    const depth=new Float32Array(w*h).fill(-Infinity);
    picks=new Array(w*h);
    // Orthographic software rasterizer. Color and semantic picks use the same depth test.
    function paint(m,ghost){
        const pts=m.vertices.map(project),indices=m.indices;
        for(let i=0;i+2<indices.length;i+=3){
            const face=m.names.get(m.face_ids[i/3]),name=face?.path||'';
            const plus=added.has(name),minus=removed.has(name),move=shifted.has(name);
            if(ghost&&!(m===base?minus||move:plus||move))continue;
            const a=pts[indices[i]],b=pts[indices[i+1]],c=pts[indices[i+2]];
            if(!a||!b||!c)continue;
            const ax=b[0]-a[0],ay=b[1]-a[1],bx=c[0]-a[0],by=c[1]-a[1],det=ax*by-ay*bx;
            if(Math.abs(det)<.001)continue;
            const xmin=Math.max(0,Math.floor(Math.min(a[0],b[0],c[0]))),xmax=Math.min(w-1,Math.ceil(Math.max(a[0],b[0],c[0])));
            const ymin=Math.max(0,Math.floor(Math.min(a[1],b[1],c[1]))),ymax=Math.min(h-1,Math.ceil(Math.max(a[1],b[1],c[1])));
            const az=(b[2]-a[2])*size,bz=(c[2]-a[2])*size,nx=ay*bz-az*by,ny=az*bx-ax*bz;
            const light=.48+.62*Math.abs(.36*nx-.5*ny+.79*det)/Math.hypot(nx,ny,det);
            let col=face?.col||[.6,.72,.8];
            if(diff)col=move?[1,.68,.22]:plus?[.2,.95,.56]:minus?[1,.26,.33]:[.56,.65,.72];
            if(name&&name===selected)col=[.25,.84,1];
            const rgb=col.map(v=>255*v*light);
            const edge=[Math.hypot(bx,by),Math.hypot(ax,ay),Math.hypot(bx-ax,by-ay)].map(v=>v*dpr/Math.abs(det));
            for(let y=ymin;y<=ymax;y++)for(let x=xmin;x<=xmax;x++){
                const dx=x+.5-a[0],dy=y+.5-a[1],u=(dx*by-dy*bx)/det,v=(dy*ax-dx*ay)/det,t=1-u-v;
                if(u<0||v<0||t<0)continue;
                const z=t*a[2]+u*b[2]+v*c[2],k=y*w+x;
                if(z<depth[k])continue;
                depth[k]=z;picks[k]=name;
                const j=4*k;
                pixels[j]=rgb[0];pixels[j+1]=rgb[1];pixels[j+2]=rgb[2];
                pixels[j+3]=wire?(u<edge[0]||v<edge[1]||t<edge[2]?255:28):ghost?185:255;
            }
        }
    }
    if(diff)paint(current===base?head:base,true);
    paint(current,false);
    ctx.putImageData(image,0,0);
    // Anchor each badge to a visible pixel of its face, including concave faces.
    if(!pins.length)return;
    const labels=new Map();
    pins.forEach(([name],i)=>{
        if(!labels.has(name))labels.set(name,{numbers:[],pixels:[]});
        labels.get(name).numbers.push(i+1);
    });
    picks.forEach((name,k)=>labels.get(name)?.pixels.push(k));
    ctx.font='bold '+13*dpr+'px system-ui';ctx.textAlign='center';ctx.textBaseline='middle';
    for(const {numbers,pixels:visible} of labels.values()){
        if(!visible.length)continue;
        const k=visible[visible.length>>1],x=k%w,y=Math.floor(k/w);
        const label=numbers.join(', '),half=ctx.measureText(label).width/2+6*dpr;
        ctx.fillStyle='#ffe2a1';ctx.fillRect(x-half,y-10*dpr,2*half,20*dpr);
        ctx.fillStyle='#192228';ctx.fillText(label,x,y);
    }
}
function selectFace(name){
    selected=name||'';$('face').textContent=selected||'Select a named face';$('add').disabled=!selected;redraw();
}
canvas.onpointerdown=e=>{
    canvas.setPointerCapture(e.pointerId);
    drag={x:e.clientX,y:e.clientY,yaw,pitch,moved:false};
};
canvas.onpointermove=e=>{
    if(!drag)return;
    const dx=e.clientX-drag.x,dy=e.clientY-drag.y;
    if(Math.hypot(dx,dy)>3)drag.moved=true;
    if(drag.moved){yaw=drag.yaw+dx*.012;pitch=Math.max(-1.57,Math.min(1.57,drag.pitch+dy*.012));redraw()}
};
canvas.onpointercancel=()=>{drag=null};
canvas.onpointerup=e=>{
    if(drag&&!drag.moved){
        const rect=canvas.getBoundingClientRect();
        const x=Math.floor((e.clientX-rect.left)*canvas.width/rect.width),y=Math.floor((e.clientY-rect.top)*canvas.height/rect.height);
        selectFace(picks[y*canvas.width+x]);
    }
    drag=null;
};
canvas.onwheel=e=>{e.preventDefault();zoom=Math.max(.15,Math.min(12,zoom*Math.exp(-e.deltaY*.001)));redraw()};
mode.onchange=rev.onchange=()=>selectFace('');
$('reset').onclick=reset;
window.addEventListener('resize',redraw);
const pins=data.pins;
function list(){
    $('pins').replaceChildren();
    pins.forEach(([face,text],i)=>{
        const li=append($('pins'),'li');
        append(li,'button',face).onclick=()=>selectFace(face);
        append(li,'p',text);
        append(li,'button','Remove').onclick=()=>{pins.splice(i,1);list();redraw()};
    });
}
$('add').onclick=()=>{
    const text=$('comment').value.trim();
    if(selected&&text){pins.push([selected,text]);$('comment').value='';list();redraw()}
};
async function copy(text){
    const box=$('fallback');box.hidden=true;
    try{await navigator.clipboard.writeText(text);$('status').textContent='Copied'}
    catch{box.hidden=false;box.value=text;box.select();$('status').textContent='Press Ctrl+C or ⌘C to copy'}
}
const quote=s=>JSON.stringify(s).replace(/\x7f/g,'\\u007f');
$('toml').onclick=()=>copy(pins.map(([f,t],i)=>[
    '[[pins]]','id = "review-'+(i+1)+'"','face = '+quote(f),'author = "reviewer"','text = '+quote(t),'resolved = false'
].join('\n')).join('\n\n'));
$('prompt').onclick=()=>copy(['Review '+data.title+' ('+data.base_ref+' → '+data.head_ref+').',
    'Address these face-specific comments and verify the changes with parts check and parts render.',
    ...pins.map(([f,t])=>'- '+f+' — '+t)].join('\n'));
list();reset();
</script></body></html>"#;
