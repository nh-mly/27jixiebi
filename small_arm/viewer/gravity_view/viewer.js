"use strict";
// Local WebGL STL renderer. Geometry and world transforms both come from the
// supplied URDF; no old DH model, remote assets, MuJoCo or node packages.
const el=id=>document.getElementById(id), canvas=el("canvas"), gl=canvas.getContext("webgl");
let metadata, meshes=[], state=null, yaw=1.0, elevation=0.38, distance=1.3;
let target=[.15,0,.3], homeDistance=1.3;
let previewSequence=0;
const mul=(a,b)=>a.map((row,i)=>b[0].map((_,j)=>row.reduce((s,v,k)=>s+v*b[k][j],0)));
const identity=()=>[0,1,2,3].map(i=>[0,1,2,3].map(j=>+(i===j)));
const column=a=>new Float32Array(a[0].flatMap((_,j)=>a.map(row=>row[j])));
const sub=(a,b)=>a.map((x,i)=>x-b[i]), dot=(a,b)=>a.reduce((s,x,i)=>s+x*b[i],0);
const cross=(a,b)=>[a[1]*b[2]-a[2]*b[1],a[2]*b[0]-a[0]*b[2],a[0]*b[1]-a[1]*b[0]];
const unit=a=>{const n=Math.hypot(...a);return a.map(v=>v/n)};
function lookAt(eye,target){const z=unit(sub(eye,target)),x=unit(cross([0,0,1],z)),y=cross(z,x);return [x.concat(-dot(x,eye)),y.concat(-dot(y,eye)),z.concat(-dot(z,eye)),[0,0,0,1]]}
function perspective(aspect){const f=1/Math.tan(Math.PI/8),n=.01,r=20;return [[f/aspect,0,0,0],[0,f,0,0],[0,0,(r+n)/(n-r),2*r*n/(n-r)],[0,0,-1,0]]}
function shader(type,source){const s=gl.createShader(type);gl.shaderSource(s,source);gl.compileShader(s);if(!gl.getShaderParameter(s,gl.COMPILE_STATUS))throw Error(gl.getShaderInfoLog(s));return s}
let program, loc, grid;
function initGL(){
  if(!gl)throw Error("浏览器无法启用 WebGL，请更换支持 WebGL 的浏览器。");
  program=gl.createProgram();
  gl.attachShader(program,shader(gl.VERTEX_SHADER,`attribute vec3 p;attribute vec3 n;uniform mat4 m;uniform mat4 vp;varying vec3 normal;void main(){normal=mat3(m)*n;gl_Position=vp*m*vec4(p,1.0);gl_PointSize=7.0;}`));
  gl.attachShader(program,shader(gl.FRAGMENT_SHADER,`precision mediump float;uniform vec3 color;uniform float lit;varying vec3 normal;void main(){float shade=1.0;if(lit>0.5){shade=0.35+0.65*abs(dot(normalize(normal),normalize(vec3(0.4,-0.7,1.0))));}gl_FragColor=vec4(color*shade,1.0);}`));
  gl.linkProgram(program);if(!gl.getProgramParameter(program,gl.LINK_STATUS))throw Error(gl.getProgramInfoLog(program));
  gl.useProgram(program);loc={p:gl.getAttribLocation(program,"p"),n:gl.getAttribLocation(program,"n"),m:gl.getUniformLocation(program,"m"),vp:gl.getUniformLocation(program,"vp"),color:gl.getUniformLocation(program,"color"),lit:gl.getUniformLocation(program,"lit")};
  gl.enable(gl.DEPTH_TEST);gl.disable(gl.CULL_FACE);
  const lines=[];for(let i=-6;i<=6;i++){const a=i/10;lines.push(-.6,a,-.003,.6,a,-.003,a,-.6,-.003,a,.6,-.003)}
  grid=buffer(lines,new Array(lines.length).fill(0));
}
function buffer(vertices,normals){const p=gl.createBuffer(),n=gl.createBuffer();gl.bindBuffer(gl.ARRAY_BUFFER,p);gl.bufferData(gl.ARRAY_BUFFER,new Float32Array(vertices),gl.STATIC_DRAW);gl.bindBuffer(gl.ARRAY_BUFFER,n);gl.bufferData(gl.ARRAY_BUFFER,new Float32Array(normals),gl.STATIC_DRAW);return {p,n,count:vertices.length/3}}
function draw(mesh,m,color,lit=true,kind=gl.TRIANGLES){gl.bindBuffer(gl.ARRAY_BUFFER,mesh.p);gl.vertexAttribPointer(loc.p,3,gl.FLOAT,false,0,0);gl.enableVertexAttribArray(loc.p);gl.bindBuffer(gl.ARRAY_BUFFER,mesh.n);gl.vertexAttribPointer(loc.n,3,gl.FLOAT,false,0,0);gl.enableVertexAttribArray(loc.n);gl.uniformMatrix4fv(loc.m,false,column(m));gl.uniform3fv(loc.color,color.slice(0,3));gl.uniform1f(loc.lit,+lit);gl.drawArrays(kind,0,mesh.count)}
async function loadSTL(url){const r=await fetch(url);if(!r.ok)throw Error("STL 加载失败");const b=await r.arrayBuffer(),v=new DataView(b);if(b.byteLength<84)throw Error("STL 文件过短");const count=v.getUint32(80,true);if(84+50*count!==b.byteLength)throw Error("预览需要二进制 STL");const points=[],normals=[];for(let i=0;i<count;i++){const offset=84+50*i,normal=[0,1,2].map(j=>v.getFloat32(offset+4*j,true)),tri=[0,1,2].map(k=>[0,1,2].map(j=>v.getFloat32(offset+12+12*k+4*j,true)));const nn=Math.hypot(...normal)>1e-10?normal:cross(sub(tri[1],tri[0]),sub(tri[2],tri[0]));for(const p of tri){points.push(...p);normals.push(...nn)}}return buffer(points,normals)}
let comBuffer=null;
function refresh(newState){
  state=newState;
  const valid=!!state.valid;
  el("overlay").style.display=valid?"none":"grid";
  el("overlay").textContent=state.reason||"等待六轴有效数据";
  metadata.output_joints.forEach(joint=>{
    const value=state[joint.toLowerCase()+"_hold_nm"];
    el("torque-"+joint).textContent=valid&&Number.isFinite(value)?value.toFixed(8):"—";
  });
  el("status").textContent=valid?(metadata.live?"实时六轴数据有效 · 未发送控制":"离线预览 · 未连接电机"):("暂无有效计算："+(state.reason||""));
  el("angles").innerHTML=Array.from({length:6},(_,i)=>`<tr><td>J${i}</td><td>${valid&&state.encoder_rad?state.encoder_rad[i].toFixed(5):"—"}</td><td>${valid?state.q_deg[i].toFixed(2):"—"}</td></tr>`).join("");
  el("warnings").textContent=valid?(state.limit_warnings||[]).join("；"):"";
  el("freshness").textContent=valid&&state.ages_s?`最大反馈年龄 ${(1000*Math.max(...state.ages_s)).toFixed(0)} ms · 六轴时间差 ${(1000*(Math.max(...state.ages_s)-Math.min(...state.ages_s))).toFixed(0)} ms`:"模型角单位为 °；编码器单位为 rad";
  if(valid&&!metadata.live){state.q_deg.forEach((q,i)=>{el("slider"+i).value=q;el("value"+i).textContent=q.toFixed(1)+"°"})}
  if(comBuffer){gl.deleteBuffer(comBuffer.p);gl.deleteBuffer(comBuffer.n);comBuffer=null}
  if(valid&&state.coms){const points=state.coms.flat();comBuffer=buffer(points,new Array(points.length).fill(0))}
}
function render(){
  const ratio=Math.min(devicePixelRatio||1,2),w=Math.round(canvas.clientWidth*ratio),h=Math.round(canvas.clientHeight*ratio);if(canvas.width!==w||canvas.height!==h){canvas.width=w;canvas.height=h}
  gl.viewport(0,0,w,h);gl.clearColor(.975,.983,.993,1);gl.clear(gl.COLOR_BUFFER_BIT|gl.DEPTH_BUFFER_BIT);
  const eye=[target[0]+distance*Math.cos(elevation)*Math.cos(yaw),target[1]+distance*Math.cos(elevation)*Math.sin(yaw),target[2]+distance*Math.sin(elevation)];
  const vp=mul(perspective(w/h),lookAt(eye,target));gl.uniformMatrix4fv(loc.vp,false,column(vp));draw(grid,identity(),[.82,.86,.89],false,gl.LINES);
  if(state&&state.valid&&state.transforms){
    meshes.forEach((mesh,i)=>{if(mesh){const link=metadata.links[i],scale=identity();link.scale.forEach((v,k)=>scale[k][k]=v);draw(mesh,mul(mul(state.transforms[i],link.visual),scale),link.color)}});
    if(comBuffer&&el("com").checked)draw(comBuffer,identity(),[.0,.48,.65],false,gl.POINTS);
    state.pivots.forEach((p,i)=>{const a=p.concat(1),project=vp.map(row=>dot(row,a)),tag=el("tag"+i);tag.style.display=project[3]>0?"block":"none";tag.style.left=(project[0]/project[3]*.5+.5)*canvas.clientWidth+"px";tag.style.top=(-project[1]/project[3]*.5+.5)*canvas.clientHeight+"px"});
  }else{for(let i=0;i<6;i++)el("tag"+i).style.display="none"}
  requestAnimationFrame(render);
}
let dragging=null;
canvas.addEventListener("pointerdown",e=>{dragging=[e.clientX,e.clientY];canvas.setPointerCapture(e.pointerId)});
canvas.addEventListener("pointermove",e=>{if(!dragging)return;yaw-=(e.clientX-dragging[0])*.008;elevation=Math.max(-1.35,Math.min(1.35,elevation+(e.clientY-dragging[1])*.008));dragging=[e.clientX,e.clientY]});
canvas.addEventListener("pointerup",()=>dragging=null);canvas.addEventListener("pointercancel",()=>dragging=null);
canvas.addEventListener("wheel",e=>{e.preventDefault();distance=Math.max(.3,Math.min(4,distance*Math.exp(e.deltaY*.001)))},{passive:false});
el("front").onclick=()=>{yaw=-Math.PI/2;elevation=.05};el("side").onclick=()=>{yaw=0;elevation=.05};el("reset").onclick=()=>{yaw=1;elevation=.38;distance=homeDistance};
async function preview(q){const seq=++previewSequence;try{const r=await fetch("/preview?q="+encodeURIComponent(q.join(",")));if(!r.ok)throw Error("预览请求失败");const s=await r.json();if(seq===previewSequence)refresh(s)}catch(e){el("error").textContent=e.message}}
async function poll(){try{const r=await fetch("/state",{signal:AbortSignal.timeout(1500)});if(!r.ok)throw Error("读取状态失败");refresh(await r.json());el("error").textContent=""}catch(e){refresh({valid:false,reason:"读取进程已停止或连接中断"});el("error").textContent=e.message}setTimeout(poll,200)}
async function main(){initGL();const r=await fetch("/model");if(!r.ok)throw Error("模型信息加载失败");metadata=await r.json();el("mode").textContent=metadata.live?"实时 · 只读":"离线 · 模型预览";el("preview").hidden=metadata.live;el("mass").textContent=`运动连杆合计 ${metadata.moving_mass_kg.toFixed(6)} kg · 底座 +Z 必须竖直朝上`;
  document.title=el("heading").textContent=metadata.robot+" · 姿态与重力核对";
  if(metadata.small_arm){target=[0,-.04,.19];distance=homeDistance=.84}
  el("reference").textContent=metadata.small_arm
    ? "小臂竖直立柱为参考零位。J0～J5 对应原工程 J1～J6。支撑小臂，在失能状态下逐轴核对模型与实物方向。"
    : "大臂竖直，前臂及夹爪水平伸出，近似 Γ 形。逐轴核对暂定零位、方向和姿态。模型包含电机与夹爪质量，J6 夹爪开合不参与采集。";
  el("selection").textContent="仅显示 "+metadata.output_joints.join("、")+" 补偿力矩";
  metadata.output_joints.forEach(joint=>{
    const row=document.createElement("div");row.className="torque-row";
    const label=document.createElement("div");label.className="torque-label";label.textContent=joint+" / URDF joint"+(Number(joint.slice(1))+1);
    const value=document.createElement("div");value.className="torque-value";value.id="torque-"+joint;value.textContent="—";
    row.append(label,value);el("torques").append(row);
  });
  for(let i=0;i<6;i++){const label=document.createElement("span");label.id="tag"+i;label.className="joint";label.textContent="J"+i;label.style.display="none";el("labels").append(label);const row=document.createElement("label");row.innerHTML=`J${i}<input id="slider${i}" type="range" min="-180" max="180" step="0.5" value="0"><span id="value${i}">0°</span>`;el("sliders").append(row);el("slider"+i).oninput=()=>preview(Array.from({length:6},(_,k)=>+el("slider"+k).value*Math.PI/180))}
  el("zero").onclick=()=>preview([0,0,0,0,0,0]);
  meshes=await Promise.all(metadata.links.map(link=>link.mesh?loadSTL(link.mesh):null));requestAnimationFrame(render);poll();
}
main().catch(e=>{el("overlay").textContent=e.message;el("error").textContent=e.stack});
