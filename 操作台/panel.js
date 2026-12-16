"use strict";
const el = id => document.getElementById(id);
const headers = {"X-Panel-Key": document.querySelector('meta[name="panel-key"]').content,
                 "X-Panel-Client": crypto.randomUUID(), "Content-Type":"application/json"};
const axes = ["X","Y","Z"], names = ["前后","左右","升降"];
const portNames = {0:"装载",1:"卸载",4:"吸气",5:"放气"};
const phases = {disabled:"伺服未使能",enabling:"伺服使能中",idle:"空闲",planning:"规划中",moving:"运动中",settling:"等待反馈稳定",stopping:"停止中",fault:"故障"};
let state = {}, selected = 3, first = true, sending = false, lastEvent = -1, alertUntil = 0;
let speed = 50;
const speedButtons = [...document.querySelectorAll("[data-speed]")];
function selectSpeed(value) {
  speed = value;
  for (const b of speedButtons) b.setAttribute("aria-pressed", String(Number(b.dataset.speed) === speed));
  el("speedRatio").textContent = (speed / 50) + "× 基准";
  el("jointSpeed").textContent = "本档峰值约 " + (speed / 50) + "°/s。";
}
for (const b of speedButtons) b.onclick = () => selectSpeed(Number(b.dataset.speed));
selectSpeed(speed);
const strokeScale = el("strokeScale");
function strokeMillimeters(percent) {
  return percent / 5;
}
for (const percent of [0.5, 5, 10, 25, 50, 75, 90, 100]) {
  const preset = button(percent + "%", () => {
    strokeScale.value = percent;
    showStroke();
  });
  preset.dataset.stroke = percent;
  preset.append(part("small", strokeMillimeters(percent) + " mm"));
  el("strokePresets").append(preset);
}
function showStroke() {
  const percent = strokeScale.valueAsNumber;
  const mm = strokeMillimeters(percent);
  el("strokeReadout").value = percent + "% · " + mm + " mm";
  strokeScale.setAttribute("aria-valuetext", percent + "%，每步 " + mm + " 毫米");
  for (const b of el("strokePresets").children) {
    b.setAttribute("aria-pressed", String(percent === Number(b.dataset.stroke)));
  }
}
strokeScale.oninput = showStroke;
showStroke();
const coords = [], angles = [], ports = [], jogButtons = [];
function part(tag,text,cls) {
  const n=document.createElement(tag); if(text!==null)n.textContent=text; if(cls)n.className=cls; return n;
}
function button(text,fn) {
  const b=part("button",text); b.type="button"; b.onclick=fn; return b;
}
function warn(text) {el("notice").textContent=text; el("notice").hidden=false; alertUntil=Date.now()+6000;}
async function request(path,options={}) {
  const r=await fetch(path,{headers,cache:"no-store",signal:AbortSignal.timeout(1600),...options});
  const data=await r.json(); if(!r.ok)throw Error(data.error||"操作失败"); return data;
}
async function act(op, fields={}) {
  const urgent=["stop","clear","disconnect"].includes(op) || (op==="enable" && !fields.on);
  if(sending && !urgent)return;
  if(!urgent)sending=true;
  try {
    await request("/api/action",{method:"POST",body:JSON.stringify({op,command_epoch:state.command_epoch,...fields})});
  } catch(e) {warn(e.message);}
  finally {if(!urgent)sending=false;}
}
function tab(joint) {
  el("tabJoint").setAttribute("aria-selected",String(joint));
  el("tabJog").setAttribute("aria-selected",String(!joint)); el("joint").hidden=!joint; el("jog").hidden=joint;
}
el("tabJog").onclick=()=>tab(false); el("tabJoint").onclick=()=>tab(true);
el("connect").onclick=()=>act(state.connected?"disconnect":"connect");
el("power").onclick=()=>act("enable",{on:!state.sample?.enabled});
el("stop").onclick=()=>act("stop");el("clear").onclick=()=>act("clear");
el("jointRun").onclick=()=>{
  const degrees=el("angle").valueAsNumber;
  if(!Number.isFinite(degrees)||degrees===0){warn("请输入非零相对角度。");el("angle").focus();return;}
  act("joint",{axis:selected,degrees,speed});
};
axes.forEach((a,i)=>{
  const c=part("div",null,"coord"),v=part("strong","—");c.append(part("b",a),v);el("xyz").append(c);coords.push(v);
  const row=part("div",null,"jogrow"),label=part("div",null,"axislabel"),buttons=part("div",null,"jogbuttons");
  label.append(part("i",a),part("span",names[i]));row.append(label,buttons);
  for(const sign of [-1,1]){const b=button((sign<0?"−":"+")+a,()=>act("jog",{axis:a.toLowerCase(),sign,step_mm:strokeMillimeters(strokeScale.valueAsNumber)}));
    b.disabled=true;b.setAttribute("aria-label",a+" 轴"+(sign<0?"负向":"正向")+"点动");buttons.append(b);jogButtons.push(b);}
  el("jogRows").append(row);
});
for(let i=1;i<=6;i++){
  const box=part("div",null,"joint-tile"),v=part("strong","—");box.append(part("span","J"+i),v);el("angleTiles").append(box);angles.push(v);
  const b=button("J"+i,()=>{selected=i;Array.from(el("axisPick").children).forEach((k,j)=>k.setAttribute("aria-pressed",String(j+1===i)));});
  b.setAttribute("aria-pressed",String(i===selected));el("axisPick").append(b);
}
for(let i=0;i<16;i++){
  const b=button("",()=>act("out",{port:i,on:!(state.sample?.outputs & (1<<i))}));b.className="port";b.disabled=true;
  const title=part("strong","DO"+i);title.append(part("i",null));b.append(title,part("small",portNames[i]||"关闭"));
  b.setAttribute("aria-label","DO"+i+" "+(portNames[i]||"数字输出"));b.setAttribute("aria-pressed","false");el("ports").append(b);ports.push(b);
}
const nav=Array.from(document.querySelectorAll("nav a"));
nav.forEach(a=>a.addEventListener("click",()=>nav.forEach(n=>n.classList.toggle("current",a===n))));
function fixed(n,places){return Number.isFinite(n)?(Math.abs(n)<.5*Math.pow(10,-places)?0:n).toFixed(places):"—";}
function render(){
  const s=state.sample,live=state.connected && !state.closing && !!state.fresh && !!s;
  const owner=state.connected && state.owner && !state.closing, control=owner && live;
  const idle=!!(control && s.enabled && s.phase==="idle");
  const mode=state.mode==="hardware"?"实机控制":state.mode==="simulate"?"本地模拟":"服务离线";
  el("mode").textContent=mode;el("mode").classList.toggle("real",state.mode==="hardware");
  el("sideMode").textContent=mode+" · "+(state.connected?"已连接":"未连接");
  const phase=state.closing?"正在断开":!state.connected?"未连接":!s?"等待首帧":!live?"反馈已过期":phases[s.phase]||s.phase;
  el("phase").replaceChildren(part("i",null,"light"+(live?" on":"")),document.createTextNode(" "+phase));
  el("motionStatus").textContent=state.connected&&!state.owner?"旁观模式":phase;
  el("viewState").textContent=live?(mode==="本地模拟"?"模拟反馈":"编码器反馈"):phase;
  el("connect").textContent=state.connected?(state.owner?"断开":"其他页面控制中"):"连接";
  el("connect").disabled=!state.mode||!!state.closing||!!(state.connected&&!state.owner);
  el("power").textContent=s?.enabled?"伺服退使能":"使能伺服";
  el("power").disabled=!owner||(!s?.enabled && (!control||s.phase!=="disabled"));
  el("stop").disabled=!owner;el("clear").disabled=!owner;
  el("jointRun").disabled=!idle;for(const b of jogButtons)b.disabled=!idle;
  axes.forEach((a,i)=>coords[i].textContent=fixed(s?.xyz?.[i],2));
  angles.forEach((a,i)=>a.textContent=Number.isFinite(s?.q?.[i])?fixed(s.q[i],2)+"°":"—");
  el("sampleTime").textContent=live?"最新反馈 · "+state.age_ms+" ms":phase;
  ports.forEach((b,i)=>{
    const known=!!(s?.io_ready && live),on=known && !!(s.outputs & (1<<i));
    b.disabled=!(control && s.io_ready);
    b.setAttribute("aria-pressed",known?String(on):"mixed"); const label=known?(on?"开启":"关闭"):"未知";
    b.lastChild.textContent=(portNames[i]?portNames[i]+" · ":"")+label;
  });
  const events=state.events||[], id=events.at(-1)?.id||0;
  if(id!==lastEvent){const latestError=events.findLast(e=>e.id>lastEvent && e.level==="error");if(latestError)warn(latestError.text);lastEvent=id;const list=el("log");list.replaceChildren();
    if(!events.length)list.append(part("li","暂无操作记录"));
    for(const e of [...events].reverse()){const li=part("li",null,e.level==="error"?"error":"");li.append(part("time",e.time),part("span",e.text));list.append(li);}
  }
  if(Date.now()>alertUntil)el("notice").hidden=true;
  window.RobotView.render(Array.isArray(s?.q)&&s.q.length===6?s.q:null);
}
let polling=false;
async function poll(){
  if(polling)return; polling=true;
  try{
    state=await request("/api/state");
    if(first){first=false;if(!state.connected&&state.mode==="simulate")await act("connect");}
  }catch(e){state={};warn("操作台服务未连接，请检查启动终端。");}
  finally{render();polling=false;}
}
window.addEventListener("pagehide",()=>{
  if(state.owner)fetch("/api/action",{method:"POST",headers,body:JSON.stringify({op:"disconnect"}),keepalive:true}).catch(()=>{});
});

el("viewReset").onclick=()=>window.RobotView.reset();
const reference=el("referenceDialog");
el("viewReference").onclick=()=>reference.showModal();
el("closeReference").onclick=()=>reference.close();
render();poll();setInterval(poll,200);
