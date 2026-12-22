"use strict";
const el = id => document.getElementById(id);
const uid = () => crypto.randomUUID();
const names = ["X","Y","Z","A","B","C"], joints = names.map((_,i)=>"J"+(i+1));
const bits = {0:"装载",1:"卸载",4:"吸气",5:"放气"};
const headers = {"X-Panel-Key": document.querySelector('meta[name="panel-key"]').content,
  "X-Panel-Client": uid(), "Content-Type":"application/json"};
const phases = {disabled:"未使能",enabling:"使能中",idle:"空闲",planning:"规划中",moving:"运动中",fault:"故障"};
const emptyProject = () => ({version:1, name:"未命名工程", points:[], routes:[], steps:[], routines:[]});
let project=emptyProject(), state={}, loadedMode="", timer, first=true, pageId="teach";
let recording=null, sending=0, generation=0, awaitingState=false, lastEvent=0, drawing, editor, manual, shelf;
const sample = () => state.fresh && !state.closing && state.connected ? state.sample : null;
const poseNow = () => sample()?.pose?.slice() || null;
const busy = () => !!state.program?.active;
const pendingAction = ()=>!!sending||awaitingState;
const multiplier = ()=>Number(el("override").value)/100;
const canEdit = ()=>!!shelf?.canWrite()&&!busy()&&!pendingAction()&&!manual?.holding();
const canMove = () => state.owner && sample()?.enabled && sample().phase==="idle" && !busy()&&!pendingAction()&&!manual?.holding();
const valid6 = v=>Array.isArray(v)&&v.length===6&&v.every(Number.isFinite);
const fixed = n => Number.isFinite(n) ? (Math.abs(n)<.0005?0:n).toFixed(3) : "—";
function part(tag, text, cls) {
  const node=document.createElement(tag);
  if(text!=null)node.textContent=text;
  if(cls)node.className=cls;
  return node;
}
function btn(text, fn, cls) {
  const b=part("button",text,cls); b.type="button"; b.onclick=fn; return b;
}
function row(...items) {const n=part("div",null,"row");n.append(...items);return n;}
function input(value,type="text") {
  const n=part("input"); n.type=type; n.value=value;
  if(type==="number")n.step="any"; else n.maxLength=64; return n;
}
function field(label, control) {const n=part("label",label,"field"); n.append(control);return n;}
function select(choices, value) {
  const n=part("select");
  for(const [key,label] of choices) n.add(new Option(label,key));
  n.value=String(value??"");return n;
}
let resolveConfirm=null;
function dialog(title,...content){
  manual?.cancel();
  if(el("dlg").open)closeDialog();
  el("dialogTitle").textContent=title;el("content").replaceChildren(...content);el("dialogActions").replaceChildren();
  document.querySelector("main").inert=document.querySelector(".navband").inert=true;
  el("shade").hidden=false;el("dlg").show();el("dlg").scrollTop=0;
}
function closeDialog(ok=false){
  el("dlg").close();el("shade").hidden=true;
  document.querySelector("main").inert=document.querySelector(".navband").inert=false;
  if(resolveConfirm){resolveConfirm(ok===true);resolveConfirm=null;}
}
function askConfirm(text){
  dialog("确认操作",part("p",text));
  return new Promise(resolve=>{
    resolveConfirm=resolve;
    el("dialogActions").append(btn("取消",closeDialog),btn("确定",()=>closeDialog(true),"primary"));
  });
}
function commitDialog(label,fn){
  const err=part("p","","error");
  el("content").append(err);
  el("dialogActions").append(btn("取消",closeDialog),btn(label,()=>{
    try {
      if(!canEdit())throw Error("正在执行或当前页面只读。");
      fn();closeDialog();
    } catch(e){err.textContent=e.message;}
  },"primary"));
}
el("close").onclick=el("shade").onclick=closeDialog;
window.addEventListener("keydown",e=>{if(e.key==="Escape"&&el("dlg").open)closeDialog();});
function notify(text,error=false){
  if(!error&&shelf?.unsaved())return;
  const n=el("toast");n.textContent=text;n.classList.toggle("error",error);n.hidden=false;
  clearTimeout(timer);timer=setTimeout(()=>n.hidden=true,error?6500:3000);
}
async function request(path,payload,ms=3000) {
  const r=await fetch("/api/"+path,{headers,cache:"no-store",signal:AbortSignal.timeout(ms),
    ...(payload?{method:"POST",body:JSON.stringify(payload)}:{})});
  const data=await r.json();if(!r.ok)throw Error(data.error||"请求失败");return data;
}
async function act(op,params={}){
  const urgent=["stop","disconnect","clear"].includes(op)||(op==="enable"&&!params.on);
  if(urgent)manual?.cancel(false);
  if(!urgent&&pendingAction())return;
  sending++;
  try {
    await request("action",{op,command_epoch:state.command_epoch,...params},8000);
  } catch(e) {
    if(op==="run"&&params.steps===project.steps)editor.locateError(e);
    notify(e.message,true);
  } finally {
    sending--;generation++;awaitingState=true;
  }
}
function payload(steps){
  return {steps,points:project.points,routes:project.routes,routines:project.routines,override:multiplier()};
}
function run(steps,single=false,options={}){
  if(!canEdit()||!state.owner||!sample())return;
  return act("run",{...payload(steps),single,...options});
}
function save(){return shelf.persist();}
function refreshProject(){
  el("projectName").value=project.name;
  editor.reset();library();nextName();
  if(pageId==="drawing")drawing.refresh();
}
function validate(p){
  if(!p||p.version!==1||typeof p.name!=="string"||![p.points,p.routes,p.steps].every(Array.isArray))throw Error("请选择本平台的 JSON 工程。");
  p.routines??=[];
  if(!Array.isArray(p.routines))throw Error("子程序列表无效。");
  const ids=new Set();
  function identify(x){
    if(!x||typeof x.id!=="string"||!x.id||x.id.length>80||ids.has(x.id))throw Error("编号缺失或重复。");
    ids.add(x.id);
  }
  p.points.forEach(x=>{
    identify(x);
    if(!x.name||typeof x.name!=="string"||!valid6(x.pose)||(x.q!=null&&!valid6(x.q)))throw Error("点位数据无效。");
  });
  p.routes.forEach(r=>{
    identify(r);
    const data=r.poses||r.refs;
    if(!r.name||typeof r.name!=="string"||!Array.isArray(data)||!data.length||data.length>20000||
      !(r.speed>0&&Number.isFinite(r.speed))||
      (r.poses?!data.every(valid6):!data.every(k=>p.points.some(x=>x.id===k))))throw Error("路线格式或引用无效。");
  });
  let lines=0;
  function check(block,depth){
    if(depth>24||!Array.isArray(block))throw Error("分支结构无效。");
    for(const r of block){
      if(++lines>2000)throw Error("流程超过 2000 行。");
      identify(r);if(!["MOVEL","MOVEJ","PTP","MOVEC","MOVES","MOVEPATH","DO","WAIT","IF","MOVELREL","MOVEJREL","REPEAT","WAITDI","CALL"].includes(r.type))throw Error("未知指令。");
      if(r.type==="REPEAT")check(r.body,depth+1);
      if(["MOVELREL","MOVEJREL"].includes(r.type)&&!valid6(r.delta))throw Error("相对运动需要六个分量。");
      if(r.type==="IF"){check(r.then,depth+1);check(r.else,depth+1);}
    }
  }
  check(p.steps,0);
  for(const sub of p.routines){identify(sub);if(typeof sub.name!=="string"||!sub.name.trim())throw Error("子程序名称无效。");check(sub.steps,0);}
  return p;
}
function changePage(id){
  if(pageId!==id)manual?.cancel();
  for(const n of document.querySelectorAll(".page"))n.hidden=n.id!==id;
  for(const n of el("nav").children)n.classList.toggle("active",n.dataset.page===id);
  if(pageId==="vision" && id!=="vision")window.stopVision?.();
  pageId=id;
  if(id==="library")library();
  if(id==="teach")manual.update();
  if(id==="flow")editor.render();
  if(id==="drawing")drawing.refresh();
  window.scrollTo(0,0);
}
const pages=[
  ["teach","手动示教","M12 2v4m0 12v4M2 12h4m12 0h4M20 12a8 8 0 1 1-16 0 8 8 0 1 1 16 0M14 12a2 2 0 1 1-4 0 2 2 0 1 1 4 0"],
  ["library","点位与路线","M4 5h12a4 4 0 1 1 0 8H8a3 3 0 1 0 0 6h12M6 5a2 2 0 1 1-4 0 2 2 0 1 1 4 0M22 19a2 2 0 1 1-4 0 2 2 0 1 1 4 0"],
  ["flow","流程编程","M3 3h7v6H3zM14 15h7v6h-7zM6 9v9h8m-3-3 3 3-3 3M14 5h6m-3-3v6"],
  ["drawing","手绘路径","M3 21l5-1L21 7l-4-4L4 16zM14 6l4 4M13 21h8"],
  ["vision","视觉定位","M3 6h4l2-3h6l2 3h4v14H3zM16 13a4 4 0 1 1-8 0 4 4 0 1 1 8 0"],
  ["io","数字 I/O","M5 3v7m0 4v7M12 3v11m0 4v3M19 3v3m0 4v11M3 10h4v4H3zM10 14h4v4h-4zM17 6h4v4h-4z"],
  ["history","运行记录","M3 12a9 9 0 1 0 3-6L3 9m0-5v5h5m4-2v5l4 2"]
];
for(const [id,label,d] of pages){
  const n=btn(label,()=>changePage(id));n.dataset.page=id;
  const svg=document.createElementNS("http://www.w3.org/2000/svg","svg"),path=document.createElementNS(svg.namespaceURI,"path");
  svg.setAttribute("viewBox","0 0 24 24");path.setAttribute("d",d);svg.append(path);n.prepend(svg);el("nav").append(n);
}
function initReadings(node,keys){
  return keys.map((k,i)=>{
    const box=part("div"),v=part("strong","—");
    box.append(part("b",k),v,part("small",keys===joints||i>=3?"°":"mm"));node.append(box);return v;
  });
}
const poseTiles=initReadings(el("pose"),names),jointTiles=initReadings(el("angles"),joints);
function liveRecording(){
  if(!recording||!sample())return;
  const p=poseNow(),prev=recording.at(-1);
  if(prev&&p.every((x,i)=>Math.abs(x-prev[i]) < (i<3 ? .05 : .03)))return;
  if(recording.length<20000)recording.push(p);
  el("recordInfo").textContent=`录制中 · ${recording.length} 个路点 · 采集浏览器收到的位姿`;
  if(recording.length===20000)endRecording();
}
function endRecording(){
  const poses=recording; recording=null;
  el("record").textContent="● 开始录制";el("record").classList.remove("danger");
  if(poses.length>1){
    saveRoute({name:el("recordName").value.trim()||"录制路线",speed:20,poses},false,true);
    el("recordInfo").textContent=(shelf.unsaved()?"仅在内存中记录":"已保存")+` ${poses.length} 个路点，可在「点位与路线」回放。`;
  }else el("recordInfo").textContent="未采集到位姿变化，请在录制时操作机器人。";
}
el("record").onclick=()=>{
  if(recording)return endRecording();
  if(!sample())return notify("请先连接控制器。",true);
  recording=[];liveRecording();el("record").textContent="■ 停止并保存";el("record").classList.add("danger");
};

el("viewReset").onclick=()=>RobotView.reset();
el("reference").onclick=()=>{
  const img=part("img");img.src="/dh-reference.jpg";img.alt="课程机械臂尺寸图";
  dialog("实验二 · 机械臂尺寸",img,part("p","按课程改进 DH 模型计算基座到法兰的位姿。工具尖端偏移未计入。","hint"));
};
el("connect").onclick=()=>act(state.connected?"disconnect":"connect");
el("power").onclick=()=>act("enable",{on:!(sample()?.enabled||sample()?.phase==="enabling")});
el("stop").onclick=()=>act("stop");el("clear").onclick=()=>act("clear");
el("pause").onclick=()=>act(state.program?.paused?"resume":"pause");el("next").onclick=()=>act("step");
el("last").onclick=()=>changePage("history");
el("export").onclick=()=>{
  const a=part("a");a.download=(project.name||"工程")+".json";
  a.href=URL.createObjectURL(new Blob([JSON.stringify(project,null,2)],{type:"application/json"}));
  a.click();setTimeout(()=>URL.revokeObjectURL(a.href),1000);
};
el("import").onclick=()=>el("upload").click();
el("upload").onchange=async e=>{
  try{
    const file=e.target.files[0]; if(!file)return;
    if(!canEdit()||recording)throw Error("请先结束当前程序或录制。");
    const raw=JSON.parse((await file.text()).replace(/^\uFEFF/,""));
    if(!canEdit()||recording)throw Error("控制状态已改变，请重新导入。");
    if(valid6(raw.joint_angles_deg)){
      const q=raw.joint_angles_deg;
      storePoint({name:String(raw.name||"导入点"),q,pose:RobotView.pose(q),source:"课程记录"});
      changePage("library");notify("已按原始记录的关节角计算法兰位姿。");return;
    }
    const incoming=validate(raw);
    shelf.importProject(incoming);notify("已作为独立工程导入");changePage("flow");
  }catch(err){notify("导入失败 · "+err.message,true);}
  finally {e.target.value="";}
};
function unique(list,base,skip){
  let name=base;
  for(let i=2;list.some(x=>x.id!==skip&&x.name===name);i++)name=base+" "+i;
  return name;
}
function nextName(){
  let i=1;
  while(project.points.some(p=>p.name==="P"+String(i).padStart(3,"0")))i++;
  el("pointname").value="P"+String(i).padStart(3,"0");
}
function storePoint(p){
  p.name=unique(project.points,p.name,p.id);
  if(!p.id){p.id=uid();project.points.push(p);}
  else project.points[project.points.findIndex(x=>x.id===p.id)]=p;
  save();nextName();library();el("updatePick").value=p.id;
  return p;
}
function teach(type){
  if(!canEdit())return;
  const s=sample();if(!s)return notify("请先连接并等待读数。",true);
  const name=el("pointname").value.trim();
  if(!name)return notify("请输入点位名称。",true);
  if(project.points.some(p=>p.name===name))return notify("名称已使用，请换名或更新选中点。",true);
  const p=storePoint({name,pose:s.pose.slice(),q:s.q.slice(),source:state.mode,at:new Date().toISOString()});
  if(type&&!editor.append({id:uid(),type,target:p.id,speed:type==="MOVEJ"?5:20},true))return;
  notify(type?"已记录 "+name+" 并插入 "+type+"。":"已记录 "+name+" 的位姿与六轴关节角。");
}
async function reteach(p){
  if(!p||!canEdit()||!await askConfirm("用确认时的读数更新 "+p.name+"？引用它的程序和路线会使用新位置。"))return;
  if(!canEdit()||p!==pointBy(p.id)||!sample())return notify("点位或连接状态已改变，请重试。",true);
  const s=sample();
  storePoint({...p,q:s.q.slice(),pose:s.pose.slice(),source:state.mode,at:new Date().toISOString()});
  notify("已更新 "+p.name+"。");
}
el("teachPoint").onclick=el("capture").onclick=()=>teach();
el("teachJ").onclick=()=>teach("MOVEJ");el("teachL").onclick=()=>teach("MOVEL");
el("updatePoint").onclick=()=>reteach(pointBy(el("updatePick").value));
for(const [id,fields] of [["addVacuum",{type:"DO",port:4,on:true}],["addVent",{type:"DO",port:5,on:true}],["addWait",{type:"WAIT",ms:500}]]){
  el(id).onclick=()=>{if(editor.append({id:uid(),...fields},true))notify("已插入 "+el(id).textContent.slice(2)+" 指令。");};
}
const pointBy=id=>project.points.find(p=>p.id===id), routeBy=id=>project.routes.find(r=>r.id===id);
function pointDialog(p){
  const name=input(p?.name||el("pointname").value);
  const mode=select([["q","关节角 · 同时计算 XYZABC"],["pose","XYZABC · 仅用于笛卡尔运动"]],p&&!p.q?"pose":"q");
  const grid=part("div",null,"multi");
  const drafts={};
  let fields=[];
  const fill=()=>{
    const joint=mode.value==="q",v=p?.[mode.value]||sample()?.[mode.value]||Array(6).fill(0);
    fields=drafts[mode.value]??=v.map(n=>input(n,"number"));
    grid.replaceChildren(...fields.map((n,i)=>field((joint?joints:names)[i]+(joint||i>=3?" (°)":" (mm)"),n)));
  };
  mode.onchange=fill;fill();
  dialog(p?"编辑点位":"手动输入点位",field("名称",name),field("输入方式",mode),grid,
    part("p","使用基座坐标系，关节角单位为度。仅输入 XYZABC 的点位没有关节解，不能直接用于 MoveJ 或 PTP。","hint"));
  commitDialog("保存点位",()=>{
    const v=fields.map(n=>n.valueAsNumber);
    if(!valid6(v)||!name.value.trim())throw Error("请填写名称和全部六个分量。");
    const q=mode.value==="q"?v:null,pose=q?RobotView.pose(q):v;
    if(!valid6(pose))throw Error("坐标数值无效。");
    if(!q&&p?.q&&used(x=>["MOVEJ","PTP"].includes(x.type)&&x.target===p.id))throw Error("此点用于关节运动，请保留关节角。");
    storePoint({id:p?.id,name:name.value.trim(),q,pose,source:"手动输入"});
  });
}
function used(test,block){
  if(!block)return used(test,project.steps)||project.routines.some(sub=>used(test,sub.steps));
  return block.some(s=>test(s)||(s.type==="IF"&&(used(test,s.then)||used(test,s.else)))||
    (s.type==="REPEAT"&&used(test,s.body)));
}
async function removeItem(item,kind){
  if(kind==="points"&&(used(s=>s.target===item.id||s.via===item.id)||project.routes.some(r=>r.refs?.includes(item.id)))||
     kind==="routes"&&used(s=>s.route===item.id))return notify("仍有程序或路线引用此项，请先更换引用。",true);
  if(!canEdit()||!await askConfirm("删除「"+item.name+"」？")||!canEdit()||!project[kind].includes(item))return;
  project[kind]=project[kind].filter(x=>x!==item);editor.reset();library();save();
}
function saveRoute(route,append=false,fromRecording=false){
  if(!fromRecording&&!canEdit())throw Error("请在控制页停止运行后保存路线。");
  if(!(route.speed>0&&Number.isFinite(route.speed)))throw Error("路线速度必须大于零。");
  const r={...route,id:route.id||uid(),name:unique(project.routes,route.name,route.id)};
  if(route.id)project.routes[project.routes.findIndex(x=>x.id===r.id)]=r;
  else project.routes.push(r);
  save();library();
  if(append&&!editor.append({id:uid(),type:"MOVEPATH",route:r.id,speed:r.speed}))
    throw Error("路线已加入路线库，指令未插入。请检查流程长度和插入位置。");
}
function routeDialog(existing){
  const raw=!!existing?.poses;
  if(!raw&&!project.points.length)return notify("请先记录点位，或手动输入坐标。",true);
  const name=input(existing?.name||unique(project.routes,"路线 1")),speed=input(existing?.speed||25,"number");
  const grid=part("div",null,"route-grid");
  const refs=existing?.refs?.slice()||project.points.map(p=>p.id);
  const text=part("textarea");text.rows=10;text.spellcheck=false;
  if(raw)text.value=existing.poses.map(v=>v.join(", ")).join("\n");
  function fill(){
    grid.replaceChildren(...refs.map((ref,i)=>{
      const n=select(project.points.map(p=>[p.id,p.name]),ref);
      n.onchange=()=>refs[i]=n.value;
      const shift=dir=>{if(refs[i+dir]){[refs[i+dir],refs[i]]=[refs[i],refs[i+dir]];fill();}};
      return row(part("b",i+1),n,btn("↑",()=>shift(-1)),btn("↓",()=>shift(1)),btn("移除",()=>{refs.splice(i,1);fill();}));
    }));
  }
  fill();
  dialog(existing?"编辑路线":"组合示教点",field("名称",name),field("默认速度 (mm/s)",speed),
    ...(raw?[field("每行一个位姿，按 X, Y, Z, A, B, C 填写",text)]:
      [grid,btn("＋ 追加路点",()=>{refs.push(project.points[0].id);fill();grid.scrollTop=grid.scrollHeight;})]));
  commitDialog("保存路线",()=>{
    if(!name.value.trim())throw Error("请填写路线名称。");
    let poses;
    if(raw){
      poses=text.value.trim().split(/\r?\n/).map(line=>line.trim().split(/[,\s，]+/).map(Number));
      if(!poses.every(valid6))throw Error("每行需要六个有效数值。");
    }
    if(!(raw?poses:refs).length||(raw?poses:refs).length>20000)throw Error("请设置 1 至 20000 个路点。");
    saveRoute({id:existing?.id,name:name.value.trim(),speed:speed.valueAsNumber,...(raw?{poses}:{refs})});
  });
}
el("newPoint").onclick=()=>pointDialog();el("newRoute").onclick=()=>routeDialog();el("toDraw").onclick=()=>changePage("drawing");
function library(){
  const list=el("points"),routes=el("routes");
  const pick=el("updatePick"),last=pick.value;
  pick.replaceChildren(...project.points.map(p=>new Option(p.name,p.id)));
  if(pointBy(last))pick.value=last;
  if(!project.points.length)pick.add(new Option("暂无示教点",""));
  list.replaceChildren();routes.replaceChildren();
  el("pcount").textContent=project.points.length+" 个";el("rcount").textContent=project.routes.length+" 条";
  if(!project.points.length)list.append(part("div","记录当前位姿或输入六个坐标分量，即可在编程时选择该点。","empty"));
  if(!project.routes.length)routes.append(part("div","可按顺序组合示教点，也可通过手绘或录制创建路线。","empty"));
  for(const p of project.points){
    const item=part("div",null,"item"),info=part("div");
    const origin=({simulate:"模拟示教",hardware:"实机示教"})[p.source]||p.source||"示教";
    info.append(row(part("h3",p.name),part("span",origin,"badge")),
      part("p","XYZ   "+p.pose.slice(0,3).map(fixed).join("  ")+" mm    ABC   "+p.pose.slice(3).map(fixed).join("  ")+" °","numbers"),
      part("p",p.q?"J1–6  "+p.q.map(fixed).join("  ")+" °":"仅笛卡尔位姿","numbers"));
    const op=type=>({id:uid(),type,target:p.id,speed:type==="MOVEL"?20:5});
    const actions=row(btn("MoveL",()=>run([op("MOVEL")]),"go"),btn("插入程序",()=>editor.append(op("MOVEL"))),
      btn("编辑",()=>pointDialog(p)),btn("更新示教",()=>reteach(p)),btn("删除",()=>removeItem(p,"points"),"danger"));
    if(p.q)actions.prepend(btn("PTP",()=>run([op("PTP")]),"go"));
    item.append(info,actions);list.append(item);
  }
  for(const r of project.routes){
    const item=part("div",null,"item"),info=part("div"),op=()=>({id:uid(),type:"MOVEPATH",speed:r.speed,route:r.id});
    info.append(part("h3",r.name),part("p",`${(r.refs||r.poses).length} 个路点 · ${r.speed} mm/s · `+
      (r.refs?r.refs.map(k=>pointBy(k)?.name||"?").join(" → "):"独立位姿序列"),"hint"));
    item.append(info,row(btn("预览",()=>editor.preview([op()])),btn("回放",()=>run([op()]),"go"),btn("插入程序",()=>editor.append(op())),
      btn("编辑",()=>routeDialog(r)),btn("删除",()=>removeItem(r,"routes"),"danger")));
    routes.append(item);
  }
  for(const b of el("library").querySelectorAll(".go"))b.disabled=!canMove();
}
for(const dir of ["outputs","inputs"])for(let port=0;port<16;port++){
  const out=dir==="outputs";
  const n=btn("",()=>act(out?"out":"sim_di",{port,on:!(sample()?.[dir]&(1<<port))}),"port");
  n.append(part("b",(out?"DO":"DI")+port),part("small","未知"));n.disabled=true;el(dir).append(n);
}
function render(){
  const s=sample(),owner=state.owner&&!state.closing,program=state.program;
  const real=state.mode==="hardware";
  el("mode").textContent=real?"实机控制":state.mode?"本地模拟":"服务离线";el("mode").classList.toggle("real",real);
  el("phase").textContent=state.closing?"断开中":!state.connected?"未连接":!state.sample?"等待反馈":!s?"反馈过期":phases[s.phase]||s.phase;
  el("phase").classList.toggle("live",!!s);el("age").textContent=s?`${real?"编码器":"模拟"}反馈 · ${state.age_ms} ms`:"暂无实时读数";
  el("connect").textContent=state.connected?(state.owner?"断开":"只读"):"连接";
  el("connect").disabled=!state.mode||!!state.closing||!!(state.connected&&!owner);
  el("power").disabled=!owner||!s;el("power").textContent=s?.enabled||s?.phase==="enabling"?"退使能":"使能伺服";
  el("stop").disabled=el("clear").disabled=!owner;
  const locked=!canEdit();
  for(const n of document.querySelectorAll("#toolbox,.inspector,.tree>.title,#routineBar,#projectName,#example,#library"))n.inert=locked;
  for(const id of ["teachPoint","capture","teachJ","teachL"])el(id).disabled=locked||!s;
  for(const id of ["addVent","addVacuum","addWait","pointname"])el(id).disabled=locked;
  el("updatePoint").disabled=locked||!s||!project.points.length;
  el("record").disabled=!recording&&(!s||locked);
  el("updatePick").disabled=locked||!project.points.length;
  el("import").disabled=locked||!!recording;
  el("run").disabled=el("single").disabled=!s||!owner||locked;
  el("preview").disabled=!s||busy()||pendingAction();
  el("override").disabled=busy()||pendingAction()||manual.holding();
  el("runbar").hidden=!busy();
  if(busy()){
    const special=["STOP","HOLD"].includes(program.type);
    const why=program.reason|| (program.pausing?"本步结束后暂停":"执行中");
    el("runstate").textContent=special?why:"第 "+program.line+" 行 "+program.type+" · "+(program.paused?"已暂停 · ":"")+why;
    el("pause").hidden=special;el("next").hidden=special||!program.paused;
    el("pause").textContent=program.paused?"继续运行":"本步后暂停";
    el("pause").disabled=!owner||program.pausing||pendingAction();el("next").disabled=!owner||pendingAction();
    if(s?.phase==="moving"&&s.duration)el("progress").value=s.step/s.duration;
    else el("progress").removeAttribute("value");
  }
  editor.highlight(program);
  for(let i=0;i<6;i++){
    poseTiles[i].textContent=fixed(s?.pose[i]);jointTiles[i].textContent=fixed(s?.q[i]);
  }
  if(pageId==="teach")manual.update();
  if(pageId==="drawing")el("drawing").querySelector(".draw-actions").inert=locked;
  if(pageId==="library")for(const n of el("library").querySelectorAll(".go"))n.disabled=!canMove();
  if(recording){if(!s)endRecording();else liveRecording();}
  RobotView.render(s?.q||null);
  if(pageId==="io"){
    el("diHint").textContent=real?"读取现场输入值":"模拟模式下可点击 DI 设置分支条件";
    for(const dir of ["outputs","inputs"]) Array.from(el(dir).children).forEach((n,i)=>{
      const out=dir==="outputs",isOn=!!(s?.[dir]&(1<<i));
      n.disabled=!s?.io_ready||!owner||pendingAction()||(out?busy():real);
      n.setAttribute("aria-pressed",s?.io_ready?String(isOn):"mixed");
      n.lastChild.textContent=(out&&bits[i]?bits[i]+" · ":"")+(!s?.io_ready?"未知":isOn?"ON":"OFF");
    });
  }
  const events=state.events||[],last=events.at(-1);
  if(last&&last.id!==lastEvent){
    const error=events.findLast(e=>e.level==="error"&&e.id>lastEvent);
    if(error)notify(error.text,true);
    lastEvent=last.id;
    el("last").textContent=`${last.time}   ${last.text}`;el("last").classList.toggle("error",last.level==="error");
    el("log").replaceChildren(...[...events].reverse().map(e=>{
      const n=part("div",null,e.level);n.append(part("time",e.time),document.createTextNode(e.text));return n;
    }));
  }
}
async function poll(){
  const before=generation;
  try{
    const current=await request("state",null,1800);
    if(before!==generation)return;
    state=current;awaitingState=false;
    if(loadedMode!==state.mode){
      loadedMode=state.mode;shelf.load(loadedMode);manual.load(loadedMode);
    }
    shelf.reconcile();
    if(first){
      first=false;
      if(!state.connected&&state.mode==="simulate")await act("connect");
    }
    if(pageId==="drawing"&&sample()&&!drawingReady){drawing.refresh();drawingReady=true;}
  }catch(e){state={};shelf.reconcile();notify("与本地服务的连接中断 · "+e.message,true);}
  finally{setTimeout(poll,150);render();}
}
window.addEventListener("pagehide",()=>{
  if(state.owner)fetch("/api/action",{method:"POST",headers,body:JSON.stringify({op:"disconnect"}),keepalive:true}).catch(()=>{});
});
let drawingReady=false;
drawing=Drawing.mount(el("drawing"),{points:()=>project.points,current:poseNow,save:saveRoute,notify});
editor=createEditor();
shelf=projectShelf();manual=createManual();changePage("teach");render();poll();
new ResizeObserver(entries=>document.documentElement.style.setProperty("--head-h",entries[0].target.offsetHeight+"px"))
  .observe(document.querySelector("header"));
