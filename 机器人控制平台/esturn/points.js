"use strict";
// Single point selection and transaction layer for both layouts and the camera.
window.Points=(()=>{
  let ids=[],anchor="",buffer=[],mode="",drag=[];
  const selected=()=>ids.slice();
  const rows=()=>project.points.filter(p=>ids.includes(p.id));
  const active=()=>pointBy(ids.at(-1));
  const editable=()=>canEdit()&&!recording;
  const menu=el("ptMenu");
  const refresh=()=>window.dispatchEvent(new Event("studioDisplay"));
  function clear(){ids=[];buffer=[];anchor="";mode="";menu.hidden=true;}
  function selectRows(list,reveal=true){
    ids=[...new Set(list.filter(id=>pointBy(id)))];
    const p=active();
    if(p)el("updatePick").value=p.id;
    mode=p?.q?"q":"pose";
    renderSelection(reveal);
  }
  function pick(id,e={}){
    if(dirty()&&(!ids.includes(id)||ids.length!==1||e.ctrlKey||e.shiftKey)){
      notify("有尚未应用的点位修改。点「应用」保存，按 Esc 取消。",true);
      for(const n of el("points").querySelectorAll(".ptRecord"))n.firstChild.checked=ids.includes(n.dataset.ref);
      return;
    }
    if(dirty())return;
    if(e.shiftKey&&pointBy(anchor)){
      const a=project.points.indexOf(pointBy(anchor)),b=project.points.indexOf(pointBy(id));
      selectRows(project.points.slice(Math.min(a,b),Math.max(a,b)+1).map(p=>p.id));
    }else{
      anchor=id;
      selectRows(e.ctrlKey||e.metaKey?ids.includes(id)?ids.filter(k=>k!==id):[...ids,id]:[id]);
    }
    window.Workspace?.region("points");
  }
  function highlight(r){
    if(dirty())return;
    const a=r?.route?routeBy(r.route)?.refs:[r?.via,r?.target].filter(Boolean);
    if(a?.length)selectRows(a);
  }
  function render(){
    const list=el("points"),scroll=list.scrollTop,fragment=document.createDocumentFragment();
    ids=ids.filter(id=>pointBy(id));
    if(!ids.length&&project.points.length){ids=[project.points[0].id];mode=active().q?"q":"pose";}
    if(!project.points.length)fragment.append(part("div","记录当前点，或手动输入六个分量。","empty"));
    for(const p of project.points){
      const line=part("div",null,"ptLine ptRecord");
      line.dataset.ref=p.id;line.draggable=true;line.tabIndex=0;
      const choose=input("","checkbox");choose.setAttribute("aria-label","选择 "+p.name);
      const label=part("b",p.name);
      line.append(choose,label,...p.pose.slice(0,3).map(v=>part("span",Number(v).toFixed(2))));
      line.title=[p.name,p.source,"XYZABC  "+p.pose.map(fixed).join("  "),p.q?"J1–6  "+p.q.map(fixed).join("  "):"仅笛卡尔位姿","拖动排序 · 双击编辑 · 右键更多"].filter(Boolean).join("\n");
      line.onclick=e=>pick(p.id,{shiftKey:e.shiftKey,ctrlKey:e.target===choose||e.ctrlKey||e.metaKey});
      line.onkeydown=e=>{if(e.key==="Enter"){e.preventDefault();pick(p.id,e);rename();}};
      line.ondblclick=e=>{if(e.target!==choose){pick(p.id);rename();}};
      line.oncontextmenu=e=>{e.preventDefault();if(dirty())return notify("请先应用点表草稿，或按 Esc 取消。",true);if(!ids.includes(p.id))pick(p.id);openMenu(e.clientX,e.clientY);};
      line.ondragstart=e=>{
        if(!editable()||dirty()){e.preventDefault();return;}
        if(!ids.includes(p.id))pick(p.id);
        drag=ids.slice();e.dataTransfer.effectAllowed="move";e.dataTransfer.setData("text/plain",p.name);
      };
      const after=e=>e.clientY>line.getBoundingClientRect().top+line.clientHeight/2;
      line.ondragover=e=>{if(drag.length){e.preventDefault();line.dataset.drop=after(e)?"after":"before";}};
      line.ondragleave=()=>delete line.dataset.drop;
      line.ondragend=()=>{drag=[];delete line.dataset.drop;};
      line.ondrop=e=>{
        delete line.dataset.drop;
        if(!drag.length||!editable())return;
        e.preventDefault();const moving=drag;drag=[];
        if(moving.includes(p.id))return;
        const order=project.points.filter(x=>!moving.includes(x.id));
        order.splice(order.indexOf(p)+Number(after(e)),0,...project.points.filter(x=>moving.includes(x.id)));
        transact(order,moving,"已调整点表顺序，已有路线和程序保留原引用。");
      };
      fragment.append(line);
    }
    list.replaceChildren(fragment);list.scrollTop=scroll;
    renderSelection(false);
  }
  function renderSelection(reveal){
    const set=new Set(ids),list=el("points");
    let target;
    for(const n of list.querySelectorAll(".ptRecord")){
      const on=set.has(n.dataset.ref);
      n.classList.toggle("picked",on);n.firstChild.checked=on;
      if(n.dataset.ref===ids.at(-1))target=n;
    }
    if(reveal&&target&&list.clientHeight){
      const rect=list.getBoundingClientRect(),r=target.getBoundingClientRect();
      if(r.top<rect.top||r.bottom>rect.bottom)list.scrollTop+=r.top-rect.top-list.clientHeight/2+r.height/2;
    }
    el("pcount").textContent=ids.length?ids.length+" / "+project.points.length:project.points.length+" 个";
    el("ptAll").checked=!!ids.length&&ids.length===project.points.length;
    el("ptAll").indeterminate=!!ids.length&&!el("ptAll").checked;
    for(const id of ["ptCopy","ptDup","ptDrop","ptL","ptJ","ptMore"])el(id).disabled=!ids.length;
    el("ptPaste").disabled=!buffer.length;
    buildForm();refresh();
  }
  function transact(points,next,msg){
    if(!editable())return notify("请先结束录制或程序，并确认工程可写。",true);
    editor.remember();project.points=points;save();library();selectRows(next);nextName();editor.render();
    window.Workspace?.region("points");
    if(msg)notify(msg);
  }
  function buildForm(){
    const box=el("ptEdit"),p=active(),multi=ids.length>1;
    box.replaceChildren();if(!p)return;
    const group=rows(),joint=group.every(x=>x.q);
    if(!joint)mode="pose";
    if(!mode)mode=p.q?"q":"pose";
    const name=input(multi?"":p.name);name.defaultValue=name.value;name.id="ptName";name.placeholder="批量命名前缀（可选）";name.setAttribute("aria-label","示教点名称");
    const kind=select([["q","关节 °"],["pose","XYZABC"]],mode);
    kind.setAttribute("aria-label","编辑坐标系");kind.options[0].disabled=!joint;
    kind.onchange=()=>{
      const prior=name.value;
      if(fields.some(n=>n.value!==n.defaultValue)){kind.value=mode;notify("请先应用分量修改或按 Esc 取消。",true);return;}
      mode=kind.value;buildForm();el("ptName").value=prior;
    };
    const isQ=mode==="q",values=p[mode],grid=part("div",null,"ptGrid");
    const info=part("small",multi?"批量偏移 Δ · 按表格顺序编号":!isQ&&p.q?"修改位姿将清除关节解":"", "ptNote");
    if(multi&&!isQ&&group.some(x=>x.q))info.textContent+=" · 改位姿清除关节解";
    const fields=values.map((v,i)=>{
      const label=(multi?"Δ":"")+(isQ?joints:names)[i];
      const x=input(multi?0:Number(v.toFixed(6)),"number");x.dataset.default=x.value;x.defaultValue=x.value;
      x.setAttribute("aria-label",label+(isQ||i>=3?" °":" mm"));x.title=x.getAttribute("aria-label");
      const wrap=field(label,x);grid.append(wrap);return x;
    });
    const commit=()=>{
      if(!multi&&!name.value.trim())return notify("请填写示教点名称。",true);
      const next=fields.map(n=>n.valueAsNumber);
      if(!valid6(next))return notify("六个分量均需填入有限数值。",true);
      const changed=fields.some(n=>Number(n.dataset.default)!==n.valueAsNumber);
      const occupied=project.points.filter(x=>!ids.includes(x.id));
      const updates=new Map();
      for(const [i,src] of group.entries()){
        const base=name.value.trim();
        const title=multi?(base?base+String(i+1).padStart(3,"0"):src.name):base;
        if(occupied.some(x=>x.name===title))return notify("「"+title+"」已存在，请换一个名称。",true);
        const item={...src,name:title};
        if(changed){
          const v=src[mode].map((a,k)=>multi?a+next[k]:next[k]===Number(fields[k].dataset.default)?a:next[k]);
          if(!isQ&&used(r=>["MOVEJ","PTP"].includes(r.type)&&r.target===src.id))return notify(src.name+" 用于关节运动，请保留关节角。",true);
          item.q=isQ?v:null;item.pose=isQ?RobotView.pose(v):v;item.source="手动输入";
          if(!valid6(item.pose))return notify("位姿超出数值范围，请检查输入。",true);
        }
        occupied.push(item);updates.set(src.id,item);
      }
      transact(project.points.map(x=>updates.get(x.id)||x),ids,"已更新 "+group.length+" 个点位");
    };
    const apply=btn(multi?"批量应用":"应用",commit,"ptApply");apply.id="applyPoint";
    const bar=row(name,kind,apply);bar.classList.add("ptEditBar");
    box.append(bar,grid,info);
    box.onkeydown=e=>{
      if(e.isComposing||e.keyCode===229)return;
      if(e.key==="Enter"&&e.target.tagName==="INPUT"){e.preventDefault();commit();}
    };
  }
  function rename(){const n=el("ptName");if(n){n.focus();n.select();}}
  function paste(list=buffer){
    if(!list.length||!editable())return;
    const order=project.points.slice(),at=active()?order.indexOf(active())+1:order.length,newIDs=[];
    for(const [i,p] of list.entries()){
      const id=uid();newIDs.push(id);
      order.splice(at+i,0,{...structuredClone(p),id,name:unique(order,p.name+" 副本")});
    }
    transact(order,newIDs,"已插入 "+list.length+" 个点位");
  }
  function copy(){buffer=structuredClone(rows());el("ptPaste").disabled=!buffer.length;if(buffer.length)notify("已复制 "+buffer.length+" 个示教点。");}
  async function remove(){
    if(!ids.length||!editable()||dirty())return;
    const chosen=rows(),original=project;
    const ref=()=>chosen.find(p=>used(s=>s.target===p.id||s.via===p.id)||project.routes.some(r=>r.refs?.includes(p.id)));
    if(ref())return notify(ref().name+" 仍被路线或指令引用，请先更换引用。",true);
    if(await askConfirm("删除选中的 "+ids.length+" 个示教点？")&&original===project&&editable()&&!ref()&&chosen.every(p=>project.points.includes(p)))
      transact(project.points.filter(p=>!chosen.includes(p)),[],"已删除，可按 Ctrl+Z 撤销。");
  }
  function plan(type){
    if(dirty())return notify("请先应用点位修改或按 Esc 取消。",true);
    const list=rows();
    if(!list.length)return notify("请先选择示教点。",true);
    if(type==="MOVEJ"&&list.some(p=>!p.q))return notify("关节运动需要每个点都有关节角。请改用直线，或录入关节角。",true);
    const op=(p,t)=>({id:uid(),type:t,target:p.id,speed:t==="MOVEJ"?5:25});
    let steps=list.map(p=>op(p,type));
    if(type==="MOVEC"){
      if(![2,3].includes(list.length))return notify("圆弧需要选 2 点（辅助、终点）或 3 点（起、辅助、终点），按点表顺序插入。",true);
      steps=[{...op(list.at(-1),type),via:list.at(-2).id}];
      if(list.length===3)steps.unshift(op(list[0],list[0].q?"MOVEJ":"MOVEL"));
    }
    if(editor.appendMany(steps)){
      if(window.Workspace?.all())window.Workspace.visit("flow");
      notify("已按点表顺序插入 "+steps.length+" 条指令 · Ctrl+Enter 预览");
    }
  }
  function openMenu(x,y){
    const p=active();if(!p)return;
    const one=ids.length===1;
    const options=[["重命名   F2",rename],["复制   Ctrl+C",copy],["粘贴到下方   Ctrl+V",()=>paste()],["创建副本   Ctrl+D",()=>paste(rows())],["插入新点",()=>pointDialog(null,p.id)],["插入直线指令",()=>plan("MOVEL")],["插入圆弧指令",()=>plan("MOVEC")],["删除   Delete",remove]];
    if(one)options.push(["编辑详情",()=>pointDialog(p)],["更新示教",()=>reteach(p)]);
    menu.replaceChildren(...options.map(([label,fn])=>btn(label,()=>{menu.hidden=true;fn();})));
    if(one)for(const t of p.q?["PTP","MOVEL"]:["MOVEL"]){
      const b=btn("执行 "+(t==="PTP"?"PTP":"MoveL"),()=>{
        menu.hidden=true;
        if(pointBy(p.id)===p&&canMove()&&canEdit())run([{id:uid(),type:t,target:p.id,speed:t==="PTP"?5:20}]);
      },"go");
      b.disabled=!canMove();menu.append(b);
    }
    menu.hidden=false;menu.style.left=Math.max(6,Math.min(x,innerWidth-menu.offsetWidth-8))+"px";
    menu.style.top=Math.max(6,Math.min(y,innerHeight-menu.offsetHeight-8))+"px";
  }
  function all(){selectRows(project.points.map(p=>p.id),false);}
  el("ptAll").onchange=e=>e.target.checked?all():selectRows([]);
  el("ptMore").onclick=e=>openMenu(e.clientX||innerWidth*.6,e.clientY||innerHeight*.3);
  el("ptCopy").onclick=copy;el("ptPaste").onclick=()=>paste();el("ptDup").onclick=()=>paste(rows());
  el("ptDrop").onclick=remove;el("ptJ").onclick=()=>plan("MOVEJ");el("ptL").onclick=()=>plan("MOVEL");el("ptC").onclick=()=>plan("MOVEC");
  el("ptUndo").onclick=()=>el("undo").click();el("ptRedo").onclick=()=>el("redo").click();
  document.addEventListener("pointerdown",e=>{if(!menu.contains(e.target))menu.hidden=true;},true);
  window.addEventListener("resize",()=>menu.hidden=true);
  const desk=el("pointDesk");
  desk.addEventListener("click",e=>{
    if(dirty()&&e.target.closest(".ptOps,#ptMore,#ptAll")){
      e.preventDefault();e.stopImmediatePropagation();
      notify("请先应用点位修改或按 Esc 取消。",true);
    }
  },true);
  const dirty=()=>[...el("ptEdit").querySelectorAll("input")].some(n=>n.value!==n.defaultValue);
  desk.addEventListener("input",()=>desk.classList.add("hasDraft"));
  new MutationObserver(()=>desk.classList.remove("hasDraft")).observe(el("ptEdit"),{childList:true});
  return {render,reveal(){const list=el("points"),row=list.querySelector(".picked");if(row&&list.clientHeight&&row.getBoundingClientRect().bottom>list.getBoundingClientRect().bottom)list.scrollTop+=row.getBoundingClientRect().top-list.getBoundingClientRect().top;},selected,active,pick,select:selectRows,clear,highlight,all,rename,cancel:buildForm,dirty};
})();
