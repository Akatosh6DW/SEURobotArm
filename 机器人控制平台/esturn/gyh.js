/* A display-only assistant. No controller commands and no persistent preference for tone. */
(function(){
  "use strict";
  const {lines,classify}=window.GYHCopy;
  const demo=document.querySelector("[data-gyh-demo]");
  const by=id=>document.getElementById(id);
  const launcher=by("gyhButton");
  const panel=by("gyhPanel");
  const scene=by("gyhScene");
  const pro=by("gyhStandard"),fun=by("gyhEaster");
  let tone=0, topic=demo?"arc":"welcome", stateText=demo?"文案试读":"等待反馈";
  let section="teach", link="", running=false, recent="", expires=0, lastActivity=Date.now();
  const set=(id,value)=>{const n=by(id);if(n&&n.textContent!==value)n.textContent=value};
  function show(){
    const words=lines[topic][tone+1];window.Workspace?.help(topic);
    set("gyhSpeech",words);set("advice",words);set("gyhState",stateText);
    set("gyhShort",stateText);set("gyhSceneName",lines[topic][0]);
    if(launcher)launcher.title="柑柚绘 · "+words+"  点击设置助手风格 · F1";
    pro.setAttribute("aria-pressed",String(!tone));fun.setAttribute("aria-pressed",String(!!tone));
    document.documentElement.classList.toggle("gyhAlt",!!tone);
  }
  function display(key){
    if(!Object.hasOwn(lines,key))return;
    if(topic!==key){topic=key;show();}
  }
  function choose(n){tone=n;show()}
  pro.onclick=()=>choose(0);fun.onclick=()=>choose(1);
  window.addEventListener("pageshow",event=>{if(event.persisted)choose(0)});
  window.addEventListener("pagehide",()=>choose(0));
  if(demo){
    for(const [id,[label]] of Object.entries(lines))scene.add(new Option(label,id));
    scene.value=topic;
    scene.onchange=()=>display(scene.value);
    const step=d=>{scene.selectedIndex=(scene.selectedIndex+d+scene.length)%scene.length;scene.onchange()};
    by("gyhPrev").onclick=()=>step(-1);by("gyhNext").onclick=()=>step(1);
    show();return;
  }
  function close(focus){
    panel.hidden=true;launcher.setAttribute("aria-expanded","false");
    if(focus)launcher.focus({preventScroll:true});
  }
  launcher.onclick=()=>{
    if(!panel.hidden){close(false);return}
    panel.hidden=false;launcher.setAttribute("aria-expanded","true");
    by("gyhClose").focus({preventScroll:true});
  };
  by("gyhClose").onclick=()=>close(true);
  document.addEventListener("pointerdown",e=>{
    if(!panel.hidden&&!panel.contains(e.target)&&!launcher.contains(e.target))close(false);
  },true);
  document.addEventListener("keydown",e=>{
    if(e.key==="Escape"&&!panel.hidden){e.stopPropagation();close(true)}
  },true);
  for(const kind of ["pointerdown","keydown","wheel","pointermove"])
    document.addEventListener(kind,()=>{lastActivity=Date.now()},{passive:true,capture:true});
  function base(){
    if(window.Workspace?.all()&&window.Workspace?.arc())return "arc";
    if(section==="flow"&&!by("selectedType").hidden&&/^MoveC\b/i.test(by("selectedType").textContent))return "arc";
    if(section==="drawing"&&by("drawing").querySelector(".draw-status")?.textContent.includes("路线已生成"))return "path";
    return section;
  }
  function refresh(){
    const now=Date.now();
    if(["fault","offline","stale","linking"].includes(link))return display(link);
    if(link!=="connected")return display("welcome");
    if(recent&&now<expires)return display(recent);
    if(running)return display("moving");
    display(now-lastActivity>300000&&!document.hidden?"idle":base());
  }
  function flash(key,ms=7000){recent=key;expires=Date.now()+ms;refresh()}
  function update(snapshot){
    const {mode,connected,closing,fresh,sample,program}=snapshot;
    const next=!mode||!connected?"offline":snapshot.linking&&!closing?"linking":closing||!fresh||!sample?"stale":sample.phase==="fault"?"fault":"connected";
    const status=next==="linking"?"检查通信":next==="connected"?(mode==="simulate"?"模拟已连接":"已连接"):next==="offline"?"未连接":next==="fault"?"故障":"等待反馈";
    if(stateText!==status){stateText=status;show()}
    if(next!==link){
      link=next;recent="";
      if(link==="connected"&&section==="teach")flash("connected",5500);
    }
    running=!!program?.active;
    if(running&&recent!=="error"&&recent!=="geometry")recent="";
    if(!by("dlg").hidden&&by("dlg").open&&!panel.hidden)close(false);
    refresh();
  }
  function onEvent(e){
    if(e.level==="error")flash(classify(e.text),11000);
    else if(e.text==="执行完成")flash("done");
    else if(e.text==="停止已确认")flash("stopped");
  }
  function page(id){if(!Object.hasOwn(lines,id))return;section=id;recent="";close(false);refresh()}
  window.GYH=Object.freeze({page,update,onEvent,flash,error:text=>flash(classify(text),11000)});
  by("run").addEventListener("pointerenter",()=>{if(!running&&!by("run").disabled&&Date.now()>=expires)flash("safety",4800)});
  by("power").addEventListener("focus",()=>{if(!running&&by("power").textContent==="使能伺服")flash("safety",4800)});
  by("steps").addEventListener("click",()=>{recent="";refresh()});
  show();
})();
