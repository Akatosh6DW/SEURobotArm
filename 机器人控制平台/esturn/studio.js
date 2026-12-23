"use strict";
// Only the presentation layer. Controller interlocks and commands are owned by the original modules.
(() => {
  const root=document.documentElement;
  const icons={
    compactNav:"M4 3h16a1 1 0 0 1 1 1v16a1 1 0 0 1-1 1H4a1 1 0 0 1-1-1V4a1 1 0 0 1 1-1ZM9 3v18m7-12-3 3 3 3",
    folder:"M3 7V5a1 1 0 0 1 1-1h6l2 3h8a1 1 0 0 1 1 1v2M3 7v12a1 1 0 0 0 1 1h15l3-10H6L3 19",
    down:"m6 9 6 6 6-6", import:"M12 3v12m-5-5 5 5 5-5M4 15v5h16v-5",
    export:"M12 15V3m-5 5 5-5 5 5M4 15v5h16v-5",
    cube:"m12 2 9 5v10l-9 5-9-5V7l9-5ZM3 7l9 5 9-5m-9 5v10M7.5 4.5l9 5",
    jog:"M4 12h16M12 4v16M1.8 12l3.3-3.3M1.8 12l3.3 3.3M22.2 12l-3.3-3.3m3.3 3.3-3.3 3.3M12 1.8l3.3 3.3M12 1.8 8.7 5.1M12 22.2l-3.3-3.3m3.3 3.3 3.3-3.3",
    reference:"M3 15 15 3l6 6L9 21l-6-6Zm9-9 2.5 2.5M9 9l2 2m-5 1 2.5 2.5",
    labels:"M3 4h9l9 9-8 8-10-10ZM8.5 8a.9.9 0 1 1-1.8 0 .9.9 0 1 1 1.8 0Z",
    viewReset:"M3 10a9 9 0 1 1 1.4 7M3 4v6h6",
    expand:"M8 3H3v5m13-5h5v5M3 16v5h5m13-5v5h-5",
    zoomIn:"M5 12h14M12 5v14", zoomOut:"M5 12h14",
    teachPoint:"M12 21s7-7.2 7-12a7 7 0 1 0-14 0c0 4.8 7 12 7 12ZM14.5 9a2.5 2.5 0 1 1-5 0 2.5 2.5 0 1 1 5 0Z",
    programTools:"m7 6-5 6 5 6m10-12 5 6-5 6M14 3l-4 18",
    recordTools:"M22 12a10 10 0 1 1-20 0 10 10 0 1 1 20 0Zm-6 0a4 4 0 1 1-8 0 4 4 0 1 1 8 0Z",
    plug:"M9 2v6m6-6v6M5 8h14m-13 0v4a6 6 0 0 0 12 0V8m-6 10v4",
    light:"M16.5 12a4.5 4.5 0 1 1-9 0 4.5 4.5 0 1 1 9 0ZM12 2v2m0 16v2M2 12h2m16 0h2M5 5l1.5 1.5m11 11L19 19M5 19l1.5-1.5m11-11L19 5",
    dark:"M21 13A9.3 9.3 0 1 1 11 3a7.7 7.7 0 0 0 10 10Z",
    log:"M2 12h5l3-8 4 16 3-8h5",
    spark:"M10 3c.7 6.7 1.8 8 8 9-6.2.6-7.3 2.1-8 9-.8-6.9-2-8.4-8-9 6-1 7.2-2.3 8-9ZM19 1v6m-3-3h6"
  };
  function icon(id) {
    const svg=document.createElementNS("http://www.w3.org/2000/svg","svg");
    const path=document.createElementNS(svg.namespaceURI,"path");
    svg.setAttribute("viewBox","0 0 24 24");svg.setAttribute("class","lineIcon");svg.setAttribute("aria-hidden","true");
    path.setAttribute("d",icons[id]);svg.append(path);return svg;
  }
  for(const id of ["compactNav","import","export","labels","viewReset","expand","zoomIn","zoomOut","teachPoint","programTools","recordTools","light","dark","reference"])
    el(id).prepend(icon(id));
  for(const [selector,id] of [[".sceneTitle h2","cube"],[".jog-card h2","jog"],[".quick-io h2","plug"],[".logIcon","log"]])
    document.querySelector(selector).prepend(icon(id));
  el("projects").prepend(icon("folder"));el("projects").append(icon("down"));
  for(const button of el("nav").children){button.title=button.textContent;button.setAttribute("aria-label",button.textContent)}
  const get=key=>{try{return localStorage.getItem("esturn."+key)}catch{return null}};
  const set=(key,val)=>{try{localStorage.setItem("esturn."+key,val)}catch{}};
  function theme(name){
    root.dataset.theme=name;
    for(const id of ["light","dark"])el(id).setAttribute("aria-pressed",String(name===id));
    window.dispatchEvent(new Event("studioDisplay"));
    set("theme",name);
  }
  window.studioTheme=theme;
  for(const id of ["light","dark"])el(id).onclick=()=>theme(id);
  theme(get("theme")==="dark"?"dark":"light");
  function compact(value){
    el("compactNav").setAttribute("aria-pressed",String(value));
    root.classList.toggle("compactNav",value);set("compact",String(value));
  }
  el("compactNav").onclick=()=>compact(!root.classList.contains("compactNav"));
  compact(get("compact")==="true");
  function expand(active){
    if(active){
      if(manual.holding())return;
      el("keyboard").checked=false;
      manual.update();
      tray(null);
    }
    for(const element of document.querySelectorAll(".jog-card,.quick-io,.save,.sceneTitle,.telemetry"))
      element.inert=active;
    root.classList.toggle("focusScene",active);
    el("expand").setAttribute("aria-pressed",String(active));
    if(active) el("expand").focus({preventScroll:true});
  }
  el("expand").onclick=()=>expand(!root.classList.contains("focusScene"));
  const trays=["program","record"];
  function tray(name){
    for(const id of trays){
      el(id+"Box").hidden=id!==name;el(id+"Tools").setAttribute("aria-expanded",String(id===name));
    }
  }
  for(const id of trays)el(id+"Tools").onclick=()=>tray(el(id+"Box").hidden?id:null);
  for(const b of document.querySelectorAll(".trayClose"))b.onclick=()=>tray(null);
  document.addEventListener("keydown",e=>{
    if(e.key==="Escape"){tray(null);expand(false)}
  });
  el("labels").onclick=()=>{
    const active=el("labels").getAttribute("aria-pressed")!=="true";
    el("labels").setAttribute("aria-pressed",String(active));window.dispatchEvent(new Event("studioDisplay"));
  };
  window.studioPage=id=>{
    tray(null);expand(false);root.dataset.page=id;
    window.GYH?.page(id);
    for(const b of el("nav").children){
      if(b.dataset.page===id)b.setAttribute("aria-current","page");else b.removeAttribute("aria-current");
    }
  };
  window.studioRender=(name,recording)=>{
    if(el("projectTitle").textContent!==name)el("projectTitle").textContent=name;
    el("recordTools").classList.toggle("isRecording",recording);
    el("recordTools").title=recording?"正在录制，打开后可停止保存":"轨迹录制";
  };
  window.studioPage(pageId);window.studioRender(project.name,!!recording);
})();
