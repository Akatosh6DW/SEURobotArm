"use strict";

// Four-connected components, sorted by visible area. Pixel centers start at (0,0).
function findTargets({data,width:w,height:h}, [r,g,b], tolerance, minArea) {
  const mask=new Uint8Array(w*h), queue=new Int32Array(w*h), targets=[];
  const limit=tolerance*tolerance;
  for(let i=0,j=0;i<mask.length;i++,j+=4){
    mask[i]=data[j+3]>127 && (data[j]-r)**2+(data[j+1]-g)**2+(data[j+2]-b)**2<=limit;
  }
  let end;
  function visit(i){
    if(mask[i]){ mask[i]=0; queue[end++]=i; }
  }
  for(let i=0;i<mask.length;i++){
    if(!mask[i])continue;
    end=0;visit(i);
    let sx=0,sy=0,left=w,right=0,top=h,bottom=0;
    for(let j=0;j<end;j++){
      const p=queue[j],x=p%w,y=Math.floor(p/w);
      sx+=x;sy+=y;
      left=Math.min(left,x);right=Math.max(right,x);
      top=Math.min(top,y);bottom=Math.max(bottom,y);
      if(x)visit(p-1);
      if(x<w-1)visit(p+1);
      if(y)visit(p-w);
      if(y<h-1)visit(p+w);
    }
    if(end>=minArea)targets.push({area:end,x:sx/end,y:sy/end,left,right,top,bottom});
  }
  return targets.sort((a,b)=>b.area-a.area);
}

function setupVision(){
  const canvas=el("vFrame"),ctx=canvas.getContext("2d");
  const color=el("vColor"),area=el("vArea"),tol=el("vTolerance"),camera=el("vCamera");
  const video=document.createElement("video");
  video.muted=true;video.playsInline=true;
  let frame,epoch=0,timer,source="",cameraActive=false;
  function analyze(){
    el("vToleranceText").textContent=tol.value;
    ctx.putImageData(frame,0,0);
    const w=frame.width,h=frame.height;
    const results=el("vResults"),count=el("vCount");
    results.textContent="";
    if(!area.value || !area.validity.valid){
      count.textContent="最小面积请输入 1 至 307200 的整数";return;
    }
    const rgb=color.value.slice(1).match(/../g).map(x=>parseInt(x,16));
    const targets=findTargets(frame,rgb,+tol.value,+area.value);
    count.textContent=targets.length ? "检测到 "+targets.length+" 个目标"+(targets.length>10?" · 显示最大 10 个":"") : "未检测到目标";
    const lines=[];
    ctx.font="bold 13px sans-serif";
    targets.slice(0,10).forEach(({area,x,y,left,right,top,bottom},i)=>{
      ctx.lineWidth=2;ctx.strokeStyle="#102b37";
      ctx.strokeRect(left,top,right-left+1,bottom-top+1);
      ctx.strokeStyle="#50ffbd";ctx.lineWidth=1;
      ctx.strokeRect(left,top,right-left+1,bottom-top+1);
      ctx.beginPath();ctx.moveTo(x-7,y);ctx.lineTo(x+7,y);
      ctx.moveTo(x,y-7);ctx.lineTo(x,y+7);ctx.stroke();
      const ax=Math.max(0,Math.min(left,w-23)),ay=Math.max(0,top-19);
      ctx.fillStyle="#102b37";ctx.fillRect(ax,ay,23,19);
      ctx.fillStyle="white";ctx.fillText(i+1,ax+4,ay+14);
      const pair=(a,b)=>a.toFixed(1)+", "+b.toFixed(1);
      lines.push("#"+(i+1)+"  中心 ("+pair(x,y)+")  面积 "+area,
                 "    偏移 ("+pair(x-(w-1)/2,y-(h-1)/2)+")");
    });
    results.textContent=lines.join("\n");
  }
  function show(image,w,h,name){
    const scale=Math.min(1,640/w,480/h);
    const width=Math.max(1,Math.round(w*scale)),height=Math.max(1,Math.round(h*scale));
    if(canvas.width!==width || canvas.height!==height){
      canvas.width=width;canvas.height=height;
    }else ctx.clearRect(0,0,width,height);
    ctx.drawImage(image,0,0,canvas.width,canvas.height);
    frame=ctx.getImageData(0,0,canvas.width,canvas.height);
    source=name+" · "+canvas.width+" × "+canvas.height;
    el("vSource").textContent=source;
    analyze();
  }
  function stop(){
    epoch++;
    clearInterval(timer);
    video.srcObject?.getTracks().forEach(track=>track.stop());
    video.srcObject=null;
    if(cameraActive){
      source="已停止 · 保留上次画面";
      el("vSource").textContent=source;
    }
    cameraActive=false;
    camera.textContent="开启摄像头";
  }
  function demo(){
    stop();
    const scene=document.createElement("canvas"),c=scene.getContext("2d");
    scene.width=640;scene.height=420;
    c.fillStyle="#edf2f5";c.fillRect(0,0,640,420);
    c.fillStyle="#c6d3db";
    for(let x=0;x<640;x+=20)for(let y=0;y<420;y+=20)c.fillRect(x,y,2,2);
    for(const [x,y,r,fill] of [[155,140,55,"#dc4736"],[443,272,39,"#dc4736"],[300,315,45,"#177aab"],[495,98,36,"#e9ac26"]]){
      c.fillStyle=fill;c.beginPath();c.arc(x,y,r,0,2*Math.PI);c.fill();
    }
    color.value="#dc4736";tol.value=75;area.value=100;
    show(scene,640,420,"示例图");
  }
  canvas.onclick=e=>{
    const rect=canvas.getBoundingClientRect();
    const x=Math.floor((e.clientX-rect.left)*frame.width/rect.width);
    const y=Math.floor((e.clientY-rect.top)*frame.height/rect.height);
    const i=4*(y*frame.width+x);
    if(frame.data[i+3]>127){
      color.value="#"+Array.from(frame.data.slice(i,i+3),n=>n.toString(16).padStart(2,"0")).join("");
      analyze();
    }
  };
  for(const control of [color,tol,area])control.oninput=analyze;
  el("vDemo").onclick=demo;
  el("vImport").onclick=()=>el("vFile").click();
  el("vFile").onchange=async e=>{
    const file=e.target.files[0];e.target.value="";
    if(!file)return;
    stop();const id=epoch;
    try{
      const image=await createImageBitmap(file);
      try{if(id===epoch)show(image,image.width,image.height,file.name);}
      finally{image.close();}
    }catch{if(id===epoch)el("vSource").textContent="图片读取失败，保留上次画面 · "+source;}
  };
  camera.onclick=async()=>{
    if(cameraActive){stop();return;}
    stop();const id=epoch;
    cameraActive=true;
    camera.textContent="取消开启";
    try{
      const stream=await navigator.mediaDevices.getUserMedia({video:true,audio:false});
      if(id!==epoch){stream.getTracks().forEach(t=>t.stop());return;}
      video.srcObject=stream;
      stream.getVideoTracks()[0].onended=()=>{if(id===epoch)stop();};
      await video.play();
      if(id!==epoch)return;
      camera.textContent="停止并定格";
      timer=setInterval(()=>{
        if(video.readyState>=2)show(video,video.videoWidth,video.videoHeight,"实时画面");
      },150);
    }catch{
      if(id!==epoch)return;
      stop();el("vSource").textContent="无法开启摄像头，请检查设备和权限。保留上次画面。";
    }
  };
  document.addEventListener("visibilitychange",()=>{if(document.hidden)stop();});
  window.addEventListener("pagehide",stop);
  demo();
  return stop;
}

if(typeof module!=="undefined")module.exports={findTargets};
if(typeof window!=="undefined")window.stopVision=setupVision();
