#pragma once

namespace rc {

// 板载仪表盘单页：占用栅格 + 扫描点 + 路线 + 轨迹 + 车标记，全部走现有 WS 协议
inline const char* kDashboardHtml = R"HTML(<!DOCTYPE html>
<html><head><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1">
<title>RC Car Dashboard</title><style>
body{margin:0;background:#0B1220;color:#F8FAFC;font:14px/1.5 monospace}
#bar{padding:8px 12px;background:#111A2B;border-bottom:1px solid #263449}
#bar b{color:#34D399}
canvas{display:block;margin:8px auto;background:#111A2B;border:1px solid #263449;border-radius:8px}
#leg{color:#94A3B8;text-align:center;padding-bottom:8px}
</style></head><body>
<div id="bar">RC Dashboard · <b id="st">connecting…</b> <span id="fn" style="margin-left:12px;color:#94A3B8"></span><span id="esc" style="margin-left:12px;color:#22d3ee">ESC -</span></div>
<canvas id="cv" width="640" height="640"></canvas>
<div id="leg">green=route cyan=trail orange=fence red=breach/occupancy</div>
<div id="ota" style="max-width:640px;margin:8px auto;padding:10px 12px;background:#111A2B;border:1px solid #263449;border-radius:8px">
<b style="color:#34D399">固件升级 (OTA)</b> <span style="color:#94A3B8">选 .bin 后上传，期间车辆须静止、勿断电</span><br>
<input type="file" id="fw" accept=".bin" style="margin:6px 0;color:#94A3B8">
<button onclick="ota()" style="background:#34D399;color:#0B1220;border:0;border-radius:6px;padding:6px 14px;font-weight:bold">上传刷写</button>
<span id="om" style="color:#94A3B8;margin-left:8px"></span>
</div>
<div id="bb" style="max-width:640px;margin:8px auto;padding:10px 12px;background:#111A2B;border:1px solid #263449;border-radius:8px">
<b style="color:#34D399">黑匣子</b> <span id="bs" style="color:#94A3B8">状态查询中…</span><br>
<button onclick="bbSet(true)" style="background:#34D399;color:#0B1220;border:0;border-radius:6px;padding:6px 12px;font-weight:bold;margin:6px 4px 0 0">开启</button>
<button onclick="bbSet(false)" style="background:#334155;color:#F8FAFC;border:0;border-radius:6px;padding:6px 12px;margin:6px 4px 0 0">关闭</button>
<button onclick="bbClear()" style="background:#334155;color:#F8FAFC;border:0;border-radius:6px;padding:6px 12px;margin:6px 4px 0 0">清空</button>
<a href="/log.txt" download style="color:#34D399;margin-left:8px">下载日志</a>
</div>
<div id="sc" style="max-width:640px;margin:8px auto;padding:10px 12px;background:#111A2B;border:1px solid #263449;border-radius:8px">
<b style="color:#34D399">测速标定 (ToF)</b> <span id="scs" style="color:#94A3B8">查询中…</span><br>
<button onclick="scRefresh()" style="background:#334155;color:#F8FAFC;border:0;border-radius:6px;padding:6px 12px;margin:6px 4px 0 0">刷新</button>
<button onclick="scClear()" style="background:#334155;color:#F8FAFC;border:0;border-radius:6px;padding:6px 12px;margin:6px 4px 0 0">清空</button>
<pre id="sct" style="color:#94A3B8;font-size:12px;margin:6px 0 0;white-space:pre-wrap"></pre>
</div>
<div id="bl" style="max-width:640px;margin:8px auto;padding:10px 12px;background:#111A2B;border:1px solid #263449;border-radius:8px">
<b style="color:#34D399">电调蓝牙</b> <span id="bls" style="color:#94A3B8">查询中…</span><br>
<button onclick="bleSet(true)" style="background:#334155;color:#F8FAFC;border:0;border-radius:6px;padding:6px 12px;margin:6px 4px 0 0">开启</button>
<button onclick="bleSet(false)" style="background:#334155;color:#F8FAFC;border:0;border-radius:6px;padding:6px 12px;margin:6px 4px 0 0">关闭</button>
<div style="color:#64748B;font-size:12px;margin-top:6px">关闭后 ESP32 断开电调并停止扫描，把 BLE 让给手机 SNAIL ESC App；再点“开启”自动重连</div>
</div>
<div id="fc" style="max-width:640px;margin:8px auto;padding:10px 12px;background:#111A2B;border:1px solid #263449;border-radius:8px">
<b style="color:#34D399">电子围栏</b> <span id="fst" style="color:#94A3B8">查询中…</span><br>
<button onclick="fenceMode()" id="fbtn" style="background:#334155;color:#F8FAFC;border:0;border-radius:6px;padding:6px 12px;margin:6px 4px 0 0">开始绘制</button>
<button onclick="fenceUndo()" style="background:#334155;color:#F8FAFC;border:0;border-radius:6px;padding:6px 12px;margin:6px 4px 0 0">撤销</button>
<button onclick="fenceUpload()" style="background:#34D399;color:#0B1220;border:0;border-radius:6px;padding:6px 12px;font-weight:bold;margin:6px 4px 0 0">上传启用</button>
<button onclick="fenceClear()" style="background:#334155;color:#F8FAFC;border:0;border-radius:6px;padding:6px 12px;margin:6px 4px 0 0">解除</button>
<div style="color:#64748B;font-size:12px;margin-top:6px">点地图加顶点（需先有 GPS 定位），≥3 点；围栏必须包含 Home 与车辆当前位置，越界 PX4 切 HOLD</div>
</div>
<div id="pa" style="max-width:640px;margin:8px auto;padding:10px 12px;background:#111A2B;border:1px solid #263449;border-radius:8px">
<b style="color:#34D399">路径</b> <span id="pst" style="color:#94A3B8">轨迹 0 点</span><br>
<button onclick="retrace()" style="background:#f97316;color:#0B1220;border:0;border-radius:6px;padding:6px 12px;font-weight:bold;margin:6px 4px 0 0">原路返回</button>
<button onclick="trailClear()" style="background:#334155;color:#F8FAFC;border:0;border-radius:6px;padding:6px 12px;margin:6px 4px 0 0">清除轨迹</button>
<div style="color:#64748B;font-size:12px;margin-top:6px">解锁行驶时自动记录（≥1s/≥2m，最多 250 点）；原路返回上传后自动开始 MISSION</div>
</div>
<script>
const cv=document.getElementById('cv'),cx=cv.getContext('2d'),st=document.getElementById('st');
const W0=-2,W1=12,S=cv.width/(W1-W0);
let trail=[],scan=[],grid=null,car=null,origin=null,mode='-',spd=0,ws=null;
let routeWgs=[],fenceWgs=[],fenceEditing=false,fenceActive=false,fenceOut=false,trailPts=0,bleEn=true;
const px=x=>(x-W0)*S, py=y=>cv.height-(y-W0)*S;
function loc(p){if(!origin)return null;
  const x=(p.lon-origin[1])*111320*Math.cos(origin[0]*Math.PI/180),y=(p.lat-origin[0])*111320;
  return{x,y};}
function draw(){
  cx.clearRect(0,0,cv.width,cv.height);
  if(grid){const n=grid.n,r=grid.res;
    for(let j=0;j<n;j++)for(let i=0;i<n;i++){const v=grid.cells[j*n+i];
      if(v>20){cx.fillStyle=v>128?'rgba(248,113,113,'+(0.3+0.7*v/255)+')':'rgba(148,163,184,'+(v/255*0.35)+')';
        cx.fillRect(px(grid.ox+i*r),py(grid.oy+(j+1)*r),r*S+0.5,r*S+0.5);}}}
  const rp=routeWgs.map(loc).filter(Boolean);
  cx.strokeStyle='#34D399';cx.setLineDash([6,4]);cx.lineWidth=2;cx.beginPath();
  rp.forEach((p,i)=>i?cx.lineTo(px(p.x),py(p.y)):cx.moveTo(px(p.x),py(p.y)));cx.stroke();cx.setLineDash([]);
  const fp=fenceWgs.map(loc).filter(Boolean);
  if(fp.length){cx.strokeStyle=fenceOut?'#ef4444':'#f97316';cx.lineWidth=2;cx.beginPath();
    fp.forEach((p,i)=>i?cx.lineTo(px(p.x),py(p.y)):cx.moveTo(px(p.x),py(p.y)));
    if(fp.length>2)cx.closePath();cx.stroke();
    cx.fillStyle=fenceOut?'rgba(239,68,68,0.12)':'rgba(249,115,22,0.08)';if(fp.length>2)cx.fill();}
  cx.strokeStyle='#22d3ee';cx.lineWidth=1.5;cx.beginPath();
  trail.forEach((p,i)=>i?cx.lineTo(px(p.x),py(p.y)):cx.moveTo(px(p.x),py(p.y)));cx.stroke();
  cx.fillStyle='#fbbf24';scan.forEach(p=>cx.fillRect(px(p[0])-1,py(p[1])-1,2.5,2.5));
  if(car){cx.save();cx.translate(px(car.x),py(car.y));cx.rotate(car.h);
    cx.fillStyle='#34D399';cx.beginPath();cx.moveTo(0,-9);cx.lineTo(6,7);cx.lineTo(0,3);cx.lineTo(-6,7);cx.closePath();cx.fill();cx.restore();}
}
function connect(){
  ws=new WebSocket('ws://' + location.hostname + ':' + (location.port==='8080'?'8765':(location.port||'80')) + '/ws');
  ws.onopen=()=>{st.textContent='linked';ws.send(JSON.stringify({cmd:'route.get',seq:1}));bsend('log.info');bsend('speed.cal');bsend('fence.get');bsend('ble.get');};
  ws.onclose=()=>{st.textContent='reconnecting…';setTimeout(connect,2000);};
  ws.onmessage=e=>{const m=JSON.parse(e.data);
    if(m.cmd==='telemetry'){const d=m.data;mode=d.mode;spd=d.speed;
      fenceActive=!!d.fence_active;fenceOut=!!d.fence_out;trailPts=d.trail_pts||0;
      document.getElementById('pst').textContent='轨迹 '+trailPts+' 点';
      document.getElementById('fn').textContent=fenceActive?(fenceOut?'围栏:越界!':'围栏:正常'):'';
      document.getElementById('fn').style.color=fenceOut?'#ef4444':'#34D399';
      document.getElementById('esc').textContent=d.esc_ok?('ESC '+d.esc_v.toFixed(1)+'V '+d.esc_erpm+'eRPM '+Math.round(d.esc_temp)+'°C'):'ESC -';
      if(bleEn)document.getElementById('bls').textContent='已开启 · '+(d.esc_ok?('已连接 '+d.esc_v.toFixed(1)+'V '+d.esc_erpm+'eRPM'):'搜索/连接中');
      if(d.lat&&d.lon){if(!origin)origin=[d.lat,d.lon];
        const x=(d.lon-origin[1])*111320*Math.cos(origin[0]*Math.PI/180),y=(d.lat-origin[0])*111320;
        car={x,y,h:d.heading_deg*Math.PI/180};trail.push([x,y]);if(trail.length>4000)trail.shift();}
      st.textContent=mode+' v='+spd.toFixed(2)+'m/s gps='+(d.gps_valid?d.sats:'-')+' F='+(d.front_mm>=0?d.front_mm:'-')+' R='+(d.rear_mm>=0?d.rear_mm:'-')+'mm';draw();}
    else if(m.event==='scan'){const d=m.data;scan=d.bins.map(b=>{
      const a=d.h+b[0];return [d.x+b[1]*Math.sin(a),d.y+b[1]*Math.cos(a)];});draw();}
    else if(m.event==='grid'){const d=m.data;const bin=atob(d.cells);
      const cells=new Uint8Array(bin.length);for(let i=0;i<bin.length;i++)cells[i]=bin.charCodeAt(i);
      grid={n:d.n,res:d.res,ox:d.ox,oy:d.oy,cells};draw();}
    else if(m.cmd==='route.get'&&m.ok){routeWgs=m.data.points||[];draw();}
    else if(m.cmd==='fence.get'&&m.ok){fenceWgs=m.data.points||[];fenceActive=!!m.data.enabled;fenceStatus(m.data.uploaded);draw();}
    else if(m.cmd==='fence.set'){fenceStatus(m.data?m.data.uploaded:undefined);draw();}
    else if(m.cmd==='fence.upload'){fenceStatus(true);}
    else if(m.cmd==='fence.clear'){fenceWgs=[];fenceActive=false;fenceOut=false;fenceEditing=false;fenceStatus();draw();}
    else if(m.cmd==='route.retrace'&&m.ok){document.getElementById('pst').textContent='已上传反向航线 '+m.data.count+' 点，等待自动开始…';}
    else if(m.cmd==='trail.clear'){trailPts=0;document.getElementById('pst').textContent='轨迹 0 点';}
    else if(m.event==='fence.upload'){document.getElementById('fst').textContent=(m.data&&m.data.ok)?'围栏已加载，HOLD 动作即将生效':'围栏上传失败';}
    else if(m.event==='route.upload'){document.getElementById('pst').textContent=(m.data&&m.data.ok?'航线上传成功':'航线上传失败')+(m.data&&m.data.auto?' · 自动开始':'');}
    else if(m.cmd==='log.info'&&m.ok){const d=m.data;
      document.getElementById('bs').textContent=(d.enabled?'已开启':'已关闭')+' · '+(d.mounted?'已挂载':'未挂载')+' · boot '+d.boot+' · '+Math.round((d.total||0)/1024)+'KB';}
    else if(m.cmd==='log.set'||m.cmd==='log.clear'){setTimeout(()=>bsend('log.info'),300);}
    else if(m.cmd==='speed.cal'&&m.ok){const d=m.data,bins=(d.bins||[]).slice().sort((a,b)=>a.esc-b.esc);
      document.getElementById('scs').textContent='样本 '+(d.samples||0)+' · 最近 '+(d.last||0).toFixed(2)+' m/s';
      document.getElementById('sct').textContent=bins.map(b=>(b.off>0?'前进 ':'倒车 ')+b.esc+'µs: '+b.speed.toFixed(2)+' m/s ×'+b.n).join('\n')||'（空）';}
    else if(m.cmd==='speed.clear'){setTimeout(scRefresh,300);}
    else if(m.cmd==='ble.get'&&m.ok){bleStatus(m.data);}
    else if(m.cmd==='ble.set'&&m.ok){bleStatus({enabled:m.data.enabled,valid:false});setTimeout(()=>bsend('ble.get'),500);}};
}
function bsend(cmd,data){if(ws&&ws.readyState===1)ws.send(JSON.stringify({cmd:cmd,seq:(Date.now()&0x7fff),data:data||{}}));}
function bbSet(on){bsend('log.set',{enabled:on});}
function bbClear(){if(confirm('清空黑匣子日志？'))bsend('log.clear');}
function scRefresh(){bsend('speed.cal');}
function scClear(){if(confirm('清空测速标定表？'))bsend('speed.clear');}
function bleSet(on){
  if(!on&&!confirm('关闭电调蓝牙？\nESP32 将断开电调并停止扫描，把 BLE 让给手机 SNAIL ESC App。'))return;
  bsend('ble.set',{enabled:on});
}
function bleStatus(d){
  bleEn=!!d.enabled;
  document.getElementById('bls').textContent=bleEn?
    ('已开启'+(d.valid?' · 已连接 '+d.v.toFixed(1)+'V '+d.erpm+'eRPM '+d.frames+'帧':' · 搜索/连接中')):
    '已关闭 · BLE 已让给手机 App';
  document.getElementById('bls').style.color=d.enabled?'#34D399':'#f97316';
}
function fenceStatus(up){
  let s=(fenceEditing?'绘制中 · ':'')+(fenceActive?'已启用':'未启用')+' · '+fenceWgs.length+' 点 · HOLD';
  if(up===true)s+=' · 已上传';
  else if(up===false)s+=' · PX4 未连接，将自动重传';
  document.getElementById('fst').textContent=s;
  const b=document.getElementById('fbtn');
  b.textContent=fenceEditing?'结束绘制':'开始绘制';
  b.style.background=fenceEditing?'#f97316':'#334155';
}
function fenceMode(){fenceEditing=!fenceEditing;fenceStatus();}
function fenceUndo(){fenceWgs.pop();fenceStatus();draw();}
function fenceUpload(){
  if(fenceWgs.length<3){alert('至少需要 3 个顶点');return;}
  if(!origin){alert('等待 GPS 定位后才能绘制围栏');return;}
  bsend('fence.set',{points:fenceWgs,coordinate:'wgs84',action:2});
}
function fenceClear(){if(confirm('解除并清除围栏？'))bsend('fence.clear');}
function retrace(){if(confirm('上传反向轨迹并立即开始 MISSION？\n请确认车辆已停止、周围安全'))bsend('route.retrace');}
function trailClear(){if(confirm('清除已记录的轨迹？'))bsend('trail.clear');}
cv.addEventListener('click',e=>{
  if(!fenceEditing)return;
  if(!origin){alert('等待 GPS 定位后才能绘制围栏');return;}
  const r=cv.getBoundingClientRect();
  const cx0=(e.clientX-r.left)*cv.width/r.width, cy0=(e.clientY-r.top)*cv.height/r.height;
  const x=cx0/S+W0, y=(cv.height-cy0)/S+W0;
  const lat=origin[0]+y/111320;
  const lon=origin[1]+x/(111320*Math.cos(origin[0]*Math.PI/180));
  fenceWgs.push({lat,lon});fenceStatus();draw();
});
function ota(){
  const f=document.getElementById('fw').files[0],om=document.getElementById('om');
  if(!f){om.textContent='先选择 .bin 固件文件';return;}
  if(!confirm('刷写 '+f.name+'（'+f.size+' 字节）？\n期间车辆须静止、勿断电'))return;
  const x=new XMLHttpRequest();
  x.open('PUT','/ota');
  x.upload.onprogress=e=>{if(e.lengthComputable)om.textContent='上传 '+Math.round(e.loaded/e.total*100)+'%';};
  x.onload=()=>{if(x.status===200){om.textContent='刷写成功，重启中…8秒后自动刷新';setTimeout(()=>location.reload(),8000);}
    else om.textContent='失败: '+x.responseText;};
  x.onerror=()=>om.textContent='上传失败（连接中断）';
  om.textContent='开始上传…';x.send(f);
}
if(location.port==='8080')document.getElementById('ota').style.display='none';
connect();
</script></body></html>)HTML";

}  // namespace rc