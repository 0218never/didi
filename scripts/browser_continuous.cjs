'use strict';
const {chromium}=require('../outputs/browser-tools/node_modules/playwright');
const {spawn}=require('node:child_process');
const fs=require('node:fs');
const path=require('node:path');
const root=path.resolve(__dirname,'..'),out=path.join(root,'outputs');
const port=8881,base='http://127.0.0.1:'+port;
const report={started:new Date().toISOString(),checks:[],consoleErrors:[],pageErrors:[],failedRequests:[],serverLog:''};
const sleep=ms=>new Promise(r=>setTimeout(r,ms));
function check(name,value,detail){report.checks.push({name,passed:!!value,detail});if(!value)throw Error(name+': '+JSON.stringify(detail));}
async function api(route,body){const response=await fetch(base+route,body===undefined?{}:{method:'POST',headers:{'Content-Type':'application/json'},body:JSON.stringify(body)});const data=await response.json();if(!response.ok)throw Error(route+' '+response.status+' '+JSON.stringify(data));return data;}
async function until(fn,timeout=20000){const start=Date.now();while(Date.now()-start<timeout){const value=await fn();if(value)return value;await sleep(150);}throw Error('condition timeout');}
function freePoint(state,p){const sc=state.urban_scene,c=state.planner.radius_m,maxAlt=state.planner.max_altitude_m,eps=1e-9;if(!Array.isArray(p)||p.length!==3||p.some(v=>!Number.isFinite(v)))return false;if(p[0]<-eps||p[0]>sc.width+eps||p[1]<-eps||p[1]>sc.height+eps||p[2]<-eps||p[2]>maxAlt+eps)return false;return !(sc.buildings||[]).some(b=>p[0]>=b.x-c-eps&&p[0]<=b.x+b.width+c+eps&&p[1]>=b.y-c-eps&&p[1]<=b.y+b.depth+c+eps&&p[2]>=-c-eps&&p[2]<=b.height+c+eps);}
function findNearbyDestination(state,origin){for(const offset of [[1.25,0,0],[-1.25,0,0],[0,1.25,0],[0,-1.25,0],[1.25,1.25,0],[-1.25,1.25,0],[0,0,.5],[0,0,-.5],[.75,0,0],[-.75,0,0]]){const p=origin.map((v,i)=>v+offset[i]);if(freePoint(state,p))return p;}for(let x=.5;x<state.urban_scene.width;x+=.5)for(let y=.5;y<state.urban_scene.height;y+=.5){const p=[x,y,origin[2]];if(freePoint(state,p)&&Math.hypot(p[0]-origin[0],p[1]-origin[1])>1)return p;}return null;}
(async()=>{let browser,server;try{
fs.mkdirSync(out,{recursive:true});
server=spawn(process.env.PYTHON||'python',['run_session_server.py','--port',String(port),'--scene','scenarios/urban_demo.json','--map-mode','continuous','--trajectory','catmull_rom','--max-altitude','20','--hz','6','--drones','3'],{cwd:root,windowsHide:true,stdio:['ignore','pipe','pipe']});
server.on('error',e=>report.serverLog+=e.message);for(const stream of [server.stdout,server.stderr])stream.on('data',s=>report.serverLog+=s);
await until(async()=>{try{return await api('/api/state')}catch{return false}},20000);
browser=await chromium.launch({executablePath:'C:/Program Files (x86)/Microsoft/Edge/Application/msedge.exe',headless:true,args:['--use-angle=swiftshader','--enable-webgl','--no-sandbox']});
const page=await browser.newPage({viewport:{width:1512,height:1080},deviceScaleFactor:1});
page.on('console',m=>{if(m.type()==='error')report.consoleErrors.push({text:m.text(),location:m.location()})});page.on('pageerror',e=>report.pageErrors.push(e.message));page.on('requestfailed',r=>{if(!r.url().includes('/api/stream'))report.failedRequests.push({url:r.url(),error:r.failure()})});page.on('response',r=>{if(r.status()>=400&&r.url().includes('/static/'))report.failedRequests.push({url:r.url(),status:r.status()})});
await page.goto(base,{waitUntil:'domcontentloaded'});await page.waitForFunction(()=>document.querySelector('#fleet').textContent!=='—');
await until(()=>page.evaluate(()=>window.__simulationView?.renderedPositions.length>0&&getComputedStyle(document.querySelector('#city')).display!=='none'),20000);
const state0=await api('/api/state');
check('continuous service state and world positions loaded',state0.map_mode==='continuous'&&state0.mode==='3d'&&state0.planner?.coordinate_space==='world_m'&&!('grid' in state0)&&!('obstacles' in state0)&&state0.drones.every(d=>d.world_position?.length===3)&&state0.drones.some(d=>d.world_position.some(v=>!Number.isInteger(v))),{mode:state0.mode,map_mode:state0.map_mode,planner:{coordinate_space:state0.planner?.coordinate_space,max_altitude_m:state0.planner?.max_altitude_m,radius_m:state0.planner?.radius_m},drones:state0.drones.map(d=>({drone_id:d.drone_id,position:d.position,world_position:d.world_position}))});
const ui=await page.evaluate(()=>({scene:document.querySelector('#scene-label').textContent,orderLabel:document.querySelector('#order-coords-label')?.textContent,steps:['ox','oy','oz','dx','dy','dz'].map(id=>document.getElementById(id).step),maxes:['ox','oy','oz','dx','dy','dz'].map(id=>document.getElementById(id).max),obstacleDisabled:['add-obstacle','remove-obstacle','clear-obstacles'].map(id=>document.getElementById(id).disabled),obstacleInputsDisabled:['bx','by','bz'].map(id=>document.getElementById(id).disabled),hintHidden:document.getElementById('obstacle-hint').hidden,mapMode:window.__simulationView.mapMode}));
check('continuous UI label and world coordinate inputs',/连续/.test(ui.scene)&&!/体素/.test(ui.scene)&&/连续世界坐标/.test(ui.orderLabel||'')&&ui.steps.every(s=>s==='any')&&ui.mapMode==='continuous',ui);
check('obstacle controls disabled with continuous hint',ui.obstacleDisabled.every(Boolean)&&ui.obstacleInputsDisabled.every(Boolean)&&ui.hintHidden===false,ui);
const rendered0=await page.evaluate(()=>window.__simulationView.renderedPositions);
check('rendered drones match continuous world positions',rendered0.length===state0.drones.length&&rendered0.every(r=>{const d=state0.drones.find(q=>q.drone_id===r.drone_id);return d&&r.position.every((v,i)=>Math.abs(v-d.world_position[i])<1e-6)}),{rendered:rendered0,drones:state0.drones.map(d=>({drone_id:d.drone_id,world_position:d.world_position}))});
check('continuous session runs with catmull_rom trajectory in world coordinates',state0.planner?.trajectory==='catmull_rom',{trajectory:state0.planner?.trajectory,dynamics:state0.planner?.dynamics});
await page.evaluate(()=>{window.__curveSamples=[];let running=true;window.__stopCurveSampling=()=>{running=false};function sample(){if(!running)return;const v=window.__simulationView;window.__curveSamples.push({time:performance.now(),tick:v.lastRenderedTick,frame:v.activeFrame,positions:v.renderedPositions});requestAnimationFrame(sample)}requestAnimationFrame(sample)});
// Selected order through the form, using decimal world coordinates.
const origin=state0.drones[0].world_position.slice(),destination=findNearbyDestination(state0,origin);
check('free nearby continuous destination discovered',!!destination,{origin,destination});
async function fill(prefix,p){for(let i=0;i<3;i++)await page.locator('#'+prefix+['x','y','z'][i]).fill(String(p[i]));}
await fill('o',origin);await fill('d',destination);await page.locator('#reward').fill('3');
const orderRequest=page.waitForRequest(r=>r.url()===base+'/api/orders'&&r.method()==='POST');
const orderResponse=page.waitForResponse(r=>r.url()===base+'/api/orders'&&r.request().method()==='POST');
await page.locator('#order-form button[type=submit]').click();
const payload=JSON.parse((await orderRequest).postData());
const orderResult=await (await orderResponse).json();
check('selected order submits continuous world coordinates',Array.isArray(payload.origin)&&payload.origin.length===3&&payload.origin.every((v,i)=>Math.abs(v-origin[i])<1e-9)&&Array.isArray(payload.destination)&&payload.destination.length===3&&payload.destination.every((v,i)=>Math.abs(v-destination[i])<1e-9)&&payload.origin.every(Number.isFinite)&&payload.destination.every(Number.isFinite),{payload,origin,destination});
check('selected continuous order accepted',orderResult.task_id!=null&&orderResult.status==='queued',orderResult);
let progress=null,selectedOrder=null;
for(let i=0;i<40;i++){const stepped=await api('/api/control',{action:'step',ticks:1});progress=stepped.state;selectedOrder=(progress.orders||[]).find(o=>o.task_id===orderResult.task_id);if(selectedOrder?.status==='completed')break;}
check('continuous order progresses few steps and completes',progress.tick>state0.tick&&selectedOrder?.status==='completed',{taskId:orderResult.task_id,tick:progress.tick,status:selectedOrder?.status,order:selectedOrder});
const sceneBounds={width:state0.urban_scene.width,height:state0.urban_scene.height,maxAltitude:state0.planner.max_altitude_m};
function chordDeviation(curve){const a=curve[0],b=curve.at(-1),ab=b.map((v,i)=>v-a[i]),len=ab.reduce((s,v)=>s+v*v,0);let worst=0;for(const p of curve.slice(1,-1)){const t=len?p.reduce((s,v,i)=>s+(v-a[i])*ab[i],0)/len:0;const q=a.map((v,i)=>v+ab[i]*t);worst=Math.max(worst,Math.hypot(...p.map((v,i)=>v-q[i])));}return worst}
// A second order crosses the demo scene so the Catmull-Rom curve actually bends.
const curveOrigin=progress.drones[0].world_position.slice(),curveDestination=[5.0,7.0,3.0];
check('free curved-route destination discovered',freePoint(state0,curveDestination),{curveOrigin,curveDestination});
await api('/api/control',{action:'speed',hz:1});
const curveOrder=await api('/api/orders',{origin:curveOrigin,destination:curveDestination,reward:3});
check('curved-route order accepted',curveOrder.task_id!=null&&curveOrder.status==='queued',curveOrder);
let curveProgress=null;
for(let i=0;i<8;i++){curveProgress=(await api('/api/control',{action:'step',ticks:1})).state;}
const apiCurveEntries=curveProgress.motion_frames.flatMap(frame=>frame.drones.filter(d=>Array.isArray(d.curve)).map(d=>({tick:frame.tick,...d})));
const bentEntries=apiCurveEntries.filter(e=>chordDeviation(e.curve)>1e-6);
check('continuous motion_frames include curved catmull_rom world-coordinate curves',apiCurveEntries.length>0&&bentEntries.length>0&&apiCurveEntries.every(e=>e.curve.length===16&&e.curve[0].every((v,i)=>Math.abs(v-e.from[i])<1e-9)&&e.curve.at(-1).every((v,i)=>Math.abs(v-e.to[i])<1e-9)&&e.curve.every(p=>p.length===3&&p.every(Number.isFinite)&&p[0]>=-1e-6&&p[0]<=sceneBounds.width+1e-6&&p[1]>=-1e-6&&p[1]<=sceneBounds.height+1e-6&&p[2]>=-1e-6&&p[2]<=sceneBounds.maxAltitude+1e-6)),{curveEntries:apiCurveEntries.length,bentEntries:bentEntries.length,sample:bentEntries[0]||apiCurveEntries[0],sceneBounds});
await until(()=>page.evaluate(t=>!window.__simulationView.activeFrame&&window.__simulationView.queuedTicks.length===0&&window.__simulationView.lastRenderedTick===t,curveProgress.tick),30000);
const curveSamples=await page.evaluate(()=>{window.__stopCurveSampling?.();return window.__curveSamples||[]});
function distanceToPolyline(p,curve){let best=Infinity;for(let i=0;i<curve.length-1;i++){const a=curve[i],b=curve[i+1],dx=b[0]-a[0],dy=b[1]-a[1],dz=b[2]-a[2],len=dx*dx+dy*dy+dz*dz;let t=len?((p[0]-a[0])*dx+(p[1]-a[1])*dy+(p[2]-a[2])*dz)/len:0;t=Math.max(0,Math.min(1,t));const q=[a[0]+dx*t,a[1]+dy*t,a[2]+dz*t];best=Math.min(best,Math.hypot(p[0]-q[0],p[1]-q[1],p[2]-q[2]))}return best}
let curvedSamples=0,curvedInterior=0,curvedBentSamples=0,maxCurveDeviation=0;
for(const sample of curveSamples){const curved=(sample.frame?.drones||[]).filter(d=>Array.isArray(d.curve)&&d.curve.length>=2);if(!curved.length)continue;curvedSamples++;if(curved.some(d=>chordDeviation(d.curve)>1e-6))curvedBentSamples++;for(const d of curved){const rendered=sample.positions.find(p=>p.drone_id===d.drone_id);if(!rendered)continue;const deviation=distanceToPolyline(rendered.position,d.curve);maxCurveDeviation=Math.max(maxCurveDeviation,deviation);const toFrom=Math.hypot(...rendered.position.map((v,i)=>v-d.from[i])),toTo=Math.hypot(...rendered.position.map((v,i)=>v-d.to[i]));if(toFrom>1e-3&&toTo>1e-3)curvedInterior++;}}
check('continuous page animates drones along bent catmull_rom world-coordinate curves',curvedSamples>0&&curvedBentSamples>0&&curvedInterior>0&&maxCurveDeviation<1e-3,{samples:curveSamples.length,curvedSamples,curvedBentSamples,curvedInterior,maxCurveDeviation});
await api('/api/control',{action:'speed',hz:6});
await page.waitForFunction(taskId=>document.querySelector('#order-count').textContent!=='0 个订单'&&document.querySelector('#scene-label').textContent.includes('连续'),orderResult.task_id);
// Random order through the UI; the form reset runs random free-point sampling in world coordinates.
const randomRequest=page.waitForRequest(r=>r.url()===base+'/api/orders'&&r.method()==='POST');
const randomResponse=page.waitForResponse(r=>r.url()===base+'/api/orders'&&r.request().method()==='POST');
await page.locator('#random').click();
const randomPayload=JSON.parse((await randomRequest).postData());
const randomResult=await (await randomResponse).json();
check('random order submits continuous world coordinates',randomPayload.origin.length===3&&randomPayload.destination.length===3&&[...randomPayload.origin,...randomPayload.destination].every(v=>Number.isFinite(v))&&freePoint(state0,randomPayload.origin)&&freePoint(state0,randomPayload.destination),randomPayload);
check('random continuous order accepted',randomResult.task_id!=null&&randomResult.status==='queued',randomResult);
await api('/api/control',{action:'step',ticks:3});
const afterRandom=await api('/api/state'),randomOrder=(afterRandom.orders||[]).find(o=>o.task_id===randomResult.task_id);
check('random continuous order has valid state after steps',afterRandom.tick>=progress.tick+3&&randomOrder&&['waiting','to_pickup','delivering','completed'].includes(randomOrder.status),{taskId:randomResult.task_id,tick:afterRandom.tick,status:randomOrder?.status});
await page.locator('#routes').selectOption('all');await sleep(700);
const debug=await page.evaluate(()=>({trail:window.__simulationView.trailPoints,rendered:window.__simulationView.renderedPositions,lines:window.__simulationView.routeLineCount,mapMode:window.__simulationView.mapMode,label:document.querySelector('#scene-label').textContent}));
check('continuous trails, routes and rendered positions use world coordinates',debug.mapMode==='continuous'&&debug.trail.every(d=>d.points.length<=128&&d.points.every(p=>p.length===3&&p.every(Number.isFinite)))&&debug.trail.some(d=>d.points.length>1)&&debug.trail.every(d=>d.points.every(p=>p[0]>=0&&p[0]<=state0.urban_scene.width+1e-6&&p[1]>=0&&p[1]<=state0.urban_scene.height+1e-6&&p[2]>=0&&p[2]<=state0.planner.max_altitude_m+1e-6))&&debug.rendered.length===state0.drones.length&&debug.lines>0,debug);
const obstacleStatus=await fetch(base+'/api/obstacles',{method:'POST',headers:{'Content-Type':'application/json'},body:JSON.stringify({add:[[1,1,1]]})}).then(r=>r.status);
check('continuous service rejects voxel obstacle updates',obstacleStatus===400,obstacleStatus);
await page.screenshot({path:path.join(out,'urban_continuous_dashboard.png'),fullPage:true});
const fallbackPage=await browser.newPage({viewport:{width:1200,height:900}}),fallbackErrors=[];
fallbackPage.on('pageerror',e=>fallbackErrors.push(e.message));
await fallbackPage.route('**/static/three.module.js',r=>r.fulfill({status:503,body:'deliberate continuous fallback test'}));
await fallbackPage.goto(base,{waitUntil:'domcontentloaded'});
await fallbackPage.waitForFunction(()=>getComputedStyle(document.querySelector('#map')).display!=='none'&&document.querySelector('#message').textContent.includes('二维连续地图回退'));
await fallbackPage.waitForFunction(()=>document.querySelectorAll('#map circle').length>0);
const fallbackInfo=await fallbackPage.evaluate(()=>({buildings:document.querySelectorAll('#map rect').length,drones:document.querySelectorAll('#map circle').length,label:document.querySelector('#scene-label').textContent}));
check('continuous 2D fallback renders world-coordinate scene',fallbackInfo.buildings===state0.urban_scene.buildings.length&&fallbackInfo.drones===state0.drones.length&&fallbackErrors.length===0&&fallbackInfo.label.includes('连续'),{fallbackInfo,fallbackErrors});
await fallbackPage.close();
check('no console errors',report.consoleErrors.length===0,report.consoleErrors);
check('no page errors',report.pageErrors.length===0,report.pageErrors);
check('no failed module requests',report.failedRequests.length===0,report.failedRequests);
report.passed=true;
}catch(e){report.passed=false;report.error=e.stack;process.exitCode=1;}finally{if(browser)await browser.close();if(server&&!server.killed)server.kill();report.finished=new Date().toISOString();fs.writeFileSync(path.join(out,'browser_continuous.json'),JSON.stringify(report,null,2));console.log(JSON.stringify(report,null,2));}})();
