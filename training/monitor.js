'use strict';
const byId = id => document.getElementById(id);
const setText = (id, text) => { byId(id).textContent = text; };
const number = (value, digits=0) => Number.isFinite(value) ? value.toLocaleString(undefined, {maximumFractionDigits:digits}) : '—';
const duration = seconds => !Number.isFinite(seconds) ? '—' : seconds < 60 ? `${Math.round(seconds)} s` : `${Math.floor(seconds / 60)} min ${Math.round(seconds % 60)} s`;
const stateLabels = {queued:'Queued', running:'In progress', quiet:'No recent logs', completed:'Completed', failed:'Failed'};
let snapshot = null, selected = 0, userSelected = false, paused = false, busy = false;
const svgNS = 'http://www.w3.org/2000/svg';
function svgElement(tag, attributes, content) {
  const node = document.createElementNS(svgNS, tag);
  Object.entries(attributes || {}).forEach(([key,value]) => node.setAttribute(key, String(value)));
  if(content !== undefined) node.textContent = content;
  return node;
}
function chart(run) {
  const host = byId('chart'), key = byId('metric').value;
  const width = Math.max(270, host.clientWidth), height = host.clientHeight;
  const plot = {left:48, right:14, top:12, bottom:40};
  const svg = svgElement('svg', {viewBox:`0 0 ${width} ${height}`, role:'img'});
  svg.append(svgElement('title', {}, `${run.label}: ${key === 'actionLoss' ? 'action' : 'total'} loss by training update`));
  host.replaceChildren(svg);
  const points = run.metrics.filter(p => Number.isFinite(p[key]));
  if(!points.length) {
    svg.append(svgElement('text', {x:width/2,y:height/2,'text-anchor':'middle'}, run.status === 'queued' ? 'Queued · starts after the Cartesian run' : 'Waiting for the first loss sample'));
    return;
  }
  const maxY = Math.max(0.01,...points.map(p => p[key]))*1.08;
  const maxX = Math.min(run.target,Math.max(100, Math.ceil(run.iteration/100)*100));
  const x = value => plot.left + value/maxX*(width-plot.left-plot.right);
  const y = value => height-plot.bottom-value/maxY*(height-plot.top-plot.bottom);
  for(let tick=0;tick<=4;tick++) {
    const value=maxY*tick/4, yy=y(value);
    svg.append(svgElement('line',{x1:plot.left,y1:yy,x2:width-plot.right,y2:yy,class:'grid'}));
    svg.append(svgElement('text',{x:plot.left-8,y:yy+4,'text-anchor':'end'},value.toFixed(value>=10?0:1)));
  }
  const ticks = width < 450 ? 2 : 4;
  for(let tick=0;tick<=ticks;tick++) {
    const value=maxX*tick/ticks;
    svg.append(svgElement('text',{x:x(value),y:height-19,'text-anchor':'middle'},number(value)));
  }
  svg.append(svgElement('text',{x:width/2,y:height-1,'text-anchor':'middle'},'Training update'));
  const train=points.filter(p=>p.split==='train'), validation=points.filter(p=>p.split==='validation');
  const draw=(data,css) => { if(data.length) svg.append(svgElement('polyline',{points:data.map(p=>`${x(p.iteration)},${y(p[key])}`).join(' '),class:css})); };
  draw(train,'train');
  draw(train.map((p,i)=>({...p,[key]:train.slice(Math.max(0,i-4),i+1).reduce((s,v)=>s+v[key],0)/Math.min(i+1,5)})),'smooth');
  draw(validation,'validation');
  validation.forEach(p=>{
    const dot=svgElement('circle',{cx:x(p.iteration),cy:y(p[key]),r:4,class:'point'});
    dot.append(svgElement('title',{},`Update ${p.iteration}: ${p[key].toFixed(4)} · mean of ${p.samples} held-out windows`));
    svg.append(dot);
  });
}
function renderSelected() {
  if(!snapshot) return;
  const run=snapshot.runs[selected], metric=byId('metric').value;
  snapshot.runs.forEach((_,i)=>byId(`run${i}`).setAttribute('aria-pressed', String(i===selected)));
  setText('chartTitle',run.label);
  const statusText = run.status==='running' ? `Update ${number(run.iteration)} of ${number(run.target)} · latest log ${duration(run.logAgeSeconds)} ago`
    : run.status==='quiet' ? `No log update for ${duration(run.logAgeSeconds)}. The process may be validating, saving, or stalled; completion is not confirmed.`
    : run.status==='failed' ? `Run ended with exit code ${run.exitCode}. See the log below.`
    : run.status==='completed' ? 'Training process completed successfully. Policy evaluation is a separate step.'
    : 'Queued after the Cartesian experiment to share the same GPU.';
  setText('runStatus',statusText);
  const train=run.metrics.filter(p=>p.split==='train').at(-1), val=run.metrics.filter(p=>p.split==='validation').at(-1);
  setText('trainLoss', train ? number(train[metric],4) : '—');
  setText('valLoss',val ? `${number(val[metric],4)} · update ${val.iteration} (${val.samples}/16)` : '—');
  setText('speed', Number.isFinite(run.secondsPerUpdate) ? `${run.secondsPerUpdate.toFixed(2)} s` : '—');
  setText('eta',run.status==='running' ? `≈ ${duration(run.remainingUpdateSeconds)}` : '—');
  setText('hostMemory',Number.isFinite(run.hostRssBytes)
    ? `Training host RAM ${number(run.hostRssBytes/2**30,2)} GiB · WSL available ${number(run.hostAvailableBytes/2**30,1)} GiB · process swap ${number(run.hostSwapBytes/2**30,2)} GiB · sampled at update ${run.hostSampleIteration}`
    : 'Host RAM was not recorded for this attempt.');
  setText('checkpoint',run.checkpoint ? `Latest checkpoint metadata: ${run.checkpoint}` : 'No checkpoint metadata recorded yet. Checkpoints are scheduled every 250 updates.');
  setText('log',run.recentLog.join('\n') || 'No log yet.');
  byId('alerts').replaceChildren();
  if(run.status==='failed') {
    const notice=document.createElement('p'); notice.className='notice failure'; notice.textContent='Training stopped with an error. Recent log entries are available below.'; byId('alerts').append(notice);
  }
  if(run.alerts.length) {
    const details=document.createElement('details'), summary=document.createElement('summary'), pre=document.createElement('pre');
    summary.textContent=`Recent warnings / errors (${run.alerts.length})`; pre.textContent=run.alerts.join('\n'); details.append(summary,pre); byId('alerts').append(details);
  }
  chart(run);
}
function render(data) {
  snapshot=data;
  if(!userSelected) { const active=data.runs.findIndex(r=>r.status==='running'||r.status==='quiet'||r.status==='failed'); if(active>=0)selected=active; }
  const d=data.download, g=data.gpu;
  setText('download',d.complete ? `${number(d.bytes/1e9,1)} GB · verified` : `${number(d.verified)} files verified`);
  setText('downloadDetail',`${number(d.verified)} files · stored on D: · ${d.complete?'download complete':'verification in progress'}`);
  setText('conversion',data.conversion.complete ? `${number(data.conversion.frames)} frames` : 'Waiting');
  setText('conversionDetail',`${number(data.conversion.windows)} training windows · FK conversion ${data.conversion.complete?'complete':'pending'}`);
  setText('memory',Number.isFinite(g.usedMiB) ? `${number(g.usedMiB/1024,1)} / ${number(g.totalMiB/1024,1)} GiB` : 'Unavailable');
  setText('gpuDetail',g.issue || `${number(g.utilization)}% GPU · ${number(g.temperatureC)}°C · ${number(g.powerW,0)} W`);
  byId('memory').title=g.name;
  data.runs.forEach((run,i)=>{
    setText(`status${i}`,stateLabels[run.status]); byId(`status${i}`).dataset.state=run.status;
    setText(`progress${i}`,`${number(run.iteration)} / ${number(run.target)}`); byId(`bar${i}`).value=run.iteration;
    setText(`detail${i}`,run.status==='queued'?'Queued · shares GPU after the first run':run.status==='completed'?'Training complete · evaluation remains':`${number(run.iteration/run.target*100,1)}% · ${stateLabels[run.status].toLowerCase()}`);
  });
  setText('campaign',data.campaign.join('\n'));
  const paths=byId('paths'); paths.replaceChildren();
  [['Source dataset',data.sourceDirectory],['Cartesian labels',data.datasetRoot],['Experiment',data.experimentRoot],['Source revision',d.revision],['GPU',g.name]].forEach(([label,value])=>{
    const dt=document.createElement('dt'),dd=document.createElement('dd');dt.textContent=label;dd.textContent=value;paths.append(dt,dd);
  });
  setText('lastUpdate',`Sampled ${new Date(data.generatedAt).toLocaleTimeString([], {hour:'2-digit',minute:'2-digit',second:'2-digit',timeZone:'America/New_York'})} ET`);
  renderSelected();
}
async function refresh() {
  if(paused||busy) return;
  busy=true;
  try {
    const response=await fetch('/api/progress',{cache:'no-store',signal:AbortSignal.timeout(4000)});
    if(!response.ok) throw new Error(`Monitor returned HTTP ${response.status}`);
    const data=await response.json(); render(data);
    const stale=Date.now()-data.generatedAt>20000;
    byId('error').hidden=!stale;
    if(stale)setText('error','Monitor data is stale. Showing the last collected snapshot.');
    setText('connection',stale?'Stale snapshot':'Live · every 5 seconds');
  } catch(error) {
    byId('error').hidden=false;setText('error',`Monitor disconnected; displayed values are retained. ${error.message}`);setText('connection','Disconnected');
  } finally {busy=false;}
}
[0,1].forEach(i=>byId(`run${i}`).addEventListener('click',()=>{selected=i;userSelected=true;renderSelected();}));
byId('metric').addEventListener('change',renderSelected);
byId('pause').addEventListener('click',()=>{paused=!paused;byId('pause').textContent=paused?'Resume refresh':'Pause refresh';byId('pause').setAttribute('aria-pressed',String(paused));setText('connection',paused?'Refresh paused':'Reconnecting…');if(!paused)refresh();});
new ResizeObserver(()=>{if(snapshot)chart(snapshot.runs[selected]);}).observe(byId('chart'));
refresh();setInterval(refresh,5000);
