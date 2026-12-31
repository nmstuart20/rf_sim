// Scenario data stays in authored form. The server expands library items at lint time.
import {mountsFor, assignments, editMounts, applyMounts} from './mounts.mjs';
import {CONFIDENCE, METERS_PER_DEGREE, trackTargets, trackScale, hitTrack} from './tracks.mjs';

const $ = id => document.getElementById(id);
function el(parent, tag, text = '', cls = '') {
  const node = document.createElement(tag);
  node.className = cls;
  node.textContent = text;
  parent.append(node);
  return node;
}
function button(parent, text, fn, cls) {
  const b = el(parent, 'button', text, cls);
  b.onclick = fn;
  return b;
}
function post(data) {
  return {method:'POST', headers:{'Content-Type':'application/json'}, body:JSON.stringify(data)};
}
// Retain the source digits of long-run picoseconds and sample indices when
// the browser supports JSON.parse source context. Never resubmit display values.
function parse(text) {
  return JSON.parse(text, (key, value, context) =>
    Number.isInteger(value) && !Number.isSafeInteger(value) && context?.source
      ? context.source : value);
}
async function api(url, options) {
  const response = await fetch(url, options);
  if (!response.ok) throw Error(await response.text());
  return parse(await response.text());
}
function tab(name) {
  for (const [id, pane] of [['live','monitor'],['log','report'],['source','toml']]) {
    $(id).classList.toggle('active', name === id);
    $(pane).hidden = name !== id;
  }
  $('panel').scrollTop = 0;
}
for (const id of ['live','log','source']) $(id).onclick = () => tab(id);
$('expand').onclick = () => $('workspace').classList.toggle('expanded');
function report(text) {
  $('report').textContent = text;
  tab('log');
}
let config, defs, draft, selected, mode = 'select';
const canvas = document.querySelector('canvas');
const ctx = canvas.getContext('2d');
const wrap = x => ((x + 540) % 360) - 180;
const clamp = (v, a, b) => Math.max(a, Math.min(b, v));
let lat = 52, lon = 0, scale = 500, w, h, relief, generation = 0, debounce;
const aspect = () => Math.max(.08, Math.cos(lat*Math.PI/180));
const xy = p => [w/2 + wrap(p.lon-lon)*scale*aspect(), h/2 - (p.lat-lat)*scale];
const point = (x,y) => ({lat:+clamp(lat+(h/2-y)/scale,-90,90).toFixed(6),
  lon:+wrap(lon+(x-w/2)/scale/aspect()).toFixed(6)});
const route = p => p.trajectory?.waypoints ?? [];
const positions = p => [p.position,...route(p)];
const attached = (p, kind) => draft[kind].filter(e => e.platform === p.name);
function role(p) {
  if (attached(p,'receivers').length) return 'rx';
  if (p.template === 'ssr_site' || attached(p,'emitters').some(e => e.preset?.startsWith('ssr_'))) return 'ssr';
  return p.trajectory || p.template?.startsWith('generic_') ? 'air' : 'site';
}
const symbols = {rx:'◎', ssr:'◆', air:'✈', site:'●'};
const colors = {rx:'#65efbc', ssr:'#ffbc6e', air:'#74cfff', site:'#b5cddc'};
// Positions that a receiver reports to the server, by track. Display only.
const tracks = new Map();
const trackColors = ['#ff8fd0','#ffe066','#c9a7ff','#ff9f80'];
let nextFix = 0, listener = 0;
async function pollFixes(id) {
  if (id!==listener) return;
  try {
    const page = await api('/api/positions/'+nextFix);
    if (id!==listener) return;
    let changed = page.fixes.length > 0;
    // Fixes before `first` are gone: a new run began, or the server's list is full.
    for (const [name,track] of tracks) {
      const keep = page.from < nextFix ? track.fixes.length : track.fixes.findIndex(f => f.n >= page.first);
      if (keep !== 0) { track.fixes.splice(0, keep < 0 ? track.fixes.length : keep); changed = true; }
      if (!track.fixes.length) tracks.delete(name);
    }
    page.fixes.forEach((fix,i) => {
      if (!tracks.has(fix.track)) {
        const used = [...tracks.values()].map(t => t.color);
        const color = trackColors.find(c => !used.includes(c)) ?? trackColors[tracks.size % trackColors.length];
        tracks.set(fix.track,{color,fixes:[]});
      }
      tracks.get(fix.track).fixes.push({...fix,n:page.from+i});
    });
    nextFix = page.next;
    if (changed) redrawTracks();
    showFixes(page);
  } catch(e) { if (id===listener) $('fixes').textContent = 'Positions: '+e.message }
  setTimeout(pollFixes,500,id);
}
// Keep the menu stable while points update, including while the menu is open.
const trackMenu=$('track');
let targetKeys=[];
function refreshTargets() {
  const targets=trackTargets(draft.platforms,flown,tracks);
  const keys=[...targets.keys()];
  if (keys.length!==targetKeys.length || keys.some((k,i)=>k!==targetKeys[i])) {
    const previous=trackMenu.value;
    const platforms=document.createElement('optgroup'), reports=document.createElement('optgroup');
    platforms.label='Platforms';
    reports.label='Receiver tracks';
    for (const key of keys) {
      const group=key.startsWith('platform:')?platforms:reports;
      group.append(new Option(key.slice(key.indexOf(':')+1),key));
    }
    trackMenu.replaceChildren(new Option('Zoom to track',''));
    for (const group of [platforms,reports]) if (group.children.length) trackMenu.append(group);
    trackMenu.value=targets.has(previous)?previous:'';
    targetKeys=keys;
  }
  trackMenu.disabled=!keys.length;
  return targets;
}
function followTrack(key) {
  const p=refreshTargets().get(key);
  if (!p) return;
  trackMenu.value=key;
  tool('select');
  scale=trackScale(p,w,h);
  [lat,lon]=[p.lat,p.lon];
  view();
}
trackMenu.onchange=()=>followTrack(trackMenu.value);
function redrawTracks() {
  const targets=refreshTargets(), p=targets.get(trackMenu.value);
  if (p && (lat!==p.lat || lon!==p.lon)) {
    [lat,lon]=[p.lat,p.lon];
    view();
  } else draw();
}
function showFixes({rejected,error}) {
  const box=$('fixes');
  box.replaceChildren();
  if (!tracks.size) el(box,'span','Listening for positions on UDP '+config.positions);
  for (const [name,{color,fixes}] of tracks) {
    const f=fixes.at(-1), line=el(box,'div');
    el(line,'i').style.background=color;
    line.title='Follow this track on the map';
    // Not onclick: the list is redrawn twice a second, also between press and release.
    line.onpointerdown=()=>followTrack('report:'+name);
    const size=f.ellipse && [f.ellipse.major_m,f.ellipse.minor_m].map(m=>(2*m*CONFIDENCE).toFixed(1)).join(' × ')+' m';
    line.append([name,f.lat.toFixed(6)+'°, '+f.lon.toFixed(6)+'°',
      f.alt_m==null?null:f.alt_m.toFixed(1)+' m HAE',size&&'95 % ellipse '+size,f.time,fixes.length+' fixes'].filter(Boolean).join(' · '));
  }
  if (rejected) el(box,'div',rejected+' reports rejected · '+error);
}
function addEllipse(path,{lat,lon,ellipse}) {
  const [x,y]=xy({lat,lon}), unit=scale/METERS_PER_DEGREE*CONFIDENCE;
  const part=new Path2D();
  part.ellipse(x,y,ellipse.major_m*unit,ellipse.minor_m*unit,(ellipse.azimuth_deg-90)*Math.PI/180,0,2*Math.PI);
  path.addPath(part);
}
// The band that the 95 % ellipses sweep along the track, and the latest one outlined.
function drawEllipses(color,fixes) {
  const unit=scale/METERS_PER_DEGREE*CONFIDENCE, band=new Path2D();
  let last;
  for (const f of fixes) {
    const radius=f.ellipse?.major_m*unit;
    if (!(radius>=2)) continue;
    const [x,y]=xy(f);
    if (x<-radius||y<-radius||x>w+radius||y>h+radius) continue;
    // Close enough together to look continuous, also across the narrow axis.
    if (last && Math.hypot(x-last[0],y-last[1])<Math.max(1,f.ellipse.minor_m*unit/3)) continue;
    addEllipse(band,f);
    last=[x,y];
  }
  ctx.globalAlpha=.22;
  ctx.fillStyle=color;
  ctx.fill(band);
  ctx.globalAlpha=1;
  const f=fixes.at(-1);
  if (!f.ellipse) return;
  const outline=new Path2D();
  addEllipse(outline,f);
  ctx.strokeStyle=color;
  ctx.lineWidth=1.5;
  ctx.stroke(outline);
}
// Where the run's platforms are at the last delivered block, with the way they came.
const flown = new Map();
function movePlatforms(run) {
  for (const [name,p] of Object.entries(run.platforms??{})) {
    if (p.course_deg==null && !flown.has(name)) continue;
    if (!flown.has(name)) flown.set(name,[]);
    const path=flown.get(name), last=path.at(-1);
    if (last?.lat!==p.lat || last?.lon!==p.lon) path.push(p);
  }
  if (flown.size) redrawTracks();
}
function drawPlatforms() {
  for (const [name,path] of flown) {
    ctx.strokeStyle='#ffffff';
    ctx.lineWidth=1.5;
    ctx.setLineDash([5,4]);
    ctx.beginPath();
    let last;
    for (const p of path) {
      const q=xy(p);
      if (last && Math.abs(q[0]-last[0])<180*scale*aspect()) ctx.lineTo(...q);
      else ctx.moveTo(...q);
      last=q;
    }
    ctx.stroke();
    ctx.setLineDash([]);
    ctx.save();
    ctx.translate(...last);
    ctx.save();
    ctx.rotate((path.at(-1).course_deg??0)*Math.PI/180);
    ctx.beginPath();
    for (const q of [[0,-11],[7,8],[0,4],[-7,8]]) ctx.lineTo(...q);
    ctx.closePath();
    ctx.fillStyle='#ffffff';
    ctx.fill();
    ctx.strokeStyle='#092032';
    ctx.stroke();
    ctx.restore();
    ctx.font='bold 13px monospace';
    ctx.lineWidth=4;
    ctx.strokeStyle='#092032';
    ctx.strokeText(name,14,24);
    ctx.fillStyle='#ffffff';
    ctx.fillText(name,14,24);
    ctx.restore();
  }
}
function drawTracks() {
  for (const [name,{color,fixes}] of tracks) {
    drawEllipses(color,fixes);
    ctx.strokeStyle=color;
    ctx.lineWidth=2;
    ctx.beginPath();
    let last;
    for (const f of fixes) {
      const p=xy(f);
      // Lift the pen where the track leaves one side of the map for the other.
      if (last && Math.abs(p[0]-last[0])<180*scale*aspect()) ctx.lineTo(...p);
      else ctx.moveTo(...p);
      last=p;
    }
    ctx.stroke();
    const [x,y]=last;
    ctx.beginPath();
    ctx.arc(x,y,5,0,2*Math.PI);
    ctx.fillStyle=color;
    ctx.fill();
    ctx.font='bold 13px monospace';
    ctx.strokeStyle='#092032';
    ctx.lineWidth=4;
    ctx.strokeText(name,x+10,y-8);
    ctx.fillText(name,x+10,y-8);
  }
}
function fit() {
  trackMenu.value='';
  const pts = [...draft.platforms.flatMap(positions),...[...flown.values()].flat(),...[...tracks.values()].flatMap(t => t.fixes)];
  if (pts.length) {
    // Not Math.min(...list): a long track has more points than a call has arguments.
    const range = list => list.reduce(([a,b],v) => [Math.min(a,v),Math.max(b,v)],[Infinity,-Infinity]);
    const [x0,x1] = range(pts.map(p => wrap(p.lon-pts[0].lon))), [y0,y1] = range(pts.map(p => p.lat));
    lat = (y0+y1)/2;
    lon = wrap(pts[0].lon+(x0+x1)/2);
    scale = Math.min((w-150)/aspect()/Math.max(.1,x1-x0),(h-140)/Math.max(.1,y1-y0));
  } else {
    [lat, lon] = config.terrain ?? [52,0];
    scale = h;
  }
  view();
}
function view() {
  scale = clamp(scale, Math.max(w/350/aspect(),h/175,1), 1e6);
  lat = clamp(lat,-90+h/2/scale,90-h/2/scale);
  relief = null;
  draw();
  const id = ++generation;
  clearTimeout(debounce);
  if (!config.terrain || !w || !h) return;
  $('layer').textContent='Loading hillshade…';
  debounce = setTimeout(async () => {
    const dx=w/2/scale/aspect(), dy=h/2/scale;
    const width=Math.min(w,800), height=Math.min(h,650);
    try {
      const response = await fetch('/api/relief',post({west:lon-dx,east:lon+dx,
        south:lat-dy,north:lat+dy,width,height}));
      if (!response.ok) throw Error(await response.text());
      const data = new Uint8Array(await response.arrayBuffer());
      if (id !== generation) return;
      relief = document.createElement('canvas');
      relief.width=width; relief.height=height;
      const context=relief.getContext('2d'), image=context.createImageData(width,height);
      data.forEach((v,i) => {
        if (v) image.data.set([v*.32,v*.48,v*.50,255],4*i);
      });
      context.putImageData(image,0,0);
      $('layer').textContent = data.some(Boolean) ? 'Local hillshade' : 'Outside terrain coverage';
      draw();
    } catch(e) {
      if (id === generation) $('layer').textContent = e.message;
    }
  },180);
}
function draw() {
  ctx.clearRect(0,0,w,h);
  if (relief) ctx.drawImage(relief,0,0,w,h);
  ctx.font='11px monospace';
  ctx.fillStyle='#a2b8c7';
  ctx.strokeStyle='#91b6c333';
  ctx.lineWidth=1;
  ctx.beginPath();
  for (const horizontal of [true,false]) {
    const span=horizontal?h:w, center=horizontal?lat:lon;
    const unit=horizontal?scale:scale*aspect();
    const step=10**Math.floor(Math.log10(120/unit));
    const tick=step*[1,2,5,10].find(n => n*step*unit>=86);
    for (let i=Math.ceil((center-span/2/unit)/tick);i*tick<center+span/2/unit;i++) {
      const pos=span/2+(i*tick-center)*unit*(horizontal?-1:1);
      ctx.moveTo(horizontal?0:pos,horizontal?pos:0);
      ctx.lineTo(horizontal?w:pos,horizontal?pos:h);
      ctx.fillText(+(horizontal?i*tick:wrap(i*tick)).toFixed(5)+'°',horizontal?7:pos+4,horizontal?pos-5:h-8);
    }
  }
  ctx.stroke();
  for (const p of draft.platforms) {
    const color=colors[role(p)], pts=positions(p).map(xy);
    ctx.strokeStyle=color;
    ctx.lineWidth=2;
    ctx.beginPath();
    pts.forEach(([x,y]) => ctx.lineTo(x,y));
    ctx.stroke();
    pts.slice(1).forEach(([x,y],i) => {
      ctx.fillStyle=color;
      ctx.fillRect(x-4,y-4,8,8);
      ctx.fillText(String(i+1),x+7,y-4);
    });
    const [x,y]=pts[0];
    ctx.beginPath();
    ctx.arc(x,y,p===selected?17:12,0,2*Math.PI);
    ctx.fillStyle='#0b1f30';
    ctx.fill();
    ctx.strokeStyle=p===selected?'white':color;
    ctx.stroke();
    ctx.fillStyle=color;
    ctx.font='bold 18px sans-serif';
    ctx.save();
    ctx.translate(x,y);
    const heading=parseFloat(p.trajectory?.heading);
    if (Number.isFinite(heading)) ctx.rotate((heading-90)*Math.PI/180);
    const icon=symbols[role(p)];
    ctx.fillText(icon,-ctx.measureText(icon).width/2,6);
    ctx.restore();
    ctx.font='bold 13px monospace';
    ctx.strokeStyle='#092032';
    ctx.lineWidth=4;
    ctx.strokeText(p.name,x+21,y+5);
    ctx.fillStyle='#f4fbff';
    ctx.fillText(p.name,x+21,y+5);
  }
  drawTracks();
  drawPlatforms();
}
function tool(next) {
  mode=next;
  canvas.classList.toggle('draw',mode!=='select');
  $('add').classList.toggle('active',mode==='place');
  $('hint').textContent = {place:'Click to place a platform · Esc cancels',
    route:'Click to add waypoints · Esc finishes',select:'Drag to pan or move a point · Scroll to zoom'}[mode];
}
$('fit').onclick=fit;
$('resetMap').onclick=()=>{
  tool('select');
  // Keep the position cursor. Only new fixes should reappear on this page.
  tracks.clear();
  flown.clear();
  if (config.positions) showFixes({});
  $('coords').textContent='';
  refreshTargets();
  fit();
};
$('terrain').onclick=() => { trackMenu.value=''; [lat,lon]=config.terrain; scale=h; view(); };
$('plus').onclick=() => {scale*=1.5; view()};
$('minus').onclick=() => {scale/=1.5; view()};
$('add').onclick=() => tool(mode==='place'?'select':'place');
window.onkeydown=e => { if (e.key==='Escape') tool('select') };
canvas.onwheel=e => {e.preventDefault(); scale*=e.deltaY<0?1.25:.8; view()};
let drag;
canvas.onpointerdown=e => {
  const x=e.offsetX,y=e.offsetY;
  canvas.setPointerCapture(e.pointerId);
  if (mode==='place') {
    let n=1;
    while (draft.platforms.some(p=>p.name==='site'+n)) n++;
    selected={name:'site'+n,position:{...point(x,y),alt:'40 m MSL'}};
    draft.platforms.push(selected);
    tool('select');
    update();
    return;
  }
  if (mode==='route') {
    route(selected).push({...point(x,y),alt:selected.position.alt});
    update();
    return;
  }
  const hit=hitTrack(flown,tracks,xy,x,y);
  if (hit) { followTrack(hit); return; }
  trackMenu.value='';
  for (const p of draft.platforms) {
    for (const pos of positions(p)) {
      const [a,b]=xy(pos);
      if (Math.hypot(a-x,b-y)<16) {
        selected=p; drag={pos,x,y}; update(); return;
      }
    }
  }
  drag={lat,lon,x,y};
};
canvas.onpointermove=e => {
  const x=e.offsetX,y=e.offsetY, here=point(x,y);
  $('coords').textContent=here.lat.toFixed(5)+'°, '+here.lon.toFixed(5)+'°';
  if (!drag) return;
  if (drag.pos) {
    Object.assign(drag.pos,here);
    draw();
  } else {
    lat=drag.lat+(y-drag.y)/scale;
    lon=wrap(drag.lon-(x-drag.x)/scale/aspect());
    view();
  }
};
canvas.onlostpointercapture=()=>{ if (drag?.pos) update(); drag=null };

// Reuse the published scenario schema for enumerations and name constraints.
const choices = key => defs[key].oneOf.map(v => v.const);
const row = parent => el(parent,'div','','row');
function field(parent,label,obj,key,options={}) {
  const box=el(parent,'label',label);
  const input=el(box,options.items?'select':'input');
  if (options.items) {
    for (const item of options.items) input.add(new Option(item || 'None',item));
  }
  if (key==='name') {
    input.pattern=defs.Ident.pattern;
    input.title=defs.Ident.description;
  }
  if (key==='lat'||key==='lon') {
    input.type='number';
    input.step='any';
    input.max=key==='lat'?90:180;
    input.min=-input.max;
  }
  input.value=obj[key]??'';
  input.onchange=()=>{
    if (!input.reportValidity() || (input.type==='number' && !input.value)) { input.value=obj[key]; return; }
    const value=input.type==='number'?input.valueAsNumber:input.value.trim();
    if (options.set) options.set(value);
    else if (value==='' && options.optional) delete obj[key];
    else obj[key]=value;
    if (options.refresh) update();
    else changed();
  };
  return input;
}
function changed() {
  refreshTargets();
  $('title').textContent=draft.metadata.name;
  try {
    localStorage.setItem('iqsim.draft.v1',JSON.stringify(draft));
  } catch {
    $('title').textContent+=' · browser storage unavailable';
  }
  draw();
}
function settings() {
  const box=$('settings');
  box.replaceChildren();
  field(box,'Scenario name',draft.metadata,'name');
  field(box,'Epoch · UTC',draft,'epoch');
  field(box,'Seed',draft,'seed');
  const line=row(box);
  field(line,'Duration',draft.render,'duration');
  field(line,'Block',draft.render,'block');
  field(box,'Buffer (delays commands)',draft.render,'latency_budget',{optional:true});
  field(box,'Pacing',draft,'run_mode',{items:choices('RunMode'),set:value=>{
    draft.run_mode=value;
    if (value!=='realtime') setOutput('record');
  }});
  if (config.gps || draft.gnss) {
    // The server adds the navigation file, whose data hold for a few hours only.
    field(box,'GPS satellites',{on:draft.gnss?'on':'off'},'on',{items:['off','on'],set:value=>{
      if (value==='off') { delete draft.gnss; delete draft.atmosphere; }
      else {
        draft.gnss=structuredClone(config.gps?.gnss ?? {});
        draft.epoch=config.gps?.epoch ?? draft.epoch;
      }
      settings();
    }});
    if (draft.gnss) {
      field(box,'GPS elevation mask',draft.gnss,'elevation_mask',{optional:true});
      const airs=config.atmospheres??{}, now=JSON.stringify(draft.atmosphere);
      const name=now===undefined?'none':Object.keys(airs).find(k=>JSON.stringify(airs[k])===now)??'custom';
      field(box,'Atmosphere',{name},'name',{items:['none',...Object.keys(airs),...(name==='custom'?[name]:[])],set:value=>{
        if (value==='none') delete draft.atmosphere;
        else if (airs[value]) draft.atmosphere=structuredClone(airs[value]);
        settings();
      }});
      el(box,'p',draft.atmosphere
        ?'The receiver should correct for the atmosphere. For GNSS-SDR use gnss-sdr-live-corrected.conf.'
        :'The signal has no atmospheric delay, so the receiver must not correct for one. For GNSS-SDR use gnss-sdr-live.conf.');
    }
  }
}
function locationFields(parent,pos) {
  const line=row(parent);
  field(line,'Latitude',pos,'lat');
  field(line,'Longitude',pos,'lon');
  field(parent,'Altitude',pos,'alt');
}
function motion(box,p) {
  field(box,'Motion',{kind:p.trajectory?.kind??'static'},'kind',{
    items:['static','route','maneuvers'],refresh:true,set:kind=>{
      tool('select');
      delete p.trajectory;
      if (kind==='route') {
        p.trajectory={kind,speed:'200 kt',waypoints:[]};
        tool('route');
      }
      if (kind==='maneuvers') p.trajectory={kind,speed:'250 kt',heading:'0 deg',maneuvers:[{kind:'straight',duration:'30 s'}]};
    }
  });
  const t=p.trajectory;
  if (!t) return;
  field(box,'Speed',t,'speed');
  if (t.kind==='route') {
    const line=row(box);
    button(line,'Draw route',()=>tool('route'));
    button(line,'Finish',()=>tool('select'));
    t.waypoints.forEach((wp,i)=>{
      const item=el(box,'details');
      el(item,'summary','Point '+(i+1)+' · '+wp.lat+', '+wp.lon);
      locationFields(item,wp);
      field(item,'Speed override',wp,'speed',{optional:true});
      button(item,'Remove point',()=>{t.waypoints.splice(i,1);update()});
    });
    return;
  }
  field(box,'Heading',t,'heading');
  for (const [i,m] of t.maneuvers.entries()) {
    const item=el(box,'details');
    el(item,'summary',(i+1)+' · '+m.kind);
    for (const key of Object.keys(m)) {
      if (key!=='kind') field(item,key.replaceAll('_',' '),m,key,
        key==='direction'?{items:choices('DirectionSpec')}:{});
    }
    button(item,'Remove maneuver',()=>{t.maneuvers.splice(i,1);update()});
  }
  const presets={turn:{rate:'3 deg/s',by:'90 deg',direction:'left'},
    speed:{speed:'220 kt'},climb:{vertical_rate:'2000 ft/min',altitude:'FL120'},straight:{duration:'30 s'}};
  field(box,'Add maneuver',{},'add',{items:['',...choices('ManeuverKind')],refresh:true,
    set:kind=>{if(kind)t.maneuvers.push({kind,...presets[kind]})}});
}
function changeTemplate(p,value) {
  if (p.template===value) return;
  const lib=config.library;
  const links=[...attached(p,'emitters'),...attached(p,'receivers')];
  // An edited template mount can be a partial override. Retain its full
  // geometry as a custom mount when the new template lacks that mount.
  const mounts=mountsFor(p,lib);
  const next=lib.platforms[value]??{};
  const keep=mounts.filter(m=>p.mounts?.some(a=>a.name===m.name) ||
    (links.some(e=>e.mount===m.name) && !next.mounts?.some(a=>a.name===m.name)));
  for (const m of keep) m.edited=true;
  applyMounts(p,next,keep,[]);
  delete p.emitters;
  if (value) p.template=value;
  else delete p.template;
  // Reference aircraft already have a named transponder. Keep its settings
  // instead of instantiating a second emitter with the same name.
  if (next.emitters?.length && next.emitters.every(e=>links.some(t=>t.name===p.name+'_'+e.name))) {
    p.emitters=[];
  }
}
function equipment(box,p) {
  const lib=config.library;
  const menu=(label,kind,object,key,apply)=>{
    const input=field(box,label,object,key,{items:['',...Object.keys(lib[kind])],refresh:true,set:apply});
    input.title=lib[kind][object[key]]?.description??'';
  };
  menu('Platform template','platforms',p,'template',v=>changeTemplate(p,v));
  const tx=attached(p,'emitters')[0];
  menu('Emitter preset','emitters',tx??{},'preset',preset=>{
    draft.emitters=draft.emitters.filter(e=>e!==tx);
    if (!preset) {
      if (p.emitters?.length===0) delete p.emitters;
      return;
    }
    const e={name:tx?.name??p.name+'_tx',platform:p.name,preset};
    if (preset==='mode_ac_transponder') e.mode_ac_transponder={squawk:'1200',reply_jitter:'50 ns'};
    if (preset.startsWith('ssr_')) {
      changeTemplate(p,'ssr_site');
      e.ssr_interrogator={start_azimuth:'0 deg'};
    }
    draft.emitters.push(e);
  });
  if (tx) {
    field(box,'Emitter name',tx,'name');
    field(box,'Power override',tx,'power',{optional:true});
    if (tx.mode_ac_transponder) {
      const xp=tx.mode_ac_transponder;
      field(box,'Squawk',xp,'squawk');
      field(box,'Reply jitter',xp,'reply_jitter',{optional:true});
      field(box,'IDENT at',{at:xp.ident?.[0].at},'at',{set:v=>{if(v)xp.ident=[{at:v}];else delete xp.ident}});
    }
    if (tx.ssr_interrogator) {
      const ssr=tx.ssr_interrogator;
      for (const key of ['scan_period','start_azimuth','prf','jitter']) field(box,key.replaceAll('_',' '),ssr,key,{optional:true});
      field(box,'Stagger · comma separated',{list:ssr.stagger?.join(', ')},'list',
        {set:v=>{if(v)ssr.stagger=v.split(',').map(s=>s.trim());else delete ssr.stagger}});
    }
  }
  const rx=attached(p,'receivers')[0];
  menu('Receiver profile','receivers',rx??{},'profile',profile=>{
    draft.receivers=draft.receivers.filter(r=>r!==rx);
    if (!profile) return;
    const channels=lib.receivers[profile].channels.map(name=>({name,sinks:['recording'],thermal_noise:true}));
    const receiver={name:rx?.name??p.name+'_rx',platform:p.name,profile,channels};
    if (rx?.mount) receiver.mount=rx.mount;
    else if (!rx && !lib.receivers[profile].mount) {
      if (!mountsFor(p,lib).some(m=>m.name==='mast')) {
        (p.mounts??=[]).push({name:'mast',antenna:'isotropic',lever_arm:{z:'-10 m'}});
      }
      receiver.mount='mast';
    }
    draft.receivers.push(receiver);
  });
  if (rx) {
    field(box,'Receiver name',rx,'name');
    el(box,'p',rx.channels.map(c=>c.name).join(' + '));
  }
  const open=button(box,'Antennas & mounts',()=>{
    editMounts(p,lib,attached(p,'emitters'),attached(p,'receivers'),defs.Ident.pattern,update);
  });
  open.id='mountOpen';
  for (const link of assignments(p,lib,attached(p,'emitters'),attached(p,'receivers'))) {
    el(box,'p',link.label+' → '+(link.mount||'Origin · isotropic'));
  }
}
function update() {
  const list=$('list'), box=$('inspector');
  list.replaceChildren();
  box.replaceChildren();
  $('count').textContent='Platforms · '+draft.platforms.length;
  for (const p of draft.platforms) {
    const b=button(list,'',()=>{selected=p;tool('select');update()},p===selected?'active':'');
    el(b,'span',symbols[role(p)],role(p));
    b.append(p.name);
    b.title=p.name;
  }
  const p=selected;
  if (p) {
    const line=row(box);
    el(line,'h2','Platform details');
    button(line,'Remove',()=>{
      for (const key of ['receivers','emitters']) draft[key]=draft[key].filter(e=>e.platform!==p.name);
      draft.platforms=draft.platforms.filter(q=>q!==p);
      selected=draft.platforms[0];
      tool('select'); update();
    },'delete');
    field(box,'Platform name',p,'name',{refresh:true,set:name=>{
      if (!name || draft.platforms.some(q=>q!==p&&q.name===name)) return;
      for (const e of [...attached(p,'receivers'),...attached(p,'emitters')]) e.platform=name;
      p.name=name;
    }});
    locationFields(box,p.position);
    motion(box,p);
    equipment(box,p);
  } else el(box,'p','Choose Place, then click the map. Add a receiver profile to produce IQ.');
  changed();
}
function load(value) {
  draft=structuredClone(value);
  flown.clear();
  selected=draft.platforms[0];
  tool('select');
  settings();
  update();
  fit();
}
$('reference').onclick=()=>load(config.reference);
$('gps').onclick=()=>config.gps?startGpsDraft():openSettings(true);
function startGpsDraft() {
  load(config.gps);
  if (config.live) setOutput('live');
}
// Live samples follow the wall clock.
function setOutput(value) {
  $('output').value=value;
  try { localStorage.setItem('iqsim.output.v1',value); } catch { /* the choice lasts for this page */ }
  if (value!=='record' && (draft.run_mode!=='realtime' || !draft.render.latency_budget)) {
    draft.run_mode='realtime';
    // The receiver and this page often share the machine with the run.
    draft.render.latency_budget??='2 s';
    settings();
    changed();
  }
}
$('output').onchange=()=>setOutput($('output').value);
$('new').onclick=()=>load({...config.reference,metadata:{name:'untitled'},platforms:[],emitters:[],receivers:[]});

// Only v1 commands reach the scheduler. Reloads recover the original session and ack.
const session = sessionStorage.iqsimSession ??= crypto.randomUUID();
let active, socket, sequence=0, busy=false;
const envelope=(msg_type,payload)=>({schema_version:1,client_session_id:session,
  id:crypto.randomUUID(),msg_type,payload});
const showSnapshot=s=>{ if ($('snapshot').open) $('json').textContent=JSON.stringify(s,null,2) };
function metrics(s) {
  $('snapshot').ontoggle=()=>showSnapshot(s);
  const box=$('metrics');
  box.replaceChildren();
  for (const [title,value] of [
    ['Commit boundary',s?s.commit_ps+' ps':'—'],
    ['Delivered blocks',s?.delivered_blocks??'—'],
    ['Command delay',s?.command_delay_ps==null?'—':s.command_delay_ps+' ps'],
    ['Underruns',s?.underruns??'—'],
    ...Object.entries(s?.render??{}).map(([name,index])=>[name+' · samples',index])
  ]) el(el(box,'div',title),'b',value);
  if (!s) return;
  $('state').textContent=s.state==='finished' && !active.done ? 'Finalizing' : s.state;
  $('snapshot').hidden=false;
  showSnapshot(s);
  const names=Object.keys(s.entities);
  const target=$('target'), previous=target.value;
  if (JSON.stringify([...target.options].map(o=>o.value))!==JSON.stringify(names)) {
    target.replaceChildren(...names.map(name=>new Option(name,name)));
    if (names.includes(previous)) target.value=previous;
  }
  $('resume').hidden=s.state!=='waiting';
  active.phase=s.state;
  if (s.state==='draining') active.stopped=true;
  stopButton();
  $('enable').disabled=$('disable').disabled=!names.length||s.state!=='running';
}
async function request(run,env) {
  const reply=await api('/api/runs/'+run.id+'/control',post(env));
  if (reply.id!==env.id || reply.client_session_id!==session) throw Error('Unexpected response ID');
  if (reply.msg_type==='error') throw Error(reply.payload.message);
  return reply.payload;
}
function showAck(a) {
  if (a && !a.rejection && Object.keys(a.final_output??{}).length) active.stopped=true;
  if (a) $('ack').textContent=(a.rejection??'Accepted')+' · ingress '+a.ingress+' · effective '+a.effective_ps+' ps';
}
async function sync(run) {
  const command_id=sessionStorage[run.id];
  const snapshot=await request(run,envelope('status',{command_id}));
  if (active!==run) return;
  showAck(snapshot.command);
  if (snapshot.sequence<sequence) return;
  sequence=snapshot.sequence;
  metrics(snapshot);
}
async function command(kind,target) {
  const run=active;
  if (kind==='stop') {
    if ($('stop').disabled || run.done) return;
    run.stopping=true;
    stopButton();
    tab('live');
    $('ack').textContent='Stop requested. Delivering committed samples…';
  }
  const env=envelope('command',{requested_ps:0,action:{kind,target}});
  sessionStorage[run.id]=env.id;
  try {
    const ack=await request(run,env);
    if (active!==run) return;
    showAck(ack);
    if (!ack.rejection && kind==='start') run.phase='running';
    if (!ack.rejection && kind==='stop') run.stopped=true;
  } catch (e) {
    if (active!==run) return;
    $('ack').textContent=e.message;
    try { await sync(run); } catch { /* retain the original failure */ }
  } finally {
    if (kind==='stop') run.stopping=false;
    if (active===run) stopButton();
  }
}
function connect(run) {
  let latest;
  const ws=new WebSocket('ws://'+location.host+'/api/runs/'+run.id+'/ws');
  socket=ws;
  ws.onopen=()=>sync(run).catch(e=>{$('ack').textContent=e.message});
  ws.onmessage=e=>{
    if (active!==run) return;
    const {msg_type,payload}=parse(e.data);
    if (msg_type!=='telemetry'||payload.sequence<=sequence) return;
    if (sequence && payload.sequence>sequence+1) sync(run).catch(()=>{});
    sequence=payload.sequence;
    // Snapshots come 40 times a second. Showing each would take processor time from the
    // run, which often shares the machine.
    if (!latest) setTimeout(()=>{
      if (active===run && !run.done && socket===ws && latest.sequence>=sequence) metrics(latest);
      latest=null;
    },250);
    latest=payload;
  };
  ws.onclose=()=>setTimeout(()=>{
    if (active===run && !run.done && socket===ws) connect(run);
  },500);
}
function stopButton() {
  const running=active && !active.done;
  $('start').hidden=Boolean(running);
  const stop=$('stop');
  stop.hidden=!running;
  const pending=active?.stopping||active?.stopped;
  stop.disabled=!running || active.phase!=='running' || Boolean(pending);
  stop.textContent=pending?'Stopping…':'■ Stop run';
}
function buttons() {
  stopButton();
  $('dry').disabled=$('save').disabled=busy;
  $('configure').disabled=$('start').disabled=$('backend').disabled=busy||Boolean(active&&!active.done);
  $('gps').disabled=busy||(!config.gps && $('configure').disabled);
}
async function watch(run,start) {
  active=run;
  flown.clear();
  refreshTargets();
  movePlatforms(run);
  socket?.close();
  sequence=0;
  metrics(null);
  $('snapshot').hidden=true;
  $('state').textContent='Preparing';
  $('ack').textContent='';
  $('path').textContent=run.id;
  const renderer=config.renderers.find(r=>r.id===run.renderer);
  if (!run.done && renderer) $('backend').value=run.renderer;
  $('renderInfo').textContent='Selected backend · '+(renderer?.label??run.renderer);
  $('liveInfo').textContent=(run.live??[]).map(l=>l.stream+' · live IQ on '+l.endpoint+' (ZMQ SUB, int16 I/Q)').join(' · ');
  $('commands').hidden=run.done;
  $('enable').disabled=$('disable').disabled=$('stop').disabled=true;
  $('resume').hidden=true;
  buttons();
  tab('live');
  if (!run.done) connect(run);
  if (start) await command('start');
  while (!run.done && active===run) {
    await new Promise(resolve=>setTimeout(resolve,300));
    try {
      const current=await api('/api/run');
      if (current?.id!==run.id) {
        run.done=true;run.error='Run replaced. Reload to follow the new run.';break;
      }
      Object.assign(run,current);
      movePlatforms(run);
    } catch(e) { $('path').textContent='Reconnecting… '+e.message }
  }
  if (active!==run) return;
  socket?.close();
  $('commands').hidden=true;
  try { await sync(run); } catch(e) { $('ack').textContent=e.message }
  $('state').textContent=run.error?'Failed':run.stopped?'Stopped':'Finished';
  $('path').textContent=run.error??run.manifest;
  if (run.backend) {
    const {name,assignments,fallback}=run.backend;
    const streams=assignments?.map(a=>a.stream+' → '+a.parts.map(([id])=>id).join(' + '));
    $('renderInfo').textContent=[name.toUpperCase(),fallback,...(streams??[])].filter(Boolean).join(' · ');
  }
  buttons();
}
async function edit(action) {
  busy=true;
  buttons();
  if (!active||active.done) $('state').textContent='Checking';
  try {
    const payload={...draft,settings_revision:config.settings.revision};
    if (config.live) payload.output=$('output').value;
    if (action!=='save') payload.backend=$('backend').value;
    const data=await api('/api/edit/'+action,post(payload));
    $('toml').textContent=data.toml;
    if (action==='prepare') {
      watch({id:data.id,renderer:data.renderer,live:data.live,done:false},true).catch(e=>report(e.message));
      if (data.estimate) {
        $('report').textContent=data.estimate;
        $('path').textContent='Real time: '+data.estimate.split('\n')[1].trim();
      }
    } else {
      if (!active||active.done) $('state').textContent=data.failed?'Failed':'Saved';
      report('Saved '+data.file+'\n\n'+(data.report??data.diagnostics));
    }
  } catch(e) {
    if (!active||active.done) $('state').textContent='Error';
    report(e.message);
  } finally {
    busy=false; buttons();
  }
}
$('save').onclick=()=>edit('save');
$('dry').onclick=()=>edit('dry-run');
$('start').onclick=()=>edit('prepare');
$('resume').onclick=()=>command('start');
$('stop').onclick=()=>command('stop');
for (const id of ['enable','disable']) $(id).onclick=()=>command(id,$('target').value);

// Editor settings belong to this server process. Keep the draft and viewport when
// changing them, unless the operator explicitly asks to load the GPS starter.
const dialog=$('editorSettings'), form=$('editorForm');
let loadGps=false;
function openSettings(gps=false) {
  loadGps=gps;
  $('applySettings').textContent=gps?'Apply & load GPS':'Apply settings';
  $('settingsError').textContent='';
  $('exampleNav').hidden=!config.example_navigation;
  for (const [name,value] of Object.entries(config.settings)) {
    if (name!=='revision') form.elements[name].value=Array.isArray(value)?value.join('\n'):value??'';
  }
  const nav=form.elements.navigation;
  nav.required=gps;
  if (gps && !nav.value) nav.value=config.example_navigation??'';
  nav.oninput=()=>{
    const changing=draft.gnss && (nav.value.trim()||null)!==config.settings.navigation;
    $('gpsNotice').textContent=gps?'Loading GPS replaces the current draft. Live IQ is selected if configured.':
      !changing?'':nav.value.trim()?'Changing navigation updates the GPS epoch, UTC offset and atmosphere preset.':
      'Clearing navigation turns off satellites and atmosphere in this draft.';
  };
  nav.oninput();
  dialog.showModal();
  dialog.scrollTop=0;
}
$('configure').onclick=()=>openSettings();
$('editorCancel').onclick=()=>dialog.close();
$('exampleNav').onclick=()=>{
  form.elements.navigation.value=config.example_navigation;
  form.elements.navigation.oninput();
};
$('localPorts').onclick=()=>{
  form.elements.live_iq.value='tcp://127.0.0.1:5600';
  form.elements.positions.value='127.0.0.1:1234';
};

function refreshConfig(previous) {
  const backend=$('backend'), selected=backend.value;
  backend.replaceChildren();
  for (const {id,label} of config.renderers) backend.add(new Option(label,id));
  if (config.renderers.some(r=>r.id===selected) && previous?.settings.backend===config.settings.backend)
    backend.value=selected;
  backend.onchange=()=>{backend.title=backend.selectedOptions[0].textContent};
  backend.onchange();
  const ids=new Set(['auto','cpu',...config.renderers.map(r=>r.id)]);
  $('devices').replaceChildren(...Array.from(ids,id=>new Option(id,id)));
  $('layer').textContent=config.terrain?'Local hillshade':'Smooth Earth · no DTED';
  $('terrain').hidden=!config.terrain;
  $('outputBox').hidden=!config.live;
  if (previous?.live && !config.live) setOutput('record');
  if (previous?.positions!==config.positions) {
    ++listener;
    tracks.clear();
    refreshTargets();
    nextFix=0;
    $('fixes').replaceChildren();
    $('fixes').hidden=!config.positions;
    if (config.positions) pollFixes(listener);
  }
}

function updateNavigation(previous) {
  if (!draft.gnss || previous.settings.navigation===config.settings.navigation) return;
  if (!config.gps) {
    delete draft.gnss;
    delete draft.atmosphere;
    return;
  }
  draft.epoch=config.gps.epoch;
  delete draft.gnss.gps_utc_offset;
  if (config.gps.gnss.gps_utc_offset!==undefined) draft.gnss.gps_utc_offset=config.gps.gnss.gps_utc_offset;
  const preset=Object.keys(previous.atmospheres??{}).find(name=>
    JSON.stringify(previous.atmospheres[name])===JSON.stringify(draft.atmosphere));
  if (preset) draft.atmosphere=structuredClone(config.atmospheres?.[preset]);
}

dialog.oncancel=e=>{ if (busy) e.preventDefault(); };
form.onsubmit=async e=>{
  e.preventDefault();
  if (busy) return;
  const values={revision:config.settings.revision};
  for (const [name,value] of new FormData(form)) values[name]=value.trim()||null;
  values.library=(values.library??'').split('\n').map(s=>s.trim()).filter(Boolean);
  values.threads=Number(values.threads);
  busy=true;
  buttons();
  for (const control of form.elements) control.disabled=true;
  $('settingsError').textContent='';
  try {
    const previous=config;
    config=await api('/api/config',post(values));
    refreshConfig(previous);
    if (loadGps) startGpsDraft();
    else {
      updateNavigation(previous);
      settings();
      update();
      view();
    }
    dialog.close();
  } catch(e) {
    $('settingsError').textContent=e.message;
    dialog.scrollTop=0;
  } finally {
    for (const control of form.elements) control.disabled=false;
    busy=false;
    buttons();
  }
};

function resize() {
  w=canvas.clientWidth; h=canvas.clientHeight;
  const ratio=devicePixelRatio;
  canvas.width=w*ratio; canvas.height=h*ratio;
  ctx.setTransform(ratio,0,0,ratio,0,0);
}
async function init() {
  config=await api('/api/config');
  defs=(await api('/scenario.schema.json')).$defs;
  resize();
  let previous;
  try { previous=JSON.parse(localStorage.getItem('iqsim.draft.v1')); } catch { /* no saved draft */ }
  load(previous??config.reference);
  refreshConfig();
  buttons();
  if (config.live) {
    let output;
    try { output=localStorage.getItem('iqsim.output.v1'); } catch { /* no saved choice */ }
    setOutput(['live','both'].includes(output)?output:'record');
  }
  new ResizeObserver(()=>{resize();view()}).observe(canvas);
  tab('live');
  metrics(null);
  $('path').textContent='Operator data stays separate from recorded IQ. Raw spectrum previews are best effort.';
  $('report').textContent='Save the draft to lint it or choose Dry run for the full report.';
  $('toml').textContent='Save TOML to see the validated scenario.';
  const run=await api('/api/run');
  if (run) await watch(run,false);
}
init().catch(e=>report(e.message));
