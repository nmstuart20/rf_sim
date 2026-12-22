// The working copy uses meters and degrees. The draft keeps authored quantities
// and only overrides library defaults on Apply.
const axes = {arm:['x','y','z'], angles:['yaw','pitch','roll']};
const origin = [0,0,0];
const $ = id => document.getElementById(id);
const byName = (list,name) => list?.find(item => item.name === name);

export function mountsFor(p,lib) {
  const mounts = structuredClone(lib.platforms[p.template]?.mounts ?? []);
  for (const m of p.mounts ?? []) {
    const base = byName(mounts,m.name);
    const read = (field,group) => axes[group].map((key,i) => {
      const raw = m[field]?.[key];
      // The old mast field also accepted the scenario's non-metric lengths.
      if (raw == null) return base?.[group][i] ?? 0;
      const unit = raw.match(/(km|ft|nmi|m|deg)$/)?.[0];
      return parseFloat(raw) * ({km:1000,ft:.3048,nmi:1852,m:1,deg:1}[unit] ?? NaN);
    });
    const value = {name:m.name, antenna:m.antenna ?? base?.antenna,
      arm:read('lever_arm','arm'), angles:read('orientation','angles')};
    if (base) Object.assign(base,value);
    else mounts.push(value);
  }
  return mounts;
}

// Template emitters are local to the platform. Their authored overrides use
// the short name, while the runtime prefixes their names with the platform.
export function assignments(p,lib,tx,rx) {
  const links = [];
  const add = (label,source,defaultMount,local) => {
    links.push({label,source,local,defaultMount:defaultMount ?? '',mount:source?.mount ?? defaultMount ?? ''});
  };
  if (p.emitters?.length !== 0) {
    for (const e of lib.platforms[p.template]?.emitters ?? []) {
      add('Emitter · '+p.name+'_'+e.name,byName(p.emitters,e.name),
        e.mount ?? lib.emitters[e.preset]?.mount,e.name);
    }
  }
  for (const e of tx) add('Emitter · '+e.name,e,lib.emitters[e.preset]?.mount);
  for (const r of rx) add('Receiver · '+r.name,r,lib.receivers[r.profile]?.mount);
  return links;
}

export function applyMounts(p,template,mounts,links) {
  const own = [];
  for (const m of mounts) {
    const base = byName(template.mounts,m.name);
    const old = byName(p.mounts,m.name);
    // Preserve original spelling and omissions for untouched mounts.
    if (!m.edited) {
      if (old) own.push(old);
      continue;
    }
    const entry = {name:m.name};
    if (m.antenna !== base?.antenna) entry.antenna = m.antenna;
    for (const [group,field,unit] of [['arm','lever_arm',' m'],['angles','orientation',' deg']]) {
      m[group].forEach((v,i) => {
        if (v !== (base?.[group][i] ?? 0)) (entry[field] ??= {})[axes[group][i]] = v+unit;
      });
    }
    if (Object.keys(entry).length>1) own.push(entry);
  }
  if (own.length) p.mounts = own;
  else delete p.mounts;
  for (const {source,local,mount,defaultMount} of links) {
    if (mount === (source?.mount ?? defaultMount)) continue;
    if (mount === defaultMount) {
      delete source.mount;
      if (local && Object.keys(source).length===1) {
        p.emitters = p.emitters.filter(e => e!==source);
        if (!p.emitters.length) delete p.emitters;
      }
    } else if (source) source.mount = mount;
    else (p.emitters ??= []).push({name:local,mount});
  }
}

// Fast placement guesses use the template's cylinder and outermost plate
// edges. Only the editable coordinates and orientation go into the scenario.
export function placements(frame) {
  const {front,back,radius} = frame.fuselage ?? {front:[9,0,0],back:[-10,0,0],radius:1.2};
  const point = (arm,pitch=0,roll=0) => ({arm,angles:[0,pitch,roll]});
  const wing = sign => {
    const points = (frame.plates ?? []).flat();
    const span = points.reduce((extent,p)=>Math.max(extent,sign*p[1]),0);
    const tips = points.filter(p=>sign*p[1]===span);
    if (!span || span<=radius) return point([-2,sign*9,-.1],0,180);
    const center = origin.map((_,i)=>tips.reduce((sum,p)=>sum+p[i],0)/tips.length);
    center[2] -= .1;
    return point(center,0,180);
  };
  const blade = (name,sign) => {
    const m = byName(frame.mounts,name);
    return m ? {arm:m.arm,angles:m.angles} : point([0,0,sign*(radius+.1)],0,sign<0?180:0);
  };
  return {
    Top:blade('top_blade',-1), Belly:blade('bottom_blade',1),
    Nose:point([front[0]+.1,front[1],front[2]],90),
    Tail:point([back[0]-.1,back[1],back[2]],-90),
    'Left wing':wing(-1), 'Right wing':wing(1), Mast:point([0,0,-10],0,180)
  };
}

// Third column of Rz(yaw) Ry(pitch) Rx(roll), the antenna +Z axis in body coordinates.
export function pointing(angles) {
  const [y,p,r] = angles.map(a=>(a%360)*Math.PI/180);
  const x = Math.sin(p)*Math.cos(r), right = -Math.sin(r);
  return [Math.cos(y)*x-Math.sin(y)*right,Math.sin(y)*x+Math.cos(y)*right,Math.cos(p)*Math.cos(r)];
}

function svg(parent,tag,attrs,text='') {
  const node = document.createElementNS('http://www.w3.org/2000/svg',tag);
  for (const [key,value] of Object.entries(attrs)) node.setAttribute(key,value);
  node.textContent = text;
  parent.append(node);
  return node;
}

function preview(frame,mounts,active) {
  const views = $('views');
  views.replaceChildren();
  const f = frame.fuselage;
  const plates = frame.plates ?? [];
  const valid = mounts.filter(m=>m.arm.every(Number.isFinite) && m.angles.every(Number.isFinite));
  function view(title,caption,project,width,height) {
    const points = [origin,...plates.flat(),...valid.map(m=>m.arm)].map(project);
    if (f) {
      for (const p of [f.front,f.back]) {
        const [x,y] = project(p);
        points.push([x-f.radius,y-f.radius],[x+f.radius,y+f.radius]);
      }
    }
    const range = i => {
      let lo=0, hi=0;
      for (const p of points) {
        lo=Math.min(lo,p[i]);
        hi=Math.max(hi,p[i]);
      }
      return [(hi+lo)/2,Math.max(hi-lo,1)];
    };
    const [cx,w] = range(0), [cy,h] = range(1);
    const scale = Math.min((width-88)/w,(height-94)/h);
    const screen = p => {
      const [x,y] = project(p);
      return [width/2+(x-cx)*scale,height/2+8+(y-cy)*scale];
    };
    const scene = svg(views,'svg',{viewBox:'0 0 '+width+' '+height,role:'img','aria-label':title+' view · '+caption});
    svg(scene,'text',{x:14,y:22,class:'viewName'},title);
    svg(scene,'text',{x:width-14,y:22,'text-anchor':'end'},caption);
    const line = ([x1,y1],[x2,y2],cls) => svg(scene,'line',{x1,y1,x2,y2,class:cls});
    const [ox,oy] = screen(origin);
    line([10,oy],[width-10,oy],'axis');
    line([ox,32],[ox,height-8],'axis');
    for (const plate of plates) svg(scene,'polygon',{points:plate.map(screen).join(' '),class:'frame'});
    if (f) {
      const [x,y] = screen(f.front), [a,b] = screen(f.back);
      const radius = f.radius*scale;
      if (Math.hypot(a-x,b-y)<.01) svg(scene,'circle',{cx:x,cy:y,r:radius,class:'frame'});
      else {
        const angle = Math.atan2(b-y,a-x);
        const dx = radius*Math.sin(angle), dy = -radius*Math.cos(angle);
        svg(scene,'polygon',{points:[[x+dx,y+dy],[x-dx,y-dy],[a-dx,b-dy],[a+dx,b+dy]].join(' '),class:'frame'});
      }
    }
    line([ox-6,oy],[ox+6,oy],'origin');
    line([ox,oy-6],[ox,oy+6],'origin');
    for (const m of valid.filter(m=>m!==active).concat(valid.includes(active)?[active]:[])) {
      const [x,y] = screen(m.arm);
      const selected = active===m;
      if (selected) {
        line([ox,oy],[x,y],'offset');
        const [dx,dy] = project(pointing(m.angles));
        const length = Math.hypot(dx,dy);
        if (length>.05) {
          const tx=x+29*dx, ty=y+29*dy;
          line([x,y],[tx,ty],'pointer');
          const a=Math.atan2(dy,dx)*180/Math.PI;
          svg(scene,'path',{d:'M0 0L-9 -4V4Z',transform:'translate('+tx+' '+ty+') rotate('+a+')',class:'tip'});
        }
      }
      const marker = svg(scene,'circle',{cx:x,cy:y,r:selected?5:4,class:selected?'chosen':'other'});
      svg(marker,'title',{},m.name);
    }
  }
  view('Top','↑ Forward   → Right',([x,y])=>[y,-x],560,280);
  view('Side','→ Forward   ↓ Down',([x,,z])=>[x,z],276,192);
  view('Front','← Right   ↓ Down',([,y,z])=>[-y,z],276,192);
}

export function editMounts(p,lib,tx,rx,namePattern,done) {
  const frame = lib.platforms[p.template] ?? {};
  const mounts = mountsFor(p,lib);
  const links = assignments(p,lib,tx,rx);
  const presets = placements(frame);
  const patterns = ['isotropic',...Object.keys(lib.antennas)];
  const dialog = $('mountEditor'), list = $('mountList'), form = $('mountForm');
  const name = $('mountName'), pattern = $('pattern'), placement = $('placement');
  let active = byName(mounts,links[0]?.mount) ?? mounts[0];
  $('mountTitle').textContent = 'Antennas & mounts · '+p.name;
  $('frameInfo').textContent = (frame.fuselage || frame.plates?.length
    ? 'Template airframe shown. Presets use approximate locations.'
    : 'No airframe geometry. Presets use example dimensions.')+
    ' Views fit independently. Arrows show the projected antenna axis before scanning.';
  const options = (input,values,value) => {
    input.replaceChildren(...values.map(v=>new Option(v,v)));
    input.value = value;
  };
  name.pattern = namePattern;
  function validate() {
    const used = links.some(link=>link.mount===active?.name);
    $('mountRemove').disabled = used;
    $('mountHelp').textContent = !links.length ? 'Add an emitter or receiver in Platform details to use a mount.'
      : !mounts.length ? 'Add a mount, then assign it to your equipment.'
      : !used ? 'The selected mount is unassigned. Choose it above to use it.'
      : $('mountRemove').hidden ? '' : 'Reassign this mount before removing it.';
    name.setCustomValidity(mounts.some(m=>m!==active && m.name===name.value) ? 'Mount names must be unique.' : '');
  }
  function draw() {
    validate();
    preview(frame,mounts,active);
  }
  function showLinks() {
    const box = $('mountLinks');
    box.replaceChildren();
    for (const link of links) {
      const label = document.createElement('label');
      label.textContent = link.label;
      const select = document.createElement('select');
      if (!link.defaultMount) select.add(new Option('Origin · isotropic',''));
      for (const m of mounts) select.add(new Option(m.name,m.name));
      if (link.mount && !byName(mounts,link.mount)) {
        select.add(new Option('Missing · '+link.mount,link.mount));
        select.setCustomValidity('Choose a mount on this platform.');
      }
      select.value = link.mount;
      select.onchange = () => {
        link.mount = select.value;
        if (link.mount) active = byName(mounts,link.mount);
        refresh();
      };
      label.append(select);
      box.append(label);
    }
  }
  function refresh() {
    const inherited = byName(frame.mounts,active?.name);
    options(list,mounts.map(m=>m.name),active?.name);
    list.disabled = !active;
    $('mountFields').hidden = !active;
    name.disabled = !active || !!inherited;
    $('mountReset').hidden = !inherited;
    $('mountRemove').hidden = !!inherited;
    for (const group of Object.keys(axes)) $(group).replaceChildren();
    if (active) {
      name.value = active.name;
      options(pattern,patterns.includes(active.antenna)?patterns:[...patterns,active.antenna],active.antenna);
      $('patternInfo').textContent = lib.antennas[active.antenna]?.description ??
        (active.antenna==='isotropic' ? 'Equal gain in all directions.' : 'Check the selected library.');
      const match = Object.keys(presets).find(key=>['arm','angles'].every(group=>
        active[group].every((value,i)=>value===presets[key][group][i])));
      options(placement,['Custom',...Object.keys(presets)],active.preset ?? match ?? 'Custom');
      for (const [group,labels] of [['arm',['X · forward','Y · right','Z · down']],['angles',['Yaw','Pitch','Roll']]]) {
        labels.forEach((text,i)=>{
          const label = document.createElement('label'), input = document.createElement('input');
          label.textContent = text;
          input.type = 'number';
          input.step = 'any';
          if (group==='arm') { input.min=-1000; input.max=1000; }
          input.required = true;
          input.value = active[group][i];
          input.oninput = () => {
            active[group][i] = input.valueAsNumber;
            active.edited = true;
            active.preset = placement.value = 'Custom';
            draw();
          };
          label.append(input);
          $(group).append(label);
        });
      }
    }
    showLinks();
    draw();
  }
  function add() {
    let index=1;
    while (byName(mounts,'mount'+index)) index++;
    active = {name:'mount'+index,antenna:'isotropic',arm:[...origin],angles:[...origin],edited:true};
    mounts.push(active);
    refresh();
    name.select();
  }
  name.oninput = () => {
    validate();
    if (!name.validity.valid) return;
    for (const link of links) if (link.mount===active.name) link.mount = name.value;
    active.name = name.value;
    active.edited = true;
    list.selectedOptions[0].textContent = name.value;
    list.selectedOptions[0].value = name.value;
    showLinks();
    draw();
  };
  list.onchange = () => { active = byName(mounts,list.value); refresh(); };
  pattern.onchange = () => { active.antenna=pattern.value; active.edited=true; refresh(); };
  placement.onchange = () => {
    const preset = placement.value;
    if (presets[preset]) Object.assign(active,structuredClone(presets[preset]),{edited:true});
    active.preset = preset;
    refresh();
  };
  $('mountAdd').onclick = add;
  $('mountReset').onclick = () => {
    const m = structuredClone(byName(frame.mounts,active.name));
    m.edited = true;
    mounts[mounts.indexOf(active)] = m;
    active = m;
    refresh();
  };
  $('mountRemove').onclick = () => {
    mounts.splice(mounts.indexOf(active),1);
    active = mounts[0];
    refresh();
  };
  $('mountCancel').onclick = () => dialog.close();
  form.onsubmit = event => {
    event.preventDefault();
    const invalid = mounts.find(m=>m.arm.some(v=>!Number.isFinite(v) || Math.abs(v)>1000)
      || m.angles.some(v=>!Number.isFinite(v)));
    if (invalid) {
      active = invalid;
      refresh();
      form.reportValidity();
      return;
    }
    applyMounts(p,frame,mounts,links);
    dialog.close();
    done();
  };
  $('patternDetails').open = false;
  refresh();
  dialog.showModal();
  dialog.scrollTop = 0;
}
