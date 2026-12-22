// Optional frontend tests. Run with node --test crates/iqsim-cli/tests/mounts.test.mjs.
import test from 'node:test';
import assert from 'node:assert/strict';
import {applyMounts,assignments,mountsFor,placements,pointing} from '../src/serve/mounts.mjs';

const jet = {
  mounts:[
    {name:'top_blade',antenna:'blade',arm:[3,0,-1.2],angles:[0,0,180]},
    {name:'bottom_blade',antenna:'blade',arm:[2.5,0,1.2],angles:[0,0,0]}
  ],
  emitters:[{name:'xpdr',mount:'bottom_blade'}],
  fuselage:{front:[8.5,0,0],back:[-9.5,0,0],radius:1.1},
  plates:[[[0,1,0],[-4,8.5,.6],[-2,8.5,.6]]]
};
const lib = {platforms:{jet},emitters:{ssr:{mount:'lva'}},receivers:{}};

test('editing a template writes sparse overrides and reset restores inheritance',()=>{
  const p = {name:'plane',template:'jet'};
  const mounts = mountsFor(p,lib);
  const links = assignments(p,lib,[],[]);
  assert.equal(links[0].mount,'bottom_blade');
  mounts[0].angles[2]=0;
  mounts[0].edited=true;
  links[0].mount='top_blade';
  assert.deepEqual(p,{name:'plane',template:'jet'});
  applyMounts(p,jet,mounts,links);
  assert.deepEqual(p.emitters,[{name:'xpdr',mount:'top_blade'}]);
  assert.deepEqual(p.mounts,[{name:'top_blade',orientation:{roll:'0 deg'}}]);
  assert.deepEqual(mountsFor(p,lib)[0].angles,[0,0,0]);
  assert.deepEqual(jet.mounts[0].angles,[0,0,180]);
  const reset = assignments(p,lib,[],[]);
  reset[0].mount='bottom_blade';
  applyMounts(p,jet,[{...jet.mounts[0],edited:true},jet.mounts[1]],reset);
  assert.deepEqual(p,{name:'plane',template:'jet'});
});

test('receiver and explicit emitter assignments preserve existing units and preset defaults',()=>{
  const p = {name:'site',mounts:[{name:'tower',antenna:'isotropic',lever_arm:{z:'-10 ft'}}]};
  const original = structuredClone(p);
  const tx = {name:'radar',preset:'ssr'}, rx = {name:'monitor',mount:'tower'};
  const links = assignments(p,lib,[tx],[rx]);
  const mounts = mountsFor(p,lib);
  assert.equal(mounts[0].arm[2],-3.048);
  assert.equal(links[0].mount,'lva');
  links[0].mount='tower';
  links[1].mount='';
  applyMounts(p,{},mounts,links);
  assert.equal(tx.mount,'tower');
  assert.equal(rx.mount,undefined);
  assert.deepEqual(p,original);
});

test('presets use body axes and rotate +Z in yaw, pitch, roll order',()=>{
  const presets = placements(jet);
  assert.deepEqual(presets['Right wing'].arm,[-3,8.5,.5]);
  assert.deepEqual(presets.Top.arm,[3,0,-1.2]);
  const axis = angles => pointing(angles).map(v=>Math.round(v)||0);
  assert.deepEqual(axis(presets.Top.angles),[0,0,-1]);
  assert.deepEqual(axis(presets.Belly.angles),[0,0,1]);
  assert.deepEqual(axis(presets.Nose.angles),[1,0,0]);
  assert.deepEqual(axis(presets.Tail.angles),[-1,0,0]);
  assert.deepEqual(axis([90,90,0]),[0,1,0]);
  assert.deepEqual(axis([90,0,90]),[1,0,0]);
});
