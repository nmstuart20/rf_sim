// Run with node --test crates/iqsim-cli/tests/tracks.test.mjs.
import test from 'node:test';
import assert from 'node:assert/strict';
import {CONFIDENCE, METERS_PER_DEGREE, trackTargets, trackScale, hitTrack} from '../src/serve/tracks.mjs';

test('follow uses the last live point and distinguishes identically named reports',()=>{
  const start={lat:0,lon:1}, next={lat:0,lon:2}, fix={lat:0,lon:3};
  const draft=[{name:'jet',position:start}];
  const paths=new Map([['jet',[start]]]);
  const reports=new Map([['jet',{fixes:[fix]}]]);
  const targets=()=>trackTargets(draft,paths,reports);
  paths.get('jet').push(next);
  assert.equal(targets().get('platform:jet'),next);
  assert.equal(targets().get('report:jet'),fix);
  paths.clear();
  reports.clear();
  assert.deepEqual([...targets()],[['platform:jet',start]]);
});

test('a plain target gets a local view and the confidence ellipse fits a short viewport',()=>{
  assert.equal(trackScale({},800,500),METERS_PER_DEGREE/2);
  const fix={ellipse:{major_m:10}};
  for (const [height,pixels] of [[600,70],[160,40]]) {
    const scale=trackScale(fix,800,height);
    assert.ok(Math.abs(10*CONFIDENCE*scale/METERS_PER_DEGREE-pixels)<1e-8);
  }
});

test('the nearest visible track marker wins while empty space stays available to pan',()=>{
  const paths=new Map([['jet',[[1,2],[30,40]]]]);
  const reports=new Map([['rover:1',{fixes:[[40,40]]}]]);
  const hit=(x,y)=>hitTrack(paths,reports,p=>p,x,y);
  assert.equal(hit(1,2),undefined);
  assert.equal(hit(32,40),'platform:jet');
  assert.equal(hit(39,40),'report:rover:1');
  assert.equal(hit(55,40),undefined);
});
