// Latest position for each map target. A receiver can use the same name as
// a simulated platform. Keep both selectable, even with a different draft open.
export function trackTargets(platforms, flown, reports) {
  const targets = new Map();
  for (const p of platforms) targets.set('platform:'+p.name,p.position);
  for (const [name,path] of flown) targets.set('platform:'+name,path.at(-1));
  for (const [name,track] of reports) targets.set('report:'+name,track.fixes.at(-1));
  return targets;
}

export const CONFIDENCE = Math.sqrt(-2*Math.log(.05));
export const METERS_PER_DEGREE = 111320;

// Show about a kilometre on the short axis for a plain fix. With covariance,
// aim for a 70 px radius and leave room for the whole 95 % ellipse.
export function trackScale(point,width,height) {
  const side=Math.min(width,height);
  const radius=point.ellipse?.major_m*CONFIDENCE;
  return METERS_PER_DEGREE*(radius ? Math.min(70,side/4)/radius : side/1000);
}

// Only live markers are clickable here. Draft points have their own drag tool.
export function hitTrack(flown,reports,xy,x,y) {
  let best, distance=14;
  for (const [key,p] of trackTargets([],flown,reports)) {
    const [a,b]=xy(p), d=Math.hypot(a-x,b-y);
    if (d<distance) { best=key; distance=d; }
  }
  return best;
}
