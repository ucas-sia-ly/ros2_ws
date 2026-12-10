export function worldToScreen(p, v) { return [v.width / 2 + (p[0] - v.x) * v.scale, v.height / 2 - (p[1] - v.y) * v.scale] }
export function screenToWorld(p, v) { return [v.x + (p[0] - v.width / 2) / v.scale, v.y - (p[1] - v.height / 2) / v.scale] }
export function bounds(m) {
  const c = Math.cos(m.origin[2]), s = Math.sin(m.origin[2]);
  const p = [[0,0],[m.width*m.resolution,0],[0,m.height*m.resolution],[m.width*m.resolution,m.height*m.resolution]].map(([x,y]) => [m.origin[0]+c*x-s*y,m.origin[1]+s*x+c*y]);
  return [Math.min(...p.map(q=>q[0])),Math.min(...p.map(q=>q[1])),Math.max(...p.map(q=>q[0])),Math.max(...p.map(q=>q[1]))];
}
export function fit(m, v) { const b=bounds(m); return {...v,x:(b[0]+b[2])/2,y:(b[1]+b[3])/2,scale:Math.max(1,Math.min((v.width-60)/(b[2]-b[0]),(v.height-60)/(b[3]-b[1])))} }
export function dragPose(a,b,fallback=0) { return [a[0],a[1],Math.hypot(b[0]-a[0],b[1]-a[1])>.03?Math.atan2(b[1]-a[1],b[0]-a[0]):fallback] }
