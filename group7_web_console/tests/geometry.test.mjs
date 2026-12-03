// ZH: 检查旋转地图与屏幕坐标的对应关系。 EN: Check rotated maps against screen coordinates.
import assert from 'node:assert/strict';
import {worldToScreen,screenToWorld,mapImageMatrix,mapCorners,fitView} from '../static/geometry.mjs';
const near=(a,b)=>assert.ok(Math.abs(a-b)<1e-8,`${a} != ${b}`);
const view={x:3,y:-2,width:800,height:600,scale:25};
for(const [x,y] of [[0,0],[3,-2],[-7,12]]){const p=worldToScreen(x,y,view),q=screenToWorld(p.x,p.y,view);near(q.x,x);near(q.y,y);}
for(const yaw of [0,Math.PI/2,-.7]){
  const m={width:100,height:50,resolution:.1,origin:{x:2,y:-3,yaw}};
  const [a,b,c,d,e,f]=mapImageMatrix(m,view),corners=mapCorners(m);
  for(const [px,py,expected] of [[0,50,corners[0]],[100,50,corners[1]],[100,0,corners[2]],[0,0,corners[3]]]){
    const expectedScreen=worldToScreen(...expected,view);near(a*px+c*py+e,expectedScreen.x);near(b*px+d*py+f,expectedScreen.y);
  }
  const fitted=fitView(m,800,600);
  for(const [x,y] of corners){const p=worldToScreen(x,y,fitted);assert.ok(p.x>=44&&p.x<=756&&p.y>=44&&p.y<=556);}
}
console.log('Coordinate round-trip, PNG corner orientation and rotated-map fitting passed.');
