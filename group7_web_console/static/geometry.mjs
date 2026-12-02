// ZH: 共享坐标计算，独立测试以防地图翻转或偏移。 EN: Testable coordinates prevent flipped or offset maps.
export function worldToScreen(x,y,v){return {x:v.width/2+(x-v.x)*v.scale,y:v.height/2-(y-v.y)*v.scale};}
export function screenToWorld(x,y,v){return {x:v.x+(x-v.width/2)/v.scale,y:v.y-(y-v.height/2)/v.scale};}
export function mapCorners(m){const c=Math.cos(m.origin.yaw),s=Math.sin(m.origin.yaw),w=m.width*m.resolution,h=m.height*m.resolution;return [[0,0],[w,0],[w,h],[0,h]].map(([x,y])=>[m.origin.x+c*x-s*y,m.origin.y+s*x+c*y]);}
export function fitView(m,width,height){const p=mapCorners(m),xs=p.map(p=>p[0]),ys=p.map(p=>p[1]),loX=Math.min(...xs),hiX=Math.max(...xs),loY=Math.min(...ys),hiY=Math.max(...ys);return {x:(loX+hiX)/2,y:(loY+hiY)/2,width,height,scale:Math.max(1,Math.min((width-90)/(hiX-loX),(height-90)/(hiY-loY)))};}
export function mapImageMatrix(m,v){const c=Math.cos(m.origin.yaw),s=Math.sin(m.origin.yaw),r=m.resolution,k=v.scale*r,top=worldToScreen(m.origin.x-s*m.height*r,m.origin.y+c*m.height*r,v);return [k*c,-k*s,k*s,k*c,top.x,top.y];}
