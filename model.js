/* Adaptive ECU calibration research prototype; synthetic model. */
const ECU = (function buildModel(){
 const dt=.1, N=800, seg=8, clamp=(x,a,b)=>Math.max(a,Math.min(b,x));
 const presets={
 urban:{speed:[0,45,45,75,75,45,45,25,0],grade:[0,0,0,4,4,0,-3,-3,0]},
 grade:{speed:[0,50,70,70,70,70,50,30,0],grade:[0,0,5,7,7,0,-5,-5,0]},
 highway:{speed:[0,60,95,95,100,100,80,50,0],grade:[0,0,1,1,0,0,-2,-2,0]}
 };
 const defaults={mass:1800,soc:65,scenario:presets.urban,modes:[
 {name:"Eco",kp:55,ki:9,rate:180,regen:.95,map:[.78,.85,.9]},
 {name:"Normal",kp:85,ki:15,rate:320,regen:.8,map:[.95,1,1]},
 {name:"Sport",kp:120,ki:25,rate:650,regen:.65,map:[1,1,1]}]};
 const zero=()=>Array.from({length:seg},()=>[0,0,0]);
 const interp=(a,x)=>{let k=Math.min(a.length-2,Math.floor(x));return a[k]+(a[k+1]-a[k])*(x-k)};
 function validate(p){
 if(!Number.isFinite(p.mass)||p.mass<1000||p.mass>3000||!Number.isFinite(p.soc)||p.soc<10||p.soc>100)throw Error("Mass 1000–3000 kg; SOC 10–100%.");
 for(const [a,min,max] of [[p.scenario.speed,0,130],[p.scenario.grade,-10,10]])if(a.length!==9||a.some(x=>!Number.isFinite(x)||x<min||x>max))throw Error("Nine finite scenario points are required.");
 if(p.modes.length!==3||p.modes.some(m=>![m.kp,m.ki,m.rate,m.regen,...m.map].every(Number.isFinite)||m.kp<0||m.kp>200||m.ki<0||m.ki>50||m.rate<50||m.rate>1000||m.regen<0||m.regen>1||m.map.length!==3||m.map.some(x=>x<.3||x>1)))throw Error("Invalid calibration parameters.");
 }
 function sim(p,path,offset=zero(),trace=false,forecast=1){
 const {mass:m,soc:initial,scenario:s,modes}=p;let v=0,I=0,T=0,net=0,draw=0,rec=0,d=0,targetD=0,err2=0,j2=0,prevA=0,soc=initial,switches=0,peak=0;const rows=[];
 for(let i=0;i<N;i++){
 const t=i*dt,k=Math.floor(i/100),mode=path[k],c=modes[mode],o=offset[k],ref=interp(s.speed,t/10)/3.6,grade=interp(s.grade,t/10)*forecast,angle=Math.atan(grade/100),omega=v*9/.32;
 if(i%100===0&&k>0&&mode!==path[k-1])switches++;
 const res=m*9.81*Math.sin(angle)+(v>0.001||ref>0?m*9.81*.011*Math.cos(angle):0)+.5*1.225*.28*2.3*v*v;
 const e=ref-v,ff=res*.32/(9*.94),kp=c.kp*(1+o[2]),ki=c.ki*(1+o[2]),raw=ff+kp*e+ki*I+o[0];
 const rpm=omega*60/(2*Math.PI),limMap=interp(c.map,clamp(rpm/4000,0,2)),drive=Math.min(240*limMap,85000/Math.max(omega,1),soc>10?240:0),regen=Math.min(130*clamp(c.regen+o[1],0,1),45000/Math.max(omega,1),soc<99.5?130:0);
 const desired=clamp(raw,-regen,drive);
 if((raw>=-regen&&raw<=drive)||(raw>drive&&e<0)||(raw< -regen&&e>0))I=clamp(I+e*dt,-30,30);
 T=clamp(T+clamp(desired-T,-c.rate*dt,c.rate*dt),-regen,drive);
 // Friction fills unmet braking demand. Limit total equivalent braking to 350 Nm.
 const brake=clamp(Math.min(0,raw)-Math.min(0,T),-350-Math.min(0,T),0);
 const a0=((T+brake)*9*.94/.32-res)/m,a=Math.max(-v/dt,a0),nv=v+a*dt;
 const power=T*omega,load=clamp(Math.abs(T)/240,0,1),speedFrac=clamp(rpm/8000,0,1);
 const efficiency=clamp(.94-.09*(load-.55)**2-.045*(speedFrac-.5)**2,.75,.94);
 const batt=power>=0?power/efficiency:power*efficiency*.82;
 const wh=batt*dt/3600000;net+=wh;draw+=Math.max(0,wh);rec+=Math.max(0,-wh);soc=initial-net/60*100;
 d+=(v+nv)*.5*dt;targetD+=ref*dt;err2+=(e*3.6)**2;j2+=((a-prevA)/dt)**2;peak=Math.max(peak,Math.abs(e*3.6));prevA=a;
 if(trace)rows.push({t,ref:ref*3.6,speed:v*3.6,grade,mode,torque:T,brake,accel:a,energy:net,soc,dist:d,offset:o[0],regenOffset:o[1],gainOffset:o[2]});
 v=nv;
 }
 const rmse=Math.sqrt(err2/N),jerk=Math.sqrt(j2/N),distanceError=100*(d-targetD)/Math.max(targetD,1),terminal=Math.abs(v*3.6-s.speed[8]);
 const score=.45*net/.5+.4*rmse/3+.14*jerk/2+.01*switches;
 const violation=Math.max(0,rmse-4)/4+Math.max(0,Math.abs(distanceError)-2)/2+Math.max(0,terminal-2)/2;
 return {path:[...path],offset:offset.map(x=>[...x]),net,draw,rec,rmse,jerk,distance:d,distanceError,terminal,peak,switches,score,violation,feasible:violation<1e-9,finalSoc:soc,rows};
 }
 const compare=(a,b)=>a.violation-b.violation||a.score-b.score;
 function optimize(p,{forecast=1,offsets=true}={}){
 validate(p);
 const fixed=[0,1,2].map(m=>sim(p,Array(8).fill(m),zero(),false,forecast)).sort(compare);
 let best=fixed[0],all=[];
 for(let id=0;id<6561;id++){let q=id,path=[];for(let k=0;k<8;k++){path.push(q%3);q=Math.floor(q/3)}let r=sim(p,path,zero(),false,forecast);if(compare(r,best)<0)best=r;all.push({rmse:r.rmse,net:r.net,score:r.score,feasible:r.feasible,path:path.join(""),jerk:r.jerk});}
 let best3=best,heat=[],count=0;
 if(offsets){
 for(let k=0;k<8;k++){let line=[];for(const val of [-30,-15,0,15,30]){let o=zero();o[k][0]=val;let r=sim(p,best.path,o,false,forecast);line.push({delta:r.score-best.score,feasible:r.feasible});count++;}heat.push(line);}
 // Coordinate descent, also allowing mode changes; keep zero-offset best as incumbent.
 for(let pass=0;pass<2;pass++)for(let k=0;k<8;k++){
 for(let j=0;j<4;j++){let values=j===0?[-30,-15,0,15,30]:j===1?[-.2,0,.2]:j===2?[-.15,0,.15]:[0,1,2];
 const base=best3;for(const val of values){let o=base.offset.map(a=>[...a]),path=[...base.path];if(j===3)path[k]=val;else o[k][j]=val;let r=sim(p,path,o,false,forecast);count++;if(compare(r,best3)<0)best3=r;}
 }
 }
 }
 const front=[];let low=Infinity;for(const a of all.filter(a=>a.feasible).sort((a,b)=>a.rmse-b.rmse||a.net-b.net)){if(a.net<low){front.push(a);low=a.net;}}
 return {fixed,best,best3,all,heat,front,count};
 }
 return {defaults,presets,zero,sim,optimize,validate,compare};
})();
if(typeof module !== 'undefined') module.exports=ECU;
