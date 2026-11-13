const COLORS = { grid: 'rgba(255,255,255,.38)', text: '#f1f1f1', actual: '#ff4050', target: '#ffd64d', velocity: '#26e6aa', torque: '#45a3ff' };
const finite = (value) => { const number = Number(value); return Number.isFinite(number) ? number : null; };

class ScopeChart {
  constructor(canvas, series) {
    this.canvas = canvas; this.series = series; this.zoom = 1; this.pointer = null; this.xOffset = 0; this.yOffset = 0; this.dragging = false; this.lastDrag = null; this.view = null;
    canvas.addEventListener('wheel', (event) => { event.preventDefault(); this.zoom = Math.min(64, Math.max(.02, this.zoom * Math.exp(-event.deltaY * .0012))); this.onChange?.(); }, { passive:false });
    canvas.addEventListener('pointerdown',(event)=>{if(!this.view)return;this.dragging=true;this.lastDrag={x:event.clientX,y:event.clientY};canvas.setPointerCapture(event.pointerId);canvas.classList.add('dragging');});
    canvas.addEventListener('pointermove', (event) => { const rect=canvas.getBoundingClientRect(); this.pointer={x:event.clientX-rect.left,y:event.clientY-rect.top};if(this.dragging&&this.lastDrag&&this.view){const dx=event.clientX-this.lastDrag.x,dy=event.clientY-this.lastDrag.y;this.xOffset=Math.max(0,Math.min(this.view.maxOffset,this.xOffset+dx/Math.max(1,this.view.plotW)*this.view.visibleCount));this.yOffset+=dy/Math.max(1,this.view.plotH)*this.view.span;this.lastDrag={x:event.clientX,y:event.clientY};this.onPan?.();}this.onChange?.(); });
    const endDrag=()=>{this.dragging=false;this.lastDrag=null;canvas.classList.remove('dragging');};canvas.addEventListener('pointerup',endDrag);canvas.addEventListener('pointercancel',endDrag);
    canvas.addEventListener('mouseleave',()=>{if(!this.dragging)this.pointer=null;this.onChange?.();});
    canvas.addEventListener('dblclick',()=>{this.followLatest(true);this.onChange?.();});
  }
  followLatest(resetZoom=false){this.xOffset=0;this.yOffset=0;if(resetZoom)this.zoom=1;}
  enabledSeries(){ return this.series.filter((item)=>item.enabled !== false); }
  draw(samples) {
    const canvas=this.canvas, ratio=Math.min(window.devicePixelRatio||1,2), width=Math.max(1,canvas.clientWidth), height=Math.max(1,canvas.clientHeight);
    if(canvas.width!==Math.round(width*ratio)||canvas.height!==Math.round(height*ratio)){canvas.width=Math.round(width*ratio);canvas.height=Math.round(height*ratio);}
    const ctx=canvas.getContext('2d');ctx.setTransform(ratio,0,0,ratio,0,0);ctx.fillStyle='#000';ctx.fillRect(0,0,width,height);
    const pad={l:62,r:18,t:14,b:27}, plotW=width-pad.l-pad.r, plotH=height-pad.t-pad.b;
    const baseVisible=Math.min(samples.length,600),visibleCount=Math.min(samples.length,Math.max(8,Math.ceil(baseVisible/this.zoom))),maxOffset=Math.max(0,samples.length-visibleCount);this.xOffset=Math.min(maxOffset,this.xOffset);const end=Math.max(0,samples.length-Math.round(this.xOffset)),start=Math.max(0,end-visibleCount),visible=samples.slice(start,end),active=this.enabledSeries();
    const all=visible.flatMap((sample)=>active.map((item)=>finite(sample[item.key])).filter((v)=>v!=null));
    let autoMin=all.length?Math.min(...all):-1, autoMax=all.length?Math.max(...all):1;
    if(autoMin===autoMax){const d=Math.max(.01,Math.abs(autoMin)*.1);autoMin-=d;autoMax+=d;}
    const autoSpan=autoMax-autoMin, center=(autoMax+autoMin)/2+this.yOffset, span=(autoSpan*1.24)/Math.sqrt(this.zoom), min=center-span/2,max=center+span/2;this.view={plotW,plotH,visibleCount,maxOffset,span};
    ctx.strokeStyle=COLORS.grid;ctx.lineWidth=1;ctx.setLineDash([2,4]);ctx.fillStyle=COLORS.text;ctx.font='11px Consolas';
    for(let i=0;i<=5;i+=1){const y=pad.t+plotH*i/5;ctx.beginPath();ctx.moveTo(pad.l,y);ctx.lineTo(width-pad.r,y);ctx.stroke();const label=max-(max-min)*i/5;ctx.fillText(label.toFixed(Math.abs(label)<1?3:2),6,y+4);}
    for(let i=0;i<=8;i+=1){const x=pad.l+plotW*i/8;ctx.beginPath();ctx.moveTo(x,pad.t);ctx.lineTo(x,height-pad.b);ctx.stroke();if(visible.length){const index=Math.round((visible.length-1)*i/8),dt=(visible[index]?.time-visible[0]?.time)/1000;ctx.fillText(`${Number.isFinite(dt)?dt.toFixed(1):'0.0'}s`,x-10,height-8);}}
    ctx.setLineDash([]);
    if(visible.length>=2) active.forEach((item)=>{ctx.strokeStyle=item.color;ctx.lineWidth=1.6;ctx.beginPath();let started=false;visible.forEach((sample,index)=>{const point=finite(sample[item.key]);if(point==null)return;const x=pad.l+plotW*index/Math.max(1,visible.length-1),y=pad.t+(max-point)/(max-min)*plotH;if(!started){ctx.moveTo(x,y);started=true;}else ctx.lineTo(x,y);});ctx.stroke();});
    if(this.pointer&&this.pointer.x>=pad.l&&this.pointer.x<=width-pad.r&&this.pointer.y>=pad.t&&this.pointer.y<=height-pad.b){
      const x=this.pointer.x,y=this.pointer.y;ctx.strokeStyle='#fff';ctx.lineWidth=1;ctx.setLineDash([5,5]);ctx.beginPath();ctx.moveTo(x,pad.t);ctx.lineTo(x,height-pad.b);ctx.moveTo(pad.l,y);ctx.lineTo(width-pad.r,y);ctx.stroke();ctx.setLineDash([]);
      const index=Math.min(visible.length-1,Math.max(0,Math.round((x-pad.l)/plotW*Math.max(0,visible.length-1)))),sample=visible[index];
      if(sample){const lines=active.map((item)=>`${item.label}: ${finite(sample[item.key])?.toFixed(4)??'—'}`),boxW=150,boxH=18+lines.length*16,bx=Math.min(width-boxW-6,x+10),by=Math.max(5,y-boxH-8);ctx.fillStyle='rgba(0,0,0,.86)';ctx.fillRect(bx,by,boxW,boxH);ctx.fillStyle='#fff';lines.forEach((line,i)=>ctx.fillText(line,bx+8,by+18+i*16));}
    }
  }
}

export class TelemetryCharts {
  constructor(elements) {
    this.samples=[];this.maxSamples=12000;this.paused=false;this.pending=false;this.elements=elements;
    this.position=new ScopeChart(elements.position,[{key:'position',label:'实际',color:COLORS.actual,enabled:true},{key:'target',label:'目标',color:COLORS.target,enabled:true}]);
    this.charts=[this.position,new ScopeChart(elements.velocity,[{key:'velocity',label:'速度',color:COLORS.velocity}]),new ScopeChart(elements.torque,[{key:'torque',label:'力矩',color:COLORS.torque}])];
    this.following=true;this.charts.forEach((chart)=>{chart.onChange=()=>this.render();chart.onPan=()=>{this.following=false;this.updateFollowState();};});
    elements.showActual?.addEventListener('change',()=>{this.position.series[0].enabled=elements.showActual.checked;this.render();});
    elements.showTarget?.addEventListener('change',()=>{this.position.series[1].enabled=elements.showTarget.checked;this.render();});
    window.addEventListener('resize',()=>this.render());
    this.updateFollowState();
  }
  updateFollowState(){if(this.elements.followButton){this.elements.followButton.className=this.following?'accent':'secondary';this.elements.followButton.textContent=this.following?'正在跟随最新':'回到最新';}}
  followLatest(){this.following=true;this.charts.forEach((chart)=>chart.followLatest(false));this.updateFollowState();this.render();}
  push(motor){if(this.paused)return;const sample={time:Date.now(),motorId:motor.motor_id,position:finite(motor.position),target:finite(motor.target_position),velocity:finite(motor.velocity),torque:finite(motor.torque)};if(!this.following)this.charts.forEach((chart)=>{chart.xOffset+=1;});this.samples.push(sample);if(this.samples.length>this.maxSamples){this.samples.splice(0,this.samples.length-this.maxSamples);if(!this.following)this.charts.forEach((chart)=>{chart.xOffset=Math.max(0,chart.xOffset-1);});}if(this.elements.positionValue)this.elements.positionValue.textContent=`${sample.position?.toFixed(4)??'—'} rad`;if(this.elements.velocityValue)this.elements.velocityValue.textContent=`${sample.velocity?.toFixed(4)??'—'} rad/s`;if(this.elements.torqueValue)this.elements.torqueValue.textContent=`${sample.torque?.toFixed(4)??'—'} N·m`;if(!this.pending){this.pending=true;requestAnimationFrame(()=>{this.pending=false;this.render();});}}
  render(){this.charts.forEach((chart)=>chart.draw(this.samples));}
  clear(){this.samples=[];this.followLatest();}
  setPaused(paused){this.paused=Boolean(paused);}
  csv(){const rows=['time_iso,motor_id,position_rad,target_rad,velocity_rad_s,torque_nm'];this.samples.forEach((s)=>rows.push(`${new Date(s.time).toISOString()},${s.motorId},${s.position??''},${s.target??''},${s.velocity??''},${s.torque??''}`));return rows.join('\n');}
}
