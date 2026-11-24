import { api, postJson } from '../core/api.js';
import { $, downloadText, log, setBusy, showAction } from '../core/ui.js';
import { replaceMotors, setConnection, state } from '../core/store.js';

const SERIAL_BACKENDS=new Set(['witd']);
const SERIAL_BAUDS=[0];
const DEFAULT_WITD_ENDPOINT='127.0.0.1:8765';
let adapterCache=[];

function parseNumber(raw){const text=String(raw).trim().toLowerCase();return text.startsWith('0x')?parseInt(text,16):Number(text);}
function replaceOptions(select,items,preferred){
  select.innerHTML='';
  if(!items.length){const option=new Option('未检测到可用设备','');option.disabled=true;option.selected=true;select.add(option);return;}
  items.forEach(({value,label})=>select.add(new Option(label,String(value))));
  const target=items.some((item)=>String(item.value)===String(preferred))?String(preferred):String(items[0].value);
  select.value=target;
}
function serialDescription(item){
  const id=item.vid!=null&&item.pid!=null?`VID:PID ${Number(item.vid).toString(16).toUpperCase().padStart(4,'0')}:${Number(item.pid).toString(16).toUpperCase().padStart(4,'0')}`:'';
  return [item.manufacturer,item.description,id].filter(Boolean).join(' · ');
}
function renderChannelHint(){
  const backend=$('interfaceSelect').value,channel=$('channelInput').value;
  const item=adapterCache.find((entry)=>entry.interface===backend&&entry.channel===channel);
  $('channelHint').textContent=item?(serialDescription(item)||'本机 runtime 可用'):(SERIAL_BACKENDS.has(backend)?'请先启动 witd --serve':'请选择通道');
}
function updateTransport({preferredChannel=null,preferredBaud=null}={}){
  const backend=$('interfaceSelect').value,serial=SERIAL_BACKENDS.has(backend);
  const currentChannel=$('channelInput').value;
  const matches=adapterCache.filter((item)=>item.interface===backend);
  replaceOptions($('channelInput'),matches.map((item)=>({value:item.channel,label:`${item.channel} — ${item.description}${item.current?'（当前连接）':item.recommended?'（推荐设备）':''}`})),preferredChannel||currentChannel);
  const recommendedBaud=0;
  const baudItems=SERIAL_BAUDS.map((baud)=>({value:baud,label:`${baud}${serial&&baud===recommendedBaud?'（推荐）':''}`}));
  replaceOptions($('bitrateInput'),baudItems,preferredBaud||($('bitrateInput').value||(serial?921600:1000000)));
  $('channelLabel').textContent=serial?'witd 本机端点':'通道';
  $('bitrateLabel').textContent=serial?'硬件由 witd 配置':'仲裁波特率';
  $('refreshAdaptersBtn').textContent=serial?'刷新 runtime':'刷新适配器';
  renderChannelHint();
}
function setBadge(){
  $('connectionBadge').className=`badge ${state.connected?'online':'offline'}`;
  $('connectionBadge').textContent=state.connected?`已连接 ${state.runtimeName||state.instanceId||state.channel} · ${state.backendLabel||state.backend||'runtime'}`:'未连接';
  $('connectBtn').textContent='连接/切换';
  $('disconnectBtn').disabled=!state.connected;
  ['interfaceSelect','bitrateInput'].forEach((id)=>{$(id).disabled=state.connected;});
  $('scanBtn').disabled=!state.connected;
  if(state.connected){$('interfaceSelect').value=state.interface;updateTransport({preferredChannel:state.channel,preferredBaud:state.bitrate});}
}
async function refreshAdapters({announce=true}={}){
  const button=$('refreshAdaptersBtn');
  try{
    if(announce)setBusy(button,true,'检测中…');
    const data=await api('/api/adapters');adapterCache=data.adapters||[];
    // A configured local endpoint is not a hot-plug device. Keep it selectable
    // while witd is stopped so the user gets the real connection error instead
    // of the misleading "no device" message.
    if(!adapterCache.some((item)=>item.interface==='witd'))adapterCache.push({interface:'witd',channel:DEFAULT_WITD_ENDPOINT,description:'本机 C++ witd（当前未响应）',recommended:true});
    updateTransport({preferredChannel:state.connected?state.channel:null,preferredBaud:state.connected?state.bitrate:0});
    if(announce){
      const serialPorts=[...new Set(adapterCache.filter((item)=>SERIAL_BACKENDS.has(item.interface)).map((item)=>item.channel))];
      const message=serialPorts.length?`已配置 runtime：${serialPorts.join('、')}`:'未配置 witd runtime';
      log(message,serialPorts.length?'info':'warning');showAction(message,serialPorts.length?'ok':'error');
    }
  }catch(error){if(announce){log(error.message,'error');showAction(`适配器检测失败：${error.message}`,'error');}}
  finally{if(announce)setBusy(button,false);}
}
async function toggleConnection(){
  const button=$('connectBtn');
  try{
    setBusy(button,true,'连接中…');
    const channel=$('channelInput').value;if(!channel)throw new Error('没有可用的 witd 本机端点');
    const body={interface:$('interfaceSelect').value,channel,bitrate:Number($('bitrateInput').value)};
    const data=await postJson('/api/connect',body);setConnection({connected:true,...data});replaceMotors((await api('/api/status')).motors||[]);showAction(`已选择 ${data.runtime_name||channel}`,'ok');await refreshAdapters({announce:false});
    setBadge();
  }catch(error){showAction(`连接失败：${error.message}`,'error');log(error.message,'error');}
  finally{setBusy(button,false);}
}
async function disconnectCurrent(){
  const button=$('disconnectBtn');
  try{
    setBusy(button,true,'断开中…');await postJson('/api/disconnect');setConnection({connected:false});replaceMotors([]);showAction('当前 runtime 已断开','ok');await refreshAdapters({announce:false});setBadge();
  }catch(error){showAction(`断开失败：${error.message}`,'error');log(error.message,'error');}
  finally{setBusy(button,false);}
}
async function scan(){
  if(!state.connected){showAction('请先连接 witd，再扫描电机','error');return;}
  const button=$('scanBtn');
  try{
    setBusy(button,true,'扫描中…');showAction('正在扫描电机…','busy');
    // feedback_offset is retained only for compatibility with the old Web API.
    // The selected runtime now owns each vendor's feedback-ID mapping.
    const data=await postJson('/api/scan',{start_id:parseNumber($('startId').value),end_id:parseNumber($('endId').value),feedback_offset:0,timeout_ms:Number($('scanTimeout').value)});
    replaceMotors(data.motors);showAction(`扫描完成：找到 ${data.motors.length} 台电机`,data.motors.length?'ok':'error');log(`扫描完成，找到 ${data.motors.length} 台电机`,data.motors.length?'ok':'warning');
  }catch(error){showAction(`扫描失败：${error.message}`,'error');log(error.message,'error');}
  finally{setBusy(button,false);}
}
export function initDiagnostics(){
  $('interfaceSelect').onchange=()=>updateTransport({preferredBaud:0});$('channelInput').onchange=renderChannelHint;
  $('refreshAdaptersBtn').onclick=()=>refreshAdapters();$('connectBtn').onclick=toggleConnection;$('disconnectBtn').onclick=disconnectCurrent;$('scanBtn').onclick=scan;
  $('downloadLogBtn').onclick=()=>downloadText(`wtzn-motion-${new Date().toISOString().replace(/[:.]/g,'-')}.log`,$('log').textContent);$('clearLogBtn').onclick=()=>{$('log').textContent='';};
  updateTransport();refreshAdapters({announce:false});setInterval(()=>{if(!state.connected&&!document.hidden)refreshAdapters({announce:false});},2500);
}
export function renderConnection(){setBadge();}
