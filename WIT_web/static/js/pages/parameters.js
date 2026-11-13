import { api, postJson } from '../core/api.js';
import { $, askConfirm, downloadText, log, setBusy, showAction, toast, value } from '../core/ui.js';
import { activeMotor, on, state } from '../core/store.js';
import { loadObjectDictionary } from '../data/object-dictionary.js?v=20261110-1';

const parameterState={motorId:null,interface:null,values:new Map(),edits:new Map(),extra:[],catalog:[],containerKeys:new Set(),category:'manufacturer',objectIndex:null,expandedCategories:new Set(['manufacturer']),search:'',pdoOnly:false,cycleTimer:null,cycleCursor:0,cycleBusy:false};
const WIT_OBJECT_BACKENDS=new Set(['witd']);
const statusNames={ENABLED:'已使能',DISABLED:'已失能',READY:'准备就绪',SWITCHED_ON:'已接通',OPERATION_ENABLED:'运行使能',FAULT:'故障'};

function renderStatus(){const motor=activeMotor();$('parameterMotorStatus').innerHTML=motor?`<strong>当前电机：J${motor.motor_id}　${motor.joint?.name||''}</strong><span>位置 ${value(motor.position)} 弧度　速度 ${value(motor.velocity)} 弧度/秒　状态 ${statusNames[motor.status_name]||motor.status_name||'未知'}</span>`:'<strong>请选择电机</strong><span>连接并扫描后，从左侧设备栏选择需要配置的关节</span>';}
function realValue(item){return parameterState.values.get(item.key);}
function canEdit(item,actual){const motor=activeMotor();return Boolean(actual&&!actual.read_error&&actual.writable&&actual.generic_write_allowed!==false&&!(actual.requires_disabled&&motor?.enabled_hint)&&WIT_OBJECT_BACKENDS.has(parameterState.interface));}
function formatValue(raw,item){if(raw===null||raw===undefined||raw==='')return '—';const number=Number(raw);if(!Number.isFinite(number))return String(raw);if(item.display==='十六进制'&&Number.isInteger(number))return `0x${number.toString(16).toUpperCase()}`;return Number.isInteger(number)?String(number):Number(number).toPrecision(9);}
function visibleRows(){const all=[...parameterState.extra,...parameterState.catalog],term=parameterState.search.toLowerCase();return all.filter((item)=>item.category===parameterState.category&&(!parameterState.objectIndex||item.index===parameterState.objectIndex)&&(!parameterState.pdoOnly||item.pdo==='Y')&&(!term||`${item.index} ${item.subindex} ${item.name}`.toLowerCase().includes(term)));}

const categoryLabels={communication:'通信对象',manufacturer:'厂家对象',device:'设备对象'};
function escapeHtml(text){return String(text).replace(/[&<>"']/g,(char)=>({'&':'&amp;','<':'&lt;','>':'&gt;','"':'&quot;',"'":'&#39;'}[char]));}
function shortName(name){return String(name||'未命名对象').replace(/\([^)]*\)/g,'').replace(/（子项数量）/g,'').trim();}
function renderObjectTree(){
  const all=[...parameterState.extra,...parameterState.catalog],tree=$('parameterObjectTree');
  tree.innerHTML='<div class="od-tree-head"><span>对象索引</span><span>数量</span></div>'+Object.entries(categoryLabels).map(([category,label])=>{
    const items=all.filter((item)=>item.category===category),objects=new Map();
    items.forEach((item)=>{if(!objects.has(item.index))objects.set(item.index,shortName(item.name));});
    const open=parameterState.expandedCategories.has(category);
    const children=open?[...objects].map(([index,name])=>`<button class="od-object ${parameterState.objectIndex===index?'active':''}" data-object-index="${escapeHtml(index)}"><b>${escapeHtml(index)}</b><span>${escapeHtml(name)}</span></button>`).join(''):'';
    return `<div class="od-category-group"><button class="od-category ${open?'active':''}" data-param-category="${category}"><span>${open?'⌄':'›'} ${label}</span><b>${items.length}</b></button><div class="od-object-list">${children}</div></div>`;
  }).join('');
  tree.querySelectorAll('[data-param-category]').forEach((button)=>button.onclick=()=>{const category=button.dataset.paramCategory;parameterState.category=category;parameterState.objectIndex=null;parameterState.cycleCursor=0;if(parameterState.expandedCategories.has(category))parameterState.expandedCategories.delete(category);else parameterState.expandedCategories.add(category);renderObjectTree();renderRows();});
  tree.querySelectorAll('[data-object-index]').forEach((button)=>button.onclick=()=>{parameterState.category=button.closest('.od-category-group').querySelector('[data-param-category]').dataset.paramCategory;parameterState.objectIndex=button.dataset.objectIndex;parameterState.cycleCursor=0;renderObjectTree();renderRows();});
}

function initObjectTreeResize(){
  const layout=document.querySelector('.od-layout'),handle=$('objectTreeResizer');
  if(!layout||!handle)return;
  let startX=0,startWidth=0;
  const move=(event)=>{const width=Math.min(520,Math.max(150,startWidth+event.clientX-startX));layout.style.setProperty('--od-tree-width',`${width}px`);localStorage.setItem('wtzn-object-tree-width',String(width));};
  const end=()=>{document.body.classList.remove('resizing-columns');window.removeEventListener('pointermove',move);window.removeEventListener('pointerup',end);};
  handle.onpointerdown=(event)=>{startX=event.clientX;startWidth=$('parameterObjectTree').getBoundingClientRect().width;document.body.classList.add('resizing-columns');handle.setPointerCapture?.(event.pointerId);window.addEventListener('pointermove',move);window.addEventListener('pointerup',end);};
  const saved=Number(localStorage.getItem('wtzn-object-tree-width'));if(Number.isFinite(saved)&&saved>=150&&saved<=520)layout.style.setProperty('--od-tree-width',`${saved}px`);
}

function initTableColumnResize(){
  const table=document.querySelector('.od-table');if(!table)return;
  const headers=[...table.querySelectorAll('thead th')];
  headers.forEach((header,index)=>{
    const handle=document.createElement('span');handle.className='column-resizer';handle.title='拖动调整列宽';header.appendChild(handle);
    let startX=0,startWidth=0;
    const move=(event)=>{const width=Math.max(70,startWidth+event.clientX-startX);header.style.width=`${width}px`;header.style.minWidth=`${width}px`;localStorage.setItem(`wtzn-od-column-${index}`,String(width));};
    const end=()=>{document.body.classList.remove('resizing-columns');window.removeEventListener('pointermove',move);window.removeEventListener('pointerup',end);};
    handle.onpointerdown=(event)=>{event.preventDefault();event.stopPropagation();startX=event.clientX;startWidth=header.getBoundingClientRect().width;document.body.classList.add('resizing-columns');window.addEventListener('pointermove',move);window.addEventListener('pointerup',end);};
    const saved=Number(localStorage.getItem(`wtzn-od-column-${index}`));if(Number.isFinite(saved)&&saved>=70){header.style.width=`${saved}px`;header.style.minWidth=`${saved}px`;}
  });
}

function renderRows(){const rows=visibleRows();$('parameterRows').innerHTML=rows.length?rows.map((item)=>{const actual=realValue(item),editable=canEdit(item,actual),editValue=parameterState.edits.has(item.key)?parameterState.edits.get(item.key):(actual&&!actual.read_error?formatValue(actual.value,item):''),current=actual?.read_error?'读取失败':formatValue(actual?.value,item),readClass=actual?.read_error?'od-read-error':'',container=parameterState.containerKeys.has(item.key);return `<tr data-object-key="${item.key}" class="${parameterState.edits.has(item.key)?'dirty-row':''}"><td>${item.index}</td><td>${item.subindex}</td><td class="dictionary-name">${item.name}${container?'（子项数量）':''}</td><td>${editable?`<input data-param-key="${item.key}" value="${editValue}" aria-label="${item.name}编辑值">`:'—'}</td><td class="od-current ${readClass}" title="${actual?.read_error||''}">${current}</td><td><select data-display-key="${item.key}"><option ${item.display==='十进制'?'selected':''}>十进制</option><option ${item.display==='十六进制'?'selected':''}>十六进制</option></select></td><td>${item.typeLabel}</td><td><span class="od-access read">读</span>${item.access.includes('W')?`<button data-write-key="${item.key}" class="od-access write" ${editable?'':'disabled'}>写</button>`:'<span class="od-access disabled">写</span>'}</td></tr>`;}).join(''):'<tr><td colspan="8" class="empty">当前分类没有对象</td></tr>';
  document.querySelectorAll('[data-param-key]').forEach((input)=>input.oninput=()=>{parameterState.edits.set(input.dataset.paramKey,input.value);input.closest('tr').classList.add('dirty-row');});
  document.querySelectorAll('[data-display-key]').forEach((select)=>select.onchange=()=>{const item=[...parameterState.extra,...parameterState.catalog].find((entry)=>entry.key===select.dataset.displayKey);if(item){item.display=select.value;renderRows();}});
  document.querySelectorAll('[data-write-key]').forEach((button)=>button.onclick=(event)=>{event.stopPropagation();writeKeys([button.dataset.writeKey]);});
  document.querySelectorAll('[data-object-key]').forEach((row)=>row.onclick=()=>{const item=[...parameterState.extra,...parameterState.catalog].find((entry)=>entry.key===row.dataset.objectKey);const actual=realValue(item);$('parameterDescription').textContent=`${item.description} 当前值：${actual?.read_error?'读取失败：'+actual.read_error:formatValue(actual?.value,item)}；默认值：${item.defaultValue}。`;});
}

function ingest(values){parameterState.values.clear();parameterState.extra=[];values.forEach((item)=>{parameterState.values.set(item.key,item);if(item.key.startsWith('RID:')){const rid=item.key.split(':')[1],entry={key:item.key,index:'兼容寄存器',subindex:rid,name:item.name,category:'manufacturer',access:item.writable?'RW':'R',pdo:'N',storable:'Y',type:item.type||'Float32',typeLabel:'单精度浮点',display:'十进制',defaultValue:'—',description:`DM兼容协议寄存器 ${rid}。`};parameterState.extra.push(entry);}});renderObjectTree();}
function mergeValues(values){values.forEach((item)=>parameterState.values.set(item.key,item));}

async function readParameters({silent=false}={}){const motor=activeMotor();if(!motor){if(!silent)showAction('请先选择电机','error');return;}const button=$('readParametersBtn');try{if(!silent)setBusy(button,true,'读取中…');const data=await api(`/api/motors/${motor.motor_id}/parameters`);parameterState.motorId=motor.motor_id;parameterState.interface=data.interface;ingest(data.values);const success=data.values.filter((item)=>!item.read_error).length;$('parameterBackendBadge').className='badge online';$('parameterBackendBadge').textContent=WIT_OBJECT_BACKENDS.has(data.interface)?'WIT 对象字典已读取':'对象字典已读取';renderRows();renderStatus();if(!silent)showAction(`已读取 ${success}/${data.values.length} 个对象`,'ok');}catch(error){if(!silent){showAction(`参数读取失败：${error.message}`,'error');log(error.message,'error');}}finally{if(!silent)setBusy(button,false);}}

async function writeKeys(keys){const motor=activeMotor();if(!motor||parameterState.motorId!==motor.motor_id){showAction('请先读取当前电机参数','error');return;}const changes=keys.map((key)=>({key,item:parameterState.values.get(key),text:parameterState.edits.get(key)})).filter(({item,text})=>item&&text!==undefined&&Number.isFinite(Number(text))&&Number(text)!==Number(item.value));if(!changes.length){toast('没有待写入的修改');return;}const warning=motor.enabled_hint?'电机当前已使能，修改可能立即改变关节响应。请确保急停可用并采用小步调整。':'电机当前已失能。';if(!await askConfirm('写入对象参数',`将向 J${motor.motor_id} 写入 ${changes.length} 项。${warning}`))return;try{for(const change of changes){const result=await postJson(`/api/motors/${motor.motor_id}/parameters`,{key:change.item.key,value:Number(change.text),confirmed:true});change.item.value=result.value;parameterState.edits.delete(change.key);}renderRows();showAction('参数写入并读回校验成功','ok');toast('已写入，尚未保存到电机','ok');}catch(error){showAction(`参数写入失败：${error.message}`,'error');log(error.message,'error');}}
async function writeAll(){await writeKeys([...parameterState.edits.keys()]);}
function restoreEdits(){parameterState.edits.clear();renderRows();showAction('编辑值已恢复为当前读取值','ok');}
async function store(){const motor=activeMotor();if(!motor)return;const message=motor.enabled_hint?'电机当前已使能，确认把当前参数保存到非易失存储器？':'确认把当前参数保存到非易失存储器？';if(!await askConfirm('保存参数',message,false))return;try{await postJson(`/api/motors/${motor.motor_id}/command`,{action:'store'});showAction('参数已保存到电机','ok');}catch(error){showAction(`保存失败：${error.message}`,'error');}}

function exportDictionary(){downloadText(`WTZN-HY-私有对象字典-${Date.now()}.json`,JSON.stringify(parameterState.catalog,null,2),'application/json;charset=utf-8');}
function importDictionary(file){const reader=new FileReader();reader.onload=()=>{try{const data=JSON.parse(reader.result);if(!Array.isArray(data)||!data.every((item)=>item.key&&item.index&&item.name))throw new Error('格式不正确');parameterState.catalog=data;parameterState.objectIndex=null;renderObjectTree();renderRows();showAction(`已导入 ${data.length} 个对象定义`,'ok');}catch(error){showAction(`对象字典导入失败：${error.message}`,'error');}};reader.readAsText(file,'utf-8');}
async function cycleReadChunk(){
  if(parameterState.cycleBusy||document.hidden||document.querySelector('[data-param-key]:focus'))return;
  const motor=activeMotor();if(!motor)return;
  const candidates=visibleRows().filter((item)=>!parameterState.containerKeys.has(item.key)&&!parameterState.values.get(item.key)?.read_error);
  if(!candidates.length)return;
  const keys=[];for(let i=0;i<Math.min(20,candidates.length);i+=1)keys.push(candidates[(parameterState.cycleCursor+i)%candidates.length].key);
  parameterState.cycleCursor=(parameterState.cycleCursor+keys.length)%candidates.length;
  parameterState.cycleBusy=true;
  try{const data=await postJson(`/api/motors/${motor.motor_id}/parameters/read`,{keys});parameterState.motorId=motor.motor_id;parameterState.interface=data.interface;mergeValues(data.values);renderRows();}
  catch(error){log(`周期读取失败：${error.message}`,'warning');}
  finally{parameterState.cycleBusy=false;}
}
function setCycleRead(enabled){if(parameterState.cycleTimer){clearInterval(parameterState.cycleTimer);parameterState.cycleTimer=null;}parameterState.cycleCursor=0;if(enabled){cycleReadChunk();parameterState.cycleTimer=setInterval(cycleReadChunk,400);}}

async function loadCatalog(){
  try{
    const loaded=await loadObjectDictionary();
    parameterState.catalog=loaded.entries;
    parameterState.containerKeys=loaded.containerKeys;
    renderObjectTree();renderRows();
    $('parameterBackendBadge').textContent=`对象字典已载入（${loaded.entries.length}项）`;
  }catch(error){
    $('parameterBackendBadge').className='badge offline';
    $('parameterBackendBadge').textContent='对象字典加载失败';
    showAction(error.message,'error');
  }
}

export function initParameters(){
  on('active',()=>{parameterState.values.clear();parameterState.extra=[];parameterState.edits.clear();parameterState.motorId=null;parameterState.interface=null;parameterState.cycleCursor=0;$('parameterBackendBadge').className='badge offline';$('parameterBackendBadge').textContent='对象字典已载入';renderRows();renderStatus();});on('motor',({motor})=>{if(motor.motor_id===state.activeId)renderStatus();});
  $('parameterSearch').oninput=()=>{parameterState.search=$('parameterSearch').value.trim();renderRows();};$('readParametersBtn').onclick=()=>readParameters();$('writeParametersBtn').onclick=writeAll;$('restoreParametersBtn').onclick=restoreEdits;$('storeParametersBtn').onclick=store;
  $('pdoObjectsBtn').onclick=()=>{parameterState.pdoOnly=!parameterState.pdoOnly;$('pdoObjectsBtn').className=parameterState.pdoOnly?'accent':'secondary';renderRows();};$('cycleReadCheck').onchange=()=>setCycleRead($('cycleReadCheck').checked);
  $('exportObjectDictionaryBtn').onclick=exportDictionary;$('importObjectDictionaryBtn').onclick=()=>$('objectDictionaryFile').click();$('objectDictionaryFile').onchange=()=>{const file=$('objectDictionaryFile').files?.[0];if(file)importDictionary(file);};
  initObjectTreeResize();initTableColumnResize();renderObjectTree();renderStatus();renderRows();loadCatalog();
}
