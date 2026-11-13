const TYPE_LABELS={Uint8:'无符号8位',Int8:'有符号8位',Uint16:'无符号16位',Int16:'有符号16位',Uint32:'无符号32位',Int32:'有符号32位',Float32:'单精度浮点'};
const DISPLAY_LABELS={Decimal:'十进制',Hexadecimal:'十六进制'};

export async function loadObjectDictionary(){
  const response=await fetch('/api/object-dictionary',{cache:'no-store'});
  if(!response.ok)throw new Error(`对象字典加载失败（${response.status}）`);
  const source=await response.json();
  const indexCounts=new Map();
  source.forEach((item)=>indexCounts.set(item.index,(indexCounts.get(item.index)||0)+1));
  const entries=source.map((item)=>({
    ...item,
    index:`0x${Number(item.index).toString(16).toUpperCase().padStart(4,'0')}`,
    subindex:`0x${Number(item.subindex).toString(16).toUpperCase().padStart(2,'0')}`,
    pdo:item.pdo?'Y':'N',
    storable:item.storable?'Y':'N',
    typeLabel:TYPE_LABELS[item.type]||item.type,
    display:DISPLAY_LABELS[item.display]||'十进制',
    defaultValue:item.default||'—',
  }));
  const containerKeys=new Set(entries.filter((item)=>item.subindex==='0x00'&&indexCounts.get(Number(item.index))>1).map((item)=>item.key));
  return {entries,containerKeys};
}
