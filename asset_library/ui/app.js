import {AssetParameters} from './details.js';
const $=id=>document.getElementById(id),icon=name=>`<svg aria-hidden="true"><use href="#i-${name}"/></svg>`;
const escape=s=>String(s??'').replace(/[&<>"']/g,c=>({'&':'&amp;','<':'&lt;','>':'&gt;','"':'&quot;',"'":'&#39;'}[c]));
const params=new URLSearchParams(location.search);
const state={tab:'preview',query:params.get('q')||'',category:params.get('category')||'',source:params.get('source')||'',format:params.get('format')||'',layer:params.get('layer')||'',availability:params.get('availability')||'',assets:[],selected:null,total:0,bridge:{},visible:new Set(),pending:new Set(),generation:0,importing:false,importResult:null,importError:null};
let viewer,toastTimer;
let resultsPending=false, accessKnown=false;
let jointControls, previewGeneration=0, previewMode='poster', retryPreparation=false;
const thumbnailCache=new Map();
async function api(url,body){const response=await fetch(url,body===undefined?{}:{method:'POST',headers:{'Content-Type':'application/json'},body:JSON.stringify(body)});const result=await response.json();if(!response.ok)throw new Error(result.error||result.reason||'操作未完成');return result}
const assetParameters = new AssetParameters($('technicalDetails'), api);
function toast(message){$('toast').textContent=message;$('toast').hidden=false;clearTimeout(toastTimer);toastTimer=setTimeout(()=>$('toast').hidden=true,4500)}
function size(bytes){if(!Number.isFinite(bytes))return '在线 USD';return bytes>=1e9?(bytes/1e9).toFixed(2)+' GB':bytes>=1e6?(bytes/1e6).toFixed(1)+' MB':(bytes/1e3).toFixed(0)+' KB'}
function dimensions(value){return Array.isArray(value)&&value.length===3?value.map(n=>Number(n).toFixed(3)).join(' × ')+' m':'待记录'}
function properties(target,rows){$(target).innerHTML=rows.map(([label,value])=>`<div class="property-row"><dt>${escape(label)}</dt><dd>${escape(value??'待记录')}</dd></div>`).join('')}
function updateUrl(){const q=new URLSearchParams;for(const key of ['query','category','source','format','layer','availability'])if(state[key])q.set(key==='query'?'q':key,state[key]);if(state.selected&&!resultsPending)q.set('asset',state.selected.id);if(state.selected&&!resultsPending&&state.tab!=='preview')q.set('tab',state.tab);history.replaceState(null,'',q.size?'?'+q:'/')}
function refreshChips(){const active=['category','source','format','layer','availability'].filter(k=>state[k]);$('activeFilters').innerHTML=active.map(key=>`<button class="filter-chip" data-clear="${key}">${escape(key==='availability'?({local:'已在本机',online:'在线可下载'})[state[key]]:state[key])}${icon('close')}</button>`).join('');document.querySelectorAll('.category').forEach(b=>b.classList.toggle('active',b.dataset.category===state.category));$('collectionTitle').textContent=state.query?`“${state.query}”的搜索结果`:state.category||'浏览现有资产';$('collectionSummary').textContent=state.source||'机器人、设备与工厂场景';$('scopeLabel').textContent=state.availability==='online'?'官方在线资产':state.availability==='local'?'本机数字资产':'数字资产目录'}
const observer=new IntersectionObserver(entries=>{for(const e of entries){const id=e.target.dataset.id;if(e.isIntersecting){state.visible.add(id);ensureThumbnail(assetById(id))}else state.visible.delete(id)}},{root:$('assetScroll'),rootMargin:'70px'});
function displayName(asset) {
  if (asset.availability !== 'online') return asset.name;
  const model = asset.source_asset?.match(/_([a-z]\d+[a-z\d]*)$/i)?.[1];
  return model ? asset.name + ' · ' + model.toUpperCase() : asset.name;
}
function updateCategoryCounts(counts) {
  if (!counts) return;
  $('allCount').textContent = Object.values(counts).reduce((sum, count) => sum + count, 0).toLocaleString();
  for (const button of $('categories').querySelectorAll('[data-category]')) {
    const count = counts[button.dataset.category] || 0;
    button.querySelector('.count').textContent = count.toLocaleString();
  }
}
function robotPage(asset) {
  const q = new URLSearchParams(location.search);
  q.set('asset',asset.id);q.delete('tab');
  return '/robot?'+q;
}
function card(asset){const button=document.createElement('button');button.type='button';button.className='asset-card';button.dataset.id=asset.id;button.setAttribute('aria-label',`${displayName(asset)}，${asset.source}，查看详情`);button.innerHTML=`<div class="card-image"><div class="card-placeholder">${icon(asset.category==='机器人'?'robot':'cube')}</div><span class="format-chip">${escape(asset.format)}</span><span class="card-selected">${icon('check')}</span><span class="card-status">准备预览</span></div><div class="card-category">${escape(asset.category)}</div><div class="card-title">${escape(displayName(asset))}</div><div class="card-meta"><span>${escape(asset.availability==='online'?asset.source_asset:asset.source)}</span><span>${size(asset.bytes)}</span></div>`;button.addEventListener('click',()=>selectAsset(asset));
  button.dataset.version=asset.version;
  const cached=thumbnailCache.get(asset.id);
  if (asset.thumbnail_url) drawCardImage(button,asset,asset.thumbnail_url);
  else if (cached?.version===asset.version && cached.state==='ready') drawCardImage(button,asset,cached.thumbnail_url);
  else observer.observe(button);
  return button;
}
function displayDetailHeader(asset, message='') {
  $('detailCategory').textContent=asset?.category || '资产详情';
  $('detailName').textContent=asset ? displayName(asset) : '未选择资产';
  $('detailFilename').textContent=asset?.filename || message;
  $('closeDetail').hidden=!asset;
  for(const area of $('detailPanel').querySelectorAll('.detail-tabs,.detail-body,.detail-footer')){
    area.hidden=!asset;
  }
}
function clearSelection(message) {
  state.selected=null;
  assetParameters.reset();
  resetAssetPreview();
  for(const id of ['filePath','sourceInfo','overview','properties','description','tags','evidence','previewStats','previewNote']){
    $(id).replaceChildren();
  }
  for(const id of ['openWorkbench','originalSource','sourceLicense']){
    $(id).removeAttribute('href');
    $(id).hidden=true;
  }
  $('copyPath').hidden=true;
  $('detailPanel').classList.remove('open');
  displayDetailHeader(null,message);
  updateImport();
}
async function loadAssets(append=false,{initial=false,preferredId,delay=0}={}) {
  if(append && (resultsPending || $('loadMore').disabled)) return;
  const generation=++state.generation;
  const requested=preferredId || state.selected?.id || (initial ? params.get('asset') : null);
  const q=new URLSearchParams();
  for(const key of ['query','category','source','format','layer','availability']){
    if(state[key])q.set(key,state[key]);
  }
  q.set('offset',append?state.assets.length:0);
  q.set('limit',36);
  if(!append && requested)q.set('selected',requested);
  $('loadMore').disabled=true;
  if(!append){
    resultsPending=true;
    observer.disconnect();
    state.visible.clear();
    state.assets=[];
    $('assetGrid').replaceChildren();
    $('assetScroll').scrollTop=0;
    $('emptyState').hidden=true;
    $('loadMore').hidden=true;
    $('resultCount').textContent='正在搜索…';
    displayDetailHeader(null,'正在核对搜索结果…');
    $('detailPanel').classList.remove('open');
    updateImport();
    if(!initial)updateUrl();
  }
  try{
    if(delay)await new Promise(resolve=>setTimeout(resolve,delay));
    if(generation!==state.generation)return;
    const data=await api('/api/assets?'+q);
    if(generation!==state.generation)return;
    state.assets=append?[...state.assets,...data.assets]:data.assets;
    state.total=data.total;
    resultsPending=false;
    for(const asset of data.assets)$('assetGrid').append(card(asset));
    $('resultCount').innerHTML=`<strong>${state.total.toLocaleString()}</strong> 项资产 <span class="result-shown">· 已显示 ${state.assets.length}</span>`;
    $('emptyState').hidden=state.total!==0;
    $('loadMore').hidden=state.assets.length>=state.total;
    updateCategoryCounts(data.category_counts);
    refreshChips();
    if(!append){
      const first=initial && !requested && innerWidth>760 ? data.assets[0] : null;
      const target=data.selected_asset || first;
      if(!target){
        clearSelection(state.total?'请从当前结果中选择资产。':'当前搜索和筛选条件下没有资产。');
      }else if(state.selected?.id===target.id && state.selected.version===target.version){
        // 相同版本仍匹配时保留用户正在查看的参数、模型与姿态。
        state.selected=target;
        displayDetailHeader(target);
        $('openWorkbench').href=robotPage(target);
        updateImport();
      }else{
        selectAsset(target);
      }
    }
    updateSelected();
    updateUrl();
  }catch(error){
    if(generation!==state.generation)return;
    toast(error.message);
    if(!append){
      resultsPending=false;
      state.total=0;
      clearSelection('资产读取失败，请重新搜索。');
      $('resultCount').textContent='资产读取失败';
      updateUrl();
    }
  }finally{
    if(generation===state.generation)$('loadMore').disabled=false;
  }
}
function updateSelected(){document.querySelectorAll('.asset-card').forEach(b=>{const selected=b.dataset.id===state.selected?.id;b.classList.toggle('selected',selected);b.setAttribute('aria-pressed',selected)})}
function assetById(id){return state.assets.find(a=>a.id===id)||(state.selected?.id===id?state.selected:null)}
function drawCardImage(button,asset,url) {
  const box=button.querySelector('.card-image'), status=button.querySelector('.card-status');
  const image=box.querySelector('img') || new Image();
  if(image.getAttribute('src')===url)return;
  image.loading='lazy';image.alt=asset.name;image.referrerPolicy='no-referrer';
  image.onload=()=>{box.querySelector('.card-placeholder')?.remove();status.hidden=true;};
  image.onerror=()=>{image.remove();status.hidden=false;status.textContent='缩略图暂不可用';};
  image.src=url;
  if(!image.parentElement)box.prepend(image);
}
function applyThumbnail(asset,result) {
  const button=document.querySelector(`.asset-card[data-id="${asset.id}"]`);
  if(button && button.dataset.version===asset.version) {
    const status=button.querySelector('.card-status');
    if(result.state==='ready')drawCardImage(button,asset,result.thumbnail_url);
    else status.textContent=result.state==='error'?'缩略图暂不可用':'正在准备缩略图…';
    if(result.state==='ready' || result.state==='error'){
      observer.unobserve(button);state.visible.delete(asset.id);
    }
  }
  if(previewMode==='poster' && state.selected?.id===asset.id && state.selected.version===asset.version) {
    if(result.state==='ready')displayPoster(asset,result.thumbnail_url);
    else if(result.state==='error')showViewerMessage('缩略图暂不可用，可进入 3D 预览。');
  }
}
async function ensureThumbnail(asset) {
  if(!asset || asset.availability!=='local' || asset.thumbnail_url)return;
  const cached=thumbnailCache.get(asset.id);
  if(cached?.version===asset.version && ['ready','error'].includes(cached.state)){
    applyThumbnail(asset,cached);
    return;
  }
  const key=asset.id+'@'+asset.version;
  if(state.pending.has(key) || state.pending.size>=4)return;
  state.pending.add(key);
  let result;
  try{result=await api('/api/thumbnail/'+asset.id);}
  catch(error){result={state:'error',error:error.message};}
  finally{state.pending.delete(key);}
  if(assetById(asset.id)?.version!==asset.version)return;
  thumbnailCache.set(asset.id,{...result,version:asset.version});
  applyThumbnail(asset,result);
}
setInterval(()=>{
  if(document.hidden)return;
  const asset=state.selected;
  if(previewMode==='poster' && state.tab==='preview' && asset?.availability==='local'
      && !$('officialPreview').getAttribute('src')){
    const known=thumbnailCache.get(asset.id);
    if(known?.version!==asset.version || known.state!=='error')ensureThumbnail(asset);
  }
  for(const id of state.visible)ensureThumbnail(assetById(id));
},1400);
function selectAsset(asset) {
  if(resultsPending)return;
  state.selected=asset;
  displayDetailHeader(asset);
  $('openWorkbench').hidden=asset.category!=='机器人'||asset.availability!=='local';
  $('openWorkbench').href=robotPage(asset);
  assetParameters.reset();
  if(!$('infoTab').hidden)assetParameters.open(asset);
  updateSelected();
  $('detailPanel').classList.add('open');
  $('filePath').textContent=asset.path||'下载后可查看本机原件';
  $('copyPath').hidden=!asset.path;
  $('description').textContent=asset.description||'此资产尚未补充用途描述。';
  $('evidence').textContent=asset.evidence;
  $('tags').innerHTML=(asset.tags||[]).filter(Boolean).map(t=>`<span>${escape(t)}</span>`).join('');
  properties('overview',[['资产来源',asset.source],['文件格式',asset.format],['尺寸 XYZ',dimensions(asset.dimensions_m)],['资产层级',({'L1':'L1 · 制作资产','L2':'L2 · 仿真运行','L3':'L3 · 前端展示'})[asset.layer]],['授权声明',asset.license]]);
  showSourceInfo(asset);
  properties('properties',[['文件格式',asset.format],['入口文件大小',asset.bytes==null?null:size(asset.bytes)],['目录登记尺寸',asset.dimensions_m?dimensions(asset.dimensions_m):null]]);
  $('previewStats').textContent='—';
  $('previewNote').hidden=true;
  updateImport();
  updateUrl();
  showAssetPoster(asset);
}
function showSourceInfo(asset) {
  const rows = [['资产来源', asset.source], ['原文件大小', size(asset.bytes)]];
  if (asset.publisher) rows.push(['发布方', asset.publisher]);
  if (asset.source_revision) rows.push(['上游修订', asset.source_revision]);
  rows.push(['文件标识', asset.version], ['资产编号', asset.id]);
  properties('sourceInfo', rows);
  for (const [id, url] of [['originalSource', asset.source_url], ['sourceLicense', asset.license_url]]) {
    const link = $(id);
    link.hidden = !url?.startsWith('https://');
    if (link.hidden) link.removeAttribute('href');
    else link.href = url;
  }
}
function showViewerMessage(message,loading=false){$('viewerMessage').hidden=false;$('viewerMessage').classList.toggle('loading',loading);$('viewerMessage').querySelector('span').textContent=message}
function resetAssetPreview() {
  previewGeneration++;
  previewMode='poster';
  retryPreparation=false;
  viewer?.clearModel();
  jointControls?.selectAsset(null);
  $('jointPanel').hidden=true;
  $('viewer').classList.add('poster-mode');
  $('viewer').classList.remove('online');
  const poster=$('officialPreview');
  poster.onload=null;poster.onerror=null;poster.hidden=true;poster.removeAttribute('src');
  $('enter3d').hidden=true;
  $('previewStats').textContent='';
  $('viewerInstructions').textContent='';
}
function displayPoster(asset,url) {
  const poster=$('officialPreview');
  if(poster.getAttribute('src')===url)return;
  const generation=previewGeneration;
  poster.alt=asset.name+' · 预览图';
  poster.referrerPolicy='no-referrer';
  poster.onload=()=>{
    if(previewGeneration!==generation || previewMode!=='poster')return;
    poster.hidden=false;$('viewerMessage').hidden=true;
  };
  poster.onerror=()=>{
    if(previewGeneration!==generation || previewMode!=='poster')return;
    poster.hidden=true;showViewerMessage(asset.availability==='online'?'官方预览图暂不可用。':'缩略图暂不可用，可进入 3D 预览。');
  };
  poster.src=url;
  if(poster.complete && poster.naturalWidth)poster.onload();
}
function showAssetPoster(asset) {
  resetAssetPreview();
  const online=asset.availability==='online';
  $('viewer').classList.toggle('online',online);
  $('enter3d').hidden=online;
  $('enter3d').disabled=false;
  $('enter3d').querySelector('span').textContent='进入 3D 预览';
  document.querySelector('[data-tab=preview]').textContent=online?'官方预览':'预览';
  $('previewStats').textContent=online?'官方预览图':'缩略图';
  showViewerMessage('正在准备预览图…',true);
  if(asset.thumbnail_url)displayPoster(asset,asset.thumbnail_url);
  else if(state.tab==='preview')ensureThumbnail(asset);
}
function showModelMetadata(asset,m) {
  $('previewStats').textContent=(m.triangle_count||0).toLocaleString()+' 面';
  properties('properties',[['文件格式',asset.format],['原文件大小',size(asset.bytes)],['预览包围盒',dimensions(m.dimensions_m)],['几何数量',m.geometry_count],['三角面数量',(m.triangle_count||0).toLocaleString()],['声明关节',m.joint_count??'待记录'],['预览坐标来源',m.up_axis||'待记录']]);
  if(!asset.dimensions_m)properties('overview',[['资产来源',asset.source],['文件格式',asset.format],['预览包围盒',dimensions(m.dimensions_m)],['资产层级',asset.layer],['授权声明',asset.license]]);
  if(m.preview_note){$('previewNote').hidden=false;$('previewNote').textContent=m.preview_note;}
}
async function enter3D(refresh=false) {
  const asset=state.selected;
  if(!asset || asset.availability!=='local' || resultsPending)return;
  const generation=++previewGeneration;
  previewMode='loading';
  $('enter3d').hidden=true;
  $('officialPreview').hidden=true;
  $('viewer').classList.add('poster-mode');
  $('jointPanel').hidden=true;
  $('previewStats').textContent='';
  showViewerMessage('正在准备 3D 预览…',true);
  try{
    const [{AssetViewer},{JointControls}]=await Promise.all([import('./viewer.js'),import('./robot-joints.js')]);
    if(generation!==previewGeneration)return;
    if(!viewer){
      try{viewer=new AssetViewer($('viewerCanvas'));}
      catch{throw new Error('浏览器未能启用 WebGL，请检查硬件加速设置。');}
      jointControls=new JointControls($('jointPanel'),viewer,api);
    }
    let result=refresh ? await api('/api/preview/refresh',{id:asset.id}) : await api('/api/preview/'+asset.id);
    while(result.state==='building' || result.state==='queued'){
      if(generation!==previewGeneration)return;
      showViewerMessage(result.state==='building'?'正在生成三维模型…':'三维模型已加入准备队列…',true);
      await new Promise(resolve=>setTimeout(resolve,1000));
      if(generation!==previewGeneration)return;
      result=await api('/api/preview/'+asset.id);
    }
    if(generation!==previewGeneration)return;
    if(result.state!=='ready'){
      retryPreparation=true;
      throw new Error(result.error || '模型尚未准备完成');
    }
    retryPreparation=false;
    showViewerMessage('正在加载 3D 模型…',true);
    const loaded=await viewer.load(result.model_url);
    if(!loaded || generation!==previewGeneration)return;
    $('viewer').classList.remove('poster-mode');
    $('viewerMessage').hidden=true;
    previewMode='interactive';
    jointControls.selectAsset(asset);
    jointControls.load(asset);
    showModelMetadata(asset,result.metadata);
    $('viewerInstructions').textContent='拖动旋转 · 滚轮缩放 · 右键平移';
    if(result.thumbnail_url){
      asset.thumbnail_url=result.thumbnail_url;
      applyThumbnail(asset,{state:'ready',thumbnail_url:result.thumbnail_url});
    }
    for(const id of ['wireframe','autoRotate'])$(id).setAttribute('aria-pressed','false');
    viewer.setRotate(false);viewer.resize();
  }catch(error){
    if(generation!==previewGeneration)return;
    previewMode='error';
    showViewerMessage('3D 预览加载失败 · '+error.message);
    $('enter3d').hidden=false;
    $('enter3d').querySelector('span').textContent='重试 3D 预览';
  }
}
$('enter3d').addEventListener('click',()=>enter3D(retryPreparation && accessKnown && !state.bridge.read_only));
async function checkConnection() {
  try{
    state.bridge=await api('/api/isaac/status');
    accessKnown=true;
  }catch{
    state.bridge={...state.bridge,connected:false,ready:false,reason:'连接检查失败'};
    accessKnown=false;
  }
  const status = state.bridge;
  $('connection').classList.toggle('connected', status.ready);
  $('connection').classList.toggle('paused', status.connected && !status.ready);
  $('connectionText').textContent = status.read_only ? '局域网浏览' : status.connected ? 'Isaac Sim 已连接' : '连接 Isaac Sim';
  $('connection').title = status.reason;
  $('connection').disabled = Boolean(status.read_only);
  $('refresh').hidden = Boolean(status.read_only);
  $('refreshPreview').hidden = Boolean(status.read_only);
  updateImport();
}
function updateImport() {
  const asset = state.selected;
  const online = asset?.availability === 'online';
  const readOnly = Boolean(state.bridge.read_only);
  $('importAsset').hidden = readOnly;
  $('viewer').classList.toggle('online', online);
  $('importAsset').disabled = !accessKnown || resultsPending || Boolean(state.importing) || !asset || (!online && (!asset.importable || !state.bridge.ready));
  $('importAsset').querySelector('span').textContent = state.importing && state.importing===asset?.id ? (online ? '正在下载并准备…' : '正在导入…') : online ? '下载到本机' : '导入 Isaac Sim';
  if (readOnly) {
    $('importAsset').disabled = true;
    $('importMessage').textContent = '局域网浏览 · 导入和资源准备请在服务器本机操作';
    $('filePath').textContent = asset ? (online ? '可在下方查看官方来源' : '已收录在本机资产库') : '';
    $('copyPath').hidden = true;
    return;
  }
  if (state.importing) {
    if(state.importing!==asset?.id)$('importMessage').textContent='正在完成另一项资产操作。';
    return;
  }
  const id = asset?.id;
  if (state.importResult?.id === id && state.importResult) $('importMessage').textContent = '已导入：' + state.importResult.prim_path;
  else if (state.importError?.id === id && state.importError) $('importMessage').textContent = state.importError.message;
  else $('importMessage').textContent = online ? '下载选中的 USD 和依赖后可进行本机 3D 预览与导入。' : !asset?.importable && asset ? '该资产可浏览，导入时请作为独立场景打开。' : asset ? (state.bridge.reason || '正在检查 Isaac Sim 连接') : '选择资产后可导入当前 Isaac Sim 场景';
}
async function downloadAsset(asset, generation) {
  let result = await api('/api/acquire', {id:asset.id});
  while (result.state === 'downloading') {
    await new Promise(resolve => setTimeout(resolve, 1500));
    result = await api('/api/acquire/' + asset.id);
  }
  if (result.state !== 'ready') throw new Error(result.error || '下载任务未完成');
  const local = await api('/api/assets/' + result.asset_id);
  const stillSelected=()=>generation===state.generation && state.selected?.id===asset.id;
  if(stillSelected())await initCatalog();
  if(!stillSelected()){
    toast('已下载 '+local.name);
    return;
  }
  state.source = local.source;
  state.availability = 'local';
  state.query = '';
  state.category = '';
  state.format = '';
  state.layer = '';
  $('search').value = '';
  for(const key of ['source','format','layer','availability'])$(key).value=state[key];
  await loadAssets(false,{preferredId:local.id});
  toast('已下载 ' + local.name + '，可导入 Isaac Sim');
}
$('importAsset').addEventListener('click', async () => {
  const asset = state.selected;
  if (!asset || resultsPending || state.importing || $('importAsset').disabled || state.bridge.read_only) return;
  state.importing = asset.id;
  state.importError = null;
  $('importMessage').textContent = asset.availability === 'online'
    ? '正在准备该资产的完整 USD 包和本机预览…'
    : '正在将原始资产引用到当前场景…';
  updateImport();
  try {
    if (asset.availability === 'online') {
      await downloadAsset(asset,state.generation);
    } else {
      const result = await api('/api/isaac/import', {id:asset.id, version:asset.version, stage_id:state.bridge.stage_id});
      if (!result.ok) throw new Error(result.error || result.reason || '导入未完成');
      state.importResult = {id:asset.id, prim_path:result.prim_path};
      toast('已导入 ' + asset.name + '，可在 Isaac Sim 中 Ctrl+Z 撤销');
    }
  } catch (error) {
    state.importError = {id:asset.id, message:error.message};
    toast(error.message);
  } finally {
    state.importing = false;
    updateImport();
  }
});
function changeFilters(){
  for(const key of ['source','format','layer','availability'])state[key]=$(key).value;
  loadAssets();
}
$('search').value=state.query;
$('searchForm').addEventListener('submit',e=>{
  e.preventDefault();state.query=$('search').value.trim();loadAssets();
});
$('search').addEventListener('input',()=>{
  state.query=$('search').value.trim();
  loadAssets(false,{delay:280});
});
for(const id of ['source','format','layer','availability'])$(id).addEventListener('change',changeFilters);
$('categories').addEventListener('click',e=>{const b=e.target.closest('[data-category]');if(b){state.category=b.dataset.category;loadAssets();$('sidebar').classList.remove('open')}});document.querySelector('.category.all').addEventListener('click',()=>{state.category='';loadAssets()});
function clearFilters(){for(const k of ['query','category','source','format','layer','availability'])state[k]='';$('search').value='';for(const k of ['source','format','layer','availability'])$(k).value='';loadAssets()}
$('clearFilters').addEventListener('click',clearFilters);$('emptyReset').addEventListener('click',clearFilters);$('activeFilters').addEventListener('click',e=>{const b=e.target.closest('[data-clear]');if(b){const key=b.dataset.clear;state[key]='';if($(key))$(key).value='';loadAssets()}});
$('loadMore').addEventListener('click',()=>loadAssets(true));
for(const [id,compact] of [['gridView',false],['listView',true]])$(id).addEventListener('click',()=>{$('assetGrid').classList.toggle('compact',compact);for(const [key,value] of [['gridView',!compact],['listView',compact]]){$(key).classList.toggle('selected',value);$(key).setAttribute('aria-pressed',value)}});
function showDetailTab(tab) {
  state.tab = tab;
  document.querySelectorAll('[data-tab]').forEach(button => {
    const active = button.dataset.tab === tab;
    button.classList.toggle('active', active);
    button.setAttribute('aria-selected', active);
    $(button.dataset.tab + 'Tab').hidden = !active;
  });
  if (tab === 'info' && state.selected) assetParameters.open(state.selected);
  viewer?.resize();
}
document.querySelectorAll('[data-tab]').forEach(button => button.addEventListener('click', () => {
  showDetailTab(button.dataset.tab);
  updateUrl();
}));
if (['info', 'files'].includes(params.get('tab'))) showDetailTab(params.get('tab'));
$('resetView').addEventListener('click',()=>viewer?.reset());for(const [id,method] of [['wireframe','setWireframe'],['autoRotate','setRotate']])$(id).addEventListener('click',()=>{const value=$(id).getAttribute('aria-pressed')!=='true';$(id).setAttribute('aria-pressed',value);viewer?.[method](value)});
$('fullscreen').addEventListener('click',()=>{if(document.fullscreenElement)document.exitFullscreen();else $('viewer').requestFullscreen().catch(()=>toast('浏览器未允许全屏预览'))});
$('copyPath').addEventListener('click',async()=>{if(!state.selected)return;try{await navigator.clipboard.writeText(state.selected.path);toast('已复制原始文件路径')}catch{toast('浏览器不支持剪贴板，请从上方路径选择复制')}});
$('closeDetail').addEventListener('click',()=>{
  clearSelection('请从当前结果中选择资产。');
  updateSelected();
  updateUrl();
});
$('toggleFilters').addEventListener('click',()=>$('sidebar').classList.toggle('open'));
$('connection').addEventListener('click',()=>{$('connectionDetail').textContent=state.bridge.reason||'正在检查连接';$('connectionDialog').showModal()});$('closeDialog').addEventListener('click',()=>$('connectionDialog').close());$('recheckConnection').addEventListener('click',async()=>{await checkConnection();$('connectionDetail').textContent=state.bridge.reason});
$('refresh').addEventListener('click',async()=>{$('refresh').disabled=true;try{await api('/api/refresh',{});await initCatalog();await loadAssets();toast('资产目录已刷新')}catch(error){toast(error.message)}finally{$('refresh').disabled=false}});
document.addEventListener('keydown',e=>{if(e.key==='/'&&!['INPUT','TEXTAREA','SELECT'].includes(document.activeElement.tagName)){e.preventDefault();$('search').focus()}if(e.key==='Escape'){$('sidebar').classList.remove('open');$('detailPanel').classList.remove('open')}});
$('panelResizer').addEventListener('pointerdown',e=>{const handle=e.currentTarget;handle.setPointerCapture(e.pointerId);handle.classList.add('dragging');const move=ev=>document.documentElement.style.setProperty('--detail-width',Math.min(innerWidth*.58,Math.max(310,innerWidth-ev.clientX))+'px');const up=()=>{handle.classList.remove('dragging');handle.removeEventListener('pointermove',move);handle.removeEventListener('pointerup',up)};handle.addEventListener('pointermove',move);handle.addEventListener('pointerup',up)});
async function initCatalog(){const data=await api('/api/catalog');$('allCount').textContent=data.total.toLocaleString(); $('availability').value=state.availability; for(const option of $('availability').options){if(option.value)option.textContent=(option.value==='local'?'已在本机':'在线可下载')+' · '+(data.availability[option.value]||0).toLocaleString();}$('categories').innerHTML=data.categories.map(c=>`<button class="category" data-category="${escape(c.name)}"><span>${escape(c.name)}</span><span class="count">${c.count.toLocaleString()}</span></button>`).join('');for(const [id,rows] of [['source',data.sources.map(s=>({value:s.name,label:`${s.name} · ${s.count}`}))],['format',data.formats.map(s=>({value:s,label:s}))],['layer',data.layers.map(s=>({value:s,label:{L1:'L1 · 制作资产',L2:'L2 · 仿真运行',L3:'L3 · 前端展示'}[s]}))]]){const select=$(id);select.length=1;for(const r of rows)select.add(new Option(r.label,r.value));select.value=state[id]}$('indexTime').textContent='索引更新 '+data.updated_at;$('catalogWarning').hidden=!data.warnings.length;$('catalogWarning').textContent=data.warnings.join('；')}
async function init(){try{await initCatalog();if(!state.generation)await loadAssets(false,{initial:true});await checkConnection();setInterval(checkConnection,5000)}catch(error){toast(error.message);$('resultCount').textContent='资产目录暂时不可用'}}init();

$('refreshPreview').addEventListener('click',()=>enter3D(true));
