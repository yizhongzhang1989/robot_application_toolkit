// The toolkit owns pattern discovery, parameter forms, unit conversion and geometry.
// This adapter supplies the shared host UI and same-origin JSON transport only.
const $=id=>document.getElementById(id);
const scripts=new Map();
let picker, loading, binding;
async function json(url,body){
  const response=await fetch(url,body===undefined?{cache:'no-store'}:{method:'POST',
    headers:{'Content-Type':'application/json'},body:JSON.stringify(body)});
  const data=await response.json();
  if(!response.ok)throw Error(data.error||'标定板请求失败');
  return data;
}
function loadScript(name){
  if(!scripts.has(name))scripts.set(name,new Promise((resolve,reject)=>{
    const script=document.createElement('script');
    script.src='/calibration-assets/toolkit/'+name;
    script.onload=resolve;
    script.onerror=()=>{scripts.delete(name);script.remove();reject(Error('无法加载标定板选择器'));};
    document.head.append(script);
  }));
  return scripts.get(name);
}
async function createPicker(){
  if(!$('pattern-picker')){
    const response=await fetch('/calibration-assets/web/pattern-picker.html');
    if(!response.ok)throw Error('无法加载标定板选择窗口');
    const template=document.createElement('template');template.innerHTML=await response.text();
    document.body.append(template.content);
    const css=document.createElement('link');css.rel='stylesheet';
    css.href='/calibration-assets/web/pattern-picker.css';document.head.append(css);
  }
  // Classic scripts expose PatternSelectionModal; don't copy its implementation.
  await loadScript('chessboard-config.js');
  await loadScript('pattern-modal.js');
  class Picker extends PatternSelectionModal {
    onPatternSelected(event){super.onPatternSelected(event);$('apply-pattern').disabled=true;}
    generateParameterForm(){
      super.generateParameterForm();
      for(const param of this.availablePatterns[this.selectedPattern].parameters){
        const input=$('modal-param-'+param.name);
        if(!input)continue;
        // Preserve zero-valued schema attributes; the native template uses ||.
        if(param.default===0)input.value='0';
        if(input.type==='number')for(const key of ['min','max']){
          if(param[key]!==undefined&&param[key]!==null)input.setAttribute(key,param[key]);
        }
        input.required=param.required!==false&&input.type!=='checkbox';
        // Native physical lengths accept continuous values (e.g. 0.0066 m).
        // Its spinner increment is not a geometry quantization constraint.
        if(param.type==='float')input.step='any';
      }
    }
    invalidate(){
      clearTimeout(this.timer);this.request=Symbol();this.validated=null;
      $('apply-pattern').disabled=true;$('pattern-preview-container').replaceChildren();
    }
    updatePreview(){
      this.invalidate();const request=this.request, owner=binding;
      $('pattern-info-display').textContent='正在生成预览…';
      this.timer=setTimeout(async()=>{
        try{
          const pattern=this.getCurrentConfiguration();$('apply-pattern').disabled=true;
          if(!pattern)return;
          if($('pattern-config-container').querySelector(':invalid'))throw Error('请检查参数范围和必填项');
          // A superseded HTTP request still occupies the native renderer. Wait
          // for it, then submit only the latest edit instead of racing its slot.
          await this.previewPending?.catch(()=>{});
          if(this.request!==request||binding!==owner)return;
          const pending=this.previewPending=json(owner.previewURL,{pattern});
          const result=await pending;
          if(this.request!==request||binding!==owner)return;
          const image=new Image();image.alt=result.pattern.name;
          image.src='data:image/png;base64,'+result.png;
          $('pattern-preview-container').replaceChildren(image);
          $('pattern-info-display').textContent=result.pattern.name+' · JSON 尺寸单位 m';
          this.validated=result.pattern;$('apply-pattern').disabled=false;
        }catch(error){if(this.request===request)$('pattern-info-display').textContent=error.message;}
      },180);
    }
    applyConfiguration(){
      if(!this.validated||!binding.canApply())return;
      const input=binding.input;input.value=JSON.stringify(this.validated,null,2);
      input.dispatchEvent(new Event('input',{bubbles:true}));
      const details=input.closest('details');if(details)details.open=true;
      $('pattern-picker').hidePopover();input.scrollIntoView({block:'nearest'});
      binding.notice('已填入 '+this.validated?.name+' 标定板参数');
    }
  }
  const modal=new Picker();modal.setupEventListeners();
  $('pattern-picker').addEventListener('toggle',event=>{if(event.newState==='closed')modal.invalidate();});
  return modal;
}
export function bindPatternPicker(button,input,options={}){
  button.removeAttribute('popovertarget');
  const owner={input,patternsURL:'/api/calibration/patterns',previewURL:'/api/calibration/pattern_preview',
    notice:()=>{},canApply:()=>true,...options};
  button.addEventListener('click',async()=>{
    binding=owner;
    try{
      loading??=createPicker();picker=await loading;
      if(binding!==owner||!owner.canApply())return;
      picker.invalidate();$('pattern-picker').showPopover();
      const select=$('pattern-type-select');select.disabled=true;
      $('pattern-info-display').textContent='正在加载标定板类型…';
      const definitions=await json(owner.patternsURL);
      if(binding!==owner||!$('pattern-picker').matches(':popover-open'))return;
      picker.availablePatterns=definitions;
      let current;try{current=JSON.parse(input.value);}catch{current=null;}
      const known=current?.parameters&&Object.hasOwn(definitions,current.pattern_id);
      picker.selectedConfig=known?current:null;
      select.replaceChildren(new Option('',known?current.pattern_id:''));
      picker.populatePatternSelect();$('apply-pattern').disabled=true;select.disabled=false;select.focus();
    }catch(error){
      if(!picker)loading=null;
      if($('pattern-info-display'))$('pattern-info-display').textContent=error.message;
      owner.notice(error.message);
    }
  });
}
