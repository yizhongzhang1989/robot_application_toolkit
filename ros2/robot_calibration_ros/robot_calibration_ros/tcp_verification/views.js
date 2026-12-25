import * as T from 'three';
import {CalibrationScene} from '/calibration-assets/web/calibration_scene.js';

const $=id=>document.getElementById(id);
const pose=p=>new T.Matrix4().compose(new T.Vector3(...p.position),
  new T.Quaternion(...p.orientation),new T.Vector3(1,1,1));
const matrix=m=>Array.from({length:4},(_,i)=>[0,1,2,3].map(j=>m.elements[j*4+i]));

export function start(read,setText,fetchChecked){
  const scene=new CalibrationScene($('robot-3d'),$('world'),text=>setText('model-status',text));
  $('reset').onclick=()=>scene.reset();
  const path=new T.Group();
  scene.scene.add(path);
  const marker=new T.Mesh(new T.SphereGeometry(.005,14,8),
    new T.MeshBasicMaterial({color:0xffbd59,depthTest:false}));
  marker.renderOrder=4;
  scene.scene.add(marker);
  const tip=new T.Mesh(new T.SphereGeometry(.006,16,10),
    new T.MeshBasicMaterial({color:0xcf87ff,depthTest:false}));
  tip.name='verification-tip';
  tip.renderOrder=5;
  const stem=new T.Line(new T.BufferGeometry().setFromPoints([new T.Vector3(),new T.Vector3(0,0,1)]),
    new T.LineBasicMaterial({color:0xcf87ff,depthTest:false}));
  scene.scene.add(tip,stem);
  let drawn='';
  function trace(s,show){
    const key=show?s.sha:'';
    marker.visible=false;
    if(drawn!==key){
      drawn=key;scene.disposeModel(path);path.clear();
      if(show){
        const points=s.preview.points.map(p=>new T.Vector3(...p.target_xyz).multiplyScalar(.001));
        const route=(s.preview.path_m || []).map(p=>new T.Vector3(...p));
        path.add(new T.Line(new T.BufferGeometry().setFromPoints(route),
          new T.LineBasicMaterial({color:0x48b8d4})));
        path.add(new T.Points(new T.BufferGeometry().setFromPoints(points),
          new T.PointsMaterial({color:0x84ebdb,size:.005})));
      }
    }
    const p=show && s.preview.points.find(p=>p.index===s.progress.index);
    if(p){marker.position.fromArray(p.target_xyz).multiplyScalar(.001);marker.visible=true;}
  }
  function draw({state:s,equipment,choice:c,reviewed},live){
    const sim=s.mode==='sim';
    const robot=equipment?.robots.find(r=>r.id===c.robot);
    const active=equipment?.active;
    const saved=active?.robots[c.robot];
    const feedback=live.find(r=>r.id===c.robot)?.state;
    const frame=feedback?.frames;
    const valid=robot && feedback?.connected && feedback.tcp_pose && frame?.tool &&
        !feedback.errors?.length && !feedback.stop_unconfirmed && !feedback.recovery_required;
    const matched=valid && saved && active.manifest.setup_id===c.setup &&
        saved.base.model_sha256 && saved.base.model_sha256===frame.model_sha256 &&
        saved.base.reference && frame.reference && pose(saved.base.reference).equals(pose(frame.reference));
    trace(s,!!(s.preview && reviewed && c.robot===s.config.robot &&
        (sim || matched && s.preview.version===active.manifest.version)));
    tip.visible=stem.visible=false;
    let tipLabel='';
    if(sim){
      setText('model-status','演练 · 合成基座坐标，非实时反馈');
      return;
    }
    if(!valid){
      scene.invalidate();setText('tip','');
      setText('model-status','机器人显示不可用：'+(!robot?'所选机器人未出现在设备目录':
        !feedback?'尚未收到机器人状态':!feedback.connected?'机器人未连接':
        feedback.errors?.length?feedback.errors.join('；'):feedback.stop_unconfirmed?'停止尚未确认':
        feedback.recovery_required?'控制器要求恢复':'状态缺少 TCP 位姿或工具坐标'));
      return;
    }
    const edges=[],cameras=[];
    if(matched){
      const flange=pose(feedback.tcp_pose).multiply(pose(frame.tool).invert());
      const tool=saved.tcp.tools[c.tool]?.candidate_tool;
      if(tool){
        tip.position.setFromMatrixPosition(flange.clone().multiply(pose(tool)));
        const origin=new T.Vector3().setFromMatrixPosition(flange);
        stem.geometry.attributes.position.setXYZ(0,...origin.toArray());
        stem.geometry.attributes.position.setXYZ(1,...tip.position.toArray());
        stem.geometry.attributes.position.needsUpdate=true;
        stem.geometry.computeBoundingSphere();
        tip.visible=stem.visible=true;
        tipLabel=c.tool+' · TCP / mm  '+tip.position.toArray().map(x=>(1000*x).toFixed(2)).join(' / ');
      }
      for(const id of [c.camera,c.wrist]){
        const ext=active.cameras[id]?.extrinsics;
        if(!ext || ext.robot_id!==c.robot || !equipment.cameras.includes(id))continue;
        let transform=ext.camera_to_base;
        if(ext.mount==='tcp'){
          const capture=saved.tcp.capture_frames[id];
          if(!capture?.tool || capture.model_sha256!==frame.model_sha256)continue;
          transform=matrix(flange.clone().multiply(pose(capture.tool)).multiply(new T.Matrix4().set(...ext.camera_to_tcp.flat())));
        }
        if(!transform)continue;
        edges.push({parent:'robot/'+c.robot+'/base',child:'camera/'+id,matrix:transform});
        cameras.push({id,frame:'camera/'+id});
      }
    }
    setText('tip',tipLabel);
    scene.update({robots:[{...robot,state:feedback}],view_robot_id:c.robot,scene:{edges,cameras}});
  }
  async function tick(){
    try {
      const current=read();
      if(!current.state)return;
      let live=[];
      if(current.state.mode==='hardware'){
        const res=await fetchChecked('/api/verify/live',{signal:AbortSignal.timeout(500),cache:'no-store'});
        live=await res.json();
      }
      draw(read(),live);
    } catch(e) {
      scene.invalidate();tip.visible=stem.visible=false;setText('tip','');
      setText('model-status','机器人显示更新失败：'+e.message);
    } finally {setTimeout(tick,100);}
  }
  tick();
}
