import * as THREE from 'three';
import {OrbitControls} from 'three/addons/controls/OrbitControls.js';
import URDFLoader from '/calibration-assets/vendor/URDFLoader.js';

// Rendering only: robot kinematics/models remain in the controller dependency.
export class CalibrationScene {
  constructor(canvas, container, status) {
    this.status=status;this.models=new Map();this.modelUrls=new Map();this.modelErrors=new Map();this.generation=0;this.robotId=null;this.last=null;
    this.scene=new THREE.Scene();this.scene.background=new THREE.Color('#101b28');
    this.camera=new THREE.PerspectiveCamera(42,1,.005,30);this.camera.up.set(0,0,1);
    this.renderer=new THREE.WebGLRenderer({canvas,antialias:true});
    this.renderer.setPixelRatio(Math.min(devicePixelRatio,2));
    this.controls=new OrbitControls(this.camera,canvas);this.controls.enableDamping=true;
    this.scene.add(new THREE.HemisphereLight('#e4f4ff','#53627b',2.4));
    const light=new THREE.DirectionalLight('#ffffff',3);light.position.set(1,-2,3);this.scene.add(light);
    const grid=new THREE.GridHelper(2,20,'#446078','#24384a');grid.rotation.x=Math.PI/2;this.scene.add(grid);
    this.scene.add(new THREE.AxesHelper(.15));
    this.teachingGroup=new THREE.Group();this.scene.add(this.teachingGroup);this.teachingKey='';this.teachingMarkers=new Map();this.teachingBuilds=0;
    this.tcp=new THREE.AxesHelper(.08);this.scene.add(this.tcp);this.tcp.visible=false;
    this.cameraGroup=new THREE.Group();this.cameraGroup.add(new THREE.AxesHelper(.09));
    const body=new THREE.Mesh(new THREE.BoxGeometry(.045,.03,.025),new THREE.MeshStandardMaterial({color:'#3dcac9'}));body.position.z=-.015;this.cameraGroup.add(body);
    const points=[0,0,0,-.08,-.06,.16, 0,0,0,.08,-.06,.16, 0,0,0,.08,.06,.16, 0,0,0,-.08,.06,.16, -.08,-.06,.16,.08,-.06,.16, .08,-.06,.16,.08,.06,.16, .08,.06,.16,-.08,.06,.16, -.08,.06,.16,-.08,-.06,.16];
    const frustum=new THREE.BufferGeometry();frustum.setAttribute('position',new THREE.Float32BufferAttribute(points,3));this.cameraGroup.add(new THREE.LineSegments(frustum,new THREE.LineBasicMaterial({color:'#5bd1dc'})));this.cameraGroup.visible=false;this.scene.add(this.cameraGroup);
    this.board=new THREE.Group();this.board.add(new THREE.AxesHelper(.08));this.board.visible=false;this.scene.add(this.board);this.pattern=null;
    const resize=()=>{const {width,height}=container.getBoundingClientRect();this.renderer.setSize(width,height,false);this.camera.aspect=width/height;this.camera.updateProjectionMatrix();};new ResizeObserver(resize).observe(container);resize();this.reset();
    this.renderer.setAnimationLoop(()=>{this.expireObservation();this.controls.update();this.renderer.render(this.scene,this.camera);});
  }
  invalidate(){this.last=null;this.observation=null;window.calibrationObservedBoard={visible:false};for(const model of this.models.values())if(model)model.visible=false;for(const object of this.extrinsics?.values()||[])object.visible=false;this.tcp.visible=false;this.status('等待新鲜状态；旧位姿已隐藏');}
  expireObservation(){
    if(this.observation&&Date.now()/1000>=this.observation.expires_unix){
      const object=this.extrinsics?.get(this.observation.board.frame);if(object)object.visible=false;
      this.observation=null;window.calibrationObservedBoard={visible:false};
    }
  }
  reset(){this.camera.position.set(.9,-1.05,.8);this.controls.target.set(.15,0,.25);this.controls.update();}
  updateTeaching(data,poses){
    const teaching=data.teaching,base=teaching&&poses.get(`robot/${teaching.robot_id}/base`);
    this.teachingGroup.visible=!!base;
    if(!base){window.calibrationTeachingScene={pathPoints:0,waypoints:0};return;}
    this.teachingGroup.matrixAutoUpdate=false;this.teachingGroup.matrix.copy(base);this.teachingGroup.matrixWorldNeedsUpdate=true;
    const signature=JSON.stringify([teaching.session_id,teaching.revision,teaching.waypoints.length,teaching.preview?.id]);
    if(signature===this.teachingKey){this.highlightTeaching(data.job?.point_id);return;}this.teachingKey=signature;
    this.teachingGroup.traverse(o=>{o.geometry?.dispose();if(o.material){o.material.map?.dispose();o.material.dispose();}});this.teachingGroup.clear();
    this.teachingMarkers.clear();this.teachingBuilds++;
    const path=teaching.preview?.path||teaching.path;
    if(path.length>1){
      const geometry=new THREE.BufferGeometry().setFromPoints(path.map(p=>new THREE.Vector3(...p)));
      this.teachingGroup.add(new THREE.Line(geometry,new THREE.LineBasicMaterial({color:'#53b7f5'})));
    }
    for(const [index,point] of teaching.waypoints.entries()){
      const color=point.split==='validation'?'#65dfb2':'#ffb068';
      const group=new THREE.Group();group.position.fromArray(point.pose.position);group.quaternion.fromArray(point.pose.orientation);
      const marker=new THREE.Mesh(new THREE.SphereGeometry(.0035,10,8),new THREE.MeshBasicMaterial({color}));group.add(marker);
      group.add(new THREE.AxesHelper(.014));this.teachingGroup.add(group);
      const canvas=document.createElement('canvas');canvas.width=64;canvas.height=40;
      const ctx=canvas.getContext('2d');ctx.fillStyle='#ffffff';ctx.font='bold 26px sans-serif';ctx.textAlign='center';ctx.fillText(String(index+1),32,29);
      const texture=new THREE.CanvasTexture(canvas),label=new THREE.Sprite(new THREE.SpriteMaterial({map:texture,color,depthTest:false}));
      label.position.fromArray(point.pose.position);label.position.z+=.012;label.scale.set(.025,.016,1);this.teachingGroup.add(label);
      this.teachingMarkers.set(point.id,{marker,label,color});
    }
    this.highlightTeaching(data.job?.point_id);
    window.calibrationTeachingScene={pathPoints:teaching.path.length,waypoints:teaching.waypoints.length,robot:teaching.robot_id,rebuilds:this.teachingBuilds};
  }
  highlightTeaching(current){for(const [id,{marker,label,color}] of this.teachingMarkers){const tint=id===current?'#ffe170':color;marker.material.color.set(tint);label.material.color.set(tint);}}
  transform(object,matrix){object.matrixAutoUpdate=false;object.matrix.set(...matrix.flat());object.matrixWorldNeedsUpdate=true;}
  removeModel(id){
    const previous=this.models.get(id);
    if(previous){this.scene.remove(previous);this.disposeModel(previous);}
    this.models.delete(id);this.modelUrls.delete(id);this.modelErrors.delete(id);
    window.calibrationSceneModels=[...this.models].filter(([,m])=>m).map(([key])=>key);
  }
  async load(robot){
    if(!robot.model_url||this.modelUrls.get(robot.id)?.url===robot.model_url)return;
    this.removeModel(robot.id);
    // Compare the request itself: a slow response from A must not win after A → B → A.
    const request={url:robot.model_url};
    this.modelUrls.set(robot.id,request);
    this.modelErrors.delete(robot.id);this.models.set(robot.id,null);
    const manager=new THREE.LoadingManager();
    const loader=new URDFLoader(manager);
    // URDFLoader inserts the slash between the package root and the mesh path.
    const root=robot.model_url.slice(0,robot.model_url.lastIndexOf('/'));
    loader.packages=()=>root;
    try{
      const model=await new Promise((resolve,reject)=>{
        let parsed;
        manager.onLoad=()=>parsed&&resolve(parsed);
        manager.onError=url=>reject(Error('资源不可用：'+url));
        loader.load(robot.model_url,value=>{parsed=value;},undefined,reject);
      });
      if(this.modelUrls.get(robot.id)!==request){this.disposeModel(model);return;}
      let meshes=0;
      model.traverse(o=>{if(o.isMesh){meshes++;const color=o.material?.color||new THREE.Color('#9cabb6');o.material=new THREE.MeshStandardMaterial({color,metalness:.15,roughness:.5});}});
      if(!meshes)throw Error('模型没有可显示的网格');
      model.visible=false;this.models.set(robot.id,model);this.scene.add(model);
      window.calibrationSceneModels=[...this.models].filter(([,m])=>m).map(([id])=>id);
      if(this.last)this.update(this.last);
    }catch(e){if(this.modelUrls.get(robot.id)===request){this.modelErrors.set(robot.id,e.message);this.status('模型加载失败：'+e.message);}}
  }
  disposeModel(model){model.traverse(o=>{o.geometry?.dispose();for(const m of (Array.isArray(o.material)?o.material:[o.material]))m?.dispose();});}
  updateRealtime(robots, selectedId, live){
    if(!this.last)return;
    if(live){
      const selected=this.last.selected;
      const incoming=live.scene_observation;
      this.observation=selected?.id===live.session_id&&selected?.camera_id===live.camera_id&&incoming?.session_id===selected.id&&incoming.camera_id===live.camera_id?incoming:null;
    }
    const states=new Map(robots.map(r=>[r.id,r.state]));
    const template=this.frameTemplate||this.last.scene||{};
    const edges=(template.edges||[]).flatMap(edge=>{
      if(edge.source!=='measured ROS feedback')return [edge];
      const state=states.get(edge.parent.split('/')[1]);
      if(!state?.tcp_pose)return [];
      const p=state.tcp_pose,m=new THREE.Matrix4().compose(
        new THREE.Vector3(...p.position),new THREE.Quaternion(...p.orientation),new THREE.Vector3(1,1,1));
      const matrix=Array.from({length:4},(_,row)=>Array.from({length:4},(_,col)=>m.elements[col*4+row]));
      return [{...edge,matrix}];
    });
    this.update({...this.last,robots,view_robot_id:selectedId,scene:{...template,edges},live:true});
    window.calibrationSceneLiveTimestamps=robots.map(r=>r.state?.timestamp);
  }
  update(data){
    if(!data.live)this.frameTemplate=data.scene;
    if(this.last?.selected?.id!==data.selected?.id)this.observation=null;
    this.expireObservation();
    // Slow full-state responses never replace the newer live observation. In
    // particular, a camera-relative edge must not ride along with the live TCP.
    const observed=this.observation;
    const template=data.scene||{};
    data={...data,scene:{...template,
      edges:[...(template.edges||[]).filter(e=>e.source!=='live board observation'),...(observed?[observed.edge]:[])],
      boards:[...(template.boards||[]).filter(b=>!b.frame.endsWith('/observed')),...(observed?[observed.board]:[])],
    }};
    this.last=data;
    const id=data.view_robot_id||data.selected?.robot_id||data.robots[0]?.id;
    const root=data.view_robot_id?`robot/${id}/base`:(data.scene?.root||`robot/${id}/base`);
    const graph=new Map();
    const add=(a,b,m)=>{if(!graph.has(a))graph.set(a,[]);graph.get(a).push([b,m]);};
    for(const edge of data.scene?.edges||[]){
      const m=new THREE.Matrix4().set(...edge.matrix.flat());
      add(edge.parent,edge.child,m);add(edge.child,edge.parent,m.clone().invert());
    }
    const poses=new Map([[root,new THREE.Matrix4()]]),queue=[root],conflicts=[];
    while(queue.length){const parent=queue.shift();for(const [child,edge]of graph.get(parent)||[]){
      const next=poses.get(parent).clone().multiply(edge);
      if(poses.has(child)){
        const difference=next.elements.reduce((sum,v,i)=>sum+Math.abs(v-poses.get(child).elements[i]),0);
        if(difference>.03)conflicts.push(child);
      }else{poses.set(child,next);queue.push(child);}
    }}
    this.poses=poses;
    this.updateTeaching(data,poses);
    const place=(object,m)=>{object.matrixAutoUpdate=false;object.matrix.copy(m);object.matrixWorldNeedsUpdate=true;object.visible=true;};
    for(const [key,model] of this.models){
      if(!data.robots.some(r=>r.id===key&&r.model_url))this.removeModel(key);
      else if(model)model.visible=false;
    }
    const visibleRobots=[];
    for(const robot of data.robots){
      this.load(robot);
      const model=this.models.get(robot.id),pose=poses.get(`robot/${robot.id}/base`);
      if(!model||!pose||!robot.state)continue;
      place(model,pose);visibleRobots.push(robot.id);
      robot.state.joint_names.forEach((name,i)=>model.setJointValue(name,robot.state.positions[i]+(robot.info.angle_offsets?.[i]||0)));
      if(Number.isFinite(robot.state.gripper?.width)){model.setJointValue('joint7',robot.state.gripper.width/2);model.setJointValue('joint8',-robot.state.gripper.width/2);}
    }
    const selectedRobot=data.robots.find(r=>r.id===id);
    this.tcp.visible=!!selectedRobot?.state?.tcp_pose;
    if(this.tcp.visible){const p=selectedRobot.state.tcp_pose;this.tcp.position.fromArray(p.position);this.tcp.quaternion.fromArray(p.orientation);}
    if(!this.extrinsics)this.extrinsics=new Map();
    for(const object of this.extrinsics.values())object.visible=false;
    const localized=[];
    for(const device of [...data.scene?.cameras||[],...data.scene?.boards||[]]){
      const pose=poses.get(device.frame);if(!pose)continue;
      let object=this.extrinsics.get(device.frame);
      if(!object){
        if(device.frame.startsWith('camera/'))object=this.cameraGroup.clone();
        else{
          object=new THREE.Group();object.add(new THREE.AxesHelper(.08));
          if(device.points?.length){
            const bounds=new THREE.Box3().setFromPoints(device.points.map(p=>new THREE.Vector3(...p)));
            const size=new THREE.Vector3(),centre=new THREE.Vector3();bounds.getSize(size);bounds.getCenter(centre);
            const plane=new THREE.Mesh(new THREE.PlaneGeometry(size.x+.01,size.y+.01),new THREE.MeshStandardMaterial({color:device.frame.endsWith('/observed')?'#83c8ff':'#ddb26b',side:THREE.DoubleSide,transparent:true,opacity:.65}));
            plane.position.copy(centre);object.add(plane);
          }
        }
        this.extrinsics.set(device.frame,object);this.scene.add(object);
      }
      place(object,pose);localized.push(device.frame);
    }
    const unlocated=data.robots.filter(r=>!poses.has(`robot/${r.id}/base`)).map(r=>r.id);
    const message=conflicts.length?'坐标闭环不一致，请检查标定与安装身份':`${id||'机器人'} 基座 · ${localized.length} 个相机 / 标定板已定位${unlocated.length?' · 其它机械臂待定位：'+unlocated.join(', '):''}`;
    const error=selectedRobot?.model_error||this.modelErrors.get(id);
    const source=selectedRobot?.model_source;
    this.status(message+(error?' · 模型不可用：'+error:!selectedRobot?.model_url?' · 此设备尚未接入模型资源':source?' · URDF：'+(source==='local'?'本地文件':source):''));
    const note=document.getElementById('scene-note');if(note)note.textContent=localized.length?'候选标定 · 单位 m · Z 向上':'实测机器人 · 相机 / 标定板待标定';
    window.calibrationSceneState={robots:visibleRobots,frames:localized,conflicts,localized:localized.length>0};
    const observedObject=observed&&this.extrinsics.get(observed.board.frame);
    window.calibrationObservedBoard=observedObject?.visible?{visible:true,timestamp:observed.timestamp,sequence:observed.sequence,parent:observed.edge.parent,matrix:[...observedObject.matrix.elements],session:observed.session_id}:{visible:false};
  }
}
