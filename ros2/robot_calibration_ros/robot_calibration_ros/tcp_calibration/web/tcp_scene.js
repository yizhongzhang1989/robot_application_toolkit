import * as THREE from 'three';
import {CalibrationScene} from '/calibration-assets/web/calibration_scene.js';

// Reuse the controller URDF viewer; overlays use recorded/measured transforms only.
export class TcpScene extends CalibrationScene {
  constructor(canvas, container, status) {
    super(canvas, container, () => {});
    this.report = status;
    this.liveGroup = new THREE.Group(); this.scene.add(this.liveGroup);
    this.historyGroup = new THREE.Group(); this.scene.add(this.historyGroup);
    this.currentPoint = this.dot('#55cfff', .0045); this.liveGroup.add(this.currentPoint);
    this.candidatePoint = this.dot('#d393ff', .005); this.liveGroup.add(this.candidatePoint);
    this.flange = new THREE.AxesHelper(.035); this.liveGroup.add(this.flange);
    this.toolLine = new THREE.Line(new THREE.BufferGeometry(), new THREE.LineBasicMaterial({color:'#55cfff'}));
    this.liveGroup.add(this.toolLine); this.liveGroup.visible = false;
    this.historyKey = ''; this.liveAt = null;
  }
  dot(color, radius=.003) {
    return new THREE.Mesh(new THREE.SphereGeometry(radius, 12, 8), new THREE.MeshBasicMaterial({color}));
  }
  expireObservation() {
    super.expireObservation();
    if(this.liveAt && performance.now()-this.liveAt > 1000) this.invalidate();
  }
  invalidate() {
    super.invalidate();
    if(this.liveGroup) this.liveGroup.visible = false;
    this.liveAt = null;
    this.report?.('实时反馈不可用，已隐藏实时模型和 TCP；保留已记录的采样点');
    window.tcpSceneState = {...window.tcpSceneState, fresh:false, modelVisible:false, current:null, candidate:null};
  }
  focusTcp() {
    const point = this.candidatePoint.visible ? this.candidatePoint : this.currentPoint;
    if(!this.liveGroup.visible) return;
    this.controls.target.copy(point.position);
    this.camera.position.copy(point.position).add(new THREE.Vector3(.22,-.28,.19));
    this.controls.update();
  }
  updateTcp(view, session, solution) {
    const robot = view.robot, state = robot.state;
    this.liveAt = performance.now();
    const modelState = view.model_error ? null : state;
    super.update({robots:[{...robot,state:modelState}],view_robot_id:robot.id,scene:{edges:[]}});
    // Never display a cached model when the selected model is unavailable.
    if(!robot.model_url) { const model=this.models.get(robot.id); if(model)model.visible=false; }
    this.liveGroup.visible = !!state;
    this.candidatePoint.visible = false;
    const sameSession = session?.robot_id === robot.id;
    const sameFrames = !state || JSON.stringify(session?.frames) === JSON.stringify(state.frames);
    const usable = sameSession && sameFrames;
    const fit = usable ? solution : null;
    if(state) {
      this.currentPoint.position.fromArray(state.tcp_pose.position);
      const flange = new THREE.Matrix4().set(...view.flange_to_base.flat());
      this.flange.matrixAutoUpdate=false; this.flange.matrix.copy(flange); this.flange.matrixWorldNeedsUpdate=true;
      if(fit) {
        this.candidatePoint.position.fromArray(fit.tcp_position_in_flange_m).applyMatrix4(flange);
        this.candidatePoint.visible=true;
      }
      const end = fit ? this.candidatePoint.position : this.currentPoint.position;
      this.toolLine.geometry.dispose();
      this.toolLine.geometry=new THREE.BufferGeometry().setFromPoints([new THREE.Vector3().setFromMatrixPosition(flange),end.clone()]);
    }
    const records = usable ? session.samples.filter(s=>!s.excluded && (s.role==='fit'||s.solution_id===fit?.id)) : [];
    const key=JSON.stringify([usable?session?.id:null,fit?.id,records.map(s=>s.id)]);
    if(key!==this.historyKey) {
      this.historyKey=key; this.disposeModel(this.historyGroup); this.historyGroup.clear();
      if(fit) {
        const reference=this.dot('#ffe16b',.006);
        reference.position.fromArray(fit.reference_position_in_base_m); this.historyGroup.add(reference);
      }
      for(const sample of records) {
        const matrix=new THREE.Matrix4().set(...sample.flange_to_base.flat());
        const point=new THREE.Vector3(...(fit?.tcp_position_in_flange_m || [0,0,0])).applyMatrix4(matrix);
        const color=sample.role==='validation'?'#65dfb2':'#ffb068';
        const marker=this.dot(color); marker.position.copy(point); this.historyGroup.add(marker);
        const axes=new THREE.AxesHelper(.018); axes.position.copy(point); axes.quaternion.setFromRotationMatrix(matrix); this.historyGroup.add(axes);
        if(fit) {
          const geometry=new THREE.BufferGeometry().setFromPoints([point,new THREE.Vector3(...fit.reference_position_in_base_m)]);
          this.historyGroup.add(new THREE.Line(geometry,new THREE.LineBasicMaterial({color})));
        }
      }
    }
    let message=state?`${robot.id} · 实测姿态`:(view.error||'等待新鲜机器人反馈');
    if(state && sameSession && !sameFrames)message+=' · 工具配置已改变，已隐藏旧会话叠加';
    if(view.model_error)message+=' · '+view.model_error;
    else if(this.modelErrors.has(robot.id))message+=' · 模型加载失败：'+this.modelErrors.get(robot.id);
    else if(!robot.model_url)message+=' · 未提供机器人模型';
    else if(!this.models.get(robot.id))message+=' · 正在加载模型';
    this.report(message);
    window.tcpSceneState={
      robot:robot.id, fresh:!!state, modelVisible:!!this.models.get(robot.id)?.visible,
      joints:state?.positions, current:state?this.currentPoint.position.toArray():null,
      candidate:state&&fit?this.candidatePoint.position.toArray():null,
      reference:fit?.reference_position_in_base_m||null, samples:records.length,
    };
  }
}
