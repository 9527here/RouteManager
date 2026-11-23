"""在当前服务主线程转腕、切换腕部视口，核对真实渲染位姿与双指可见性。"""
import json
import math
import subprocess
import time
import traceback
import types
from pathlib import Path

import numpy as np
from PIL import Image, ImageDraw, ImageFont


class WristCameraFollowCheck:
    def __init__(self, executor, directory):
        import omni.usd
        import omni.ui as ui
        from pxr import Gf, UsdGeom
        self.ex=executor;self.world=executor.world;self.art=executor.articulation
        self.stage=omni.usd.get_context().get_stage();self.Gf=Gf;self.UsdGeom=UsdGeom
        self.out=Path(directory);self.out.mkdir(parents=True,exist_ok=True)
        self.names=list(self.art.dof_names);self.paths=list(self.art._physics_view.link_paths[0])
        self.home=executor._shell_motion_home.copy();self.controlled=executor._shell_motion_controlled
        self.limits=np.asarray(self.art._physics_view.get_dof_limits()).reshape(-1,2).copy()
        self.original_step=executor.step;self.running=False;self.stop_requested=False
        self.plan=[];self.phase=0;self.phase_tick=0;self.steps=0;self.frames=[]
        self.q=[];self.targets=[];self.poses=[];self.times=[];self.phases=[]
        self.active=None;self.base_images={};self.base_board_masks={};self.saved=set()
        self.capture_every=16;self.last_capture_wall=0.;self.switch_pending=False
        self.font=ImageFont.truetype('/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc',21)
        self.small=ImageFont.truetype('/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc',18)
        self.encoder_log=open(self.out/'encoder.log','wb')
        self.encoder=subprocess.Popen(['ffmpeg','-y','-loglevel','error','-f','rawvideo','-pix_fmt','rgb24','-s','960x720','-r','15','-i','-','-an','-c:v','libx264','-preset','veryfast','-crf','22','-pix_fmt','yuv420p',str(self.out/'wrist_camera_follow.mp4')],stdin=subprocess.PIPE,stdout=subprocess.DEVNULL,stderr=self.encoder_log)
        last=self.home.copy()
        def segment(side,label,seconds,axis=None,delta=0.):
            nonlocal last
            goal=self.home.copy()
            if axis:goal[self.names.index(f'{side}_arm_{axis}_joint')]+=math.radians(delta)
            assert np.all(goal>=self.limits[:,0]-.0001) and np.all(goal<=self.limits[:,1]+.0001)
            self.plan.append({'side':side,'label':label,'steps':round(seconds*240),'start':last.copy(),'goal':goal.copy()});last=goal
        for side in ('left','right'):
            segment(side,'neutral',.8)
            segment(side,'roll_positive_motion',1.4,6,30.);segment(side,'roll_positive',.6,6,30.)
            segment(side,'roll_negative_motion',2.0,6,-30.);segment(side,'roll_negative',.6,6,-30.)
            segment(side,'roll_return',1.4);segment(side,'roll_center',.4)
            segment(side,'pitch_positive_motion',.9,5,8.);segment(side,'pitch_positive',.4,5,8.)
            segment(side,'pitch_negative_motion',1.3,5,-8.);segment(side,'pitch_negative',.4,5,-8.)
            segment(side,'pitch_return',.9);segment(side,'final',.6)
        (self.out/'plan.json').write_text(json.dumps({'physics_hz':240,'camera_hz':15,'duration_s':sum(s['steps'] for s in self.plan)/240,'roll_delta_deg':[-30,30],'pitch_delta_deg':[-8,8],'phases':[{**p,'start':p['start'].tolist(),'goal':p['goal'].tolist()} for p in self.plan]},ensure_ascii=False,indent=2))
        self.window=ui.Window('左右腕部相机跟随检查',width=365,height=156);self.window.position_x=14;self.window.position_y=625
        with self.window.frame:
            with ui.VStack(spacing=4):
                self.label=ui.Label('准备转腕与切换视角',height=25)
                self.metric_label=ui.Label('每次只启用当前腕部一路传感器',height=24)
                self.status_label=ui.Label('同时检查渲染位姿和两指/指垫',height=24)
                ui.Button('停止本次检查',height=30,clicked_fn=self.request_stop)

    def request_stop(self):
        self.stop_requested=True

    def switch(self,side):
        if self.active:
            self.ex._shell_camera_sensors[self.active]._hydra_texture.hydra_texture.set_updates_enabled(False)
        self.active=('CAM-06' if side=='left' else 'CAM-07')+'/RGB'
        sensor=self.ex._shell_camera_sensors[self.active]
        sensor._data_ready=False;sensor._hydra_texture.hydra_texture.set_updates_enabled(True)
        self.ex._shell_camera_pending_view=self.active
        self.switch_pending=True

    def body_matrix(self,pose):
        m=self.Gf.Matrix4d().SetRotate(self.Gf.Quatd(float(pose[6]),self.Gf.Vec3d(*map(float,pose[3:6]))))
        m.SetRow(3,self.Gf.Vec4d(*map(float,pose[:3]),1.));return m

    def capture(self,q,poses,segment):
        side=segment['side'];key=self.active;sensor=self.ex._shell_camera_sensors[key]
        record=self.ex._shell_camera_records[key];local=self.Gf.Matrix4d(record['local_matrix_row_major'])
        expected=np.asarray(local*self.body_matrix(poses[self.paths.index(record['parent_body'])]))
        clock=float(self.world.current_time);ann=self.ex._shell_motion_camera_params[key]
        position_error=float('inf');angle_error=float('inf')
        for attempt in range(6):
            sensor._data_ready=False;self.world.render()
            raw=ann.get_data(device='cpu')
            if 'cameraViewTransform' not in raw:continue
            values=np.asarray(raw['cameraViewTransform'])
            if values.size!=16:continue
            view=values.reshape(4,4)
            # 新建/重新启用产品的CameraParams可先返回全零占位矩阵，
            # 等待真实新帧，不能把它当作有效相机姿态求逆。
            if not np.isfinite(view).all() or abs(np.linalg.det(view))<1e-9:continue
            rendered=np.linalg.inv(view)
            position_error=float(np.linalg.norm(rendered[3,:3]-expected[3,:3]))
            cosine=np.clip((np.trace(rendered[:3,:3]@expected[:3,:3].T)-1)/2,-1,1)
            angle_error=float(np.rad2deg(np.arccos(cosine)))
            if sensor.has_data() and attempt>=1 and position_error<.001 and angle_error<.1:break
        assert sensor.has_data(),'腕部相机未产生新帧'
        assert position_error<.003 and angle_error<.6,('渲染相机没有跟上原生腕部',position_error,angle_error)
        assert abs(float(self.world.current_time)-clock)<1e-8,'渲染推进了物理时钟'
        actual_q=np.asarray(self.art.get_joint_positions()).reshape(-1)
        assert np.max(np.abs(actual_q[self.controlled]-q[self.controlled]))<1e-5,'抓图期间关节发生额外步进'
        data=self.ex._shell_capture_sensor_cpu(self.ex,sensor,['rgb','instance_id_segmentation'],render=False)
        rgb,_=data['rgb'];ids,meta=data['instance_id_segmentation'];ids=ids.reshape(rgb.shape[:2]);labels=meta.get('idToLabels',{})
        fingers={}
        for finger in ('left','right'):
            selected=[int(i) for i,v in labels.items() if side+'_gripper_'+finger+'_' in str(v)]
            pads=[int(i) for i,v in labels.items() if side+'_gripper_'+finger+'_pad_link' in str(v)]
            fingers[finger]={'pixels':int(np.isin(ids,selected).sum()),'pad_pixels':int(np.isin(ids,pads).sum())}
        board_ids=[int(i) for i,v in labels.items() if '/WristCameraFollowReference/' in str(v)]
        board=np.isin(ids,board_ids)
        outlet_ids=[int(i) for i,v in labels.items() if '/electrical_outlet/' in str(v)]
        outlet_pixels=int(np.isin(ids,outlet_ids).sum())
        if side not in self.base_images:
            self.base_images[side]=rgb.copy();self.base_board_masks[side]=board.copy()
        common=board&self.base_board_masks[side]
        difference=np.abs(rgb.astype(float)-self.base_images[side].astype(float)).mean(2)
        delta6=math.degrees(q[self.names.index(side+'_arm_6_joint')]-self.home[self.names.index(side+'_arm_6_joint')])
        delta5=math.degrees(q[self.names.index(side+'_arm_5_joint')]-self.home[self.names.index(side+'_arm_5_joint')])
        row={'side':side,'phase':segment['label'],'time_s':self.steps/240,'roll_delta_deg':delta6,'pitch_delta_deg':delta5,'fingers':fingers,'two_fingers_visible':all(v['pixels']>0 and v['pad_pixels']>0 for v in fingers.values()),'camera_world_matrix':rendered.tolist(),'expected_camera_world_matrix':expected.tolist(),'camera_position_error_m':position_error,'camera_angle_error_deg':angle_error,'board_pixels':int(board.sum()),'outlet_pixels':outlet_pixels,'background_mean_abs_difference':float(difference[common].mean()) if common.any() else None,'background_changed_fraction':float((difference[common]>12).mean()) if common.any() else None,'viewport':self.ex._shell_camera_current_view,'sensor_products_active':sum(s._hydra_texture.hydra_texture.get_updates_enabled() for s in self.ex._shell_camera_sensors.values())}
        self.frames.append(row)
        if not row['two_fingers_visible']:
            Image.fromarray(rgb).save(self.out/(side+'_lost_'+str(len(self.frames))+'.png'))
        if np.allclose(segment['start'],segment['goal']) and (side,segment['label']) not in self.saved:
            self.saved.add((side,segment['label']));Image.fromarray(rgb).save(self.out/(side+'_'+segment['label']+'.png'))
        canvas=Image.new('RGB',(960,720),'#172331');draw=ImageDraw.Draw(canvas)
        title=('左腕' if side=='left' else '右腕')+'相机实际画面 · 原生PhysX转腕'
        draw.text((18,12),title,font=self.font,fill='white')
        draw.text((18,45),f'第6轴偏转 {delta6:+.1f}°  第5轴偏转 {delta5:+.1f}°  仿真 {self.steps/240:.2f}s',font=self.small,fill='#c5e1ff')
        image=Image.fromarray(rgb);image.thumbnail((940,550));canvas.paste(image,((960-image.width)//2,80+(550-image.height)//2))
        draw.text((18,640),f'两指/指垫可见：{"是" if row["two_fingers_visible"] else "否"} · 当前只开启一路腕部传感器',font=self.small,fill='#8bf2ae' if row['two_fingers_visible'] else '#ff8888')
        draw.text((18,672),f'实际渲染跟随偏差：{position_error*1000:.3f} mm / {angle_error:.3f}°',font=self.small,fill='white')
        self.encoder.stdin.write(np.asarray(canvas).tobytes())
        self.metric_label.text=f'两指/指垫：{"可见" if row["two_fingers_visible"] else "丢失"} · 样本 {len(self.frames)}'
        self.status_label.text=f'渲染跟随偏差 {position_error*1000:.2f}mm / {angle_error:.3f}°'
        delay=self.last_capture_wall+1/15-time.monotonic()
        if delay>0:time.sleep(delay)
        self.last_capture_wall=time.monotonic()

    def tick(self):
        if self.stop_requested or not self.world.is_playing():self.finish('stopped');return
        if self.phase>=len(self.plan):self.finish('complete');return
        segment=self.plan[self.phase];side=segment['side']
        key=('CAM-06' if side=='left' else 'CAM-07')+'/RGB'
        if self.active!=key:self.switch(side)
        self.phase_tick+=1;u=self.phase_tick/segment['steps'];smooth=u*u*(3-2*u)
        target=segment['start']+(segment['goal']-segment['start'])*smooth
        self.art.set_joint_position_targets(target[self.controlled].reshape(1,-1),joint_indices=self.controlled)
        self.world.step(render=False,update_fabric=True);self.steps+=1
        q=np.asarray(self.art.get_joint_positions()).reshape(-1).copy();poses=np.asarray(self.art._physics_view.get_link_transforms()[0]).copy()
        assert np.isfinite(q).all() and np.isfinite(poses).all()
        assert np.max(np.maximum(self.limits[:,0]-q,q-self.limits[:,1]))<.02
        self.q.append(q);self.targets.append(target.copy());self.poses.append(poses);self.times.append(float(self.world.current_time));self.phases.append(self.phase)
        self.label.text=('左腕' if side=='left' else '右腕')+'：'+segment['label']
        if self.steps%self.capture_every==0:self.capture(q,poses,segment)
        if self.phase_tick>=segment['steps']:self.phase+=1;self.phase_tick=0

    def finish(self,status,error=None):
        self.running=False;self.world.pause();self.ex.step=self.original_step
        for sensor in self.ex._shell_camera_sensors.values():sensor._hydra_texture.hydra_texture.set_updates_enabled(False)
        self.encoder.stdin.close();self.encoder.wait(timeout=20);self.encoder_log.close()
        summaries={}
        for side in ('left','right'):
            rows=[r for r in self.frames if r['side']==side]
            if not rows:continue
            rotations=np.array([r['camera_world_matrix'] for r in rows])[:,:3,:3]
            cosine=(np.einsum('fij,gij->fg',rotations,rotations)-1)/2
            span=float(np.degrees(np.arccos(np.clip(cosine,-1,1))).max())
            summaries[side]={'samples':len(rows),'lost_finger_frames':sum(not r['two_fingers_visible'] for r in rows),'minimum_finger_pixels':min(v['pixels'] for r in rows for v in r['fingers'].values()),'minimum_pad_pixels':min(v['pad_pixels'] for r in rows for v in r['fingers'].values()),'actual_rendered_camera_rotation_span_deg':span,'max_camera_position_error_m':max(r['camera_position_error_m'] for r in rows),'max_camera_angle_error_deg':max(r['camera_angle_error_deg'] for r in rows),'roll_delta_range_deg':[min(r['roll_delta_deg'] for r in rows),max(r['roll_delta_deg'] for r in rows)],'pitch_delta_range_deg':[min(r['pitch_delta_deg'] for r in rows),max(r['pitch_delta_deg'] for r in rows)],'maximum_background_changed_fraction':max((r['background_changed_fraction'] or 0.) for r in rows),'maximum_active_sensor_products':max(r['sensor_products_active'] for r in rows)}
        q=np.asarray(self.q);target=np.asarray(self.targets)
        result={'status':status,'error':error,'steps':self.steps,'seconds':self.steps/240,'physics_hz':240,'camera_hz':15,'sides':summaries,'max_final_home_error_rad_m':float(np.max(np.abs(q[-1,self.controlled]-self.home[self.controlled]))) if len(q) else None,'scope':'当前下垂前伸姿态、固定基座空载，左右第6轴±30°、第5轴±8°；逐帧核对两指/两垫和真实渲染相机矩阵，非全范围/任意轨迹验收'}
        (self.out/'summary.json').write_text(json.dumps(result,ensure_ascii=False,indent=2));(self.out/'frame_checks.json').write_text(json.dumps(self.frames,ensure_ascii=False,indent=2))
        np.savez_compressed(self.out/'native_feedback.npz',q=q,targets=target,poses=np.asarray(self.poses),times=np.asarray(self.times),phases=np.asarray(self.phases),names=np.array(self.names),body_paths=np.array(self.paths))
        self.label.text='检查完成，已暂停' if status=='complete' else '检查停止'
        self.status_label.text='左右样本均见两指' if status=='complete' and all(s['lost_finger_frames']==0 for s in summaries.values()) else str(error or status)
        self.ex._shell_wrist_follow_result=result


def install_and_start(executor,directory):
    assert not executor.world.is_playing() and executor.articulation is not None
    assert all(getattr(executor,n,None) is None for n in ('_motion','_auto_pick','_base_cmd'))
    old=getattr(executor,'_shell_wrist_follow_check',None);assert old is None or not old.running
    runner=WristCameraFollowCheck(executor,directory);executor._shell_wrist_follow_check=runner
    def step(self,render=None):
        if not runner.running:return runner.original_step(render=render)
        try:runner.tick()
        except Exception:runner.finish('failed',traceback.format_exc())
    executor.step=types.MethodType(step,executor);runner.running=True;runner.world.play()
    return {'started':True,'seconds':sum(s['steps'] for s in runner.plan)/240}
