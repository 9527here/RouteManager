"""Lab批采的真实RGB四宫格；仅交换图像/状态文件，不接管桌面仿真。"""
import hashlib
import io
import json
import math
from pathlib import Path
import time


def publish_frame(output, images, environments, sequence, simulation_time, total_envs=None):
    import numpy as np
    from PIL import Image, ImageDraw
    images = np.asarray(images)
    if images.ndim != 4 or images.shape[-1] < 3 or images.dtype != np.uint8:
        raise ValueError('批采预览需要N×H×W×3的真实uint8彩色图像')
    count = min(4, len(environments), len(images))
    if not count:raise ValueError('没有可显示的采集环境')
    columns = min(2, count)
    tile_width, tile_height = 480, 360
    canvas = Image.new('RGB', (columns*tile_width, math.ceil(count/columns)*(tile_height+24)), (26, 29, 33))
    draw = ImageDraw.Draw(canvas)
    stats = []
    for i in range(count):
        pixels = images[i, ..., :3]
        x, y = i%columns*tile_width, i//columns*(tile_height+24)
        canvas.paste(Image.fromarray(pixels).resize((tile_width, tile_height)), (x, y+24))
        # 编号与下方中文状态一一对应；不依赖机器是否安装中文Pillow字体。
        draw.text((x+8, y+5), str(environments[i]['env_id']+1), fill='white')
        stats.append({'mean':float(pixels.mean()), 'std':float(pixels.std())})
    buffer = io.BytesIO()
    canvas.save(buffer, format='JPEG', quality=88)
    payload = buffer.getvalue()
    directory = Path(output)/'preview'
    directory.mkdir(exist_ok=True)
    name = f'frame_{sequence:08d}.jpg'
    pending = directory/(name+'.tmp')
    pending.write_bytes(payload)
    pending.replace(directory/name)
    metadata = {'schema':'l3_live_preview_v1', 'status':'running', 'frame_id':sequence,
        'image':name, 'sha256':hashlib.sha256(payload).hexdigest(),
        'size':list(canvas.size), 'wall_time':time.time(), 'simulation_time':simulation_time,
        'environments':environments[:count], 'image_stats':stats,
        'total_environments':total_envs or len(environments),
        'source':'live_isaaclab_camera_rgb', 'preview_only':True}
    temporary = directory/'latest.tmp'
    temporary.write_text(json.dumps(metadata, ensure_ascii=False, indent=2))
    temporary.replace(directory/'latest.json')
    # 每批只保留最近三张监看图；训练RGB由原来的--rgb开关独立控制。
    for old in sorted(directory.glob('frame_*.jpg'))[:-3]:old.unlink(missing_ok=True)
    return metadata


def read_frame(output, previous=None):
    """先校验同一帧hash再解码，跨进程发布/清理时不会显示错配图像。"""
    from PIL import Image
    directory = Path(output)/'preview'
    metadata = json.loads((directory/'latest.json').read_text())
    signature = (str(Path(output)), metadata['frame_id'])
    if signature == previous:return metadata, None, signature
    name = metadata['image']
    if Path(name).name != name:raise ValueError('预览图像路径无效')
    payload = (directory/name).read_bytes()
    if hashlib.sha256(payload).hexdigest() != metadata['sha256']:
        raise ValueError('预览帧正在更新，请等待下一帧')
    with Image.open(io.BytesIO(payload)) as source:
        image = source.convert('RGBA')
        if list(image.size) != metadata['size']:raise ValueError('预览图像尺寸不符')
        rgba = image.tobytes()
    return metadata, rgba, signature


class LivePreview:
    def __init__(self, output, camera, num_envs):
        self.output, self.camera = Path(output), camera
        self.num_envs, self.total_envs = min(4, num_envs), num_envs
        self.next_frame, self.sequence = 0., 0

    def update(self, env, runs, *, rendered=False, force=False):
        if not force and time.monotonic() < self.next_frame:return
        self.next_frame = time.monotonic()+.25
        physics_step = env.sim.get_physics_step_count()
        if not rendered:
            env.update_lights()
            env.sim.render()
        if isinstance(self.camera, PreviewCameras):
            images = self.camera.read_rgb()
            camera_positions = self.camera.positions
        else:
            self.camera.update(.25, force_recompute=True)
            images = self.camera.data.output['rgb'].torch[:self.num_envs].cpu().numpy()
            camera_positions = self.camera.data.pos_w.torch[:self.num_envs].cpu().numpy()
        if env.sim.get_physics_step_count() != physics_step:
            raise RuntimeError('预览渲染意外推进物理，停止采集以保留时间对齐')
        if images is None:return
        rows = []
        origins = env.scene.env_origins.cpu().numpy()
        for i in range(self.num_envs):
            if i < len(runs):
                run = runs[i]
                task = run['task']
                rows.append({'env_id':i, 'task_id':task['task_id'],
                    'task_name':task.get('task_name', task['prompt_zh']),
                    'repetition':task['repetition'], 'phase':run['phase'],
                    'phase_count':len(run['phases']), 'done':run['done'],
                    'kind':task['kind'], 'joint_names':env.names[task['asset_id']],
                    'q':env.assets[task['asset_id']].data.joint_pos.torch[i].cpu().numpy().tolist(),
                    'feedback':env.feedback(task['asset_id'])[i].cpu().numpy().tolist(),
                    'origin_world':origins[i].tolist(),
                    'camera_position_world':camera_positions[i].tolist()})
            else:
                rows.append({'env_id':i, 'task_name':'本组空闲', 'done':True,
                    'origin_world':origins[i].tolist()})
        self.sequence += 1
        simulation_time = env.sim.get_physics_step_count()*env.sim.get_physics_dt()
        publish_frame(self.output, images, rows, self.sequence, float(simulation_time), self.total_envs)

    def finish(self, status):
        path = self.output/'preview/latest.json'
        if path.is_file():
            metadata = json.loads(path.read_text())
            metadata['status'] = status
            temporary = path.with_suffix('.tmp')
            temporary.write_text(json.dumps(metadata, ensure_ascii=False, indent=2))
            temporary.replace(path)


class PreviewCameras:
    """监看固定4路，不受Lab SensorBase按全部clone计数的限制。"""
    def __init__(self, stage, origins, eye_offset=(.85,0.,1.1), target_offset=(0.,0.,1.1), far_clip=1.5, pose_bridge=None,tiled=False):
        import numpy as np
        import omni.replicator.core as rep
        from pxr import Gf, UsdGeom
        self.annotators, self.products, self.positions = [], [], []
        self.world_matrices,self.intrinsics=[],[]
        self.pose_bridge=pose_bridge
        self.tiled=tiled;paths=[]
        self.paths=paths
        for i, origin in enumerate(origins[:4]):
            path = f'/World/LivePreview/Camera_{i}'
            camera = UsdGeom.Camera.Define(stage, path)
            eye = Gf.Vec3d(*(origin+np.array(eye_offset)))
            target = Gf.Vec3d(*(origin+np.array(target_offset)))
            matrix = Gf.Matrix4d().SetLookAt(eye, target, Gf.Vec3d(0,0,1)).GetInverse()
            UsdGeom.Xformable(camera).AddTransformOp().Set(matrix)
            camera.CreateFocalLengthAttr(18.)
            camera.CreateHorizontalApertureAttr(20.955)
            camera.CreateVerticalApertureAttr(20.955*3/4)
            # 本工位距离0.85m、环境间隔2m，远裁剪避免后排工位漏进本格。
            camera.CreateClippingRangeAttr(Gf.Vec2f(.05,far_clip))
            paths.append(path)
            if not tiled:
                product = rep.create.render_product(path, (480,360))
                annotator = rep.AnnotatorRegistry.get_annotator('rgb')
                annotator.attach([product])
                self.products.append(product)
                self.annotators.append(annotator)
            self.positions.append(np.asarray(eye))
            self.world_matrices.append(np.asarray(matrix))
            focal=camera.GetFocalLengthAttr().Get()
            self.intrinsics.append(np.array([[480*focal/camera.GetHorizontalApertureAttr().Get(),0.,240.],
                [0.,360*focal/camera.GetVerticalApertureAttr().Get(),180.],[0.,0.,1.]]))
        if tiled:
            import uuid
            product=rep.create.render_product_tiled(cameras=paths,tile_resolution=(480,360),name='human_'+uuid.uuid4().hex)
            annotator=rep.AnnotatorRegistry.get_annotator('rgb');annotator.attach([product])
            self.products.append(product);self.annotators.append(annotator)

    def read_rgb(self):
        import numpy as np
        from isaaclab_physx.renderers.isaac_rtx_renderer_utils import ensure_isaac_rtx_render_update
        # 普通资产走Lab官方路径；嵌套人形URDF由实际刚体位姿驱动可视覆盖。
        if self.pose_bridge is not None:self.pose_bridge.render()
        else:ensure_isaac_rtx_render_update(force=True)
        if self.tiled:
            frame=self.annotators[0].get_data()
            if isinstance(frame,dict):frame=frame['data']
            return split_tiles(frame,len(self.positions))
        frames = [np.asarray(annotator.get_data()) for annotator in self.annotators]
        if any(frame.ndim != 3 or frame.shape[:2] != (360,480) or frame.shape[2]<3 for frame in frames):
            return None
        frames = [frame[..., :3] for frame in frames]
        return np.stack(frames)


def split_tiles(frame,count):
    """与Replicator/Lab的行优先相机顺序一致，不把四格合图当作单路相机。"""
    import numpy as np
    if count<=0:return None
    frame=np.asarray(frame)
    columns=math.ceil(math.sqrt(count))
    # Kit 110 只分配实际需要的行；两路相机输出 960×360。
    rows=(count+columns-1)//columns
    if frame.ndim!=3 or frame.shape[:2]!=(rows*360,columns*480) or frame.shape[2]<3:return None
    return np.stack([frame[(i//columns)*360:(i//columns+1)*360,
                           (i%columns)*480:(i%columns+1)*480,:3] for i in range(count)])
