"""在离屏深度缓冲中拍摄真实三角网格，使用同一套棚拍灯光与背景。"""
import os

import numpy as np
from PIL import Image, ImageFilter

# 目录可能同时准备几张图，软件 OpenGL 不应独占工作站的全部 CPU。
os.environ.setdefault("LP_NUM_THREADS", "2")
os.environ.setdefault("VTK_SMP_MAX_THREADS", "2")

from vtkmodules.util.numpy_support import numpy_to_vtk, vtk_to_numpy
from vtkmodules.vtkCommonCore import vtkPoints
from vtkmodules.vtkCommonDataModel import vtkCellArray, vtkImageData, vtkPolyData
from vtkmodules.vtkCommonMath import vtkMatrix4x4
from vtkmodules.vtkFiltersCore import vtkPolyDataNormals
from vtkmodules.vtkRenderingCore import (
    vtkActor, vtkLight, vtkPolyDataMapper, vtkRenderer, vtkTexture, vtkWindowToImageFilter,
)
from vtkmodules.vtkRenderingOpenGL2 import vtkEGLRenderWindow

from .thumbnail_materials import thumbnail_materials

SIZE = (640, 560)
SUPERSAMPLE = 1.25
VIEW = np.array([2.1, .78, .94])
VIEW /= np.linalg.norm(VIEW)
RIGHT = np.cross([0., 1., 0.], VIEW)
RIGHT /= np.linalg.norm(RIGHT)
UP = np.cross(VIEW, RIGHT)
BASIS = np.stack([RIGHT, UP])
KEY = .95 * VIEW - .9 * RIGHT + 1.65 * np.array([0., 1., 0.])


def _matrix(values):
    matrix = vtkMatrix4x4()
    matrix.DeepCopy(np.asarray(values, dtype=float).ravel())
    return matrix


def _texture(image, alpha_mode, cutoff):
    channels = "RGBA" if alpha_mode in ("BLEND", "MASK") else "RGB"
    pixels = np.ascontiguousarray(np.asarray(image.convert(channels))[::-1])
    if alpha_mode == "MASK":
        pixels[:, :, 3] = np.where(pixels[:, :, 3] >= cutoff * 255, 255, 0)
    h, w, c = pixels.shape
    raster = vtkImageData()
    raster.SetDimensions(w, h, 1)
    raster.GetPointData().SetScalars(numpy_to_vtk(pixels.reshape(-1, c), deep=True))
    texture = vtkTexture()
    texture.SetInputData(raster)
    texture.InterpolateOn()
    texture.RepeatOn()
    texture.MipmapOn()
    return texture


def _display_color(material):
    factor = getattr(material, "baseColorFactor", None)
    if factor is None:
        factor = getattr(material, "diffuse", None)
    if factor is None:
        return (1., 1., 1.) if material is not None else (.72, .75, .77)
    linear = np.asarray(factor, dtype=float)[:3] / 255.
    # glTF 的基色因子是线性值，PNG 为 sRGB。深色漆在棚灯下仍有微弱反射。
    srgb = np.where(linear <= .0031308, 12.92 * linear, 1.055 * linear ** (1/2.4) - .055)
    return np.clip(.085 + .915 * srgb, 0, 1)


def _build_actors(mesh, matrix):
    points = vtkPoints()
    points.SetData(numpy_to_vtk(np.asarray(mesh.vertices, dtype=np.float32), deep=True))
    uv = getattr(mesh.visual, "uv", None)
    texcoords = None
    if uv is not None and len(uv) == len(mesh.vertices):
        texcoords = numpy_to_vtk(np.asarray(uv, dtype=np.float32), deep=True)
    actors = []
    for indices, material in thumbnail_materials(mesh):
        faces = mesh.faces if indices is None else mesh.faces[indices]
        if len(faces) == 0:
            continue
        cells = vtkCellArray()
        cells.SetData(3, numpy_to_vtk(np.asarray(faces, dtype=np.int32).ravel(), deep=True))
        poly = vtkPolyData()
        poly.SetPoints(points)
        poly.SetPolys(cells)
        if texcoords is not None:
            poly.GetPointData().SetTCoords(texcoords)
        mapper = vtkPolyDataMapper()
        if mesh.visual.kind in ("face", "vertex"):
            if mesh.visual.kind == "face":
                colors = mesh.visual.face_colors if indices is None else mesh.visual.face_colors[indices]
                poly.GetCellData().SetScalars(numpy_to_vtk(np.ascontiguousarray(colors[:, :3]), deep=True))
                mapper.SetScalarModeToUseCellData()
            else:
                colors = np.ascontiguousarray(mesh.visual.vertex_colors[:, :3])
                poly.GetPointData().SetScalars(numpy_to_vtk(colors, deep=True))
                mapper.SetScalarModeToUsePointData()
            mapper.SetColorModeToDirectScalars()
        else:
            mapper.ScalarVisibilityOff()
        # 锐边处保留硬法线，圆面在同一平滑组内插值。点索引不影响源文件及浏览器 GLB。
        normals = vtkPolyDataNormals()
        normals.SetInputData(poly)
        normals.SetFeatureAngle(40.)
        normals.ConsistencyOff()
        mapper.SetInputConnection(normals.GetOutputPort())
        actor = vtkActor()
        actor.SetMapper(mapper)
        actor.SetUserMatrix(_matrix(matrix))
        prop = actor.GetProperty()
        prop.SetInterpolationToPhong()
        prop.SetColor(_display_color(material))
        roughness = getattr(material, "roughnessFactor", None)
        roughness = np.clip(.65 if roughness is None else roughness, 0, 1)
        prop.SetAmbient(.40)
        prop.SetDiffuse(.78)
        prop.SetSpecular(.08 + .18 * (1 - roughness))
        prop.SetSpecularPower(12 + 38 * (1 - roughness))
        image = getattr(material, "baseColorTexture", None)
        if image is None:
            image = getattr(material, "image", None)
        if image is not None and texcoords is not None:
            actor.SetTexture(_texture(image, getattr(material, "alphaMode", None),
                                      getattr(material, "alphaCutoff", None) or .5))
        actors.append(actor)
    return actors


def _capture(window):
    window.Render()
    grab = vtkWindowToImageFilter()
    grab.SetInput(window)
    grab.SetInputBufferTypeToRGBA()
    grab.ReadFrontBufferOff()
    grab.ShouldRerenderOff()
    grab.Update()
    raster = grab.GetOutput()
    w, h, _ = raster.GetDimensions()
    return Image.fromarray(vtk_to_numpy(raster.GetPointData().GetScalars()).reshape(h, w, 4)[::-1])


def _background(size):
    w, h = size
    y = np.linspace(0, 1, h)[:, None]
    x = np.linspace(-1, 1, w)[None, :]
    # 连续灰背景在地面附近渐亮，照度沿两侧轻微衰减。
    brightness = np.interp(y[:, 0], [0, .42, .64, 1.], [184, 199, 228, 235])[:, None]
    brightness = brightness - 5 * x**2
    return Image.fromarray(np.uint8(np.stack([brightness, brightness+3, brightness+5], axis=-1)))


def studio_image(scene):
    lo, hi = scene.bounds
    center, span = (lo + hi) / 2., float(np.max(hi - lo))
    if not np.isfinite(span) or span <= 0:
        raise ValueError("模型范围无效，无法取景")
    normalize = np.diag([1/span, 1/span, 1/span, 1.])
    normalize[:3, 3] = -center/span
    floor = float((lo[1] - center[1]) / span)
    window = vtkEGLRenderWindow()
    window.SetOffScreenRendering(True)
    window.SetAlphaBitPlanes(1)
    window.SetMultiSamples(0)
    window.SetSize(*(round(v * SUPERSAMPLE) for v in SIZE))
    renderer = vtkRenderer()
    renderer.SetBackground(0., 0., 0.)
    renderer.SetBackgroundAlpha(0.)
    renderer.SetAmbient(1., 1., 1.)
    renderer.AutomaticLightCreationOff()
    window.AddRenderer(renderer)
    try:
        actors = []
        lower = np.full(2, np.inf)
        upper = -lower
        for name in scene.graph.nodes_geometry:
            transform, geometry = scene.graph[name]
            mesh = scene.geometry[geometry]
            if not hasattr(mesh, "faces") or not len(mesh.faces):
                continue
            matrix = normalize @ transform
            projection = BASIS @ matrix[:3, :]
            xy = mesh.vertices @ projection[:, :3].T + projection[:, 3]
            lower = np.minimum(lower, xy.min(axis=0))
            upper = np.maximum(upper, xy.max(axis=0))
            for actor in _build_actors(mesh, matrix):
                renderer.AddActor(actor)
                actors.append((actor, matrix))
        if not actors:
            raise ValueError("模型没有可渲染的表面")
        viewport = np.maximum(upper-lower, .00001)
        half = .5 * max(viewport[1], viewport[0] * SIZE[1] / SIZE[0]) / .84
        target = (lower+upper)/2 @ BASIS - .015*half*UP
        camera = renderer.GetActiveCamera()
        camera.SetFocalPoint(*target)
        camera.SetPosition(*(target + 4*VIEW))
        camera.SetViewUp(0, 1, 0)
        camera.ParallelProjectionOn()
        camera.SetParallelScale(half)
        camera.SetClippingRange(.5, 12)
        for position, strength, color in [
            (KEY, .94, (1., .985, .96)), (.92*VIEW+1.5*RIGHT+.2*UP, .46, (.92, .96, 1.)),
            (-VIEW + .7*RIGHT + 1.4*UP, .48, (1., 1., 1.)),
        ]:
            light = vtkLight()
            light.SetLightTypeToSceneLight()
            light.SetPosition(*position)
            light.SetFocalPoint(0., 0., 0.)
            light.SetIntensity(strength)
            light.SetColor(*color)
            renderer.AddLight(light)
        model = _capture(window)
        if model.getchannel("A").getbbox() is None:
            raise ValueError("模型渲染为空，请检查几何与图形驱动")
        # 将物体沿棚灯方向投影到地面，以真实轮廓合成柔和投影。
        project = np.eye(4)
        overhead = KEY.copy()
        overhead[1] *= 2.1
        project[:3, 1] -= overhead / overhead[1]
        project[:3, 3] = floor * overhead / overhead[1]
        for actor, matrix in actors:
            actor.SetUserMatrix(_matrix(project @ matrix))
            actor.GetProperty().LightingOff()
        shadow = _capture(window).getchannel("A")
        soft = shadow.filter(ImageFilter.GaussianBlur(model.width*.015))
        tight = shadow.filter(ImageFilter.GaussianBlur(model.width*.004))
        opacity = Image.blend(soft, tight, .36).point(lambda x: int(x*.25))
        bg = _background(model.size)
        bg.paste((49, 56, 60), mask=opacity)
        bg.paste(model.convert("RGB"), mask=model.getchannel("A"))
        return bg.resize(SIZE, Image.Resampling.LANCZOS)
    finally:
        window.Finalize()
