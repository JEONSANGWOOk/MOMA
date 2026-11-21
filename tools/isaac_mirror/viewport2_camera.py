"""Persist Viewport 2's world camera pose; never modifies mirrored geometry."""
import json
import os
from pathlib import Path

SAVE_PATH=Path.home()/'.seer_amr_console'/'isaac_viewport2.json'
CAMERA_PATH='/World/MOMA_SavedViews/Viewport2Camera'
_window=None


def save_current():
    import omni.usd
    from omni.kit.viewport.utility import get_viewport_from_window_name
    from pxr import Usd,UsdGeom
    viewport=get_viewport_from_window_name('Viewport 2')
    if viewport is None:raise RuntimeError('Viewport 2 창을 먼저 열어 주세요. 다른 뷰는 저장하지 않았습니다.')
    stage=omni.usd.get_context().get_stage()
    camera=UsdGeom.Camera(stage.GetPrimAtPath(str(viewport.camera_path)))
    if not camera:raise RuntimeError('Viewport 2 카메라를 찾지 못했습니다.')
    matrix=UsdGeom.Xformable(camera.GetPrim()).ComputeLocalToWorldTransform(Usd.TimeCode.Default())
    attrs={}
    for name in ('projection','focalLength','horizontalAperture','verticalAperture','horizontalApertureOffset','verticalApertureOffset','clippingRange','focusDistance','fStop'):
        value=camera.GetPrim().GetAttribute(name).Get()
        attrs[name]=list(value) if name=='clippingRange' else value
    data={'version':1,'viewport':'Viewport 2','matrix':[[float(matrix[i][j]) for j in range(4)] for i in range(4)],'attributes':attrs}
    SAVE_PATH.parent.mkdir(parents=True,exist_ok=True)
    if SAVE_PATH.exists():
        import shutil
        shutil.copy2(SAVE_PATH,SAVE_PATH.with_suffix('.previous.json'))
    temp=SAVE_PATH.with_suffix('.tmp');temp.write_text(json.dumps(data,indent=2),encoding='utf-8');os.replace(temp,SAVE_PATH)
    restore(stage)
    print('[MOMA] Viewport 2 camera saved:',SAVE_PATH)
    return data


def restore(stage):
    global _window
    if not SAVE_PATH.exists():return False
    import math
    from pxr import Gf,UsdGeom
    from omni.kit.viewport.utility import get_viewport_from_window_name,create_viewport_window
    data=json.loads(SAVE_PATH.read_text(encoding='utf-8'))
    matrix=data.get('matrix')
    if data.get('version')!=1 or data.get('viewport')!='Viewport 2' or not isinstance(matrix,list) or len(matrix)!=4 or any(len(row)!=4 or any(type(v) not in (int,float) or not math.isfinite(v) for v in row) for row in matrix):
        raise ValueError('저장된 Viewport 2 카메라 형식 오류')
    viewport=get_viewport_from_window_name('Viewport 2')
    if viewport is None:
        _window=create_viewport_window('Viewport 2')
        if _window is None:return False
        viewport=_window.viewport_api
    # The named camera sits outside the mirror root, so a scene rebuild cannot
    # remove its pose or make it follow the robot.
    camera=UsdGeom.Camera.Define(stage,CAMERA_PATH)
    for name,value in data['attributes'].items():
        attr=camera.GetPrim().GetAttribute(name)
        if attr:attr.Set(Gf.Vec2f(*value) if name=='clippingRange' else value)
    xf=UsdGeom.Xformable(camera.GetPrim());xf.ClearXformOpOrder()
    xf.AddTransformOp().Set(Gf.Matrix4d(*[v for row in matrix for v in row]))
    viewport.camera_path=CAMERA_PATH
    print('[MOMA] Restored saved Viewport 2 camera')
    return True


if __name__=='__main__':save_current()
