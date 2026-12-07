# -*- coding: utf-8 -*-
"""
Ranger Mini V3 参数化示意模型 —— Autodesk Fusion 360 脚本
=====================================================
运行方式：Fusion 360 -> 实用程序(Utility) -> 附加模块(Add-Ins) -> 脚本(Scripts)
          -> 我的脚本(My Scripts) 右侧 "+" -> 选中本文件夹 -> 运行(Run)

它会新建一个设计文档，并在特征树里生成 5 类零件：
    Chassis        底盘盒体
    Wheel_FL/FR/RL/RR  四个轮子
    LiDAR          顶部激光雷达（含支架）
    ArmBase        机械臂底座
    AnchorMarker   操作锚点位姿标记 (x, y, yaw 的方向箭头)

【重要 · 数据口径】
   下面 CONFIG 里的尺寸全部是「示意占位值」，不是 Ranger Mini V3 官方实测尺寸。
   本项目工程守则要求「结论强度 <= 数据强度」，所以请勿把这些数字当作实测参数
   写进结题报告。拿到底盘图纸/实测后，改 CONFIG 再重跑即可，模型会整体重建。

【Fusion API 单位】
   Fusion 内部长度单位是厘米(cm)，而 CONFIG 用毫米(mm) 书写，更接近机械图纸习惯。
   所有传给 API 的长度都必须经 cm() 换算，切勿直接把 mm 数值传进去。

【坐标系】
   X = 车头前进方向，Y = 车身左侧，Z = 竖直向上；底盘几何中心在 (0, 0, ·)。
"""

import adsk.core
import adsk.fusion
import traceback

# ---------------------------------------------------------------------------
# CONFIG：改这里 -> 回到 Fusion 重新点 Run，模型整体重建（单位 mm）
# ---------------------------------------------------------------------------
CONFIG = {
    'chassis_L':      620.0,   # 底盘前后长
    'chassis_W':      500.0,   # 底盘左右宽
    'chassis_H':      120.0,   # 底盘盒体高
    'ground_clear':    90.0,   # 底盘底面离地高度

    'wheel_R':        120.0,   # 轮半径
    'wheel_W':         60.0,   # 轮宽
    'wheelbase':      440.0,   # 前后轴距（X 方向轮心距）
    'track':          420.0,   # 左右轮距（Y 方向轮心距）

    'lidar_R':         40.0,   # 雷达半径
    'lidar_H':         60.0,   # 雷达高度
    'lidar_ped_H':     25.0,   # 雷达支架高度
    'lidar_x':         90.0,   # 雷达相对车心的 X 偏移

    'armbase_R':       90.0,   # 机械臂底座半径
    'armbase_H':       40.0,   # 机械臂底座高度
    'armbase_x':     -150.0,   # 机械臂底座相对车心的 X 偏移

    'anchor_R':        60.0,   # 锚点地面圆盘半径
    'anchor_H':         5.0,   # 圆盘厚度
    'anchor_x':       560.0,   # 锚点相对车心的 X 偏移（车头前方）
    'arrow_L':        180.0,   # 朝向箭头长度（表示 yaw=0 时的 X 正向）
    'arrow_W':         16.0,   # 朝向箭头宽度
    'arrow_H':          8.0,   # 朝向箭头厚度
}

# 可选：运行结束后自动导出一份 STEP 到项目目录（失败不影响建模）
AUTO_EXPORT_STEP = True
STEP_PATH = r'D:\导航\Fusion建模\RangerMiniV3_示意.step'


def cm(mm):
    """毫米 -> Fusion 内部单位（厘米）。"""
    return mm / 10.0


def new_component(root, name, x_mm, y_mm, z_mm):
    """在 root 下新建一个组件，并把它的原点平移到 (x, y, z) mm。"""
    mat = adsk.core.Matrix3D.create()
    mat.translation = adsk.core.Vector3D.create(cm(x_mm), cm(y_mm), cm(z_mm))
    occ = root.occurrences.addNewComponent(mat)
    occ.component.name = name
    return occ.component


def make_box(comp, name, l_mm, w_mm, h_mm, centered=True):
    """在组件的 XY 平面画矩形并拉伸成盒体。centered=True 时矩形以原点为中心。"""
    sk = comp.sketches.add(comp.xYConstructionPlane)
    sk.name = name + '_Sketch'
    if centered:
        p0 = adsk.core.Point3D.create(cm(-l_mm / 2), cm(-w_mm / 2), 0)
        p1 = adsk.core.Point3D.create(cm(l_mm / 2), cm(w_mm / 2), 0)
    else:
        p0 = adsk.core.Point3D.create(0, 0, 0)
        p1 = adsk.core.Point3D.create(cm(l_mm), cm(w_mm), 0)
    sk.sketchCurves.sketchLines.addTwoPointRectangle(p0, p1)
    prof = sk.profiles.item(0)

    ext = comp.features.extrudeFeatures
    inp = ext.createInput(prof, adsk.fusion.FeatureOperations.NewBodyFeatureOperation)
    inp.setDistanceExtent(False, adsk.core.ValueInput.createByReal(cm(h_mm)))
    feat = ext.add(inp)
    body = feat.bodies.item(0)
    body.name = name
    return body


def make_cylinder(comp, name, r_mm, h_mm, plane='xy', symmetric=False):
    """画圆并拉伸成圆柱。
    plane='xy' -> 圆柱轴沿 Z（水平面上的圆盘/立柱）
    plane='xz' -> 圆柱轴沿 Y（车轮：轮轴指向车身左右）
    symmetric=True 时以草图平面为中心向两侧各拉伸 h/2，避免方向歧义。
    """
    base_plane = comp.xZConstructionPlane if plane == 'xz' else comp.xYConstructionPlane
    sk = comp.sketches.add(base_plane)
    sk.name = name + '_Sketch'
    sk.sketchCurves.sketchCircles.addByCenterRadius(
        adsk.core.Point3D.create(0, 0, 0), cm(r_mm))
    prof = sk.profiles.item(0)

    ext = comp.features.extrudeFeatures
    inp = ext.createInput(prof, adsk.fusion.FeatureOperations.NewBodyFeatureOperation)
    inp.setDistanceExtent(symmetric, adsk.core.ValueInput.createByReal(cm(h_mm)))
    feat = ext.add(inp)
    body = feat.bodies.item(0)
    body.name = name
    return body


def paint(body, keyword):
    """给零件上个颜色，纯粹为了看图和答辩配图；找不到外观库就静默跳过。"""
    try:
        app = adsk.core.Application.get()
        for lib in app.materialLibraries:
            if 'appearance' not in lib.name.lower():
                continue
            for ap in lib.appearances:
                if keyword.lower() in ap.name.lower():
                    body.appearance = ap
                    return
    except Exception:
        pass


def run(context):
    ui = None
    try:
        app = adsk.core.Application.get()
        ui = app.userInterface

        # 每次运行都新建一个设计文档，不会覆盖你已有的文件
        app.documents.add(adsk.core.DocumentTypes.FusionDesignDocumentType)
        design = app.activeProduct
        try:
            app.activeDocument.name = 'RangerMiniV3_示意模型'
        except Exception:
            pass  # 某些版本 Document.name 只读，改名失败不影响建模
        root = design.rootComponent

        C = CONFIG
        top_z = C['ground_clear'] + C['chassis_H']   # 底盘顶面高度

        # 1) 底盘 -----------------------------------------------------------
        ch = new_component(root, 'Chassis 底盘', 0, 0, C['ground_clear'])
        body = make_box(ch, 'ChassisBody', C['chassis_L'], C['chassis_W'], C['chassis_H'])
        paint(body, 'steel')

        # 2) 四个轮子：轮轴沿 Y，圆盘画在 XZ 平面、两侧对称拉伸 --------------
        half_wb = C['wheelbase'] / 2
        half_tr = C['track'] / 2
        wheel_pos = [
            ('Wheel_FL 左前轮',  half_wb,  half_tr),
            ('Wheel_FR 右前轮',  half_wb, -half_tr),
            ('Wheel_RL 左后轮', -half_wb,  half_tr),
            ('Wheel_RR 右后轮', -half_wb, -half_tr),
        ]
        for name, x, y in wheel_pos:
            wc = new_component(root, name, x, y, C['wheel_R'])
            wb = make_cylinder(wc, name.split(' ')[0] + '_Tire',
                               C['wheel_R'], C['wheel_W'], plane='xz', symmetric=True)
            paint(wb, 'rubber')

        # 3) 激光雷达（支架 + 本体）-----------------------------------------
        lid = new_component(root, 'LiDAR 激光雷达', C['lidar_x'], 0, top_z)
        ped = make_cylinder(lid, 'LiDAR_Pedestal', C['lidar_R'] * 0.6, C['lidar_ped_H'])
        head = new_component(root, 'LiDAR_Head',
                             C['lidar_x'], 0, top_z + C['lidar_ped_H'])
        hb = make_cylinder(head, 'LiDAR_Body', C['lidar_R'], C['lidar_H'])
        paint(ped, 'aluminum')
        paint(hb, 'black')

        # 4) 机械臂底座 ------------------------------------------------------
        arm = new_component(root, 'ArmBase 机械臂底座', C['armbase_x'], 0, top_z)
        ab = make_cylinder(arm, 'ArmBase_Flange', C['armbase_R'], C['armbase_H'])
        paint(ab, 'aluminum')

        # 5) 操作锚点标记：地面圆盘 + 朝向箭头（对应 anchor pose 的 x,y,yaw）--
        anc = new_component(root, 'AnchorMarker 操作锚点', C['anchor_x'], 0, 0)
        ad = make_cylinder(anc, 'Anchor_Disc', C['anchor_R'], C['anchor_H'])
        paint(ad, 'yellow')
        arr = new_component(root, 'Anchor_Yaw_Arrow',
                            C['anchor_x'] + C['arrow_L'] / 2, 0, C['anchor_H'])
        ab2 = make_box(arr, 'YawArrow', C['arrow_L'], C['arrow_W'], C['arrow_H'])
        paint(ab2, 'red')

        # 让相机自动适配全模型
        try:
            app.activeViewport.fit()
        except Exception:
            pass

        # 可选：导出 STEP（可直接再导入 Fusion / 转给 Gazebo 建模用）
        exported = ''
        if AUTO_EXPORT_STEP:
            try:
                opts = design.exportManager.createSTEPExportOptions(STEP_PATH)
                design.exportManager.execute(opts)
                exported = '\nSTEP 已导出：' + STEP_PATH
            except Exception:
                exported = '\nSTEP 自动导出未成功（不影响模型，可手动 文件->导出）。'

        ui.messageBox(
            '建模完成。\n'
            '特征树：Chassis / 4x Wheel / LiDAR / ArmBase / AnchorMarker\n'
            '尺寸为示意占位值，改脚本顶部 CONFIG 后重跑即可重建。'
            + exported,
            'Ranger Mini V3 参数化示意模型')

    except Exception:
        if ui:
            ui.messageBox('脚本执行失败：\n' + traceback.format_exc(),
                          'RangerMiniV3_ParamModel')


def stop(context):
    """Fusion 要求脚本可停止；本脚本不常驻后台，无需清理。"""
    pass
