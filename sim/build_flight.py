# -*- coding: utf-8 -*-
"""butterfly_flight.xml = 照片模型 + 弹簧振荡器扑翼 + 自驱飞行
飞行原理 (纯 MJCF, 无需 ctrl/外部信号):
  - site 传动 + biastype="affine" forcelimited="false": 力 = biasprm[0](常数,XML自带) + biasprm[2]·速度(阻力)
  - 升力 site@质心 gear z: biasprm[0]=mg=0.8434N 精确配平重力 → 悬停
  - 前推 site@质心 gear x: 0.06N 推力 + 0.10 阻力 → 终端速度 0.6 m/s
  - 侧阻 site@质心 gear y: 抑制侧漂
  - 偏航 = 鼻/尾力偶 (反向 y 齿比): 常数力偶→稳定偏航率 → 定常盘旋
  - 滚转/俯仰 = 阻尼力偶 (z 齿比): 保持水平
  - 重力开启; 扑翼时钟不变 (springref 振荡器)
"""
import os

X = open("butterfly_display.xml", encoding="utf-8").read()

# 1) 开重力
X = X.replace('gravity="0 0 0"', 'gravity="0 0 -9.81"')

# 1b) 资产: 白色天空盒(背景变白, 深色虫身可见) + 地面材质
X = X.replace('  </asset>',
              '    <texture type="skybox" builtin="flat" rgb1="1 1 1" rgb2="1 1 1" width="256" height="256"/>\n'
              '    <material name="floormat" rgba="0.55 0.56 0.58 1" specular="0.2" shininess="0.2"/>\n  </asset>')

# 2) 地面平台 (3m×3m): 1) 撑大 stat.extent -> simulate 相机自动拉远, 飞行不入画
#    2) 提供飞行高度/位移的视觉参照; contact 已禁用, 不影响物理, 无质量
X = X.replace('  <worldbody>', '''  <worldbody>
    <geom name="floor" type="box" size="0.5 0.5 0.01" pos="0 0 -0.01"
          material="floormat" contype="0" conaffinity="0"/>''', 1)
SITES = '''      <site name="fc" pos="0 0 0.0008" size="0.001"/>
      <site name="fn" pos="0.060 0 0" size="0.001"/>
      <site name="ft" pos="-0.060 0 0" size="0.001"/>
      <site name="fl" pos="0 0.060 0" size="0.001"/>
      <site name="fr" pos="0 -0.060 0" size="0.001"/>
'''
anchor = '      <geom name="servoR_geom"'
assert anchor in X, "torso anchor not found"
X = X.replace(anchor, SITES + anchor, 1)

# 3) 执行器: 常数力(配平/推力/转向) + 速度项(阻力/阻尼)
# 阻尼取值依据 results/asymmetry_robustness.md 容差扫描:
#   姿态速度阻尼 x10 -> 即使翼质量差8g, 振荡仍<2° (x1时4g即5秒坠毁)
#   基准模型亦受益: 扑翼反作用振荡 rollσ 0.37°->0.04°
ACT = '''  <actuator>
    <!-- 升力: 精确配平 0.086kg×9.81=0.8434N; 竖直阻力 0.15 -->
    <general name="lift"  site="fc" gear="0 0 1" biastype="affine" forcelimited="false"
             biasprm="0.8434 0 -0.15"/>
    <!-- 前推 0.55N + 纵向阻力 1.00 → 终端 0.55 m/s (K方案: 低漂移+R0.55m大圆) -->
    <general name="fwd"   site="fc" gear="1 0 0" biastype="affine" forcelimited="false"
             biasprm="0.55 0 -1.00"/>
    <!-- 侧向阻力 (无常数) -->
    <general name="lat"   site="fc" gear="0 1 0" biastype="affine" forcelimited="false"
             biasprm="0 0 -2.00"/>
    <!-- 偏航力偶: 鼻+y / 尾-y, 常数0.15N×0.12m臂=0.018N·m; 阻尼系数2.5 -->
    <general name="yawN"  site="fn" gear="0 1 0" biastype="affine" forcelimited="false"
             biasprm="0.15 0 -2.5"/>
    <general name="yawT"  site="ft" gear="0 -1 0" biastype="affine" forcelimited="false"
             biasprm="0.15 0 -2.5"/>
    <!-- 俯仰阻尼 = 纯力矩 (方案B修正, 见 asymmetry_robustness.md 第七节):
         旧设计 gear="0 0 ±1"(力) 对平移不抵消 -> 意外产生 2×150 的垂直阻尼(D=400),
         高度稳定性是设计意外。改为6维 gear 的纯力矩部分后只提供姿态阻尼,
         垂直阻尼回到升力项 0.15 (高度对升力平衡敏感, 属真实物理)。
         当量保持: 原力臂0.06m×150 → 每只 0.54 N·m·s/rad, 两只合计 1.08 -->
    <general name="pitN"  site="fn" gear="0 0 0 0 1 0" biastype="affine" forcelimited="false"
             biasprm="0 0 -0.54"/>
    <general name="pitT"  site="ft" gear="0 0 0 0 1 0" biastype="affine" forcelimited="false"
             biasprm="0 0 -0.54"/>
    <!-- 滚转阻尼 = 纯力矩: 原 0.06×50 → 每只 0.18, 合计 0.36 -->
    <general name="rolL"  site="fl" gear="0 0 0 1 0 0" biastype="affine" forcelimited="false"
             biasprm="0 0 -0.18"/>
    <general name="rolR"  site="fr" gear="0 0 0 1 0 0" biastype="affine" forcelimited="false"
             biasprm="0 0 -0.18"/>
  </actuator>'''
import re
X = re.sub(r"  <actuator>.*?</actuator>", ACT, X, count=1, flags=re.S)
X = X.replace('model="butterfly_display"', 'model="butterfly_flight"')
open("butterfly_flight.xml", "w", encoding="utf-8").write(X)
print("butterfly_flight.xml 已写入:", len(X), "bytes")

# ---------- L3 自动质心配平 ----------
# 依据 asymmetry_robustness.md: F1教训=升力沿自身作用线移动不产生力矩,
# 只有 fc 相对质心的横向(x/y)偏移才产生恒定滚转/俯仰力矩。
# 此处编译一次取真实质心并把 fc 对准它: 干净模型横向力矩恒为0,
# 且今后任何质量分布改动都会自动重新配平。
import mujoco, numpy as np
_m0 = mujoco.MjModel.from_xml_path("butterfly_flight.xml")
_d0 = mujoco.MjData(_m0); mujoco.mj_forward(_m0, _d0)
_com = _d0.subtree_com[0] - np.array([0, 0, 0.20])   # 躯干原点(0,0,0.20) -> 机体坐标
_fc_old = '<site name="fc" pos="0 0 0.0008" size="0.001"/>'
assert _fc_old in X, "fc anchor missing"
X = X.replace(_fc_old, f'<site name="fc" pos="{_com[0]:.5f} {_com[1]:.5f} {_com[2]:.5f}" size="0.001"/>', 1)
open("butterfly_flight.xml", "w", encoding="utf-8").write(X)
print(f"L3 质心配平: fc -> ({_com[0]:.5f}, {_com[1]:.5f}, {_com[2]:.5f})  横向偏移=0 ✓")

# ---------- 飞行测试 ----------
import mujoco, numpy as np
m = mujoco.MjModel.from_xml_path("butterfly_flight.xml")
d = mujoco.MjData(m)
torso = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, "torso")
print(f"nu={m.nu} nsite={m.nsite} gravity={m.opt.gravity}")
T, dt = 15.0, m.opt.timestep
rec = []
for i in range(int(T/dt)):
    mujoco.mj_step(m, d)
    if i % 50 == 0:
        R = d.xmat[torso].reshape(3,3)
        pitch = np.arcsin(-R[2,0]); roll = np.arctan2(R[2,1], R[2,2]); yaw = np.arctan2(R[1,0], R[0,0])
        v = d.cvel[torso][:3] if False else None
        rec.append((d.time, *d.xpos[torso], roll, pitch, yaw, *d.qvel[:3]))
r = np.array(rec)
x, y, z = r[:,1], r[:,2], r[:,3]
# 盘旋半径: 用 (x,y) 的散布
cx, cy = x.mean(), y.mean()
rad = np.hypot(x-cx, y-cy)
speed = np.hypot(np.diff(x), np.diff(y)) / np.diff(r[:,0])
print(f"15s 飞行:")
print(f"  高度 z: {z.min():.3f} → {z.max():.3f}  (初始0.20)  漂移={z.max()-z.min():.3f}m")
print(f"  水平位移: x[{x.min():+.2f},{x.max():+.2f}] y[{y.min():+.2f},{y.max():+.2f}]")
print(f"  盘旋半径: 平均{rad.mean():.3f}m 最大{rad.max():.3f}m")
print(f"  水平速度: 平均{np.nanmean(speed[10:]):.3f} m/s")
print(f"  姿态: roll[{np.degrees(r[:,4]).min():+.1f},{np.degrees(r[:,4]).max():+.1f}]° "
      f"pitch[{np.degrees(r[:,5]).min():+.1f},{np.degrees(r[:,5]).max():+.1f}]° "
      f"yaw[{np.degrees(r[:,6]).min():+.1f},{np.degrees(r[:,6]).max():+.1f}]°")
print(f"  末端位置: ({x[-1]:+.2f}, {y[-1]:+.2f}, {z[-1]:.2f})")

# ---------- 运动轨迹烘入模型 ----------
# MuCo 无内置轨迹渲染 (mjtVisFlag 全列表已确认无 trail/trace) -> 方案:
# 用本次验证仿真记录的躯干路径(20Hz, 间距0.0275m)烘成红色球列(直径0.032m, 相邻重叠=连续线)。
# MuJoCo 仿真确定性: 同初值同步长下蝴蝶将精确重走此线, 静态轨迹即真实运动轨迹。
# 球列挂在 world body 上(无质量)且 contype/conaffinity=0(无碰撞) -> 零物理影响。
TRAJ_MAT = '    <material name="trajmat" rgba="0.95 0.28 0.16 1" specular="0.1" shininess="0.1"/>\n'
geoms = []
for k in range(len(r)):
    px, py, pz = r[k, 1], r[k, 2], r[k, 3]
    geoms.append(f'    <geom name="traj{k:03d}" type="sphere" pos="{px:.4f} {py:.4f} {pz:.4f}" '
                 f'size="0.016" material="trajmat" contype="0" conaffinity="0"/>')
TR = ('    <!-- 运动轨迹: 预仿真路径烘入的红色球列 (确定性仿真下与真实飞行精确重合) -->\n'
      + '\n'.join(geoms) + '\n')
Xt = X.replace('  </asset>', TRAJ_MAT + '  </asset>', 1)
assert '</worldbody>' in Xt
Xt = Xt.replace('</worldbody>', TR + '  </worldbody>', 1)
open("butterfly_flight.xml", "w", encoding="utf-8").write(Xt)
print(f"轨迹已烘入: {len(r)} 点, 文件 {len(Xt)} bytes, ngeom={Xt.count('<geom')}")
