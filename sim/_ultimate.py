# -*- coding: utf-8 -*-
"""终极检验: ①lift->DOF映射(jacSite) ②100N升力/前推功能测试"""
import os, re, mujoco, numpy as np

os.chdir(r'D:\hermes_workspace\mujoco_flap')
BASE = open('butterfly_flight.xml', encoding='utf-8').read()

def set_lift(x, v):
    return re.sub(r'(name="lift"[^>]*?biasprm=")[0-9.]+', rf'\g<1>{v}', x, count=1)

# ① lift -> DOF 映射
open('_p.xml', 'w', encoding='utf-8').write(set_lift(BASE, 0.5))
m = mujoco.MjModel.from_xml_path('_p.xml'); d = mujoco.MjData(m)
mujoco.mj_forward(m, d)
L = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_ACTUATOR, 'lift')
sid = m.actuator_trnid[L, 0]
print('lift site =', mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_SITE, sid),
      ' body =', mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_BODY, m.site_bodyid[sid]),
      ' xpos =', np.round(d.site_xpos[sid], 5))
jacp = np.zeros((3, m.nv)); jacr = np.zeros((3, m.nv))
mujoco.mj_jacSite(m, d, jacp, jacr, sid)
axis_w = d.site_xmat[sid].reshape(3, 3)[:, 2]      # site z轴(世界系) = gear方向
mom_dof = jacp.T @ axis_w                          # 单位力->DOF映射
print('lift 单位力->DOF 映射:', np.round(mom_dof, 6))
print('  (DOF0-2=x,y,z平移; 3-5=转动)')

# ② 100N 升力
p2 = set_lift(BASE, 100.0)
open('_p2.xml', 'w', encoding='utf-8').write(p2)
m2 = mujoco.MjModel.from_xml_path('_p2.xml'); d2 = mujoco.MjData(m2)
dt = m2.opt.timestep
for i in range(int(2/dt)):
    mujoco.mj_step(m2, d2)
print(f'\n100N升力 2s后: z={d2.xpos[1][2]:.3f}(起0.200) qvel[2]={d2.qvel[2]:+.3f} '
      f'force={d2.actuator_force[0]:.2f}')

# ③ 100N 前推 (对照)
p3 = re.sub(r'(name="fwd"[^>]*?biasprm=")[0-9.]+', r'\g<1>100', BASE, count=1)
open('_p3.xml', 'w', encoding='utf-8').write(p3)
m3 = mujoco.MjModel.from_xml_path('_p3.xml'); d3 = mujoco.MjData(m3)
for i in range(int(2/dt)):
    mujoco.mj_step(m3, d3)
print(f'100N前推 2s后: x={d3.xpos[1][0]:+.3f} qvel[0]={d3.qvel[0]:+.3f} '
      f'force={d3.actuator_force[1]:.2f}')

# ④ 关键对照: 0.8434 vs 0.5 的高度差 (30s)
def zend(v):
    open('_p4.xml', 'w', encoding='utf-8').write(set_lift(BASE, v))
    mm = mujoco.MjModel.from_xml_path('_p4.xml'); dd = mujoco.MjData(mm)
    for i in range(int(30/mm.opt.timestep)):
        mujoco.mj_step(mm, dd)
    return dd.xpos[1][2], dd.qvel[2]
z_a, v_a = zend(0.8434)
z_b, v_b = zend(0.5)
z_c, v_c = zend(2.0)
print(f'\n30s高度: 升力0.8434 -> z={z_a:.4f}(vz={v_a:+.4f}) | '
      f'0.5 -> z={z_b:.4f}(vz={v_b:+.4f}) | 2.0 -> z={z_c:.4f}(vz={v_c:+.4f})')
print('DONE')
