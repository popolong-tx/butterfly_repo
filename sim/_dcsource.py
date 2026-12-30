# -*- coding: utf-8 -*-
"""最终定位: 各执行器时均z贡献 + 本运行姿态角/角速度均值 (lift=2.0N)"""
import os, re, mujoco, numpy as np

os.chdir(r'D:\hermes_workspace\mujoco_flap')
BASE = open('butterfly_flight.xml', encoding='utf-8').read()
p = re.sub(r'(name="lift"[^>]*?biasprm=")[0-9.]+', r'\g<1>2.0', BASE, count=1)
open('_p.xml', 'w', encoding='utf-8').write(p)
m = mujoco.MjModel.from_xml_path('_p.xml'); d = mujoco.MjData(m)
dt = m.opt.timestep
T = 1
# 预计算各执行器的 z 映射系数(近似: 用初始状态的jac)
maps = np.zeros(m.nu)
for i in range(m.nu):
    sid = m.actuator_trnid[i, 0]
    jacp = np.zeros((3, m.nv)); mujoco.mj_jacSite(m, d, jacp, np.zeros((3, m.nv)), sid)
    R = d.site_xmat[sid].reshape(3, 3)
    maps[i] = (jacp.T @ (R @ m.actuator_gear[i, :3]))[2]

acc = np.zeros((0, m.nu))
rows = []
for i in range(int(8/dt)):
    mujoco.mj_step(m, d)
    if i % 20 == 0 and d.time > 4:
        rows.append(d.actuator_force.copy())
F = np.array(rows)
print('各执行器 force 均值 -> z贡献 (时均):')
tot = 0.0
for i in range(m.nu):
    name = mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_ACTUATOR, i)
    c = F[:, i].mean() * maps[i]
    tot += c
    print(f'  {name:6s} force均={F[:,i].mean():+.5f}  x map {maps[i]:+.3f} = z贡献 {c:+.5f}')
print(f'  合计 = {tot:+.5f}   (实测 qfrc_actuator[2]均应≈{tot:.5f})')
print()
# 姿态与角速度
qs = []
for i in range(int(8/dt)):
    mujoco.mj_step(m, d)
    if i % 20 == 0 and d.time > 4:
        R = d.xmat[T].reshape(3, 3)
        pitch = np.degrees(np.arcsin(-R[2, 0]))
        roll = np.degrees(np.arctan2(R[2, 1], R[2, 2]))
        q = d.qvel[4]   # pitch rate (DOF4)
        p_rate = np.degrees(q)
        qs.append((pitch, roll, p_rate, d.qvel[2]))
qs = np.array(qs)
print(f'本运行(lift=2.0): pitch均={qs[:,0].mean():+.3f}° σ={qs[:,0].std():.3f}°  '
      f'roll均={qs[:,1].mean():+.3f}° σ={qs[:,1].std():.3f}°')
print(f'  pitch角速度均={qs[:,2].mean():+.4f}°/s σ={qs[:,2].std():.4f}°/s   vz均={qs[:,3].mean():+.5f}')
print('DONE')
