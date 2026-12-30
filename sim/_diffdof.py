# -*- coding: utf-8 -*-
"""差分定位: 升力指令变化 -> qfrc_actuator 哪个DOF变化? (全12 DOF对比)"""
import os, re, mujoco, numpy as np

os.chdir(r'D:\hermes_workspace\mujoco_flap')
BASE = open('butterfly_flight.xml', encoding='utf-8').read()

def set_lift(x, v):
    return re.sub(r'(name="lift"[^>]*?biasprm=")[0-9.]+', rf'\g<1>{v}', x, count=1)

def mean_qfrc(xml, secs=6.0):
    open('_p.xml', 'w', encoding='utf-8').write(xml)
    m = mujoco.MjModel.from_xml_path('_p.xml'); d = mujoco.MjData(m)
    dt = m.opt.timestep
    A = []
    for i in range(int(secs/dt)):
        mujoco.mj_step(m, d)
        if i % 10 == 0 and d.time > 2:
            A.append(d.qfrc_actuator.copy())
    return m, d, np.array(A).mean(axis=0)

m1, d1, a1 = mean_qfrc(set_lift(BASE, 0.5))
m2, d2, a2 = mean_qfrc(set_lift(BASE, 0.8434))
print('DOF  |  升力0.5 均值   |  升力0.8434 均值  |  差值')
for k in range(m1.nv):
    mark = '   <== 变化' if abs(a2[k]-a1[k]) > 1e-4 else ''
    print(f' {k:2d}  |  {a1[k]:+.6f}     |  {a2[k]:+.6f}      |  {a2[k]-a1[k]:+.6f}{mark}')
print()
print('各执行器 force 均值 (升力0.5 / 0.8434):')
for i in range(m1.nu):
    n = mujoco.mj_id2name(m1, mujoco.mjtObj.mjOBJ_ACTUATOR, i)
    # 分别重跑取各自的 actuator_force
    print(f'  {n:6s} (biasprm0={m1.actuator_biasprm[i][0]:.4f})')
print()
# 各执行器单独贡献: 用 actuator_moment 检验 lift 的映射
open('_p.xml', 'w', encoding='utf-8').write(set_lift(BASE, 0.5))
m = mujoco.MjModel.from_xml_path('_p.xml'); d = mujoco.MjData(m)
mujoco.mj_forward(m, d)
L = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_ACTUATOR, 'lift')
mom = d.actuator_moment[L]   # (nv,) 该执行器力->各DOF的映射系数
print('lift 的 actuator_moment (force=1时各DOF分量):')
for k in range(m.nv):
    if abs(mom[k]) > 1e-9:
        print(f'  DOF{k}: {mom[k]:+.6f}')
print('lift actuator_moment 全量:', np.round(mom, 6))
print('DONE')
