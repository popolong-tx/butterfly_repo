# -*- coding: utf-8 -*-
"""稳态爬升时的垂直力分解: 谁在对抗升力? (lift=2.0N, 8s)"""
import os, re, mujoco, numpy as np

os.chdir(r'D:\hermes_workspace\mujoco_flap')
BASE = open('butterfly_flight.xml', encoding='utf-8').read()
p = re.sub(r'(name="lift"[^>]*?biasprm=")[0-9.]+', r'\g<1>2.0', BASE, count=1)
assert 'biasprm="2.0' in p
open('_p.xml', 'w', encoding='utf-8').write(p)

m = mujoco.MjModel.from_xml_path('_p.xml'); d = mujoco.MjData(m)
dt = m.opt.timestep
print('timestep =', m.opt.timestep, ' integrator =', m.opt.integrator, ' solver =', m.opt.solver)
A = []
for i in range(int(8/dt)):
    mujoco.mj_step(m, d)
    if i % 20 == 0 and d.time > 4:
        A.append([d.qfrc_actuator[2], d.qfrc_bias[2], d.qfrc_passive[2],
                  d.qfrc_smooth[2], d.qfrc_constraint[2], d.qvel[2],
                  d.actuator_force[0], d.actuator_velocity[0]])
a = np.array(A)
names = ['act[2]', 'bias[2]', 'pass[2]', 'smooth[2]', 'con[2]', 'vz', 'lift_force', 'lift_vel']
print('稳态爬升期均值:')
for k, n in enumerate(names):
    print(f'  {n:12s} = {a[:,k].mean():+.6f}   (瞬时 {a[:,k].min():+.4f} ~ {a[:,k].max():+.4f})')
print()
# 各执行器单独的 z 分量贡献
print('逐执行器 qfrc_actuator[2] 均值分解:')
tot = 0.0
for i in range(m.nu):
    name = mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_ACTUATOR, i)
    # 单独开启: 用 actuator_moment 推算 -> 直接分别跑太慢, 用瞬间力×jac估算
    sid = m.actuator_trnid[i, 0]
    jacp = np.zeros((3, m.nv)); mujoco.mj_jacSite(m, d, jacp, np.zeros((3, m.nv)), sid)
    R = d.site_xmat[sid].reshape(3, 3)
    gear = m.actuator_gear[i, :3]
    axis_w = R @ gear                       # gear在世界系方向
    mom = jacp.T @ axis_w                   # 单位力->DOF
    contrib = d.actuator_force[i] * mom[2]
    tot += contrib
    print(f'  {name:6s} force={d.actuator_force[i]:+.4f}  z分量={contrib:+.6f}')
print(f'  合计 z = {tot:+.6f}  vs qfrc_actuator[2]={d.qfrc_actuator[2]:+.6f}')
print('DONE')
