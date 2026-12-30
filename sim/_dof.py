# -*- coding: utf-8 -*-
"""DOF顺序与真实加速度解剖 — 解释'净力非零但轨迹平坦'矛盾"""
import os, mujoco, numpy as np

os.chdir(r'D:\hermes_workspace\mujoco_flap')
m = mujoco.MjModel.from_xml_path('butterfly_flight.xml')
print('nq=%d nv=%d nu=%d nbody=%d' % (m.nq, m.nv, m.nu, m.nbody))
print('关节顺序 (前8):')
for j in range(min(8, m.njnt)):
    print(f'  jnt[{j}] type={m.jnt_type[j]} body={m.jnt_bodyid[j]}'
          f'({mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_BODY, m.jnt_bodyid[j])})'
          f' qposadr={m.jnt_qposadr[j]} dofadr={m.jnt_dofadr[j]}')
print('DOF->关节映射 (前10):', [int(m.dof_jntid[d]) for d in range(min(10, m.nv))])

d = mujoco.MjData(m)
T = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, 'torso')
dt = m.opt.timestep
for i in range(int(8/dt)):
    mujoco.mj_step(m, d)
z0 = d.qpos[2].copy(); vz0 = d.qvel[2].copy()
for i in range(int(2/dt)):
    mujoco.mj_step(m, d)
z1 = d.qpos[2].copy(); vz1 = d.qvel[2].copy()
acc_fd = (vz1 - vz0)/2.0
print(f'\n2s窗: qpos[2] {z0:.5f}->{z1:.5f} (Δ={z1-z0:+.5f})  '
      f'qvel[2] {vz0:+.5f}->{vz1:+.5f}  有限差分加速度={acc_fd:+.6f} m/s²')
print('qacc[0:3] =', np.round(d.qacc[0:3], 6))
print('qvel[0:3] =', np.round(d.qvel[0:3], 5))
print('qfrc_smooth[0:3] =', np.round(d.qfrc_smooth[:3], 6))
print('qfrc_constraint[0:3] =', np.round(d.qfrc_constraint[:3], 6))
M = np.zeros((m.nv, m.nv)); mujoco.mj_fullM(m, M, d.qM)
print('质量矩阵 M[0:3,0:3] =\n', np.round(M[:3, :3], 5))
print('M·qacc[0:3] =', np.round(M[:3, :3] @ d.qacc[:3], 6))
print('  对比 qfrc_smooth+constraint[0:3] =',
      np.round(d.qfrc_smooth[:3] + d.qfrc_constraint[:3], 6))
print('DONE')
