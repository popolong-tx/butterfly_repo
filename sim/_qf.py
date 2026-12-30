# -*- coding: utf-8 -*-
"""决定性诊断: 自由关节力矩DOF[3:6]的来源分解 (C0 vs C1)"""
import mujoco, numpy as np, os

BASE = open('butterfly_flight.xml', encoding='utf-8').read()
TMP = os.path.join(os.environ.get('TMPDIR', '.'), '_qf.xml')
c1 = BASE.replace('<inertial pos="0 0.2 0" mass="0.006"', '<inertial pos="0 0.2 0" mass="0.008"')
c1 = c1.replace('<inertial pos="0 -0.2 0" mass="0.006"', '<inertial pos="0 -0.2 0" mass="0.004"')

def decomp(xml, label, secs=10.0):
    open(TMP, 'w', encoding='utf-8').write(xml)
    m = mujoco.MjModel.from_xml_path(TMP); d = mujoco.MjData(m)
    dt = m.opt.timestep
    acc = {k: [] for k in ['act', 'con', 'bias', 'pass', 'tot']}
    for i in range(int(secs/dt)):
        mujoco.mj_step(m, d)
        if i % 25 == 0 and d.time > 2.0:   # 跳过启动瞬态
            acc['act'].append(d.qfrc_actuator[3:6].copy())
            acc['con'].append(d.qfrc_constraint[3:6].copy())
            acc['bias'].append(d.qfrc_bias[3:6].copy())
            acc['pass'].append(d.qfrc_passive[3:6].copy())
            acc['tot'].append(d.qfrc_smooth[3:6].copy())
    print(f'\n{label} (t=2~10s, 力矩DOF x/y/z 均值±σ  N·m):')
    for k, v in acc.items():
        a = np.array(v)
        print(f'  {k:5s}: mean=({a[:,0].mean():+.5f},{a[:,1].mean():+.5f},{a[:,2].mean():+.5f})  '
              f'std=({a[:,0].std():.5f},{a[:,1].std():.5f},{a[:,2].std():.5f})')
    # 姿态
    T = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, 'torso')
    R = d.xmat[T].reshape(3,3)
    print(f'  t={d.time:.1f}s姿态: roll={np.degrees(np.arctan2(R[2,1],R[2,2])):+.1f}° '
          f'pitch={np.degrees(np.arcsin(-R[2,0])):+.1f}° z={d.xpos[T][2]:.3f}')
    # 扑翼轴
    for jn in ['flapDL', 'flapDR']:
        j = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_JOINT, jn)
        print(f'  {jn} axis={m.jnt_axis[j]}')

decomp(BASE, 'C0 干净基准')
decomp(c1,   'C1 重量差4g')
