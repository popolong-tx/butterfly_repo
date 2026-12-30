# -*- coding: utf-8 -*-
"""C0 vs C1: 扑翼图案/振荡器是否被不对称质量扰动 (放大器假设)"""
import mujoco, numpy as np, os

BASE = open('butterfly_flight.xml', encoding='utf-8').read()
TMP = os.path.join(os.environ.get('TMPDIR', '.'), '_flap.xml')

c1 = BASE.replace('<inertial pos="0 0.2 0" mass="0.006"', '<inertial pos="0 0.2 0" mass="0.008"')
c1 = c1.replace('<inertial pos="0 -0.2 0" mass="0.006"', '<inertial pos="0 -0.2 0" mass="0.004"')

def probe(xml, label, secs=30.0):
    open(TMP, 'w', encoding='utf-8').write(xml)
    m = mujoco.MjModel.from_xml_path(TMP); d = mujoco.MjData(m)
    T = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, 'torso')
    jL = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_JOINT, 'flapDL')
    jR = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_JOINT, 'flapDR')
    cL = m.jnt_qposadr[jL]; cR = m.jnt_qposadr[jR]
    clk_j = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_JOINT, 'clkx')
    if clk_j < 0:
        # 找 clk 的 slide 关节
        for j in range(m.njnt):
            if mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_JOINT, j) and \
               'clk' in mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_JOINT, j):
                clk_j = j; break
    clk_a = m.jnt_qposadr[clk_j]
    dt = m.opt.timestep
    F = {'lift': [], 'fwd': [], 'yawN': [], 'pitN': [], 'rolL': []}
    ids = {k: mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_ACTUATOR, k) for k in F}
    rec = []
    for i in range(int(secs/dt)):
        mujoco.mj_step(m, d)
        if i % 25 == 0:
            R = d.xmat[T].reshape(3,3)
            rec.append((d.time, np.degrees(d.qpos[cL]), np.degrees(d.qpos[cR]),
                        d.qpos[clk_a], np.degrees(np.arctan2(R[2,1], R[2,2])),
                        np.degrees(np.arcsin(-R[2,0])), d.xpos[T][2]))
        for k, a in ids.items():
            if i % 250 == 0: F[k].append(d.actuator_force[a])
    r = np.array(rec)
    print(f'\n{label} (30s):')
    print(f'  flapDL: [{r[:,1].min():+.1f}, {r[:,1].max():+.1f}]° 均值{r[:,1].mean():+.2f}  '
          f'flapDR: [{r[:,2].min():+.1f}, {r[:,2].max():+.1f}]° 均值{r[:,2].mean():+.2f}')
    print(f'  振荡器clk: [{r[:,3].min():.4f}, {r[:,3].max():.4f}] 均值{r[:,3].mean():.4f} 振幅{(r[:,3].max()-r[:,3].min())/2:.4f}')
    print(f'  roll: 均值{r[:,4].mean():+.2f}° σ={r[:,4].std():.2f}°   pitch: 均值{r[:,5].mean():+.2f}° σ={r[:,5].std():.2f}°')
    print(f'  z: {r[:,6,].min():.3f}~{r[:,6].max():.3f} 末值{r[-1,6]:.3f}')
    print('  执行器力(每2.5s均值): ' + '  '.join(f'{k}={np.mean(v):+.3f}' for k, v in F.items()))
    return r

probe(BASE, 'C0 干净基准')
probe(c1,   'C1 重量差4g')
