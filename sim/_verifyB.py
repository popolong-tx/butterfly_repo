# -*- coding: utf-8 -*-
"""方案B验证: ①垂直阻尼D是否回到~0.15 ②姿态阻尼当量是否保持 ③基准高度行为"""
import os, re, mujoco, numpy as np

os.chdir(r'D:\hermes_workspace\mujoco_flap')
BASE = open('butterfly_flight.xml', encoding='utf-8').read()

def set_lift(x, v):
    return re.sub(r'(name="lift"[^>]*?biasprm=")[0-9.]+', rf'\g<1>{v}', x, count=1)

def set_mass(x, dl, dr):
    x = re.sub(r'(<inertial pos="0 0.2 0" mass=")[0-9.]+(")', rf'\g<1>{dl/1000:.4f}\g<2>', x, count=1)
    x = re.sub(r'(<inertial pos="0 -0.2 0" mass=")[0-9.]+(")', rf'\g<1>{dr/1000:.4f}\g<2>', x, count=1)
    return x

def run(xml, secs, label):
    open('_v.xml', 'w', encoding='utf-8').write(xml)
    m = mujoco.MjModel.from_xml_path('_v.xml'); d = mujoco.MjData(m)
    T = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, 'torso')
    dt = m.opt.timestep
    zs = []; bank = []; pit = []
    for i in range(int(secs/dt)):
        mujoco.mj_step(m, d)
        if i % 25 == 0:
            zs.append(d.xpos[T][2])
            R = d.xmat[T].reshape(3, 3)
            bank.append(np.degrees(np.arctan2(R[2, 1], R[2, 2])))
            pit.append(np.degrees(np.arcsin(-R[2, 0])))
    z = np.array(zs); b = np.array(bank)[len(bank)//2:]; p = np.array(pit)[len(pit)//2:]
    print(f'{label}: z末={z[-1]:+.3f} z范围[{z.min():.3f},{z.max():.3f}] '
          f'rollσ={b.std():.2f}° pitσ={p.std():.2f}°', flush=True)
    return d, m

# ① D 探针: 升力0.5N(欠0.34N) -> 终端下沉应≈0.34/0.15=2.3m/s (旧D=400时仅0.00085)
d, m = run(set_lift(BASE, 0.5), 1.0, 'A 升力0.5N(欠0.34N) 1s')
print(f'   -> 平均下沉速度≈{(0.2-d.xpos[1][2])/1.0:.3f} m/s (D=0.15预测2.3; D=400预测0.00085)')

# ② 姿态阻尼当量: δ=4g 不对称 -> σ应≈旧版0.9°
run(set_mass(BASE, 8, 4), 45, 'B 质量差4g 45s(姿态阻尼检查)')

# ③ 基准 45s
run(BASE, 45, 'C 基准 45s')
print('DONE')
