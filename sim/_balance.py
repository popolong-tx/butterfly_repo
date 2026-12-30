# -*- coding: utf-8 -*-
"""垂直力平衡解剖: 升力0.8644(过量+0.021N)下, 什么在抵消?"""
import os, re, mujoco, numpy as np

os.chdir(r'D:\hermes_workspace\mujoco_flap')
BASE = open('butterfly_flight.xml', encoding='utf-8').read()
probe = re.sub(r'(name="lift"[^>]*?biasprm=")[0-9.]+', r'\g<1>0.8644', BASE, count=1)
assert 'biasprm="0.8644' in probe
open('_probe.xml', 'w', encoding='utf-8').write(probe)

m = mujoco.MjModel.from_xml_path('_probe.xml'); d = mujoco.MjData(m)
T = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, 'torso')
dt = m.opt.timestep
LID = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_ACTUATOR, 'lift')

acc = {'act': [], 'bias': [], 'con': [], 'smooth': [], 'pass': []}
zsamples = []
for i in range(int(20/dt)):
    mujoco.mj_step(m, d)
    if i % 100 == 0 and d.time > 5:
        acc['act'].append(d.qfrc_actuator[:3].copy())
        acc['bias'].append(d.qfrc_bias[:3].copy())
        acc['con'].append(d.qfrc_constraint[:3].copy())
        acc['smooth'].append(d.qfrc_smooth[:3].copy())
        acc['pass'].append(d.qfrc_passive[:3].copy())
        zsamples.append((d.time, d.xpos[T][2]))

print('lift 执行器 id =', LID)
print('末态 qfrc_actuator[0:3] =', np.round(d.qfrc_actuator[:3], 5))
print('末态 qfrc_bias[0:3]     =', np.round(d.qfrc_bias[:3], 5))
print('末态 qfrc_passive[0:3]  =', np.round(d.qfrc_passive[:3], 5))
print('末态 qfrc_smooth[0:3]   =', np.round(d.qfrc_smooth[:3], 5))
print('末态 qfrc_constraint[0:3]=', np.round(d.qfrc_constraint[:3], 5))
print('接触点数 ncon =', d.ncon, ' 接触力总和 =',
      np.round(sum(d.efc_force[:d.ncon]) if d.ncon else 0, 4))
for k, v in acc.items():
    a = np.array(v)
    print(f'{k:7s} mean=({a[:,0].mean():+.5f},{a[:,1].mean():+.5f},{a[:,2].mean():+.5f})')
print('z轨迹(5-20s):', ' '.join(f'{z:+.3f}' for _, z in zsamples[::3]))

# 对照: 把升力改小到 0.5 (欠重0.34N, 应明显下沉)
p2 = re.sub(r'(name="lift"[^>]*?biasprm=")[0-9.]+', r'\g<1>0.5', BASE, count=1)
open('_probe2.xml', 'w', encoding='utf-8').write(p2)
m2 = mujoco.MjModel.from_xml_path('_probe2.xml'); d2 = mujoco.MjData(m2)
zs = []
for i in range(int(10/dt)):
    mujoco.mj_step(m2, d2)
    if i % 100 == 0: zs.append((d2.time, d2.xpos[T][2]))
print('升力0.5N(欠0.34N) 10s:', ' '.join(f't={t:.0f}s z={z:+.3f}' for t, z in zs[::4]))
print('  末态 act[0:3] =', np.round(d2.qfrc_actuator[:3], 5))
print('  末态 smooth[0:3] =', np.round(d2.qfrc_smooth[:3], 5))
print('  ncon =', d2.ncon)
print('DONE')
