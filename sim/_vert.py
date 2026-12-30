# -*- coding: utf-8 -*-
"""定位残余下沉: E1(δ4g+配平+阻尼x10) 的垂直力分解 vs E5基准"""
import mujoco, numpy as np, os, re

BASE = open('butterfly_flight.xml', encoding='utf-8').read()
TMP = os.path.join(os.environ.get('TMPDIR', '.'), '_vert.xml')

def com_body(t):
    open(TMP, 'w', encoding='utf-8').write(t)
    m = mujoco.MjModel.from_xml_path(TMP); d = mujoco.MjData(m)
    mujoco.mj_forward(m, d)
    return d.subtree_com[0].copy() - np.array([0, 0, 0.20])

def make(delta_g, damp_mult, trim):
    x = BASE
    if delta_g:
        x = x.replace('<inertial pos="0 0.2 0" mass="0.006"', f'<inertial pos="0 0.2 0" mass="{(6+delta_g/2)/1000:.4f}"')
        x = x.replace('<inertial pos="0 -0.2 0" mass="0.006"', f'<inertial pos="0 -0.2 0" mass="{(6-delta_g/2)/1000:.4f}"')
    if damp_mult != 1:
        for name, bv in [('rolL', 5.0), ('rolR', 5.0), ('pitN', 15.0), ('pitT', 15.0)]:
            pat = re.compile(rf'(<general name="{name}"[^>]*?biasprm="0 0 -)({bv:g}\.0)(")')
            x, n = pat.subn(rf'\g<1>{bv*damp_mult:g}\g<3>', x); assert n == 1, name
    if trim:
        c = com_body(x)
        x = x.replace('<site name="fc" pos="0 0 0.0008" size="0.001"/>',
                      f'<site name="fc" pos="{c[0]:.5f} {c[1]:.5f} {c[2]:.5f}" size="0.001"/>')
    return x

def analyze(xml, label, secs=60.0):
    open(TMP, 'w', encoding='utf-8').write(xml)
    m = mujoco.MjModel.from_xml_path(TMP); d = mujoco.MjData(m)
    T = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, 'torso')
    dt = m.opt.timestep
    A = {'act': [], 'bias': [], 'con': [], 'smooth': []}
    zs = []; pits = []; rolls = []
    for i in range(int(secs/dt)):
        mujoco.mj_step(m, d)
        if i % 50 == 0:
            zs.append(d.xpos[T][2])
            R = d.xmat[T].reshape(3,3)
            pits.append(np.degrees(np.arcsin(-R[2,0]))); rolls.append(np.degrees(np.arctan2(R[2,1], R[2,2])))
            if d.time > 10:
                A['act'].append(d.qfrc_actuator[:3].copy())
                A['bias'].append(d.qfrc_bias[:3].copy())
                A['con'].append(d.qfrc_constraint[:3].copy())
                A['smooth'].append(d.qfrc_smooth[:3].copy())
    zs = np.array(zs); pits = np.array(pits); rolls = np.array(rolls)
    print(f'\n{label}:')
    print(f'  z时间线(每10s): ' + ' '.join(f'{zs[k*1000//1]:+.2f}' for k in []) )
    idx = [int(k*10/dt//50) for k in range(7)]
    print('  z@0,10..60s: ' + ' '.join(f'{zs[min(j,len(zs)-1)]:+.3f}' for j in idx))
    print(f'  pitch均值={pits[len(pits)//2:].mean():+.2f}°  roll均值={rolls[len(rolls)//2:].mean():+.2f}°')
    for k, v in A.items():
        a = np.array(v)
        print(f'  {k:6s} 力N: mean=({a[:,0].mean():+.5f},{a[:,1].mean():+.5f},{a[:,2].mean():+.5f})')

analyze(make(4, 10, True),  'E1 δ4g+配平+阻尼x10')
analyze(make(0, 1, False),  'E5 基准对照')
print('DONE')
