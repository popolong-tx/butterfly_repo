# -*- coding: utf-8 -*-
"""容差扫描(续): 修复负号正则; 补跑 0.5g边界 + x3/x10阻尼列"""
import mujoco, numpy as np, os, re

BASE = open('butterfly_flight.xml', encoding='utf-8').read()
TMP = os.path.join(os.environ.get('TMPDIR', '.'), '_sweep.xml')

def make(delta_g, damp_mult):
    x = BASE
    mL, mR = 6 + delta_g/2, 6 - delta_g/2
    x = x.replace('<inertial pos="0 0.2 0" mass="0.006"', f'<inertial pos="0 0.2 0" mass="{mL/1000:.4f}"')
    x = x.replace('<inertial pos="0 -0.2 0" mass="0.006"', f'<inertial pos="0 -0.2 0" mass="{mR/1000:.4f}"')
    if damp_mult != 1:
        for name, base_v in [('rolL', 5.0), ('rolR', 5.0), ('pitN', 15.0), ('pitT', 15.0)]:
            pat = re.compile(rf'(<general name="{name}"[^>]*?biasprm="0 0 -)({base_v:g}\.0)(")')
            x2, n = pat.subn(rf'\g<1>{base_v*damp_mult:g}\g<3>', x)
            assert n == 1, f'{name} 匹配{n}次'
            x = x2
    return x

def run(xml, secs=45.0):
    open(TMP, 'w', encoding='utf-8').write(xml)
    m = mujoco.MjModel.from_xml_path(TMP); d = mujoco.MjData(m)
    T = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, 'torso')
    dt = m.opt.timestep
    pitch = []; roll = []
    for i in range(int(secs/dt)):
        mujoco.mj_step(m, d)
        if i % 25 == 0 and d.time > 5.0:
            R = d.xmat[T].reshape(3,3)
            roll.append(np.degrees(np.arctan2(R[2,1], R[2,2])))
            pitch.append(np.degrees(np.arcsin(-R[2,0])))
    z = d.xpos[T][2]; esc = np.hypot(*d.xpos[T][:2])
    rs, ps = np.std(roll), np.std(pitch)
    ok = (z > 0.15) and (esc < 2.0) and (ps < 6.0)
    return z, esc, rs, ps, ok

print('翼质量差δ | 阻尼倍数 | 45s末: z(m)  esc(m)  rollσ°  pitchσ°  -> 存活?')
print('-' * 74)
CASES = [(0.5, 1), (1, 3), (2, 3), (4, 3), (1, 10), (2, 10), (4, 10), (8, 10)]
for delta, mult in CASES:
    z, esc, rs, ps, ok = run(make(delta, mult))
    flag = '✓存活' if ok else '✗失效'
    print(f'  δ={delta}g   |   x{mult:<5d} |  {z:+.3f}  {esc:5.2f}   {rs:5.2f}   {ps:5.2f}   -> {flag}', flush=True)
print('DONE')
