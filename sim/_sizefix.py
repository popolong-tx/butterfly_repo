# -*- coding: utf-8 -*-
"""尺寸差修复验证: C2(升力+0.021 + 气动中心移5mm) + 升力重配平 + 质心配平 + 阻尼x10"""
import mujoco, numpy as np, os, re

BASE = open('butterfly_flight.xml', encoding='utf-8').read()
TMP = os.path.join(os.environ.get('TMPDIR', '.'), '_sizefix.xml')

def com_body(t):
    open(TMP, 'w', encoding='utf-8').write(t)
    m = mujoco.MjModel.from_xml_path(TMP); d = mujoco.MjData(m)
    mujoco.mj_forward(m, d)
    return d.subtree_com[0].copy() - np.array([0, 0, 0.20])

def run(xml, secs=60.0, label=''):
    open(TMP, 'w', encoding='utf-8').write(xml)
    m = mujoco.MjModel.from_xml_path(TMP); d = mujoco.MjData(m)
    T = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, 'torso')
    dt = m.opt.timestep
    bank = []; pit = []; xy = []
    for i in range(int(secs/dt)):
        mujoco.mj_step(m, d)
        if i % 25 == 0:
            R = d.xmat[T].reshape(3,3)
            bank.append(np.degrees(np.arctan2(R[2,1], R[2,2])))
            pit.append(np.degrees(np.arcsin(-R[2,0])))
        if i % 100 == 0: xy.append(d.xpos[T][:2].copy())
    b = np.array(bank)[len(bank)//2:]; p = np.array(pit)[len(pit)//2:]
    q = np.array(xy); tail = q[len(q)//2:]
    A = np.c_[2*tail[:,0], 2*tail[:,1], np.ones(len(tail))]; rhs = (tail**2).sum(1)
    sol, *_ = np.linalg.lstsq(A, rhs, rcond=None)
    Rf = np.sqrt(max(sol[2]+sol[0]**2+sol[1]**2, 0))
    drift = np.hypot(sol[0]+0.315, sol[1]-0.521)
    z = d.xpos[T][2]
    print(f'{label:34s} z末={z:+.3f} bank均={b.mean():+.2f}° rollσ={b.std():.2f}° '
          f'pitσ={p.std():.2f}° R={Rf:.2f}m 中心漂={drift:.2f}m', flush=True)
    return z

# C2 原始 (未修复): 升力0.8644 + fc y=-0.005
c2 = BASE.replace('biasprm="0.8434 0 -0.15"', 'biasprm="0.8644 0 -0.15"')
c2 = c2.replace('<site name="fc" pos="0 0 0.0008" size="0.001"/>',
                '<site name="fc" pos="0 -0.005 0.0008" size="0.001"/>')
# 修复: 升力重配平(回mg) + fc对准质心 + 阻尼x10
fix = BASE   # 基准已含正确升力
for name, bv in [('rolL', 5.0), ('rolR', 5.0), ('pitN', 15.0), ('pitT', 15.0)]:
    pat = re.compile(rf'(<general name="{name}"[^>]*?biasprm="0 0 -)({bv:g}\.0)(")')
    fix, n = pat.subn(rf'\g<1>{bv*10:g}\g<3>', fix); assert n == 1, name
# 尺寸差本身不改变质量 -> 质心仍在原处 -> fc保持即可; 但保留配平步骤验证幂等
c = com_body(fix)
fix = fix.replace('<site name="fc" pos="0 0 0.0008" size="0.001"/>',
                  f'<site name="fc" pos="{c[0]:.5f} {c[1]:.5f} {c[2]:.5f}" size="0.001"/>')

run(c2,  label='S1 尺寸差(未修复)')
run(fix, label='S2 尺寸差(升力重配+质心配平+阻尼x10)')
run(BASE, label='S0 基准对照')
print('DONE')
