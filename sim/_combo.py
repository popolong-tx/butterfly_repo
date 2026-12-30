# -*- coding: utf-8 -*-
"""组合方案验证: F2质心配平(消静态侧倾) + 阻尼倍数(压动态振荡)
指标含: 侧倾均值(bank)、z、轨道中心漂移(真正的漂移度量)"""
import mujoco, numpy as np, os, re

BASE = open('butterfly_flight.xml', encoding='utf-8').read()
TMP = os.path.join(os.environ.get('TMPDIR', '.'), '_combo.xml')

def com_body(xml_text):
    open(TMP, 'w', encoding='utf-8').write(xml_text)
    m = mujoco.MjModel.from_xml_path(TMP); d = mujoco.MjData(m)
    mujoco.mj_forward(m, d)
    return d.subtree_com[0].copy() - np.array([0, 0, 0.20])

def make(delta_g, damp_mult, trim=False, lift_retrim=False):
    x = BASE
    if delta_g:
        mL, mR = 6 + delta_g/2, 6 - delta_g/2
        x = x.replace('<inertial pos="0 0.2 0" mass="0.006"', f'<inertial pos="0 0.2 0" mass="{mL/1000:.4f}"')
        x = x.replace('<inertial pos="0 -0.2 0" mass="0.006"', f'<inertial pos="0 -0.2 0" mass="{mR/1000:.4f}"')
    if damp_mult != 1:
        for name, base_v in [('rolL', 5.0), ('rolR', 5.0), ('pitN', 15.0), ('pitT', 15.0)]:
            pat = re.compile(rf'(<general name="{name}"[^>]*?biasprm="0 0 -)({base_v:g}\.0)(")')
            x2, n = pat.subn(rf'\g<1>{base_v*damp_mult:g}\g<3>', x)
            assert n == 1, name; x = x2
    if lift_retrim:   # 尺寸差带来的升力增量 -> 重配平回 mg
        x = x.replace('biasprm="0.8644 0 -0.15"', 'biasprm="0.8434 0 -0.15"')
    if trim:          # F2: 升力点对准实际质心 (等效压载配平)
        c = com_body(x)
        x = x.replace('<site name="fc" pos="0 0 0.0008" size="0.001"/>',
                      f'<site name="fc" pos="{c[0]:.5f} {c[1]:.5f} {c[2]:.5f}" size="0.001"/>')
    return x

def run(xml, secs=60.0):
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
    b = np.array(bank)[int(len(bank)*0.5):]; p = np.array(pit)[int(len(pit)*0.5):]
    q = np.array(xy); tail = q[len(q)//2:]
    A = np.c_[2*tail[:,0], 2*tail[:,1], np.ones(len(tail))]; rhs = (tail**2).sum(1)
    sol, *_ = np.linalg.lstsq(A, rhs, rcond=None)
    Rf = np.sqrt(max(sol[2]+sol[0]**2+sol[1]**2, 0))
    # 轨道中心相对基准中心(-0.315,+0.521)的漂移
    drift = np.hypot(sol[0]+0.315, sol[1]-0.521)
    z = d.xpos[T][2]
    ok = (z > 0.15) and (abs(b.mean()) < 5) and (p.std() < 6)
    return z, b.mean(), b.std(), p.std(), Rf, drift, ok

print('方案                            | z末   bank均 rollσ  pitσ   R     中心漂  -> 判定')
print('-' * 88)
CASES = [
    ('E1 δ4g+F2配平+阻尼x10',      make(4, 10, trim=True)),
    ('E2 δ4g+F2配平+阻尼x3',       make(4, 3, trim=True)),
    ('E3 δ4g+仅阻尼x10(不配平)',    make(4, 10)),
    ('E4 δ4g+F2+阻尼x10+升力配平',  make(4, 10, trim=True, lift_retrim=True)),
    ('E5 基准对照(0g)',            make(0, 1)),
]
for label, xml in CASES:
    z, bm, bs, ps, Rf, dr, ok = run(xml)
    print(f'{label:30s} | {z:+.3f} {bm:+6.2f}° {bs:5.2f}° {ps:5.2f}° {Rf:.2f}m {dr:5.2f}m -> {"✓存活" if ok else "✗失效"}', flush=True)
print('DONE')
