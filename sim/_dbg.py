# -*- coding: utf-8 -*-
"""诊断: 1) F1是否真的生效 2) 质心计算对不对 3) 坠毁的时间线形态"""
import mujoco, numpy as np, os, re

BASE = open('butterfly_flight.xml', encoding='utf-8').read()
TMP = os.path.join(os.environ.get('TMPDIR', '.'), '_dbg.xml')

# ---- 1) F1 改动是否落盘 ----
x = BASE.replace('<site name="fcx"', 'KEEP')  # 占位
f1 = BASE.replace('<site name="fn"',
                  '<site name="fcx" pos="0 0 0.0008" size="0.001"/>\n      <site name="fn"')
f1 = f1.replace('<site name="fc" pos="0 0 0.0008" size="0.001"/>',
                '<site name="fc" pos="0 0 -0.05" size="0.001"/>')
f1 = f1.replace('name="fwd"   site="fc"', 'name="fwd"   site="fcx"')
f1 = f1.replace('name="lat"   site="fc"', 'name="lat"   site="fcx"')
print(f'1) F1文件与基准不同: {f1 != BASE}  fc行数变化: '
      f'{BASE.count(chr(60)+"site name="+chr(34)+"fc"+chr(34))} -> {f1.count(chr(60)+"site name="+chr(34)+"fc"+chr(34))}')
open(TMP, 'w', encoding='utf-8').write(f1)
m1 = mujoco.MjModel.from_xml_path(TMP)
fc_id = mujoco.mj_name2id(m1, mujoco.mjtObj.mjOBJ_SITE, 'fc')
fcx_id = mujoco.mj_name2id(m1, mujoco.mjtObj.mjOBJ_SITE, 'fcx')
print(f'   加载后 fc pos={m1.site_pos[fc_id]}  fcx pos={m1.site_pos[fcx_id]}')
lift_id = mujoco.mj_name2id(m1, mujoco.mjtObj.mjOBJ_ACTUATOR, 'lift')
print(f'   lift->trnid={m1.actuator_trnid[lift_id]} (fc={fc_id}, fcx={fcx_id})')

# ---- 2) 逐身体质心核对 (C1: 左翼8g 右翼4g) ----
c1 = BASE.replace('<inertial pos="0 0.2 0" mass="0.006"', '<inertial pos="0 0.2 0" mass="0.008"')
c1 = c1.replace('<inertial pos="0 -0.2 0" mass="0.006"', '<inertial pos="0 -0.2 0" mass="0.004"')
open(TMP, 'w', encoding='utf-8').write(c1)
m = mujoco.MjModel.from_xml_path(TMP); d = mujoco.MjData(m)
mujoco.mj_forward(m, d)
print('\n2) C1 逐身体(质量, 世界质心):')
tot = 0; com = np.zeros(3)
for i in range(1, m.nbody):
    mi = m.body_mass[i]
    if mi <= 0: continue
    bi = mujoco.mj_id2name(m, mujoco.mjtObj.mjOBJ_BODY, i)
    print(f'   {bi:8s} m={mi*1000:7.2f}g  com={np.round(d.xpos[i] + d.xmat[i].reshape(3,3) @ m.body_ipos[i], 4)}')
    tot += mi; com += mi * (d.xpos[i] + d.xmat[i].reshape(3,3) @ m.body_ipos[i])
print(f'   合计 {tot*1000:.3f}g  质心={np.round(com/tot, 5)}  (subtree_com={np.round(d.subtree_com[0],5)})')

# ---- 3) 坠毁时间线 ----
def timeline(xml_text, label, secs=60.0):
    open(TMP, 'w', encoding='utf-8').write(xml_text)
    m = mujoco.MjModel.from_xml_path(TMP); d = mujoco.MjData(m)
    T = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, 'torso')
    dt = m.opt.timestep
    print(f'\n3) {label}  (每5s: roll/pitch/z/xy):')
    for i in range(int(secs/dt)):
        mujoco.mj_step(m, d)
        if i % int(5.0/dt) == 0:
            R = d.xmat[T].reshape(3,3)
            roll = np.degrees(np.arctan2(R[2,1], R[2,2])); pitch = np.degrees(np.arcsin(-R[2,0]))
            p = d.xpos[T]
            print(f'   t={d.time:4.0f}s roll={roll:+7.1f}° pitch={pitch:+7.1f}° z={p[2]:+7.3f} xy=({p[0]:+.2f},{p[1]:+.2f})')

timeline(BASE, 'C0 干净基准')
timeline(c1,   'C1 重量差4g')
