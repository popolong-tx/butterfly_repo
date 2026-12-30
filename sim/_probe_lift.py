# -*- coding: utf-8 -*-
"""核实 R5/R6 构造 + 升力过量探针(升力改值是否真产生爬升)"""
import os, re, mujoco

os.chdir(r'D:\hermes_workspace\mujoco_flap')
BASE = open('butterfly_flight.xml', encoding='utf-8').read()

def set_lift(x, v):
    return re.sub(r'(name="lift"[^>]*?biasprm=")[0-9.]+', rf'\g<1>{v}', x, count=1)

def set_fc_y(x, y):
    return re.sub(r'(<site name="fc" pos="[0-9. -]+ )([0-9.-]+)(")',
                  lambda m: m.group(1) + f'{y:.5f}' + m.group(3), x, count=1)

def set_mass(x, dl, dr):
    x = re.sub(r'(<inertial pos="0 0.2 0" mass=")[0-9.]+(")', rf'\g<1>{dl/1000:.4f}\g<2>', x, count=1)
    x = re.sub(r'(<inertial pos="0 -0.2 0" mass=")[0-9.]+(")', rf'\g<1>{dr/1000:.4f}\g<2>', x, count=1)
    return x

# 1) 构造断言
x5 = set_lift(set_fc_y(BASE, -0.005), 0.8644)
print('R5 lift=0.8644:', 'biasprm="0.8644' in x5, '| fc y=-0.005:', '-0.00500' in x5)
x6 = set_mass(set_mass(BASE, 8, 4), 8, 8)
x6 = set_lift(x6, 0.8829)
print('R6 wings=8g/8g:', x6.count('mass="0.0080"') == 2, '| lift=0.8829:', 'biasprm="0.8829' in x6)

def probe(xml, label, secs=30.0):
    open('_probe.xml', 'w', encoding='utf-8').write(xml)
    m = mujoco.MjModel.from_xml_path('_probe.xml'); d = mujoco.MjData(m)
    T = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, 'torso')
    dt = m.opt.timestep; zs = []
    for i in range(int(secs/dt)):
        mujoco.mj_step(m, d)
        if i % 100 == 0: zs.append((d.time, d.xpos[T][2]))
    print(label + ': ' + ' '.join(f't={t:.0f}s z={z:+.3f}' for t, z in zs[::6]))

# 2) 升力过量/欠量探针 —— 检验 biasprm[0] 改值是否真的产生爬升/下沉
probe(set_lift(BASE, 0.8644), '探针A 升力+0.021N(0.8644)')
probe(set_lift(BASE, 0.8200), '探针B 升力-0.023N(0.8200)')
probe(BASE,                          '探针C 基准(0.8434)')
print('DONE')
