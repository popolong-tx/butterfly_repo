# -*- coding: utf-8 -*-
"""执行器内部量测量: actuator_force/length/velocity 均值 -> 确定 affine 公式真实形式"""
import os, re, mujoco, numpy as np

os.chdir(r'D:\hermes_workspace\mujoco_flap')
BASE = open('butterfly_flight.xml', encoding='utf-8').read()

def set_lift(x, v):
    return re.sub(r'(name="lift"[^>]*?biasprm=")[0-9.]+', rf'\g<1>{v}', x, count=1)

def run(xml, label, secs=8.0):
    open('_p.xml', 'w', encoding='utf-8').write(xml)
    m = mujoco.MjModel.from_xml_path('_p.xml'); d = mujoco.MjData(m)
    T = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, 'torso')
    dt = m.opt.timestep
    L = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_ACTUATOR, 'lift')
    F, LEN, VEL, AZ, VZ, PITCH = [], [], [], [], [], []
    for i in range(int(secs/dt)):
        mujoco.mj_step(m, d)
        if i % 10 == 0 and d.time > 2:
            F.append(d.actuator_force[L])
            LEN.append(d.actuator_length[L])
            VEL.append(d.actuator_velocity[L])
            AZ.append(d.qfrc_actuator[2])
            VZ.append(d.qvel[2])
            R = d.xmat[T].reshape(3, 3)
            PITCH.append(np.degrees(np.arcsin(-R[2, 0])))
    f, ln, v, az, vz, pi = map(lambda a: np.array(a), (F, LEN, VEL, AZ, VZ, PITCH))
    print(f'{label}')
    print(f'  lift: force均={f.mean():+.5f}(瞬时{f.min():+.3f}~{f.max():+.3f})  '
          f'length均={ln.mean():+.5f}  velocity均={v.mean():+.5f}(瞬时{v.min():+.3f}~{v.max():+.3f})')
    print(f'  qfrc_actuator[2]均={az.mean():+.5f}  qvel[2]均={vz.mean():+.6f}  '
          f'pitch均={pi.mean():+.2f}°  pitchσ={pi.std():.2f}°')
    # 检验公式: force == biasprm0 + biasprm1*len + biasprm2*vel ?
    return d, m

d, m = run(BASE, 'A 基准(指令0.8434)')
bp = np.array(m.actuator_biasprm[0])
print(f'  公式检验: bp0+bp1*len+bp2*vel = {bp[0]+bp[1]*d.actuator_length[0]+bp[2]*d.actuator_velocity[0]:+.5f}'
      f'  vs 实测force={d.actuator_force[0]:+.5f}   biasprm={bp}')
print(f'  actuator_biastype[0]={m.actuator_biastype[0]} (0=none,1=affine,2=muscle,3=distance,4=velocity)')

run(set_lift(BASE, 0.5),  'B 升力0.5N(欠0.34N)')
run(set_lift(BASE, 0.8644), 'C 升力0.8644N(过0.021N)')
print('DONE')
