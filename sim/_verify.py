# -*- coding: utf-8 -*-
"""建议落地验证 (基于新默认: 阻尼x10 + fc自动配平)
V1: 翼质量差4g未配重(物理缺陷) + 新默认 -> 应接近E1(姿态/轨道好,慢沉)
V2: L1配重方案: 轻翼加4g配重(同半径, 同时匹配惯量与质心) + 升力重配平(90g) -> 应≈基准
V0: 干净基准"""
import mujoco, numpy as np, os

BASE = open('butterfly_flight.xml', encoding='utf-8').read()
TMP = os.path.join(os.environ.get('TMPDIR', '.'), '_verify.xml')

def run(xml, label, secs=60.0):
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
    print(f'{label:38s} z末={z:+.3f} bank均={b.mean():+.2f}° rollσ={b.std():.2f}° '
          f'pitσ={p.std():.2f}° R={Rf:.2f}m 中心漂={drift:.2f}m', flush=True)

# V1: 左翼8g 右翼4g (未配重) —— 仅改质量, 新默认已在BASE中
v1 = BASE.replace('<inertial pos="0 0.2 0" mass="0.006"', '<inertial pos="0 0.2 0" mass="0.008"')
v1 = v1.replace('<inertial pos="0 -0.2 0" mass="0.006"', '<inertial pos="0 -0.2 0" mass="0.004"')

# V2: L1配重 —— 轻翼加4g(同半径0.214): 惯量匹配(8=8) + 质心自动回中(±8g对称)
#     总重86->90g -> 升力重配平 0.090*9.81=0.8829N; L3会自动重配fc(脚本内已做,此处手工)
v2 = BASE.replace('<inertial pos="0 0.2 0" mass="0.006"', '<inertial pos="0 0.2 0" mass="0.008"')
v2 = v2.replace('<inertial pos="0 -0.2 0" mass="0.006"', '<inertial pos="0 -0.2 0" mass="0.008"')
v2 = v2.replace('biasprm="0.8434 0 -0.15"', 'biasprm="0.8829 0 -0.15"')
# fc横向重配 (L3逻辑: 该配置质心y=0, fc已x=y=0 -> 无需改)

run(v1, 'V1 质量差4g(未配重)+新默认')
run(v2, 'V2 L1配重(轻翼+4g)+升力重配90g')
run(BASE, 'V0 干净基准(新默认)')
print('DONE')
