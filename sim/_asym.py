# -*- coding: utf-8 -*-
"""翅膀尺寸/重量不对称 -> 现有方案鲁棒性实验
背景: 飞行方案 = 升力常数@fc(质心) + 阻尼保姿态 + 无回正刚度(开环)
不对称的两种物理效应:
  A) 重量差 -> 质心横移 -> 升力不过质心 -> 恒定滚转力矩 (+ 翼质量差导致4Hz惯性反作用不对称)
  B) 尺寸差 -> 升力增大(爬升) + 气动中心横移 -> 恒定滚转力矩
候选修复:
  F1 升力点下移(质心下方 d) -> k = F_lift·d 的被动滚转/俯仰回正刚度, 居中时无力矩副作用
  F2 升力点横移对准实际质心 -> 消除恒定力矩 (等效实物压载配平)
  F3 滚转阻尼x3 -> 只减慢不封顶
  F4 升力重配平 -> 消除尺寸差带来的爬升
"""
import mujoco, numpy as np, os

BASE = open('butterfly_flight.xml', encoding='utf-8').read()
TMP = os.path.join(os.environ.get('TMPDIR', '.'), '_asym_tmp.xml')

def sub(x, old, new, cnt=1):
    n = x.count(old)
    assert n == cnt, f'anchor {old!r} found {n}x (want {cnt})'
    return x.replace(old, new)

# 锚点
A_WL   = '<inertial pos="0 0.2 0" mass="0.006"'
A_WR   = '<inertial pos="0 -0.2 0" mass="0.006"'
A_FC   = '<site name="fc" pos="0 0 0.0008" size="0.001"/>'
A_FN   = '<site name="fn"'
A_LIFT = 'biasprm="0.8434 0 -0.15"'
A_FWD  = 'name="fwd"   site="fc"'
A_LAT  = 'name="lat"   site="fc"'
A_ROL  = 'biasprm="0 0 -5.0"'

def op_mass(x):      # A) 重量差4g: 左翼+2g 右翼-2g (总重仍86g, 质心右移~5mm)
    x = sub(x, A_WL, '<inertial pos="0 0.2 0" mass="0.008"')
    x = sub(x, A_WR, '<inertial pos="0 -0.2 0" mass="0.004"')
    return x

def op_size(x):      # B) 尺寸差: 升力+0.021N(5%面积) + 气动中心横移5mm
    x = sub(x, A_LIFT, 'biasprm="0.8644 0 -0.15"')
    x = sub(x, A_FC, '<site name="fc" pos="0 -0.005 0.0008" size="0.001"/>')
    return x

def op_f1(x, dz=-0.05):   # F1 升力点下移 -> 回正刚度 k=F*dz; fwd/lat 移到原高度避免推力偏心力矩
    x = sub(x, A_FN, '<site name="fcx" pos="0 0 0.0008" size="0.001"/>\n      <site name="fn"')
    x = sub(x, A_FC, f'<site name="fc" pos="0 0 {dz}" size="0.001"/>')
    x = sub(x, A_FWD, 'name="fwd"   site="fcx"')
    x = sub(x, A_LAT, 'name="lat"   site="fcx"')
    return x

def op_f3(x):         # F3 滚转阻尼 x3
    return sub(x, A_ROL, 'biasprm="0 0 -15.0"', cnt=2)

def op_f4(x):         # F4 升力重配平(去掉尺寸差的爬升分量)
    return sub(x, 'biasprm="0.8644 0 -0.15"', 'biasprm="0.8434 0 -0.15"')

def com_body(xml_text):
    """质心(躯干坐标系): 写临时文件加载"""
    open(TMP, 'w', encoding='utf-8').write(xml_text)
    m = mujoco.MjModel.from_xml_path(TMP); d = mujoco.MjData(m)
    mujoco.mj_forward(m, d)
    c = d.subtree_com[0].copy()
    return c - np.array([0, 0, 0.20])   # 躯干原点在 (0,0,0.20)

def op_f2(x, com):    # F2 升力点对准实际质心 (等效压载配平)
    return sub(x, A_FC, f'<site name="fc" pos="{com[0]:.5f} {com[1]:.5f} {com[2]:.5f}" size="0.001"/>')

def run(xml_text, secs=60.0, label=''):
    open(TMP, 'w', encoding='utf-8').write(xml_text)
    m = mujoco.MjModel.from_xml_path(TMP)
    d = mujoco.MjData(m)
    T = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, 'torso')
    dt = m.opt.timestep
    n = int(secs/dt)
    roll = np.empty(n//25); pitch = np.empty(n//25); zs = np.empty(n//25)
    xy = np.zeros((n//100, 2)); k25 = k100 = 0
    for i in range(n):
        mujoco.mj_step(m, d)
        if i % 25 == 0:
            R = d.xmat[T].reshape(3,3)
            roll[k25] = np.degrees(np.arctan2(R[2,1], R[2,2]))
            pitch[k25] = np.degrees(np.arcsin(-R[2,0]))
            zs[k25] = d.xpos[T][2]; k25 += 1
        if i % 100 == 0:
            xy[k100] = d.xpos[T][:2]; k100 += 1
    tail = slice(int(len(roll)*0.5), None)          # 后30s
    esc = np.hypot(*xy[-1])
    p = xy[len(xy)//2:]
    A = np.c_[2*p[:,0], 2*p[:,1], np.ones(len(p))]; b = (p**2).sum(1)
    sol, *_ = np.linalg.lstsq(A, b, rcond=None)
    R_fit = np.sqrt(max(sol[2]+sol[0]**2+sol[1]**2, 0))
    resid = np.abs(np.hypot(p[:,0]-sol[0], p[:,1]-sol[1]) - R_fit).mean()
    print(f'{label:26s} bank={roll[tail].mean():+6.2f}° rollσ={roll[tail].std():5.2f}° '
          f'pitσ={pitch[tail].std():5.2f}° z={zs[tail].mean():.3f} '
          f'esc={esc:5.2f}m R={R_fit:.2f}m 圆散={resid:.3f}')
    return dict(bank=roll[tail].mean(), rollstd=roll[tail].std(), z=zs[tail].mean(), esc=esc, R=R_fit)

# ---- 预计算: C1模型的实际质心 (供F2) ----
c1 = op_mass(BASE)
com_c1 = com_body(c1)
print(f'C1(重量不对称)质心 = {np.round(com_c1,5)}  (干净模型应为 ~[0.003, 0, 0.0008])')
com_clean = com_body(BASE)
print(f'C0(干净)质心     = {np.round(com_clean,5)}')
print()
print('案例(各60s):')
run(BASE,                              label='C0 干净基准')
run(c1,                                label='C1 重量差4g')
run(op_size(BASE),                     label='C2 尺寸差(+升力/中心移)')
run(op_f1(c1),                         label='C3 C1+F1升力点下移5cm')
run(op_f2(c1, com_c1),                 label='C4 C1+F2质心配平')
run(op_f3(c1),                         label='C5 C1+F3阻尼x3')
run(op_f1(BASE),                       label='C6 干净+F1(是否伤基准)')
run(op_f1(op_size(BASE)),              label='C7 C2+F1')
run(op_f4(op_f1(op_size(BASE))),       label='C8 C2+F1+F4升力重配')
run(op_f2(op_f1(c1), com_c1),          label='C9 C1+F1+F2(组合)')
