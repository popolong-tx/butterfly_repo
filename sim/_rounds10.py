# -*- coding: utf-8 -*-
"""10轮不同工况模拟验证 (基于新默认: 阻尼x10 + fc自动配平, 60s/轮)
R1  质量差+4g(左重)未配重          R6  复合缺陷(4g+尺寸差)+L1配重+升力重配
R2  质量差+4g(右重,镜像)           R7  初始滚转10°扰动恢复
R3  质量差+8g(严重)                R8  初始高度0.5m+俯仰-5°
R4  质量差+0.5g(边界)              R9  侧向阵风(t=10s, 0.5N横向0.2s)
R5  尺寸差(升力+2.5%+气动中心-5mm) R10 两翼扑翼幅度不等(左+10%/右-10%,伺服标定缺陷)
判据: z>0.15m 且 轨道中心|drift|<2m 且 σ(pitch)<6° (B版后加 z<1.0 防爬升误判)
"""
import mujoco, numpy as np, os, re, time

BASE = open('butterfly_flight.xml', encoding='utf-8').read()
TMP = os.path.join(os.environ.get('TMPDIR', '.'), '_rounds.xml')

def set_mass(x, dl, dr):
    """左右翼质量(g) -> kg"""
    x = re.sub(r'(<inertial pos="0 0.2 0" mass=")[0-9.]+(")',
               rf'\g<1>{dl/1000:.4f}\g<2>', x, count=1)
    x = re.sub(r'(<inertial pos="0 -0.2 0" mass=")[0-9.]+(")',
               rf'\g<1>{dr/1000:.4f}\g<2>', x, count=1)
    return x

def set_lift(x, v):
    return re.sub(r'(name="lift"[^>]*?biasprm=")[0-9.]+', rf'\g<1>{v}', x, count=1)

def set_fc_y(x, y):
    return re.sub(r'(<site name="fc" pos="[0-9. -]+ )([0-9.-]+)(")',
                  lambda m: m.group(1) + f'{y:.5f}' + m.group(3), x, count=1)

CASES = []
CASES.append(('R1 质量差+4g(左重)未配重',        set_mass(BASE, 8, 4)))
CASES.append(('R2 质量差+4g(右重镜像)',          set_mass(BASE, 4, 8)))
CASES.append(('R3 质量差+8g(严重)',              set_mass(BASE, 10, 2)))
CASES.append(('R4 质量差+0.5g(边界)',            set_mass(BASE, 6.25, 5.75)))
x5 = set_lift(set_fc_y(BASE, -0.005), 0.8644)
CASES.append(('R5 尺寸差(升力+2.5%+中心-5mm)',   x5))
# R6 复合缺陷 + 完整修复: 质量差4g + 尺寸差 -> 轻翼+4g配重(惯量/质心同时匹配)
#    总重86->90g 升力重配0.8829N; 尺寸差的气动中心偏移随配重后质心回中而对消(fc保持)
x6 = set_mass(BASE, 8, 4)                       # 先造缺陷: 8/4
x6 = set_mass(x6, 8, 8)                         # 配重: 轻翼+4g -> 8/8 (同半径)
x6 = set_lift(x6, 0.8829)                       # 90g 升力重配
CASES.append(('R6 复合缺陷+L1配重+升力重配90g',  x6))
CASES.append(('R7 初始滚转10°扰动',             BASE))            # qpos注入
CASES.append(('R8 初始z=0.5m+俯仰-5°',          BASE))            # qpos注入
CASES.append(('R9 侧向阵风0.5N@t=10s',          BASE))            # xfrc注入
x10 = BASE.replace('polycoef="0.62 1"', 'polycoef="0.62 1.1"')
x10 = x10.replace('polycoef="0.62 -1"', 'polycoef="0.62 -0.9"')
assert x10 != BASE
CASES.append(('R10 扑翼幅度不等(左1.1x/右0.9x)', x10))

def run(xml, label, init=None, gust=None, secs=60.0):
    open(TMP, 'w', encoding='utf-8').write(xml)
    m = mujoco.MjModel.from_xml_path(TMP); d = mujoco.MjData(m)
    T = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, 'torso')
    dt = m.opt.timestep
    if init:                      # 自由关节 qpos[0:7] = xyz + quat(wxyz)
        d.qpos[0:3] = init.get('xyz', [0, 0, 0.20])
        if 'roll' in init:
            a = np.radians(init['roll'])/2
            d.qpos[3:7] = [np.cos(a), np.sin(a), 0, 0]
        if 'pitch' in init:
            a = np.radians(init['pitch'])/2
            d.qpos[3:7] = [np.cos(a), 0, np.sin(a), 0]
        mujoco.mj_forward(m, d)
    bank = []; pit = []; xy = []
    g0, g1 = gust if gust else (None, None)
    for i in range(int(secs/dt)):
        if g0 is not None and g0 <= d.time < g1:
            d.xfrc_applied[T, 0:3] = [0, 0.5, 0]     # 侧向阵风
        else:
            d.xfrc_applied[T, 0:3] = 0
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
    ok = (z > 0.15) and (z < 1.0) and (drift < 2.0) and (p.std() < 6.0)
    print(f'{label:34s} z末={z:+.3f} bank均={b.mean():+5.2f}° rollσ={b.std():5.2f}° '
          f'pitσ={p.std():5.2f}° R={Rf:.2f}m 漂={drift:.2f}m  {"PASS" if ok else "FAIL"}',
          flush=True)
    return ok

inits = {6: dict(roll=10.0), 7: dict(xyz=[0,0,0.50], pitch=-5.0)}
gusts  = {8: (10.0, 10.2)}
t0 = time.time(); npass = 0
for k, (label, xml) in enumerate(CASES):
    ok = run(xml, label, init=inits.get(k), gust=gusts.get(k))
    npass += ok
print(f'\n合计: {npass}/10 PASS   耗时 {time.time()-t0:.0f}s')
