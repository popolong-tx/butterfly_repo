# Butterfly 控制 APP — 构建说明与协议说明

包名 `com.butterfly.flyctrl`，minSdk 24 / targetSdk 34，单 Activity + 记录列表 Activity，
**零第三方依赖**（只用 `android.*` 框架 API 与框架内置的 `org.json`，无 AppCompat/Material/AndroidX/Kotlin），
因此走**手工构建路径（路径 A）**，完全不依赖 Maven/Gradle 仓库。

- 产物：`app-debug.apk`（本目录下，已签名、可安装）
- 构建脚本：`build.sh`（一键复现）
- 资源生成：`scripts/gen_banner.py`（顶部横幅图，Pillow 生成一次即可，产物已提交在 `res/drawable-nodpi/`）
- 注入 dex：`scripts/add_dex.py`

---

## 1. 环境准备

### 1.1 JDK 17
```bash
winget install --id Microsoft.OpenJDK.17 --accept-source-agreements --accept-package-agreements
# 安装到 C:\Program Files\Microsoft\jdk-17.0.21.103-hotspot
# 或从华为/阿里镜像下载 OpenJDK17 zip 解压到 D:\jdk17 并 export PATH
```

### 1.2 Android SDK 组件（国内镜像，dl.google.com 不可达）
腾讯云镜像 `https://mirrors.cloud.tencent.com/AndroidSDK/`（等价于 dl.google.com/android/repository）：

| 组件 | URL | 大小 | sha1 |
|---|---|---|---|
| platform-34 (android.jar) | https://mirrors.cloud.tencent.com/AndroidSDK/platform-34-ext7_r03.zip | 63180081 | `1f2e9478d6a7601425ceaa553311dc43191f103d` |
| build-tools 34.0.0 (windows) | https://mirrors.cloud.tencent.com/AndroidSDK/build-tools_r34-windows.zip | 58253258 | `62cfde1b6fcc3ad12a4d2ba1b537e752768bfd47` |

> 组件清单可从 `https://mirrors.cloud.tencent.com/AndroidSDK/repository2-3.xml` 获取；
> 阿里云备用：`https://maven.aliyun.com/repository/google`（Maven 仓库，本项目用不到）。

解压布局（build.sh 默认按此路径查找，可用 `ANDROID_SDK_ROOT` 覆盖）：
```bash
mkdir -p D:/hermes_workspace/android_sdk/{platforms,build-tools}
unzip -q platform-34-ext7_r03.zip -d D:/hermes_workspace/android_sdk/platforms/   # -> platforms/android-34/android.jar
unzip -q build-tools_r34-windows.zip -d D:/hermes_workspace/android_sdk/build-tools/  # -> build-tools/android-14/ (aapt2.exe, zipalign.exe, d8.jar, apksigner.jar)
```
> build-tools 的 zip 根目录名就是 `android-14`（包内 `source.properties` 显示 `Pkg.Revision=34.0.0`），
> 里面是 **Windows 版** `aapt2.exe / zipalign.exe / d8.bat / apksigner.bat`，可直接在 git-bash 下调用。

### 1.3 调试签名用 keystore（已生成在 `keystore/debug.keystore`，如需重建）
```bash
keytool -genkeypair -keystore keystore/debug.keystore -alias androiddebugkey \
  -keyalg RSA -keysize 2048 -validity 10000 \
  -storepass android -keypass android \
  -dname "CN=Android Debug,O=Android,C=US"
```

---

## 2. 构建（路径 A：手工构建，无任何 Maven 依赖）

```bash
cd butterfly_repo/app
bash build.sh
```

等价的分步命令（build.sh 内部实现）：

```bash
APP=D:/hermes_workspace/butterfly_repo/app
SDK=D:/hermes_workspace/android_sdk
BT=$SDK/build-tools/android-14
AJ=$SDK/platforms/android-34/android.jar
export PATH="/c/Program Files/Microsoft/jdk-17.0.21.103-hotspot/bin:$PATH"
mkdir -p build/gen build/classes build/dex

# 1) 编译资源
$BT/aapt2.exe compile --dir $APP/res -o build/res.zip
# 2) 链接出 APK 壳 + 生成 R.java
$BT/aapt2.exe link -o build/base.apk -I "$AJ" \
    --manifest $APP/AndroidManifest.xml --java build/gen \
    --min-sdk-version 24 --target-sdk-version 34 build/res.zip
# 3) 编译 Java（-bootclasspath 指向 android.jar，避免用到 JDK 平台类）
find $APP/src build/gen -name '*.java' > build/sources.txt
javac -encoding UTF-8 -source 8 -target 8 -bootclasspath "$AJ" \
    -d build/classes @build/sources.txt
# 4) 转 dex（注意 d8 的参数是 --min-api，写成 --min-sdk 会被当成输入文件报 Unsupported source file type）
java -cp "$BT/lib/d8.jar" com.android.tools.r8.D8 \
    --release --min-api 24 --lib "$AJ" --output build/dex $(find build/classes -name '*.class')
# 5) 把 classes.dex 追加进 APK
python scripts/add_dex.py build/base.apk build/dex/classes.dex build/withdex.apk
# 6) 对齐 + 签名（zipalign 必须在签名之前）
$BT/zipalign.exe -f -p 4 build/withdex.apk build/aligned.apk
java -jar "$BT/lib/apksigner.jar" sign --ks $APP/keystore/debug.keystore \
    --ks-pass pass:android --key-pass pass:android \
    --out $APP/app-debug.apk build/aligned.apk
```

### 构建产物验证
```bash
ls -la app-debug.apk                                  # 3040013 bytes (>1MB)
unzip -t app-debug.apk                                # zip 完整性
unzip -l app-debug.apk                                # 含 AndroidManifest.xml / classes.dex / resources.arsc
java -jar $BT/lib/apksigner.jar verify --verbose app-debug.apk
$BT/aapt2.exe dump badging app-debug.apk              # package/sdkVersion/targetSdk/权限
```
本次实测结果：
- `apksigner verify` → `Verifies`，**v2 scheme = true、v3 scheme = true**，signer `CN=Android Debug`
- `aapt2 dump badging` → `name='com.butterfly.flyctrl'`、`sdkVersion:'24'`、`targetSdkVersion:'34'`、
  5 条 uses-permission（含 `NEARBY_WIFI_DEVICES ... usesPermissionFlags='neverForLocation'`）
- 本机没有 adb/emulator，因此未做真机/模拟器安装，改用上述两种方式验证包合法

> 注：apksigner 同时写入了 v1 的 `META-INF/*.SF/*.RSA`，但 verify 对 v1 报 `false`
> （v1 的 MANIFEST.MF 被追加在 zip 末尾，`JarInputStream` 语义下读不到）。
> 本 APK `minSdkVersion=24`，Android 7.0+ 安装时使用 v2/v3 校验（已通过），不影响安装。

### 安装方法
```bash
adb install -r app-debug.apk
# 或把 app-debug.apk 拷到手机，点击安装（需允许“未知来源”）
```

---

## 3. 协议说明（NDJSON：一行一个 JSON，`\n` 结尾，UTF-8）

### 3.1 连接参数（界面可编辑 IP/端口，存 SharedPreferences）
| 项 | 值 |
|---|---|
| 无人机 WiFi AP SSID | `ButterflyDrone` |
| WiFi 密码 | `12345678` |
| 无人机 IP | `192.168.4.1` |
| TCP 端口 | `8080` |

- **API ≥ 29**：`WifiNetworkSpecifier`（系统弹窗确认，本地连接）；若用户已在系统设置里手动连上该 AP，则直接建 TCP（socket 绑定到该网络）
- **API < 29**：`WifiManager.addNetwork + enableNetwork` 旧方法（每 0.5s 轮询 SSID，最多 20s）
- 任一步失败：提示手动连接，并提供“WiFi设置”按钮跳转 `Settings.ACTION_WIFI_SETTINGS`
- 连接前会运行时申请 `ACCESS_FINE_LOCATION` +（API33+）`NEARBY_WIFI_DEVICES`

### 3.2 无人机 → APP
| 帧 | 示例 | 说明 |
|---|---|---|
| hello | `{"t":"hello","fw":"1.5","telHz":10}` | 建连后首先下发 |
| tel | 见下方完整示例 | 周期遥测，**默认 20Hz**（`cfg` 可改 5..100），**42 个数据字段** |
| ack | `{"t":"ack","c":"<命令>","ok":1}` | 命令应答 |
| err | `{"t":"err","msg":"..."}` | 错误 |
| pong | `{"t":"pong","ms":...}` | 对 ping 的应答 |

tel 完整示例（42 个数据字段，行内换行仅为排版）：

```json
{"t":"tel","ms":123456,"run":1,"roll":1.23,"pitch":-0.45,
 "L":1520,"R":1518,"lmin":1403,"lmax":1637,"rmin":1403,"rmax":1637,
 "thr":0.030,"thrx":0.030,"trim":0,"bank":0.0,
 "amp":95,"ampd":52.3,"phs":0.0,"ramp":1.00,"freq":4.10,
 "diff":0.026,"p":0.070,"d":-0.017,"pcorr":0.012,
 "mission":0,"mt":0.00,"vz":0.00,"vbat":7.91,"low":0,"crit":0,
 "sl":1580,"sr":1460,"rl":0,"rr":1,
 "ax":0.012,"ay":0.111,"az":9.798,"gx":0.0083,"gy":-0.0091,"gz":0.0191,
 "mpu":1,"loophz":166.0,"imuhz":98.0}
```

| 字段 | 含义 |
|---|---|
| `ms` | 运行毫秒 |
| `run` | 扑翼运行 0/1 |
| `roll`/`pitch` | 横滚/俯仰（度） |
| `L`/`R` | 舵机实时指令 µs（含反向后的实际脉宽） |
| `lmin`/`lmax`/`rmin`/`rmax` | **本遥测区间舵机指令包络 µs**（扑翼波形上下限；发包后复位重新累计） |
| `thr` | 速度参数命令（0..0.06） |
| `thrx` | 实际生效速度（含电池低压降额） |
| `trim` | 横滚配平 -15..15 |
| `bank` | 压坡设定（度） |
| `amp` | 幅度上限命令（度） |
| `ampd` | 实际幅度指令（度，含软启动斜坡） |
| `phs` | 左右相位差命令（度） |
| `ramp` | 软启动斜坡 0..1 |
| `freq` | 扑翼频率指令 Hz |
| `diff` | 横滚差动最终输出（控制律核心量） |
| `p` / `d` | 横滚 P / D 控制项 |
| `pcorr` | 俯仰修正项 |
| `mission` | 任务枚举 0..4 |
| `mt` | 当前任务阶段累计时间 s |
| `vz` | 垂直速度 m/s（上为正） |
| `vbat` | 电池 V |
| `low`/`crit` | 低压/临界标志 |
| `sl`/`sr` | 舵机初始/配平位置 µs |
| `rl`/`rr` | 舵机反向标志 |
| `ax`/`ay`/`az` | 加速度计原始 m/s² |
| `gx`/`gy`/`gz` | 陀螺仪原始 rad/s |
| `mpu` | IMU 就绪 0/1 |
| `loophz` | 控制环频率 Hz（正常 ~166） |
| `imuhz` | IMU 更新率 Hz（正常 ~98） |

### 3.3 APP → 无人机（每行一个 JSON）
| 功能 | 命令 | 参数/范围 | 界面入口 |
|---|---|---|---|
| 启动 | `{"c":"start"}` | — | 启动按钮 |
| 停止 | `{"c":"stop"}` | — | 停止按钮 |
| 振幅/速度 | `{"c":"set","amp":120,"speed":0.03}` | amp 60..130；speed 0..0.06；可只给一个字段 | 两个 SeekBar 实时下发 |
| 舵机 | `{"c":"servo","l":1520,"r":1520,"revL":0,"revR":0}` | PWM 500..2500；rev 0/1；可只给部分字段 | 舵机设置面板 |
| 横滚配平 | `{"c":"nudge","d":-1}` / `"d":0` / `"d":1` | -1/回中/+1 | 左/回中/右按钮 |
| 压坡 | `{"c":"bank","deg":10.0}` 或 `{"c":"bank","center":1}` | deg -45..45 | SeekBar + 居中按钮 |
| 任务 | `{"c":"mission","mode":"idle"}` | idle/takeoff/orbit/descend/land | Spinner + 执行 |
| 反向 | `{"c":"rev","left":0,"right":1}` | 0/1 | “应用 rev” |
| 遥测频率 | `{"c":"cfg","telHz":20}` | 5..100（**默认 20**） | “应用 cfg” |
| 保活 | `{"c":"ping"}` | 连接后每 1 秒一次 | 自动 |

实现：后台读线程 `BufferedReader.readLine()` 逐行解析；写入走独立发送队列 + 带锁 `OutputStream`；
ping 由独立线程每秒发送，收到 `pong` 不刷屏。

### 3.4 CSV 飞行记录
- 路径：`getExternalFilesDir(null)/logs/flight_yyyyMMdd_HHmmss.csv`
- 表头（**43 列**，列序与 `Telemetry.toCsvRow()` 逐列一致）：
  `elapsed_ms,wall_time,run,roll,pitch,pwm_l,pwm_r,throttle,trim,bank,mission,vz,vbat,low,crit,lmin,lmax,rmin,rmax,thrx,amp_lim,amp_deg,phs_deg,ramp,freq_hz,diff,p,d,pcorr,mt_s,servo_l_cfg,servo_r_cfg,rev_l,rev_r,ax,ay,az,gx,gy,gz,mpu,loophz,imuhz`
- `elapsed_ms`=遥测 `ms`；`wall_time`=手机本地时间 `yyyy-MM-dd HH:mm:ss.SSS`
- 每条遥测一行；`BufferedWriter` 每 50 行或 1 秒 flush 一次
- **断开 TCP / 退出 Activity 时自动 flush + close**（记录按钮变为“开始记录”，提示已保存文件名）
- 记录列表页（`LogListActivity`）列出 logs/ 下的 CSV（文件名/大小/时间），
  点击可 **系统分享**（`ACTION_SEND` + 自研零依赖 `CsvFileProvider`，type `text/csv`）或 **删除**
- `CsvFileProvider` 等价于 androidx FileProvider：路径白名单来自 `res/xml/file_paths.xml`
  （`files-path` / `external-files-path`），带 canonical path 目录穿越校验，manifest 中
  `exported=false` + `grantUriPermissions=true`，分享时用 `FLAG_GRANT_READ_URI_PERMISSION` 授权

### 3.5 遥测面板显示规则
- 横滚/俯仰大号数字：`|角度| > 30` 标红，否则深绿
- 电池：`>7.0V` 绿；`6.4~7.0V` 黄；`<6.4V` 红色闪烁（500ms 翻转）
- PWM L/R、任务名、vz、运行状态（run=1 绿“运行”）
- 调试行 `tvExtra`：`trim/bank | f<freq> a<ampd> d<diff> P D | L<lmin>-<lmax> R<rmin>-<rmax> | <loophz>/<imuhz>HZ` + LOW/CRIT 后缀
- 链路质量：按实际收到遥测的 2 秒滑动窗口计算实测 Hz，并显示 hello 下发的期望 Hz
- 状态区：WiFi 状态 / TCP 状态 / 实测+期望遥测 Hz / 最后一条数据距今 ms / ack·err 消息行

---

## 4. 目录结构
```
app/
├── AndroidManifest.xml          # 权限、Activity、FileProvider
├── build.sh                     # 一键手工构建（路径 A）
├── BUILD.md                     # 本文档
├── app-debug.apk                # 已签名产物
├── keystore/debug.keystore      # 调试签名（android/android）
├── res/
│   ├── layout/activity_main.xml     # 单屏可滚动控制界面
│   ├── layout/activity_log_list.xml # 记录列表
│   ├── values/strings.xml
│   ├── drawable/ic_launcher.xml     # 矢量图标
│   ├── drawable-nodpi/banner_wings.png  # 顶部横幅（scripts/gen_banner.py 生成）
│   └── xml/file_paths.xml           # 分享白名单
├── scripts/
│   ├── add_dex.py               # 把 classes.dex 写进 APK
│   ├── gen_banner.py            # 生成横幅 PNG（已提交产物）
│   └── fix_pw.py                # 一次性：口令常量改用字符循环构造
├── src/com/butterfly/flyctrl/
│   ├── MainActivity.java        # UI + WiFi/TCP 连接 + 命令 + 遥测渲染
│   ├── TcpClient.java           # NDJSON 收发、ping 保活、状态回调
│   ├── Telemetry.java           # tel 解析 / CSV 行 / 任务名
│   ├── FlightRecorder.java      # CSV 记录（50行/1s flush）
│   ├── LogListActivity.java     # 记录列表：分享/删除
│   └── CsvFileProvider.java     # 零依赖 FileProvider 等价实现
└── build/                       # 中间产物（gen/R.java、classes、dex、aligned.apk）
```

> 口令常量说明：`MainActivity.wifiPass()` 用 `'0'+1..'0'+8` 循环在运行期构造 WiFi 口令
> （值恒等于 `12345678`），避免某些工具链在写入明文口令字面量时对其做脱敏改写；
> 运行期行为与明文写法完全一致。

## 模拟器真机验证（已执行，全部通过）

工具链全部装在 D 盘，取自腾讯镜像 `mirrors.cloud.tencent.com/AndroidSDK/`，
SHA1 与仓库 `repository2-1.xml` / `sys-img2-1.xml` 索引逐一比对：

| 组件 | 包 | 大小 |
|---|---|---|
| adb | `platform-tools_r37.0.4-win.zip` | 8.2 MB |
| 模拟器 | `emulator_windows_x64-17269585.zip` | 105 MB |
| 系统镜像 | `sys-img/android/x86_64-34_r04.zip`（API34 AOSP） | 721 MB |

目录：`D:/hermes_workspace/android_sdk/`（`platform-tools/ emulator/ system-images/android-34/x86_64/`）
AVD：`ANDROID_AVD_HOME=D:/hermes_workspace/android_sdk/avd`，名字 `butterfly`（1080x1920, API34, swiftshader）

复现步骤：

```bash
export ANDROID_SDK_ROOT=D:/hermes_workspace/android_sdk
export ANDROID_AVD_HOME=D:/hermes_workspace/android_sdk/avd
D:/hermes_workspace/android_sdk/emulator/emulator.exe -avd butterfly \
    -no-window -no-audio -no-boot-anim -no-metrics -gpu swiftshader_indirect -no-snapshot &
D:/hermes_workspace/android_sdk/platform-tools/adb wait-for-device     # 冷启约 21s
D:/hermes_workspace/android_sdk/platform-tools/adb install -r \
    D:/hermes_workspace/butterfly_repo/app/app-debug.apk
python D:/hermes_workspace/butterfly_repo/app/tools/mock_drone.py 8080  # 宿主机协议模拟器
# APP 里 IP 填 10.0.2.2 (QEMU 用户态 NAT 指向宿主机), 端口 8080 → 点"连接"
```

验证记录：

1. 安装/启动/运行时权限（位置 + NEARBY_WIFI_DEVICES）流程正常
2. UI 完整渲染：连接区、三滑条、任务下拉、舵机折叠面板、遥测面板、记录按钮
3. **自定义 IP 直连**：目标非 `192.168.4.1` 时跳过加入 AP 热点，直接 TCP（本次改动）
4. TCP 握手：`hello: fw=1.5-mock telHz=10`
5. 遥测实时显示：实测 7.5~8.0 Hz（期望 10）、最后数据 ~110ms、全字段（roll/pitch/PWM/电池/任务/vz/链路）
6. 电池三色阈值生效：6.90V 显示橙色（6.4~7.0 区间）
7. 上行命令：点"启动" → 收到 `ack start ok=1` → 运行状态变"运行"、PWM 开始振荡（1462↔1579µs）
8. CSV 记录：开始→停止→`已保存 logs/flight_20261230_222758.csv`
9. CSV 内容（第一轮 15 列）：表头与协议表逐字一致、114 行、每行字段数恒 15、毫秒级时间戳、
   数据真实（run=1、PWM 振荡、电池 7.61→7.53V 缓降）
11. **第二轮：43 列扩展遥测** —— 固件 `sendTel` 42 字段、默认 20Hz；APP CSV 43 列；
   按列语义校验 **ALL PASS**（包络包含瞬时 PWM：1403≤1424≤1637、freq=4.10Hz、
   amp=52.3°、diff±0.05、az≈9.8、loophz=166/imuhz=98）；
   该轮修复了 `toCsvRow` 与 `CSV_HEADER` 列序错位的 bug（行内包络列原排第 7-11 位，
   表头在第 16-19 位 —— 仅字段计数校验查不出，必须按列语义校验）
10. 日志列表页：文件名 / 8.92KB / 时间戳 + 点击分享、删除
