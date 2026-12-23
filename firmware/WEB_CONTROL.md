# 开机站立与手机网页复位

固件自 v7 起使用 ESP32 自带 WiFi 库提供本地热点和网页，不需要路由器、手机 App 或第三方 Arduino 库。
当前 v9 开机自动恢复站立，并保留 [八路独立串口调试](../desktop/README.md)。网页复位会结束调试并恢复站姿。
主草图仍为 [bittle_bringup.ino](bittle_bringup/bittle_bringup.ino)。
OLED 继续显示电池电压、MPU6500 状态和三轴数据，不增加页面或充电提示。

## 当前配置状态

**v9 上电／主控重启后自动恢复站立姿态，并持续保持。** 手机无需连接热点，也无需发送控制心跳。
网页“起立”按钮已改为“复位 · 恢复站立姿态”，点击后重新输出同一组 CSV 目标脉宽。
**不需要起始姿态，不经过统一 1500 μs 或其他中间姿态，也不执行 12 秒插值。**
固件启动时先完成电池、IMU、OLED 初始化，随后输出站姿并启动热点；正常约上电 1～2 秒进入站姿输出。
热点或 HTTP 监听失败不阻止站姿保持。查询状态、打开网页和网络重连不会再次触发动作。
自动站立仅在每次固件启动时执行一次；主动停止后不会由主循环自行重启姿态输出。

站立初始态从根目录 [servo_calibration_points.csv](../servo_calibration_points.csv) 验证并生成，按接口顺序为：

| 接口 | GPIO | 关节 | 终点 μs |
|---|---|---|---|
| H1 | 13 | 左后髋 | 2060 |
| H2 | 23 | 右后膝 | 500 |
| H3 | 14 | 右前髋 | 1400 |
| H4 | 25 | 右后髋 | 970 |
| H5 | 18 | 左后膝 | 1550 |
| H6 | 26 | 右前膝 | 840 |
| H7 | 19 | 左前髋 | 1540 |
| H8 | 27 | 左前膝 | 1800 |

这些只是用户调整的姿态指令点，不代表角度标定、机械限位或八舵机承重已验证。
不需要重复此前完成的接口映射与单舵机往返测试。

## 连接与操作

重新编译并由用户手动烧录后：

1. **上电前支撑机身并留出关节活动空间。** ESP32 启动后会直接驱动八个舵机到站姿，不等待手机操作。
2. 手机连接热点 **`Bittle-Control`**，密码 **`Bittle2026`**。
   手机提示“无互联网”时选择保持连接。热点名称与密码可在主草图的 `AP_SSID` / `AP_PASSWORD` 修改。
3. 在手机浏览器地址栏输入 **`http://192.168.4.1`**。使用 HTTP，不是 HTTPS；没有自动弹窗或强制门户。
4. 需要恢复初始站姿时，点击“复位”。已在站立输出时直接重发目标，不先关闭 PWM。
   如果正在串口调试，复位会先结束串口输出，再接管全部八路恢复站姿。
5. 网页显示电压、“目标已发送”、保持状态及目标／当前指令脉宽，没有到位进度或站姿倒计时。
6. 点击“停止”关闭全部舵机 PWM；串口 `stop` 同样有效。停止不切断电源，机身可能失去支撑。

**实际运动速度由 SG90S 自身决定，可能较快移动。** 固件直接提交终点，没有软件限速。
SG90S 不反馈实际角度，页面“目标已发送”表示指令已经输出，不表示已经站稳或已到达终点。
这个动作恢复记录的参考脉宽，不能保证任意倒地姿态都能起立。
首次整机动作应支撑机身、脚不承重，观察连杆干涉、八舵机电源和主控是否复位，再考虑承重。
现有 5.07 V / 4.75 V 记录未验证八舵机同时动作的瞬态供电能力。

## 保持与停止规则

- 开机与网页复位的站姿**持续保持到明确停止**，不使用手机心跳或 120 秒站姿时限。
- 手机断线、锁屏、切到后台或关闭网页不发送停止、不释放站姿，避免仅因页面关闭导致机身失去支撑。
- 点击网页“停止”或发送串口 `stop` 会关闭全部 PWM；停止后，重连和查询不会自动恢复，只有再次复位或主控重启才恢复站姿。
- **主控复位、掉电重启或烧录后的启动都会自动站立**；这与网页重新连接不同。实体断电才能阻止复位后重新输出。
- 输出不叠加：串口调试先 `stop`，网页复位则明确停止旧串口／八路调试并恢复初始站姿。
- 上位机连接时仍发送全部停止，并保留串口各路 30 秒无指令与 120 秒总时限；这些限制不影响独立的持续站姿。
- 站姿输出时拒绝扫描、IMU/OLED 重初始化、电压和陀螺仪校准，需先 `stop`。
- 部分 PWM 初始化／写入失败会关闭全部姿态输出，不循环自动重试；排查后可手动复位再试。
- 电池监测与串口日志保持原有行为，不新增自动低电量停机。网页的指令脉宽不是实测关节角。

## CSV 更新

ESP32 无法在运行时读取电脑上的 `D:\Bittle_robot\servo_calibration_points.csv`。
[generate_stand_pose.py](generate_stand_pose.py) 在电脑上校验 CSV，并生成编译进固件的
[stand_pose.h](bittle_bringup/stand_pose.h)。原 CSV 和已有姿态 JSON 不改写。

生成器只处理目标 CSV，不再读取或要求 `stand_start.json`。
目标必须包含恰好 H1～H8 八条 `hardware` 记录，关节／GPIO 映射正确，脉宽为 500～2500 μs 整数。
允许的软件范围不等于装配后的安全机械范围。目标 CSV 改变后，在项目根目录运行：

```powershell
& 'E:\anaconda\envs\robo_selfrise\python.exe' firmware/generate_stand_pose.py
& 'E:\anaconda\envs\robo_selfrise\python.exe' firmware/generate_stand_pose.py --check
```

`--check` 用于发现 CSV 与编译头文件不一致。Arduino IDE 不会自动运行生成器，改动源数据后需先生成再编译。

## 本地接口与实现

| 请求 | 作用 |
|---|---|
| `GET /` | 返回离线可用的内置网页，无外部字体、脚本或 CDN |
| `GET /api/status` | 查询状态，不改变输出，`persistent=true` 表示站姿持续保持 |
| `POST /api/reset` | 恢复 CSV 站姿并持续保持，可接管串口调试或重发现有站姿 |
| `POST /api/stop` | 停止全部 PWM，作废旧动作和延迟请求 |

控制请求需要 `X-Bittle-Control: 1`，正文为固定字段 `boot`、`revision`、`lease`、`confirm`；
`confirm=1` 由复位按钮发送，不需要额外勾选；站姿复位无需持有续期凭据，`lease=0`。
端点不提供任意 GPIO、任意脉宽或串口命令执行。热点密码控制接入权限，页面不接互联网。
每次启动标识与动作版本用于隔离旧页面与过期请求。停止后，先前延迟到达的复位请求会被拒绝。
旧 `POST /api/stand` / `POST /api/keep` 暂保留为有心跳与总时限的兼容接口，新网页不再调用它们。
网页“复位”不是重启 ESP32，而是重新提交站立姿态。

HTTP 接收每个连接每轮最多 256 字节，响应每次最多 1024 字节，使用非阻塞发送；
请求头上限 1536 字节、正文上限 192 字节、连接期限 1.5 秒，同时处理两个连接。
慢连接不会让主循环等待整条请求。串口／兼容模式继续检查各自时限，开机／复位站姿保持不依赖网络。

## 手机一直加载时的诊断

连接到热点只说明 WiFi 已接入，不代表 HTTP 端口一定监听成功。
手机获得 `192.168.4.2` 等地址通常正常，网关／路由器应为 `192.168.4.1`。
完整输入 `http://192.168.4.1/`，确认未升级为 HTTPS；手机提示无互联网时保持连接，
暂时关闭流量切换、VPN／代理后，再尝试只读地址 `http://192.168.4.1/api/status`。

若仍超时，关闭桌面舵机上位机，在串口监视器以 115200 波特率、换行结尾发送 `status`，
检查固件版本、运行时间与状态，观察手机访问时 OLED 数据是否仍刷新。
查询不会启用舵机，也不续期控制超时；电脑助手不会自行打开串口或烧录。

当前诊断版本增加了 `web-status` 命令，`status` 也包含同样信息：

```text
WEB AP online=1,ssid=Bittle-Control,ip=192.168.4.1,stations=1
WEB HTTP listening=1,port=80,accepted=0,requests=0,completed=0,invalid=0,timeouts=0,send_failures=0,last_errno=0,last_status=0,last_path=--
```

这些字段从启动起累计。访问页面前后各查询一次，比较变化：

- `listening=0`：HTTP 监听未建立。启动日志会明确报告失败，不再将热点可用误报为网页就绪。
- `accepted` 不增加：还没有接受到手机的 TCP 连接，需检查访问地址、网关、手机路由和固件日志。
- `accepted` 增加、`requests` 不增加：连接已到达，但请求未完整解析；结合 `invalid` 和 `timeouts` 区分拒绝与超时。
- `requests` 增加、`completed` 不增加：检查 `send_failures`、`last_errno` 和 `timeouts`。
- `completed` 增加：响应字节已交给网络栈，并不保证浏览器已收到或展示；继续核对手机错误信息。

`last_path` / `last_status` 记录最近一次完整请求的路径和 HTTP 状态码。
诊断版本需要用户手动烧录后才会出现这些字段；旧版本可先提供原有 `status` 输出，不必为收集基础信息立即重新烧录。

## 已完成的软件验证

- ESP32 Arduino **3.3.12**、FQBN `esp32:esp32:esp32` 的 v9 目标编译通过：
  程序 **987,071 字节**，全局变量 **58,324 字节**。仅编译，未连接或烧录主板。
- 2.x / 3.x API 主机测试验证了八关节首次输出即为 CSV 终点、持续保持、不经过中间姿态、心跳与绝对时限、计时回绕，
  PWM 部分失败回滚、串口互斥、旧请求拒绝、分片 HTTP、慢客户端及停止。
- 新增开机／复位测试验证 CSV 站姿、无手机持续保持、长时间／计时回绕、重复复位无 PWM 间断、串口接管、停止后不重启与旧请求拒绝。
  另覆盖开机时部分 PWM 失败、无 AP、无自动重试及手动恢复。
- Node 执行实际网页脚本，验证复位按钮、后台／断线不释放站姿、明确停止、延迟回复隔离和重连只查询。
- 姿态生成器测试覆盖目标 CSV 一致性、只生成终点与 GPIO，以及缺失／重复接口、非实机记录、错误映射、非整数与越界脉宽拒绝。
- 原单舵机、OLED／电池测试、34 项上位机测试和八路隐藏界面自检通过。

测试只使用模拟输入，尚未烧录、连接手机热点或进行实机多关节／承重验证。

在项目根目录执行离线测试：

```powershell
g++ -std=c++17 -Wall -Wextra -Werror -Ifirmware/tests/mocks firmware/tests/boot_reset_host_test.cpp -o "$env:TEMP/bittle_boot_reset_test.exe"
& "$env:TEMP/bittle_boot_reset_test.exe"
& "$env:TEMP/bittle_boot_reset_test.exe" attach-fail
& "$env:TEMP/bittle_boot_reset_test.exe" write-fail
& "$env:TEMP/bittle_boot_reset_test.exe" no-ap
g++ -std=c++17 -Wall -Wextra -Werror -Ifirmware/tests/mocks firmware/tests/web_stand_host_test.cpp -o "$env:TEMP/bittle_web_test.exe"
& "$env:TEMP/bittle_web_test.exe"
node firmware/tests/web_panel_test.js
& 'E:\anaconda\envs\robo_selfrise\python.exe' -m unittest discover -s firmware/tests -p 'test_*.py' -v
```

用 `-DESP_ARDUINO_VERSION_MAJOR=2` 可验证旧 LEDC 接口分支；真实目标编译验证的是 3.3.12。
