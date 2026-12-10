# RBE201 小车试车说明

今晚先测 **一次回车能否跑完一圈**。启动时加 `--skip-sampling`，小车会连续通过横标，留一份循迹记录供复盘。丢线后，小车先停车，再从右侧开始，按左右各 **1、3、5、20 步**分档原地扫线。每步转 0.14 秒，再停稳 0.08 秒。扫线时，一帧有两颗或三颗探头见黑就恢复循迹。只见一颗读黑时，连续两帧见黑才恢复。扫完两侧或到 **22 秒**就停车。

## 把程序复制到 RDK

在 Windows 电脑上打开 PowerShell。把 `RDK_IP` 换成小车这次的地址，电脑和 RDK 要连同一个网络。能打开 RDK 本机终端时，可在板上运行 `hostname -I` 查地址。

```powershell
git clone https://github.com/SNOWMAN-V/rbe201-assessment.git
Set-Location rbe201-assessment
$board = 'sunrise@RDK_IP'
ssh $board 'mkdir -p ~/rbe201-assessment'
scp team_line_follower.py team_field_terminal.py team_drive.py team_measure.py team_assessment_telemetry.py "${board}:rbe201-assessment/"
ssh -L 127.0.0.1:18765:127.0.0.1:18765 $board
```

如果板上已有控制台，先在旧控制台按 `Q` 释放电机串口。使用课程的 RDK X5 镜像，并从车上原来的 `~/RBE201TC` 复制课程依赖 `line_follower.py`。如果这台板是第一次部署，把课程资料里的同名文件传到 `~/rbe201-assessment`。驱动板接好并上电后，检查串口和 Python 依赖。

```bash
cp ~/RBE201TC/line_follower.py ~/rbe201-assessment/
ls -l /dev/ttyUSB0
python3 -c 'import serial; import Hobot.GPIO'
```

## 先验停车，再跑一圈

在 RDK 的 SSH 窗口启动 Assessment。

```bash
cd ~/rbe201-assessment
sudo python3 team_line_follower.py Assessment --pwm 600 --turn-pwm 540 --duration 360 --skip-sampling
```

1. **架空验停车。** 看到 `Idle` 后轻点一次 `W`。轮子应转约半秒并停稳。若轮子持续转，切断驱动板供电。
2. **放到起点。** 车头对准普通黑线。探头从左到右是 `X1` 到 `X4`，`0` 表示黑色。起点优先摆到 `1001`，宽线上的 `0001` 和 `1000` 也可以起跑。
3. **按一次回车。** 跟着看它通过横标、转弯，到了终点就按**空格**。`360` 秒是整趟运行上限，包含找线时间。

| 按键 | 动作 |
| --- | --- |
| `Enter` | 从待机启动一趟自主循迹 |
| `Space` | 立即停车，回到待机 |
| `W` / `S` | 前进 / 后退点动 |
| `A` / `D` | 左移 / 右移点动 |
| `Z` / `C` | 原地左转 / 右转点动 |
| `Q` | 停车并退出 |

如果要单独复测约 30° 斜弯，把车放到弯前一小段黑线上，将命令里的 `--duration 360` 改成 `--duration 25`。过弯并沿下一段走稳后按空格。

## 看数据和查停车原因

使用电脑小窗时，保持带 `-L` 的 SSH 窗口和 RDK 上的 Assessment 程序运行。在电脑另开 PowerShell，从仓库目录运行 `python .\team_assessment_monitor.py`。连接后可用英文按钮或窗口快捷键启动、停车、点动和退出车端程序。窗口内的停车和退出指令会优先于排队的移动指令。

启动带温湿度采样的 Assessment 后，小窗的 **Check sensor** 会发起一次读数，并在按钮旁显示结果。横标采样进行时，手动读数会等待传感器空闲。

**Course map** 根据场地图示意重画，共 36 个横标。默认从斜段一端出发，开跑前可用 **Start at** 改为左端。小窗按横标检测顺序将这一趟的温度和相对湿度绘到标记上。漏检或重复触发后，可用 **Set marker** 把最新检测对应到实际标记，之后的检测从下一标记继续。地图是现场示意，MATLAB 制图所需坐标使用现场测量数据。

结束时把终端最后一条提示、停车位置和 RDK 程序目录里的 `tracking_assessment_<run_id>.csv` 一起发给组里。`Stopped (operator)` 表示按空格停车，`Stopped (turn_exhausted)` 表示左右扫完仍未找回黑线，`Stopped (turn_timeout)` 表示找线已到 22 秒，`Stopped (time_limit)` 表示整趟时限用完。

## 恢复温湿度采样

温湿度模块接好后，把课程资料里的 `dht11_rdk_x5_gpio401.c` 复制到 RDK 的程序目录，再编译并启动采样版。看到 `Station N saved` 时，该点的温湿度已写入 `temperature_points_<run_id>.csv`。

探头第一次读到全黑后，将它作为候选横标并向前行驶最多 0.3 秒。确认期间如果读到全白，进入找弯流程。若确认是横标，通常停车并在停稳 0.2 秒后开始采样。上一站采样结束后 2 秒内遇到的候选横标，如果通过确认，会记录为跳过并直接通过。每个采样站最多有 10 秒的采样时间，按 3 秒间隔重试，首次成功后继续循迹。到时仍未取得有效读数会显示 `Station N skipped`，CSV 保留这个点的失败记录。每个横标的多次读数沿用同一个点号。

```bash
gcc -Wall dht11_rdk_x5_gpio401.c -o dht11_rdk_x5_gpio401_server
sudo python3 team_line_follower.py Assessment --pwm 600 --turn-pwm 540 --duration 360
```

`team_*.py` 是小组的 Assessment 程序和遥测小窗。`line_follower.py` 和 `dht11_rdk_x5_gpio401.c` 请从课程资料获取。
