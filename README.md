# RBE201 小车试车说明

今晚先测 **一次回车能否跑完一圈**。启动时加 `--skip-sampling`，小车会连续通过横标，留一份循迹记录供复盘。新版丢线后短退并原地找线，单次找线最多 **14 秒**，找到线就接回循迹。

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
sudo python3 team_line_follower.py Assessment --pwm 600 --turn-pwm 540 --duration 120 --skip-sampling
```

1. **架空验停车。** 看到 `Idle` 后轻点一次 `W`。轮子应转约半秒并停稳。若轮子持续转，切断驱动板供电。
2. **放到起点。** 车头对准普通黑线。探头从左到右是 `X1` 到 `X4`，`0` 表示黑色。起点优先摆到 `1001`，宽线上的 `0001` 和 `1000` 也可以起跑。
3. **按一次回车。** 跟着看它通过横标、转弯，到了终点就按**空格**。`120` 秒是整趟运行上限，包含找线时间。

| 按键 | 动作 |
| --- | --- |
| `Enter` | 从待机启动一趟自主循迹 |
| `Space` | 立即停车，回到待机 |
| `W` / `S` | 前进 / 后退点动 |
| `A` / `D` | 左移 / 右移点动 |
| `Z` / `C` | 原地左转 / 右转点动 |
| `Q` | 停车并退出 |

如果要先复测上次卡住的约 30° 斜弯，把车放到弯前一小段黑线上，将命令里的 `--duration 120` 改成 `--duration 25`。过弯并沿下一段走稳后按空格。上一轮单次启动识别了 14 次横标，在约 85 秒时于这个弯找线超时。**14 秒版本已通过模拟，斜弯和整圈有待实车复测。**

## 看数据和查停车原因

想看电脑小窗时，保持带 `-L` 的 SSH 窗口打开。在电脑另开 PowerShell，从仓库目录运行 `python .\team_assessment_monitor.py`。控制按键在 SSH 的 Assessment 界面操作。

结束时把终端最后一条提示、停车位置和 RDK 程序目录里的 `tracking_assessment_<run_id>.csv` 一起发给组里。`Stopped (operator)` 表示按空格停车，`Stopped (turn_timeout)` 表示约 14 秒内没有重新确认黑线，`Stopped (time_limit)` 表示整趟时限用完。

## 恢复温湿度采样

温湿度模块接好后，把课程资料里的 `dht11_rdk_x5_gpio401.c` 复制到 RDK 的程序目录，再编译并启动采样版。看到 `Station N saved` 时，该点的温湿度已写入 `temperature_points_<run_id>.csv`。

```bash
gcc -Wall dht11_rdk_x5_gpio401.c -o dht11_rdk_x5_gpio401_server
sudo python3 team_line_follower.py Assessment --pwm 600 --turn-pwm 540 --duration 120
```

`team_*.py` 是小组的 Assessment 程序和遥测小窗。`line_follower.py` 和 `dht11_rdk_x5_gpio401.c` 请从课程资料获取。
