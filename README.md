# DimOS Go2 分布式采图与巡检

本项目拆分为 **Go2/Orin 本机执行端** 和 **远程操作端**。本机负责实时性和安全相关工作；远程端负责操作界面、地图可视化、事件接收、告警呈现和归档。`simulation_legacy/` 是从原项目复制的仿真/本地控制台基线，未改其仿真工作流。

> **硬件状态**：项目仍未在实际 Go2 EDU/Orin 上验收。真机 WebRTC/AES、固件、LiDAR/odom、地图初始位姿、网络失联安全以及火情传感器都需要设备到货后逐项验证。软件暂停不是硬件急停。默认不要将端口裸露到公网。

## 职责划分

### Go2 / Orin Robot Agent

- 本机连接 Go2、接收 LiDAR/odom/相机数据；执行 DimOS 采图、PGO 地图导出、重定位、规划和运动控制。导航闭环在机器人侧，即使远程页面暂时断线也不应依赖远程电脑发高频控制量。
- 接受地图/巡检启动、暂停、确认安全、返航结束等低频任务命令。
- 将任务状态、地图点云预览、运行日志和火情状态提供给远程端。
- 火情状态 schema 为 `NaN`（无信号）、`Fire_alarm`、`Safe`。收到 `Fire_alarm` 时锁存暂停；必须收到/操作确认 `Safe` 后才继续。事件追加到设备本机 `robot_data/fire-alarm-events.jsonl`。
- 配置及访问入口见 [robot_agent/agent.py](robot_agent/agent.py) 与 [start_robot_agent.sh](start_robot_agent.sh)。

### Remote Operator Client

- 提供操作页面和地图 XY 俯视预览；地图与路线/任务分开管理。
- 通过 HTTP API 向机器人发送采图、巡检、暂停、恢复和结束请求；不在远程主机上启动 DimOS 或控制高频 `cmd_vel`。
- 接收并归档状态和火情事件到 `logs/robot-events.jsonl`、`logs/robot-status.jsonl`；地图、录制和 Rerun 回放文件同步到 `remote_client/data/maps/`。
- 页面入口是 [remote_client/console.py](remote_client/console.py)；默认仅监听回环地址，可通过 SSH 隧道访问。地图编辑和原先操作控件沿用经仿真验证的页面。

## 仿真保持原样

原来的仿真/单机流程被保留在 [simulation_legacy](simulation_legacy)。需要新建隔离虚拟环境（不复制原目录 13 GB `.venv`）：

```bash
cd /home/cy/Dimos/dimos_Go2/simulation_legacy
python3 -m venv .venv
.venv/bin/python -m pip install --upgrade pip
.venv/bin/python -m pip install 'dimos[base,unitree,sim,mapping]' Flask numpy
./start_patrol_console.sh
```

然后浏览器打开 `http://127.0.0.1:7781/`，保持 UI 选择“仿真（MuJoCo）”。使用仿真采图/巡检按钮，或按 `simulation_legacy/README.md` 的步骤操作。仓库预置的 `maps/warehouse.pc2.lcm` 和 `warehouse.rrd` 只作示例；新建地图时使用独立名字，不覆盖样例。原有安装环境里有本项目定制过的 DimOS relocalization 模块；重建环境时请按机器人的 DimOS fork/固定 wheel 部署，避免退回缺少 `transform_file` 的上游版本。

## 真机部署前准备

真机由 **Orin 本机 agent** 独占控制；远程机只调用代理 API。两台机器先加入可信的同一私网/VPN，配置稳定地址。HTTP API 使用共享 bearer token；生产网络请加 HTTPS（反向代理或 VPN），不允许将未加密服务直接暴露公网。共享 token 只通过环境变量/服务管理器注入，绝不可提交到 Git。

### 0. 拉取后一键配置（推荐）

`*.env`、DimOS/venv、turbojpeg 等运行时文件不进 Git。clone/`git pull` 后在对应机器执行：

```bash
# Orin（狗上）
cd ~/dimos_Go2
git checkout slam_lab_test_ready   # 或你的工作分支
./scripts/bootstrap.sh --role orin
# 若尚无 DimOS 虚拟环境且 Orin 能上网：
# ./scripts/bootstrap.sh --role orin --install-dimos
./start_robot_agent.sh

# 上位机
cd ~/dimos_Go2
git checkout slam_lab_test_ready
./scripts/bootstrap.sh --role host
# 与 Orin 已有 token 对齐（需 SSH 通）：
# ./scripts/bootstrap.sh --role host --pull-token-from go2-orin
./start_remote_console.sh
```

浏览器打开 `http://127.0.0.1:7781/`。`bootstrap.sh` 会：从 `.env.example` 生成 gitignored `.env`、创建 `remote_client/.venv`、在 Orin 上准备 turbojpeg、必要时安装 DimOS、并补全 `~/.ssh/config` 链路别名。

给 Orin 增加一个开机就连的 WiFi（WPA-PSK）：`sudo ./scripts/orin_wifi.sh add <id> "<SSID>" "<密码>"`。连接名用 `<id>`，并设为首选。密码只留在本机 NetworkManager 里，不要写进 Git。

上位机↔Orin 链路用同一套启动脚本切换（不要另起无线入口）：

```bash
./start_remote_console.sh --link wire     # 网线 192.168.123.18（默认）
./start_remote_console.sh --link guest    # Guest WiFi：先改 remote_client/link_profiles/guest.env 里的 Orin IP
./start_remote_console.sh --link dog_ap   # 先连狗 AP，确认 Orin IP 后启动
```

Orin 侧始终 `./start_robot_agent.sh`（监听 `0.0.0.0:8787`）。MCU/LiDAR 仍走狗内网 `192.168.123.x`。

### 1. Orin 手动安装（可选）

若不用 `--install-dimos`，可自行构建与 Orin/Python/固件匹配的 DimOS 虚拟环境：

```bash
cd /opt/dimos_Go2/simulation_legacy
python3 -m venv .venv
.venv/bin/python -m pip install --upgrade pip
.venv/bin/python -m pip install 'dimos[base,unitree,mapping]' Flask numpy PyYAML
```

Go2 固件 ≥1.1.15 需要 AES 时，在上位机运行 `scripts/fetch_go2_aes_key.sh`（写入 Orin 的 `robot_agent/.env`，勿提交）。启动：

```bash
cd /opt/dimos_Go2
./start_robot_agent.sh
```

Agent 默认监听 `0.0.0.0:8787`；所有 `/api/v1/*` 需要 `Authorization: Bearer ...`。`/health` 仅用于存活探测。

### 2. 远程客户端手动安装（可选）

```bash
cd /opt/dimos_Go2
./scripts/bootstrap.sh --role host
./start_remote_console.sh
```

调度台会经本机 SSH 隧道打开 Command Center / Rerun（默认 `17779` / `19878`），不要把可视化端口直接暴露公网。

## 操作流程

1. **建图**：远程 UI 选“真机”，输入地图名后启动采图；从安全 Command Center 遥控 Go2 覆盖区域；停止后 Orin 端自动 PGO 并导出。远端 UI/worker 接收地图点云，3D Rerun 文件归档到远端。
2. **地图审核**：在地图工作区选择机器人已有地图，查看 XY 点云、覆盖范围、墙体连续性和重影；重要地图还需在 Rerun/外部可视化查看高度层次。XY 图不自动判定地图合格。
3. **路线编辑**：在地图上设置唯一出发/最终返航点、巡检点及停留时间；可优化近似 XY 直线顺序。检查路线与可通行空间后保存；替换地图后重新核对坐标。
4. **启动**：定位成功后 Orin 还会等待实时 `/global_costmap` 首次有效更新，确认导航代价图就绪才下发起点/巡检目标；最长 60 秒，超时不发送运动目标并报错。然后选择立即开始或预约一次；选只运行一轮或持续循环至时长结束。持续循环的间隔 `0` 表示马上开始下一轮；循环轮次之间不回起点。任务时长到期或人工结束时，Orin 从当前位置返航。
5. **火情**：当前未接相机/火情检测器时显示 `NaN`。未来检测端在 Orin 本地调用 `POST /api/v1/fire-signal`，提交 `{"state":"Fire_alarm","source":"thermal-camera"}` 或 `{"state":"Safe","source":"operator-confirmation"}`。Fire_alarm 会锁存暂停且不发新运动目标；Safe 之后才恢复。事件会传到远端并存档。硬件急停必须独立有效。
6. **断网**：导航留在 Orin。上位机调度台直接访问 Orin 的地址（iPhone 热点上一般是 `172.20.10.4:8787`），不是经 SSH 隧道。控制台曾经连上过之后，若大约 8 秒没有再轮询，狗停在当前路径上，任务保留，不改道、不返航。页面重新开始要状态后，沿原来的目标继续，不用再确认位姿，也不用重新点开始。任务日志写 `link_lost` 和 `link_back`。WiFi 重连靠 Orin 已保存的首选网络（开机时大约试 90 秒；运行中掉线由系统自动重连）。地址如果变了，要改上位机里的 Orin 地址，否则页面仍找旧地址。断线期间本机 `logs/` 先停，恢复后按事件序号把缺口补回。
7. **巡检照片**：到达每个巡检点时用机身前摄像头存一张图，目录是 `patrol_image/<任务日志同名>/`，文件名是本地时间、点号和当时火情，例如 `20261201-164937+0800_wp7_NaN.jpg`。`reached` 日志的 `image` 字段就是这个文件名。没有新画面时该字段为空，巡检继续。
8. **障碍**：行走中不再绕开突然出现的障碍。代价地图向前看 1.6 m；实时雷达看到路径前方 1.8 m 内的障碍就停，障碍离开这段距离后再沿原路径走。按当前行走速度，停稳时离障碍应大于 0.7 m。地图里已经有的货架，出发前规划路线时仍会绕开。
9. **遥控器**：行走指令发得很密，遥控器的停止容易被下一条行走指令盖掉。程序在看到遥控器按键（先松开，再连续两帧按下）后停止下发行走、补一次 StopMove，并把任务标为原地结束。2026-12-01 的实测里这条没有记进日志，阻尼要点多次才压过行走指令，不能把它当成已经可靠的急停。人在旁边时仍要以遥控器阻尼作为最后手段。
10. **时钟**：任务日志里的 `t` 是 UTC。Orin 若停在出厂时间或时区是 UTC，和上位机的北京时间对不上。调度台连上后若两边相差 5 秒以上，或时区不是 `Asia/Shanghai`，会把上位机的 UTC 推给 Orin。Orin 上需要一次性安装（要 sudo）：`sudo ./scripts/orin_timesync.sh install`。装好之后对时和时区都不需要再输入密码。

## 巡检定位

首次锁定之后，跟踪不用 ICP，改为把实时雷达的墙面滑到已加载地图的墙面上，取最吻合的位置。

- 搜索窗口和每次修正的比例跟位姿不确定度走。不确定度随走过的距离、转过的角度增大，匹配清晰时缩小。走得快，窗口更宽、修正更强。窗口约 0.10–1.0 m、1.5–15°，单次最多移动 0.15 m / 3°，只在当前位姿附近搜索，不会出现 90°/180° 翻转。
- 认不出墙，或各处分数差不多时，保持里程计推算并放宽下一次窗口。站着不动时也会往墙上贴，但出发前的修正限制在输入位姿的 0.70 m / 20° 以内，不会自动确认位姿，也不会让狗自己走。
- 一侧墙的点云只能把航向定到大约 ±2–3°，走出几米后才收紧。里程计突然跳变后会有一两秒滞后。
- 日志行是 `relocalize field: step|hold|lost`。设 `DIMOS_RELOC_FIELD_TRACK=0` 可退回原来的 ICP 跟踪。
- 代码在 `scripts/reloc_field_track.py`，由 `scripts/apply_reloc_field_track_patch.py` 装进 DimOS；`start_patrol.sh` 每次启动都会装，并用 `scripts/check_reloc_patch.py` 自检，自检失败不启动巡检。最近两次巡检的原始雷达帧留在 `robot_data/reloc-rec` 和 `reloc-rec.prev`，可用 `scripts/reloc_field_track.py <frames> <map.pc2.lcm>` 离线回放。

## API（设备侧）

- `GET /health`：存活探测。
- `GET /api/v1/status`、`GET /api/v1/events?after=<cursor>`、`GET /api/v1/logs`：状态、事件与日志。
- `GET /api/v1/maps`、`GET /api/v1/maps/<map>.pc2.lcm/points`、`GET /api/v1/maps/<name>/artifact/{map,recording,rerun}`：地图查看/归档。
- `POST /api/v1/mapping/{start,stop}`、`POST /api/v1/patrol/start`、`POST /api/v1/patrol/{pause,resume,stop}`。
- `POST /api/v1/fire-signal`：只接受 `Fire_alarm` 或 `Safe`；`source`/`detail` 记录信号来源和说明。

远端客户端是唯一建议的网络入口。尚未在实际硬件上验证 API 可用性、TLS 配置、token 生命周期和火情 detector adapter；这些是到货验收项，不应被视为已通过。

## 安全、数据和已知限制

- Go2 的站立、行走、制动与失联行为都未完成硬件验证。第一轮只在围挡空旷区域、低速、人工急停随手可及的情况下测试；禁止直接无人值守运行。
- 远端巡检命令仅为低频任务调度；运动闭环、本地定位与规划必须保持在 Orin。不要从远端持续发送速度流。
- `simulation_legacy/` 是冻结的仿真基线；分布式真机功能只在 `robot_agent/` 与 `remote_client/` 开发。
- 机器人端录制/日志保存在 `simulation_legacy/maps`、`simulation_legacy/logs`、`robot_data/`；远程副本在 `remote_client/data/maps` 和 `logs/`。原始 DB 可能很大，实际部署前须配置磁盘预算、轮转/清理及加密备份。
- 当前 Flask server 是开发服务器；在真实设备部署前应使用生产 WSGI server、TLS 反向代理、认证密钥轮换与审计策略。
