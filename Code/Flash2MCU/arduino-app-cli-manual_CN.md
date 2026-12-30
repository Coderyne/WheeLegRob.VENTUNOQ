# arduino-app-cli 使用手册

适用于 Arduino Ventuno Q 板（App Lab 平台）。本手册基于本机安装的
**Arduino App CLI 0.12.1**（daemon 同为 0.12.1）实测整理。

---

## 1. 它是什么

`arduino-app-cli` 是 Arduino App Lab 的命令行入口，负责：

- 创建、启动、停止、销毁 **App**（一个 App = Python 程序 + 可选 sketch + 配置）
- 管理 **Brick**（可复用的功能模块，如摄像头扫码、LLM、TTS）
- 管理 **Model**（本地 AI 模型）
- 查看 Python 日志、挂接 MCU 串口监视器
- 板子自身配置：名称、网络模式、键盘、系统更新、磁盘清理
- 以 HTTP daemon 方式对外提供同一套能力（App Lab 的 Web UI 就走它）

### 本机路径

| 项目 | 位置 |
|---|---|
| 可执行文件 | `/usr/bin/arduino-app-cli` |
| 用户 App 目录 | `/home/arduino/ArduinoApps` |
| 数据目录 | `/var/lib/arduino-app-cli` |
| 内置示例 | `/var/lib/arduino-app-cli/examples/{common,platform_ventunoq}` |
| 模型目录 | `/var/lib/arduino-app-cli/models` |
| 默认应用登记 | `/var/lib/arduino-app-cli/properties.msgpack` |

> App 不一定要放在 `ArduinoApps` 里：大多数命令的第一个参数是 `app_path`，
> 只要目录结构合法、`app.yaml` 合法即可，例如 `~/Robo`。

---

## 2. 全局选项

```bash
arduino-app-cli [--format text|json] [--log-level debug|info|warn|error] <command>
```

| 选项 | 说明 |
|---|---|
| `--format json` | 输出 JSON，适合脚本/jq 解析；不带则为人类可读表格 |
| `--log-level` | 默认 `error`，排查异常时用 `debug` |
| `-h, --help` | 任意层级都可用，`arduino-app-cli app new -h` |

版本与自检：

```bash
arduino-app-cli version          # CLI 版本 + daemon 版本
arduino-app-cli config get       # 数据/应用/示例目录
arduino-app-cli system network-mode status
```

Shell 补全（bash 示例）：

```bash
arduino-app-cli completion bash > ~/.arduino-app-cli.sh
echo 'source ~/.arduino-app-cli.sh' >> ~/.bashrc
# 也支持 zsh / fish / powershell，加 --no-descriptions 可去掉描述
```

---

## 3. 五分钟上手

```bash
# 1) 看看板上有哪些功能模块
arduino-app-cli brick list

# 2) 看某个 brick 的说明、依赖和示例代码
arduino-app-cli brick details arduino:camera_code_detection

# 3) 新建 App（默认建在 /home/arduino/ArduinoApps 下）
arduino-app-cli app new my-robot -d "扫码小车"

# 4) 启动（首次会构建镜像/依赖，稍慢）
arduino-app-cli app start my-robot -v

# 5) 看日志 / 停止
arduino-app-cli app logs my-robot --follow
arduino-app-cli app stop my-robot
```

运行中的 App 在 `app list` 里显示 `running`；新建但没启动过的是 `uninitialized`。

---

## 4. 核心概念

### App

一个目录，最小结构：

```
my-robot/
├── app.yaml          # 必需：名称、图标、端口、bricks
├── python/
│   └── main.py       # 必需：App 入口，调用 App.run()
├── sketch/
│   ├── sketch.ino    # 可选：跑在 MCU 上的固件
│   └── sketch.yaml
├── assets/           # 可选：网页、图片等静态资源（web_ui 用）
└── README.md
```

`app.yaml` 关键字段（`app new` 生成的文件带注释，可直接改）：

```yaml
name: my-robot          # 显示名
icon: 🤖                # emoji 或短字符串
description: 扫码小车    # 可选
ports: [80]             # 需要对外暴露的端口
bricks:                 # 引用的功能模块
  - arduino:vlm
  - arduino:web_ui
```

`python/main.py` 骨架：

```python
import time
from arduino.app_utils import App

def loop():
    # 周期性执行的逻辑
    time.sleep(1)

App.run(user_loop=loop)
```

引入 brick 后在 Python 里可直接 import，例如：

```python
from arduino.app_bricks.vlm import VisionLanguageModel
from arduino.app_bricks.web_ui import WebUI
from arduino.app_peripherals.camera import Camera
```

### Brick

预打包的能力：模型 + 依赖 + Python 封装 + 示例。`brick list` 的列是
`ID / NAME / AUTHOR`；`brick details <id>` 会打印 Category、Status
（installed / 需下载）和完整 README。

常见 brick：

| 分类 | Brick |
|---|---|
| 视觉 | `arduino:camera_code_detection`、`arduino:object_detection`、`arduino:image_classification`、`arduino:video_object_detection` |
| 语音 | `arduino:asr`、`arduino:tts`、`arduino:keyword_spotting`、`arduino:audio_classification` |
| 大模型 | `arduino:llm`、`arduino:vlm`、`arduino:cloud_llm`、`arduino:cloud_asr` |
| 交互/存储 | `arduino:web_ui`、`arduino:telegram_bot`、`arduino:dbstorage_sqlstore`、`arduino:dbstorage_tsstore` |
| 传感器 | `arduino:air_quality_monitoring`、`arduino:motion_detection`、`arduino:vibration_anomaly_detection` |

### Model

`model list` 显示本机可用模型（`BUILTIN` 打勾的是随系统自带）。
`--exclude-builtin` 只看自己下载的；`model delete <名字> [--force]` 删除
（模型正在被 App 使用时需要 `--force`）。

---

## 5. 命令详解

### 5.1 arduino-app-cli app —— App 生命周期

| 命令 | 用法 | 说明 |
|---|---|---|
| `list` | `app list [--show-broken-apps]` | 列出 App：ID / NAME / ICON / STATUS / EXAMPLE；`--show-broken-apps` 额外列出结构损坏的 |
| `new` | `app new <name> [flags]` | 新建 App |
| `start` | `app start <app_path> [-v]` | 启动；`-v` 输出详细构建信息 |
| `restart` | `app restart <app_path> [-v]` | 重启；未运行时等同于 start |
| `stop` | `app stop <app_path>` | 停止 |
| `logs` | `app logs <app_path> [--follow] [--tail N] [--all]` | Python 侧日志，默认最后 100 行 |
| `destroy` | `app destroy <app_path>` | 从管理列表/缓存中移除（**不删源码目录**） |
| `export` | `app export <app_path> [output_path] [--include-data] [--overwrite]` | 打包成 zip；`-` 表示写到 stdout |
| `import` | `app import <zip_path>` | 从 zip 导入；`-` 表示从 stdin 读 |
| `clean-cache` | `app clean-cache <app-id> [--force]` | 清缓存，运行中的 App 需 `--force` |

#### app new

```bash
arduino-app-cli app new my-robot \
  -b arduino:llm -b arduino:web_ui \
  -d "我的机器人" \
  -i 🤖
```

| 参数 | 说明 |
|---|---|
| `-b, --bricks` | 预置 brick，可重复写多次 |
| `-d, --description` | App 描述 |
| `-i, --icon` | 图标（emoji） |
| `--from-app <path>` | 以已有 App 为模板复制，再改名 |
| `--no-sketch` | 不生成 `sketch/`（纯 Python App） |

> **0.12.1 实测注意**：`-b` 和 `-d` 会被接受但**不会写入 `app.yaml`**
> （生成文件里 `bricks: []`，也没有 description）。传 `-i` 是生效的。
> 需要 brick 时直接编辑 `app.yaml` 的 `bricks:` 列表最稳妥。
> `--from-app` 复制后 `name` 会改成新名字，其余内容保留。

`app new` 成功输出形如：

```
App created successfully: /home/arduino/ArduinoApps/my-robot (ok)
```

#### 导出 / 导入

```bash
# 备份（默认不含 data/)
arduino-app-cli app export my-robot - --overwrite > my-robot.zip
# 含运行时数据
arduino-app-cli app export my-robot backup.zip --include-data
# 导入并改名（导入总是生成新 ID，形如 user:my-robot-20261116-200427）
arduino-app-cli app import backup.zip
```

导入后会多出一个带时间戳后缀的 App ID，不会覆盖同名 App。

#### 日志

```bash
arduino-app-cli app logs my-robot                # 最近 100 行
arduino-app-cli app logs my-robot --tail 500
arduino-app-cli app logs my-robot --all
arduino-app-cli app logs my-robot --follow       # 实时跟踪，Ctrl+C 退出
```

容器/构建阶段的异常建议配合 `--log-level debug` 与 `app start -v`。

### 5.2 arduino-app-cli brick

```bash
arduino-app-cli brick list
arduino-app-cli brick details arduino:llm
arduino-app-cli --format json brick list        # 脚本里取 ID 更方便
```

`brick details` 输出包含：Name、ID、Author、Category、Status（是否 installed）、
Description 和 README（含 Python 用法示例）。**写代码前先看 README**，
各 brick 的初始化参数、回调接口都在里面。

### 5.3 arduino-app-cli model

```bash
arduino-app-cli model list
arduino-app-cli model list --exclude-builtin
arduino-app-cli model delete <model-name> [--force]
```

模型文件较大，空间紧张时用 `model list` + `model delete` 清理不用的模型，
再用 `system cleanup` 清理旧镜像。

### 5.4 arduino-app-cli monitor

```bash
arduino-app-cli monitor
```

挂接 MCU（sketch 侧）串口监视器，用来调试 `sketch/sketch.ino` 的 `Serial.print`。
Ctrl+C 退出。Python 侧日志请用 `app logs`。

### 5.5 arduino-app-cli system

| 命令 | 用法 | 说明 |
|---|---|---|
| `set-name` | `system set-name <name>` | 设置板子显示名（影响 App Lab / 网络发现） |
| `network-mode` | `system network-mode <enable\|disable\|status>` | Wi-Fi/网络模式管理 |
| `keyboard` | `system keyboard [layout]` | 不带参数查看当前布局，带参数设置（如 `us`、`it`） |
| `update` | `system update [--only-arduino] [--yes]` | 升级系统包；`--only-arduino` 只升 Arduino 组件，`--yes` 免交互 |
| `cleanup` | `system cleanup` | 删除未使用/过期的应用镜像释放磁盘 |

```bash
arduino-app-cli system set-name robo-01
arduino-app-cli system update --only-arduino --yes
arduino-app-cli system cleanup
```

> 升级与清理会改动系统状态，执行前确认没有正在跑的重要任务；
> `update` 后通常需要重启板子。

### 5.6 arduino-app-cli properties —— 开机自启

```bash
arduino-app-cli properties get default            # 未设置时输出 "No default app set"
arduino-app-cli properties set default my-robot   # 设为默认 App
arduino-app-cli properties set default none       # 取消
```

### 5.7 arduino-app-cli daemon

```bash
arduino-app-cli daemon --port 8080
```

以 HTTP 服务方式运行，App Lab Web UI 与远程调用都通过它。前台运行，
一般由系统服务托管，手动启动多用于调试。改端口后记得同步访问地址。

---

## 6. 典型场景

### 场景 A：跑官方示例

```bash
arduino-app-cli app list                    # 找 examples:xxx
arduino-app-cli app start examples:blink
arduino-app-cli app logs examples:blink --follow
```

### 场景 B：基于示例改自己的项目

```bash
# 直接复制示例目录到工作区
cp -r /var/lib/arduino-app-cli/examples/platform_ventunoq/smart-mirror ~/Robo/smart-mirror
cd ~/Robo/smart-mirror
# 改 app.yaml 的 name / bricks，改 python/main.py
arduino-app-cli app start ~/Robo/smart-mirror -v
```

或用 `--from-app` 生成后再改。

### 场景 C：添加 Brick

1. `arduino-app-cli brick details arduino:tts` 看 README 与 Python 接口
2. 在 `app.yaml` 的 `bricks:` 下加 `- arduino:tts`
3. 在 `python/main.py` 里 `from arduino.app_bricks.tts import ...`
4. `app restart <path> -v` 让依赖重新构建

### 场景 D：开机自动跑机器人程序

```bash
arduino-app-cli app start ~/Robo/my-robot
arduino-app-cli properties set default ~/Robo/my-robot
arduino-app-cli properties get default
```

### 场景 E：磁盘吃紧

```bash
df -h /
arduino-app-cli model list --exclude-builtin
arduino-app-cli model delete <不用的模型>
arduino-app-cli app clean-cache <app-id>
arduino-app-cli system cleanup
```

---

## 7. 脚本化用法

JSON 输出适合 jq：

```bash
# 列出所有 running 的 App 名称
arduino-app-cli --format json app list \
  | jq -r '.apps[] | select(.status=="running") | .name'

# 取第一个 brick 的 ID
arduino-app-cli --format json brick list | jq -r '.bricks[0].id'
```

其他约定：

- 成功时退出码 0，失败非 0，可直接用 `&&` / `set -e`
- 交互式提示（如 `system update`）用 `--yes` 跳过
- 需要管道时用 `app export ... - ` 与 `app import - `

---

## 8. 常见问题

**Q: `app start` 报错找不到 App？**
传目录路径或 `user:<name>` / `examples:<name>` 形式的 ID，用 `app list` 确认 ID。
路径含空格时加引号。

**Q: 启动后立刻退出？**
先 `app logs <path> --all` 看 Python 异常；再看 `app start -v` 的构建输出。
常见原因是 `app.yaml` 里引用了未安装的 brick，或 main.py 没有 `App.run()`。

**Q: `app destroy` 后代码还在？**
是的，destroy 只清理注册信息、容器与缓存，源码目录保留。要彻底删除需
手动 `rm -rf`。

**Q: 日志里没有 sketch 的输出？**
sketch 的 `Serial` 输出走 `arduino-app-cli monitor`，不在 `app logs` 里。

**Q: 改了 `app.yaml` 的 bricks 不生效？**
需要 `app restart <path>`（会重建依赖）；只改 Python 代码也建议 restart。

**Q: 状态一直是 uninitialized？**
表示还没执行过 start。执行一次 `app start` 后才会变成 running/stopped。

**Q: 端口冲突？**
在 `app.yaml` 的 `ports:` 声明需要暴露的端口，并确认不与 daemon
（默认 8080）及其他 App 冲突。

---

## 9. 速查表

```bash
arduino-app-cli version                       # 版本
arduino-app-cli config get                    # 目录配置
arduino-app-cli app list                      # 所有 App 及状态
arduino-app-cli app new NAME [-b BRICK] [-i ICON] [--no-sketch] [--from-app PATH]
arduino-app-cli app start PATH [-v]           # 启动
arduino-app-cli app restart PATH [-v]         # 重启
arduino-app-cli app stop PATH                 # 停止
arduino-app-cli app logs PATH [--follow] [--tail N] [--all]
arduino-app-cli app destroy PATH              # 移出管理（保留源码）
arduino-app-cli app export PATH [OUT.zip] [--include-data] [--overwrite]
arduino-app-cli app import ZIP
arduino-app-cli app clean-cache APP_ID [--force]
arduino-app-cli brick list | brick details ID
arduino-app-cli model list [--exclude-builtin] | model delete NAME [--force]
arduino-app-cli monitor                       # MCU 串口
arduino-app-cli system set-name NAME
arduino-app-cli system network-mode status|enable|disable
arduino-app-cli system keyboard [LAYOUT]
arduino-app-cli system update [--only-arduino] [--yes]
arduino-app-cli system cleanup
arduino-app-cli properties get default
arduino-app-cli properties set default PATH|none
arduino-app-cli daemon [--port 8080]
arduino-app-cli completion bash|zsh|fish|powershell
```

---

## 10. 延伸阅读

- 板卡使用手册：https://docs.arduino.cc/tutorials/ventuno-q/user-manual/
- App Lab 文档与 Brick 说明：https://docs.arduino.cc/software/app-lab/
- 每个 brick 的完整用法：`arduino-app-cli brick details <id>` 内嵌的 README
