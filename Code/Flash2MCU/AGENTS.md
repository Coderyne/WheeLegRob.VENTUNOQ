1.当前设备的使用手册https://docs.arduino.cc/tutorials/ventuno-q/user-manual/
2.板载MCU（STM32H5F5，Cortex-M33 @250MHz，Zephyr，4MB flash）的使用方式：
   - 架构：sketch.ino (MCU) <-> arduino-router 守护进程 <-> python/main.py (Linux)。
     router 监听 unix socket /var/run/arduino-router.sock，MCU 侧链路是 USB CDC 串口 /dev/ttyACM0/115200。
   - 只能在 App 内使用：App 由 python/main.py（Linux 侧）与 sketch/sketch.ino（MCU 侧）组成，用 arduino-app-cli 管理。
   - MCU 侧（sketch）：
       #include <Arduino_RouterBridge.h>
       void setup() { Bridge.begin(); Bridge.provide("set_led_state", set_led_state); }
       void set_led_state(bool state) { digitalWrite(LED_BUILTIN, state ? LOW : HIGH); }
     串口日志用 Serial（Serial.println），可用 arduino-app-cli monitor 查看。
   - Linux 侧（python/main.py，镜像自带 arduino.app_utils）：
       from arduino.app_utils import App, Bridge
       Bridge.call("set_led_state", True)      # 同步调用，返回 MCU 侧返回值
       Bridge.notify("name", *args)            # 异步，失败静默
       Bridge.provide("name", lambda v: ...)   # 接收 MCU 主动上报
     反向（MCU 调 Linux）：sketch 里 Bridge.call(...) + .result(out) 读返回值。
   - 关键命令：
       arduino-app-cli app start <id>   # 编译并烧录 sketch + 拉起 python 容器（相当于一键部署）
       arduino-app-cli app logs <id>    # python 侧日志；烧录日志里会出现 openocd / "sketch updated"
       arduino-app-cli app list         # 看 STATUS，running 表示 App 正常
       arduino-app-cli monitor          # 附到 MCU 串口监视器
       arduino-router-cli <method> [args]   # 直接向 router 发 RPC，默认连 /var/run/arduino-router.sock
   - 烧录方式：arduino-cli/remoteocd 通过 SWD（OpenOCD，srst_only）把 sketch 写进 MCU flash，
     地址 0x08100000 / 0x80F0000；不依赖串口，串口只用于运行时 RPC 与日志。
   - 排障要点：
     * /dev/ttyACM0 只有在 MCU 上跑着 sketch 时才会枚举（枚举为 1209:ca01，dmesg 出现 cdc_acm）。
       router 会自动重开该端口，journalctl -u arduino-router 里出现 "Opened serial connection serial=/dev/ttyACM0" 才算链路通。
     * 若 /dev/ttyACM0 不存在，Bridge.call 报 "method xxx not available (2)"；
       此时直接 arduino-app-cli app start <id> 重新烧一遍 sketch 即可（本次就是这样恢复的）。
     * 注意别被外部 USB 串口设备干扰：曾有一块 DM-IMU-L1（VID 6877）抢占了 /dev/ttyACM0，
       router 会把它当 MCU 打开，造成"链路在但没响应"的假象。排查先核对 lsusb。
     * systemd 里 gpioset 的 -c/-t 写法是 libgpiod v2 语法，本机是 v1.6.3 会失败，但配置里
       同时提供了 v1 写法（gpioset 2 47=0 / 95=1）作为兜底，不影响启动。
3.MCU flash 的读取与恢复（SWD 由 MPU 用 linuxgpiod 位翻转，gpiochip2: swdio=70/swclk=71/srst=78）：
   - 整片备份：sudo /opt/openocd/bin/openocd -f /opt/openocd/openocd_gpiod.cfg \
       -c "init; reset halt; dump_image out.bin 0x08000000 0x400000; reset run; shutdown"
     速度约 26KB/s，4MB 约 3 分钟；已备份到 /home/arduino/Robo/mcu-backup/（见其中 README.md）。
   - flash 布局：0x08000000 起为 Arduino/Zephyr bootloader（约 308KB），0x08100000 起为 sketch 镜像。
   - dump 期间 MCU 被 halt，USB CDC 会掉线；完成后执行 arduino-app-cli app start <id> 恢复链路
     （只发 reset run 不一定能让 /dev/ttyACM0 重新枚举）。
4.烧录 PC 上编译好的自研固件（不经过 arduino-app-cli）：
   - 传到板子：scp fw.bin arduino@<board-ip>:/home/arduino/
   - 烧录：sudo /opt/openocd/bin/openocd -f /opt/openocd/openocd_gpiod.cfg \
       -c "init; reset halt" -c "program /home/arduino/fw.bin 0x08000000 verify" \
       -c "reset halt; resume; shutdown"
     .elf 可直接 program（地址从向量表来），.bin 必须给地址。
   - 速度约 26KB/s（SWD 位翻转），500KB 固件约 1~3 分钟。
   - 坑1：不要用 "reset run"，stm32h5x.cfg 在 reset-start 里设 adapter speed，linuxgpiod 不支持，
     会报 "Translation from khz to adapter speed not implemented"；用 reset halt + resume。
   - 坑2：调试 halt 会让 USB CDC 掉线，且 resume 后不会重新枚举（host 已 disconnect，
     设备栈不重新 attach）；烧完必须真复位，或直接重跑 arduino-app-cli app start。
   - 坑3：覆盖 0x08000000 后 arduino-app-cli 无法再部署；回滚刷 mcu-backup/mcu_flash_full.bin。
5.烧录工具 flash_tui.py（/home/arduino/Robo）：curses TUI，扫目录下 .bin/.elf/.hex，
   配地址/校验/复位方式，实时显示 openocd 日志；配置存 flash_tui.json。
   - ./flash_tui.py            # 交互界面（↑↓选择 Tab 切面板 e 编辑 Enter 烧录 s 保存
                               l 看本次日志 t 换主题 Esc 返回/退出，烧完自动回退）
   - ./flash_tui.py --dry-run  # 只打印 openocd 命令
   - 内部用 flash write_image erase + verify_image（不是 program，program 对 .bin 会报 no program headers）。
   - 需要注意：本板 OpenOCD 的 srst 实际不生效，reset 会退化成 halt；烧录后 MCU 不会自动
     重新枚举 USB，需整板断电重启（或对 Zephyr 工程跑 arduino-app-cli app start）。
   配色：TUI 不写任何背景色，直接沿用 shell 终端的默认前景/背景；
   auto 探测顺序 --theme > $COLORFGBG > OSC 11，探测不到就用 neutral（不用 DIM，深浅底都清晰）；
   运行中按 t 可在 dark/light/neutral 间切换，--theme 可固定。