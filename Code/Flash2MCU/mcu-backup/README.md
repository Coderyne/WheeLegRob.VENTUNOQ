# MCU flash 备份（Ventuno Q / STM32H5F5）

备份时间: 2026-11-17 19:46
固件内容: Arduino Zephyr bootloader + examples:blink sketch

## 文件

| 文件 | 大小 | 说明 |
|---|---|---|
| mcu_flash_full.bin | 4194304 (4MB) | 整片 flash 0x08000000-0x083FFFFF |
| bootloader_0x08000000_308K.bin | 315392 | 0x08000000-0x0804CFFF bootloader |
| app_0x08100000_92K.bin | 94208 | 0x08100000-0x08116FFF sketch 镜像 |

sha256:
- full:       7943af189fd592de60538923c3154a8a731260fc7032407312abe48538c5e846
- bootloader: 40cb594a923e52a295d0c56d3ca605009d1cfb45d55a6caaf96653c881d9dda5
- app:        966e776a82ac7e62655483ade6bee5ba14e7f4c9c30517072430fd7eaa31cef4

## 读取方式（只读，不影响固件）

SWD 由 MPU 用 linuxgpiod 位翻转驱动（gpiochip2: swdio=70, swclk=71, srst=78），
配置文件 /opt/openocd/openocd_gpiod.cfg：

    sudo /opt/openocd/bin/openocd -f /opt/openocd/openocd_gpiod.cfg \
      -c "init; reset halt; dump_image out.bin 0x08000000 0x400000; reset run; shutdown"

约 26 KB/s，整片 4MB 约 3 分钟。dump 期间 MCU 被 halt，USB 会掉线；
dump 完用 arduino-app-cli app start <id> 即可恢复（reset run 单独执行不一定能让 CDC 重新枚举）。

## 恢复方式

只恢复应用（推荐，保留 bootloader）：

    sudo /opt/openocd/bin/openocd -f /opt/openocd/openocd_gpiod.cfg \
      -c "init; reset halt; flash write_image erase app_0x08100000_92K.bin 0x08100000 bin; reset run; shutdown"

整片恢复（含 bootloader，慎用）：

    sudo /opt/openocd/bin/openocd -f /opt/openocd/openocd_gpiod.cfg \
      -c "init; reset halt; flash write_image erase mcu_flash_full.bin 0x08000000 bin; reset run; shutdown"

恢复后执行 arduino-app-cli app start <app-id> 让 router 重新打开 /dev/ttyACM0。
