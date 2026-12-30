#include <Arduino.h>
#include <Wire.h>
#include <U8g2lib.h>
#include <XboxSeriesXControllerESP32_asukiaaa.hpp>

// Required to replace with your xbox address
// 需要在此替换成自己的手柄蓝牙MAC地址
XboxSeriesXControllerESP32_asukiaaa::Core
    xboxController("89:19:37:2d:7a:fc");
// 65e656890bd1
// f0cf29217daf
// 8919372d7afc

// 0.42" SSD1306 72x40 OLED：SDA=GPIO5, SCL=GPIO6
U8G2_SSD1306_72X40_ER_F_HW_I2C u8g2(U8G2_R0, /* reset=*/U8X8_PIN_NONE);

// 状态指示灯：GPIO8；连接时常亮，断连时快速闪烁（若为低电平点亮，交换 LED_ON/LED_OFF）
static const uint8_t LED_PIN = 8;
static const uint8_t LED_ON = LOW;
static const uint8_t LED_OFF = HIGH;

String xbox_string()
{
  String str = String(xboxController.xboxNotif.btnY) + "," +
               String(xboxController.xboxNotif.btnX) + "," +
               String(xboxController.xboxNotif.btnB) + "," +
               String(xboxController.xboxNotif.btnA) + "," +
               String(xboxController.xboxNotif.btnLB) + "," +
               String(xboxController.xboxNotif.btnRB) + "," +
               String(xboxController.xboxNotif.btnSelect) + "," +
               String(xboxController.xboxNotif.btnStart) + "," +
               String(xboxController.xboxNotif.btnXbox) + "," +
               String(xboxController.xboxNotif.btnShare) + "," +
               String(xboxController.xboxNotif.btnLS) + "," +
               String(xboxController.xboxNotif.btnRS) + "," +
               String(xboxController.xboxNotif.btnDirUp) + "," +
               String(xboxController.xboxNotif.btnDirRight) + "," +
               String(xboxController.xboxNotif.btnDirDown) + "," +
               String(xboxController.xboxNotif.btnDirLeft) + "," +
               String(xboxController.xboxNotif.joyLHori) + "," +
               String(xboxController.xboxNotif.joyLVert) + "," +
               String(xboxController.xboxNotif.joyRHori) + "," +
               String(xboxController.xboxNotif.joyRVert) + "," +
               String(xboxController.xboxNotif.trigLT) + "," +
               String(xboxController.xboxNotif.trigRT) + "\n";
  return str;
};

void xbox_string_format(uint8_t *data)
{
  bool btnA = xboxController.xboxNotif.btnA;
  bool btnB = xboxController.xboxNotif.btnB;
  bool btnX = xboxController.xboxNotif.btnX;
  bool btnY = xboxController.xboxNotif.btnY;
  bool btnLB = xboxController.xboxNotif.btnLB;
  bool btnRB = xboxController.xboxNotif.btnRB;
  bool btnXbox = xboxController.xboxNotif.btnXbox;

  // 获取摇杆和扳机的值，中心为0
  // -100 - 100范围内 向上为正 向右为正
  int joyL_X = (int)(((float)xboxController.xboxNotif.joyLHori - 32768.0) / 32768.0 * 100.0);
  int joyL_Y = -(int)(((float)xboxController.xboxNotif.joyLVert - 32768.0) / 32768.0 * 100.0);
  int joyR_X = (int)(((float)xboxController.xboxNotif.joyRHori - 32768.0) / 32768.0 * 100.0);
  int joyR_Y = -(int)(((float)xboxController.xboxNotif.joyRVert - 32768.0) / 32768.0 * 100.0);
  int trig_L = (int)(((float)xboxController.xboxNotif.trigLT) / 1023.0 * 100.0);
  int trig_R = (int)(((float)xboxController.xboxNotif.trigRT) / 1023.0 * 100.0);

  //包头
  uint8_t header[2] = {0x07, 0x21};

  data[0] = header[0];
  data[1] = header[1];
  data[2] = (uint8_t)(joyL_X) + 128;
  data[3] = (uint8_t)(joyL_Y) + 128;
  data[4] = (uint8_t)(joyR_X) + 128;
  data[5] = (uint8_t)(joyR_Y) + 128;
  data[6] = (uint8_t)(trig_L);
  data[7] = (uint8_t)(trig_R);
  data[8] = (btnA << 0) | (btnLB << 1) | (btnRB << 2) | (btnXbox << 3);
  data[9] = (btnB << 0) | (btnX << 1) | (btnY << 2);
  // 校验和：对前10个字节求和后取低8位
  uint16_t checksum = 0;
  for (int i = 0; i < 10; ++i)
  {
    checksum += data[i];
  }
  data[10] = (uint8_t)(checksum & 0xFF);
}

void uart_feedback()
{
  uint8_t data[11];
  xbox_string_format(data);
  Serial1.write(data, sizeof(data));
}

// 断连时发送全 0 帧：摇杆居中(0x80)，扳机/按键为 0，用于通知接收端断开
void uart_feedback_disconnected()
{
  uint8_t data[11];
  data[0] = 0x07;
  data[1] = 0x21;
  data[2] = 0x80;
  data[3] = 0x80;
  data[4] = 0x80;
  data[5] = 0x80;
  data[6] = 0x00;
  data[7] = 0x00;
  data[8] = 0x00;
  data[9] = 0x00;
  // 校验和：对前10个字节求和后取低8位
  uint16_t checksum = 0;
  for (int i = 0; i < 10; ++i)
  {
    checksum += data[i];
  }
  data[10] = (uint8_t)(checksum & 0xFF);
  Serial1.write(data, sizeof(data));
}

// Serial1 接收帧解析：检测包头 0x07 0x21 时触发振动
static uint8_t rxState = 0;
static unsigned long vibrationTriggeredAt = 0;
static const unsigned long vibrationCooldownMs = 300;

void triggerVibration()
{
  unsigned long now = millis();
  if (now - vibrationTriggeredAt < vibrationCooldownMs) return;
  vibrationTriggeredAt = now;

  XboxSeriesXHIDReportBuilder_asukiaaa::ReportBase repo;
  repo.setAllOff();
  repo.v.select.shake = true;
  repo.v.select.center = true;
  repo.v.power.shake = 50;
  repo.v.power.center = 50;
  repo.v.timeActive = 25;   // 250ms
  repo.v.timeSilent = 0;
  repo.v.countRepeat = 0;
  xboxController.writeHIDReport(repo);
}

void serial1_onReceive()
{
  while (Serial1.available()) {
    uint8_t byte = Serial1.read();
    if (rxState == 0 && byte == 0x07) {
      rxState = 1;
    } else if (rxState == 1 && byte == 0x21) {
      rxState = 0;
      triggerVibration();
    } else {
      rxState = 0;
    }
  }
}

/*
支持四种振动模式
left：上左电机动
right：上右电机动
center：下左电机和下右电机一起动，频率高力量小
shake：下左电机和下右电机一起动，频率低力量大

测试结果：
四种模式都可以调振动力度
下左电机和下右电机是绑定的，只能一起动，但是提供了两种振动模式，个人猜测是两种模式的原理是给电机不同的电压
可以随意搭配使用，但center和shake一起用的话执行的应该是shake
*/

// 配置参考
// repo.v.select.center = 0;
// repo.v.select.left = 0;
// repo.v.select.right = 0;
// repo.v.select.shake = 0;
// repo.v.power.center = 0; // x% power
// repo.v.power.left = 0;
// repo.v.power.right = 30;
// repo.v.power.shake = 0;
// repo.v.timeActive = 0; // 振动 x/100 秒，最大2.56秒(uint8_t)
// repo.v.timeSilent = 0;   // 静止 x/100 秒
// repo.v.countRepeat = 0;  // 循环次数 x+1

// 官方例程
void demoVibration()
{
  XboxSeriesXHIDReportBuilder_asukiaaa::ReportBase repo;
  Serial.println("full power for 1 sec");
  xboxController.writeHIDReport(repo);
  delay(2000);

  repo.v.select.center = true;
  repo.v.select.left = false;
  repo.v.select.right = false;
  repo.v.select.shake = false;
  repo.v.power.center = 30; // 30% power
  Serial.println("run center 30\% power in half second");
  xboxController.writeHIDReport(repo);
  delay(2000);

  repo.v.select.center = false;
  repo.v.select.left = true;
  repo.v.power.left = 30;
  Serial.println("run left 30\% power in half second");
  xboxController.writeHIDReport(repo);
  delay(2000);

  repo.v.select.left = false;
  repo.v.select.right = true;
  repo.v.power.right = 30;
  Serial.println("run right 30\% power in half second");
  xboxController.writeHIDReport(repo);
  delay(2000);

  repo.v.select.right = false;
  repo.v.select.shake = true;
  repo.v.power.shake = 30;
  Serial.println("run shake 30\% power in half second");
  xboxController.writeHIDReport(repo);
  delay(2000);

  repo.v.select.shake = false;
  repo.v.select.center = true;
  repo.v.power.center = 50;
  repo.v.timeActive = 20;
  repo.v.timeSilent = 20;
  repo.v.countRepeat = 2;
  Serial.println("run center 50\% power in 0.2 sec 3 times");
  xboxController.writeHIDReport(repo);
  delay(2000);
}

// 振动反馈，根据扳机按压力度调整振动力度
void demoVibration_2()
{
  XboxSeriesXHIDReportBuilder_asukiaaa::ReportBase repo;
  static uint16_t TrigMax = XboxControllerNotificationParser::maxTrig;
  String str_1;
  repo.setAllOff();
  repo.v.select.left = true;
  repo.v.select.right = true;
  repo.v.power.left = (uint8_t)((float)xboxController.xboxNotif.trigLT / (float)TrigMax * 100);
  repo.v.power.right = (uint8_t)((float)xboxController.xboxNotif.trigRT / (float)TrigMax * 100);
  repo.v.timeActive = 50;
  xboxController.writeHIDReport(repo);
  str_1 = String(repo.v.power.left) + "," + String(repo.v.power.right) + "\n";

  Serial.print(str_1);
  delay(50);
}

//检测是否有按键被按下，或者摇杆被移动，或扳机被按下
bool isPress()
{
  if (xboxController.xboxNotif.btnY || xboxController.xboxNotif.btnX || xboxController.xboxNotif.btnB || xboxController.xboxNotif.btnA ||
      xboxController.xboxNotif.btnLB || xboxController.xboxNotif.btnRB || xboxController.xboxNotif.btnSelect || xboxController.xboxNotif.btnStart ||
      xboxController.xboxNotif.btnXbox || xboxController.xboxNotif.btnShare || xboxController.xboxNotif.btnLS || xboxController.xboxNotif.btnRS ||
      xboxController.xboxNotif.btnDirUp || xboxController.xboxNotif.btnDirRight || xboxController.xboxNotif.btnDirDown || xboxController.xboxNotif.btnDirLeft ||
      xboxController.xboxNotif.joyLHori != 32768 || xboxController.xboxNotif.joyLVert != 32767 ||
      xboxController.xboxNotif.joyRHori != 32768 || xboxController.xboxNotif.joyRVert != 32767 ||
      xboxController.xboxNotif.trigLT != 0 || xboxController.xboxNotif.trigRT != 0)
  {
    return true;
  }
  else
  {
    return false;
  }
}

// ===== 0.42" OLED 连接状态显示 =====
enum class LinkState : uint8_t
{
  Connected,
  Waiting,
  Stalled,
  Disconnected
};

void displayBegin()
{
  Wire.begin(5, 6, 400000); // SDA=GPIO5, SCL=GPIO6
  u8g2.begin();
}

// 12x16 蓝牙图标位图（U8g2 XBM：逐行、每行 2 字节、LSB 在左）
static const uint8_t bluetoothIconBits[] = {
    0x40, 0x00, 0xC0, 0x00, 0xC0, 0x01, 0xC6, 0x03,
    0xCC, 0x07, 0xD8, 0x03, 0xF0, 0x01, 0xE0, 0x00,
    0xE0, 0x00, 0xF0, 0x01, 0xD8, 0x03, 0xCC, 0x07,
    0xC6, 0x03, 0xC0, 0x01, 0xC0, 0x00, 0x40, 0x00,
};

// 绘制 12x16 蓝牙图标：(x,y) 为左上角；connected=false 时叠加斜杠表示断开
void drawBluetoothIcon(int x, int y, bool connected)
{
  u8g2.drawXBMP(x, y, 12, 16, bluetoothIconBits);
  if (!connected)
  {
    u8g2.drawLine(x, y + 15, x + 11, y); // 断开：叠加斜杠
  }
}

void displayStatus(LinkState state, unsigned long ageMs, uint8_t failCount,
                   uint8_t battery)
{
  const char *label;
  switch (state)
  {
  case LinkState::Connected:
    label = "CONNECTED";
    break;
  case LinkState::Waiting:
    label = "WAITING";
    break;
  case LinkState::Stalled:
    label = "STALLED";
    break;
  default:
    label = "DISCONN";
    break;
  }

  char buf[16];
  u8g2.clearBuffer();
  u8g2.setFont(u8g2_font_6x10_tf);

  // 左上角蓝牙图标：仅当 BLE 链路处于连接状态时显示为"已连接"
  bool linked = (state == LinkState::Connected || state == LinkState::Waiting);
  drawBluetoothIcon(0, 0, linked);

  // 状态文字避开左侧图标
  u8g2.drawStr(13, 11, label);

  if (state == LinkState::Connected || state == LinkState::Stalled)
  {
    snprintf(buf, sizeof(buf), "age:%lums", ageMs);
  }
  else
  {
    snprintf(buf, sizeof(buf), "no data");
  }
  u8g2.drawStr(0, 24, buf);

  snprintf(buf, sizeof(buf), "f:%u b:%u%%", failCount, battery);
  u8g2.drawStr(0, 36, buf);

  u8g2.sendBuffer();
}

// 状态指示灯：连接常亮，断连快速闪烁（约 5Hz）
void updateLed(bool connected)
{
  if (connected)
  {
    digitalWrite(LED_PIN, LED_ON);
  }
  else
  {
    digitalWrite(LED_PIN, (millis() % 200) < 100 ? LED_ON : LED_OFF);
  }
}

// 数据停滞看门狗：已连接但超过该时间未收到新手柄通知，视为断连并触发保护
static const unsigned long notificationTimeoutMs = 250;  // 判定停滞的时间阈值
static const unsigned long stallRestartMs = 30000;        // 停滞持续超过此时长仍无恢复则重启
static unsigned long connectedSinceMs = 0;               // 进入连接状态的时刻
static bool prevConnected = false;                       // 上一轮的连接状态
static bool stallDisconnectRequested = false;            // 本次停滞是否已触发断开

void setup()
{
  Serial.begin(921600); //DEBUG
  Serial1.begin(115200, SERIAL_8N1, 20, 21); // RX, TX
  Serial.println("Starting NimBLE Client");
  pinMode(LED_PIN, OUTPUT);
  digitalWrite(LED_PIN, LED_OFF);
  displayBegin();
  xboxController.begin();
}

void loop()
{
  delay(10);
  xboxController.onLoop();

  bool connected = xboxController.isConnected();
  if (connected && !prevConnected)
  {
    connectedSinceMs = millis();
  }
  prevConnected = connected;

  // 已连接但长时间收不到新手柄通知 -> 视为数据停滞，等价于断连
  unsigned long sinceNotif = millis() - xboxController.getReceiveNotificationAt();
  bool stalled = connected &&
                 sinceNotif > notificationTimeoutMs &&
                 (millis() - connectedSinceMs) > notificationTimeoutMs;
  if (!stalled)
  {
    stallDisconnectRequested = false;
  }

  if (stalled)
  {
    // 数据停滞：先按断连处理，输出全 0 帧
    uart_feedback_disconnected();
    // 主动断开当前连接，触发驱动自动重连（即既有断连保护流程）
    if (!stallDisconnectRequested)
    {
      stallDisconnectRequested = true;
      xboxController.disconnect();
    }
    // 长时间停滞仍未恢复，重启兜底
    if (sinceNotif > stallRestartMs)
    {
      ESP.restart();
    }
  }
  else if (connected)
  {
    if (xboxController.isWaitingForFirstNotification())
    {
      Serial.println("waiting for first notification");
    }
    else
    {
      uart_feedback();
      serial1_onReceive();

      // 通过 USB 调试串口打印手柄数据（10Hz 节流，避免高频 String 拼接）
      static unsigned long lastPrintMs = 0;
      if (millis() - lastPrintMs >= 20)
      {
        lastPrintMs = millis();
        Serial.print(xbox_string());
      }

      if (isPress())
      {
        // uart_feedback();
      }

      // demoVibration();
      // demoVibration_2();
    }
  }
  else
  {
    Serial.println("not connected");
    uart_feedback_disconnected();
    if (xboxController.getCountFailedConnection() > 2)
    {
      ESP.restart();
    }
  }

  // 刷新 OLED：状态变化时立即刷新，否则每 200ms 刷新一次
  static unsigned long lastDisplayMs = 0;
  static LinkState lastState = LinkState::Disconnected;
  LinkState state = LinkState::Connected;
  if (stalled)
  {
    state = LinkState::Stalled;
  }
  else if (!connected)
  {
    state = LinkState::Disconnected;
  }
  else if (xboxController.isWaitingForFirstNotification())
  {
    state = LinkState::Waiting;
  }
  if (state != lastState || millis() - lastDisplayMs >= 200)
  {
    lastState = state;
    lastDisplayMs = millis();
    unsigned long age = connected ? sinceNotif : 0;
    displayStatus(state, age, xboxController.getCountFailedConnection(),
                  xboxController.battery);
  }

  // 状态指示灯：链路正常时常亮，断连/停滞时快速闪烁
  bool linkUp = (state == LinkState::Connected || state == LinkState::Waiting);
  updateLed(linkUp);
}
