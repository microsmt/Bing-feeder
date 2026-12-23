// ============================================================
//  ESP32-C3 RS485 上位机 (主机) 固件 V26  -2026-1207
//  功能:
//    1. 从 USB 串口读取人工输入的命令 (如 "M600 N12 F4")
//    2. 解析出 N(地址) 和 F(次数/参数)
//    3. 通过 RS485 发给指定地址的从机 (Feeder)
//    4. 等待从机回 ACK ("OK" / "BUSY")
//    5. 失败时自动重试
//    6. 两个指示灯:
//         GPIO8: 运行指示灯, 500ms 周期闪烁
//         GPIO7: 快闪指示灯, 收到 ACK 时快闪 2 下
//  版本: V26
//  相对 V25 改动: 区分 BUSY 和超时, 日志更精确
// ============================================================

#include <Arduino.h>

// ================== 引脚定义 ==================
#define DE_RE_PIN   9          // RS485 收发方向控制: HIGH=发送, LOW=接收
#define LED_PIN     7          // 快闪指示灯 (收到 ACK 时闪)
#define RUN_LED_PIN 8          // 运行指示灯 (500ms 周期闪)

// ================== 串口参数 ==================
#define RS485_BAUD      9600   // RS485 波特率 (与从机一致)
#define RS485_RX_PIN    20     // RS485 接收引脚
#define RS485_TX_PIN    21     // RS485 发送引脚

// 使用 UART0 作为 RS485 串口
HardwareSerial Serial485(0);

// ================== 命令解析结果 ==================
int parsedN = -1;              // 解析出的目标地址 (N 值)
int parsedF = -1;              // 解析出的次数/参数 (F 值)

// ================== GPIO8 运行指示灯 ==================
unsigned long lastRunLedToggle = 0;                  // 上次翻转时刻
const unsigned long RUN_LED_INTERVAL = 250;          // 250ms 翻转 → 500ms 周期
bool runLedState = false;                            // 当前电平状态

// ================== GPIO7 快闪状态机 ==================
bool          flashActive   = false;                 // 是否正在快闪
uint8_t       flashRemain   = 0;                     // 剩余翻转次数 (亮+灭算2次)
bool          flashPhaseOn  = false;                 // 当前是否处于"亮"阶段
unsigned long flashLastTick = 0;                     // 上次翻转时刻
const unsigned long FLASH_INTERVAL = 100;            // 亮/灭各 100ms

// ================== ACK 结果枚举 ==================
// 用于区分"成功"、"从机忙"、"超时无响应"三种结果
enum AckResult {
  ACK_OK,        // 收到 "OK"
  ACK_BUSY,      // 收到 "BUSY"
  ACK_TIMEOUT    // 重试耗尽, 没收到有效 ACK
};

// ============================================================
//  关键函数: 通过 RS485 发送数据, 并等待真正发完再切回接收
// ------------------------------------------------------------
//  为什么需要这个函数:
//    ESP32 的 Serial.flush() 只保证数据写入 UART 硬件 FIFO,
//    不保证最后一个字节已经从 TX 引脚物理发出。
//    如果过早拉低 DE (切回接收), 最后一个字节会被截断,
//    从机收到残缺命令, 导致解析失败或粘包。
//
//  解决办法:
//    1) flush() 等 FIFO 空
//    2) 再按波特率算出发完所有字节所需时间, 加 2ms 余量
//    3) 才拉低 DE
//
//  9600bps 下, 1 字节 = 10 位 / 9600 = 1.0417ms
//  对 "N30 F4\n" (7 字节) 需要约 7.3ms
// ============================================================
static void rs485_send_and_wait(const char* data, size_t len) {
  digitalWrite(DE_RE_PIN, HIGH);         // 切到发送模式
  delayMicroseconds(50);                 // 等收发器方向稳定

  Serial485.write((const uint8_t*)data, len);  // 写数据
  Serial485.flush();                     // 等数据进入 TX FIFO

  // 按波特率算出发完 len 字节所需时间, 再加 2ms 余量
  uint32_t ms = (uint32_t)((len * 10ULL * 1000ULL) / RS485_BAUD) + 2;
  delay(ms);

  digitalWrite(DE_RE_PIN, LOW);          // 切回接收模式
  delayMicroseconds(50);                 // 等收发器方向稳定
}

// ============================================================
//  硬件复位 UART: 彻底清空接收 FIFO
//  每次发送命令前调用, 保证不残留上一次的 ACK 数据
// ============================================================
void resetSerial485() {
  Serial485.end();
  delay(5);
  Serial485.begin(RS485_BAUD, SERIAL_8N1, RS485_RX_PIN, RS485_TX_PIN);
  delay(5);
  while (Serial485.available()) Serial485.read();
}

// ============================================================
//  解析人工输入的命令
//  支持格式: "M600 N12 F4" / "N12 F4" / "n12 f4" 等
//  只提取 N 和 F 两个 token, 其他 token (如 M600) 被忽略
//  返回 true 表示解析成功 (N 和 F 都有效)
// ============================================================
bool parseCommand(String input) {
  parsedN = -1;
  parsedF = -1;
  input.trim();
  if (input.length() == 0) return false;

  int start = 0;
  while (start < (int)input.length()) {
    int spaceIdx = input.indexOf(' ', start);
    String token;
    if (spaceIdx == -1) {
      token = input.substring(start);
      start = input.length();
    } else {
      token = input.substring(start, spaceIdx);
      start = spaceIdx + 1;
    }
    token.trim();
    if (token.length() == 0) continue;

    char c0 = token[0];
    String numPart = token.substring(1);

    bool allDigits = numPart.length() > 0;
    for (size_t i = 0; i < numPart.length(); i++) {
      if (!isDigit(numPart[i])) { allDigits = false; break; }
    }
    if (!allDigits) continue;

    long v = numPart.toInt();
    if (c0 == 'N' || c0 == 'n') {
      if (v < 0 || v > 99) return false;
      parsedN = (int)v;
    } else if (c0 == 'F' || c0 == 'f') {
      if (v < 0 || v > 99) return false;
      parsedF = (int)v;
    }
  }
  return (parsedN != -1 && parsedF != -1);
}

// ============================================================
//  GPIO7 快闪: 启动快闪 (非阻塞)
// ============================================================
void ledFlashStart(uint8_t times) {
  if (times == 0) return;
  flashRemain  = times * 2;
  flashActive  = true;
  flashPhaseOn = true;
  digitalWrite(LED_PIN, HIGH);
  flashLastTick = millis();
}

// ============================================================
//  GPIO7 快闪: 非阻塞刷新状态机
// ============================================================
void updateLedFlash() {
  if (!flashActive) return;
  unsigned long now = millis();
  if (now - flashLastTick >= FLASH_INTERVAL) {
    flashLastTick = now;
    if (flashPhaseOn) {
      digitalWrite(LED_PIN, LOW);
      flashPhaseOn = false;
    } else {
      digitalWrite(LED_PIN, HIGH);
      flashPhaseOn = true;
    }
    flashRemain--;
    if (flashRemain == 0) {
      flashActive = false;
      digitalWrite(LED_PIN, LOW);
    }
  }
}

// ============================================================
//  GPIO8 运行灯: 非阻塞翻转 (500ms 周期)
// ============================================================
void updateRunLed() {
  unsigned long now = millis();
  if (now - lastRunLedToggle >= RUN_LED_INTERVAL) {
    lastRunLedToggle = now;
    runLedState = !runLedState;
    digitalWrite(RUN_LED_PIN, runLedState ? HIGH : LOW);
  }
}

// ============================================================
//  发送命令并等待 ACK (V26: 返回枚举, 区分三种结果)
//  参数:
//    cmd        : 要发送的命令字符串 (不含 \n)
//    timeout_ms : 等待 ACK 的超时时间 (默认 300ms)
//    retries    : 重试次数 (默认 3)
//  返回:
//    ACK_OK      : 收到 "OK"
//    ACK_BUSY    : 收到 "BUSY" (从机忙, 不重试)
//    ACK_TIMEOUT : 重试耗尽, 没收到有效 ACK
// ============================================================
AckResult sendCommandWithAck(const char* cmd, uint32_t timeout_ms = 300, uint8_t retries = 3) {
  for (uint8_t attempt = 0; attempt < retries; attempt++) {
    resetSerial485();

    // 组装发送内容 (末尾加 \n, 一次性发送, 保证不粘包)
    char txbuf[32];
    int n = snprintf(txbuf, sizeof(txbuf), "%s\n", cmd);
    if (n <= 0 || n >= (int)sizeof(txbuf)) {
      Serial.println("[ERROR] cmd too long");
      return ACK_TIMEOUT;
    }

    rs485_send_and_wait(txbuf, (size_t)n);

    // ---- 读应答: 逐字节读到 '\n' 或超时 ----
    uint32_t startTime = millis();
    String response = "";
    bool gotLine = false;

    while (millis() - startTime < timeout_ms) {
      while (Serial485.available()) {
        char c = Serial485.read();
        if (c == '\r') continue;
        if (c == '\n') { gotLine = true; break; }
        if (response.length() < 64) response += c;
      }
      if (gotLine) break;
      updateRunLed();
      updateLedFlash();
    }

    // 清掉残余
    while (Serial485.available()) Serial485.read();

    response.trim();
    String upper = response;
    upper.toUpperCase();

    // ---- 严格判定 ----
    if (upper == "OK") {
      Serial.println("[ACK] OK");
      ledFlashStart(2);
      return ACK_OK;
    }
    if (upper == "BUSY") {
      // 从机忙: 直接返回, 不重试
      return ACK_BUSY;
    }

    // 其他情况: 打印警告, 准备重试
    Serial.printf("[WARN] No valid ACK, attempt %d/%d, resp=[%s]\n",
                  attempt + 1, retries, response.c_str());

    delay(150);
  }
  // 重试耗尽
  return ACK_TIMEOUT;
}

// ============================================================
//  setup: 初始化
// ============================================================
void setup() {
  Serial.begin(115200);
  Serial485.begin(RS485_BAUD, SERIAL_8N1, RS485_RX_PIN, RS485_TX_PIN);

  pinMode(DE_RE_PIN, OUTPUT);
  digitalWrite(DE_RE_PIN, LOW);

  pinMode(LED_PIN, OUTPUT);
  digitalWrite(LED_PIN, LOW);

  pinMode(RUN_LED_PIN, OUTPUT);
  digitalWrite(RUN_LED_PIN, LOW);
  lastRunLedToggle = millis();

  delay(100);
  resetSerial485();

  Serial.println("ESP32-C3 RS485 Master Ready V26");
  Serial.println("Send command like: N12 F4");
}

// ============================================================
//  loop: 主循环
//  1. 刷新两个指示灯
//  2. 如果 USB 串口有输入, 解析并发送命令
//  3. 根据 AckResult 打印精确结果
// ============================================================
void loop() {
  updateRunLed();
  updateLedFlash();

  if (Serial.available() > 0) {
    String input = Serial.readStringUntil('\n');
    input.trim();
    if (input.length() == 0) return;

    Serial.print("Received: ");
    Serial.println(input);

    if (parseCommand(input)) {
      char cmd[24];
      snprintf(cmd, sizeof(cmd), "N%d F%d", parsedN, parsedF);
      Serial.print("Sending command: ");
      Serial.println(cmd);

      AckResult r = sendCommandWithAck(cmd);

      if (r == ACK_OK) {
        Serial.println("Command executed successfully.");
      } else if (r == ACK_BUSY) {
        Serial.println("Command failed: device busy (Feeder is running).");
      } else {
        Serial.println("Command failed: no ACK (timeout).");
      }
    } else {
      Serial.println("Parse error: invalid N/F.");
    }
  }
}
