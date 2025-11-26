#include <Wire.h>
#include <MPU6050.h>
#include <Adafruit_NeoPixel.h>
#include <WiFi.h>
#include <EEPROM.h>

#define LED_PIN 4
#define LED_COUNT 50
#define WIFI_SCAN_INTERVAL 10000
#define BIT_DURATION 10
#define MIN_BRIGHTNESS 0.5
#define EEPROM_SIZE 8192

MPU6050 mpu;
Adafruit_NeoPixel strip(LED_COUNT, LED_PIN, NEO_GRB + NEO_KHZ800);

// ============ 灯效参数 ============
float pos = LED_COUNT / 2.0;
float velocity = 0.0;
float smoothAccel = 0.0;
float friction = 0.96;
float springStrength = 0.015;
float maxVelocity = 1.5;
bool isMoving = false;
unsigned long lastMotionTime = 0;

// ============ 姿态与加速度 ============
float lastPitch = 0, lastRoll = 0;
float smoothAccX = 0, smoothAccY = 0, smoothAccZ = 0;

// ============ WiFi 编码 ============
unsigned long lastWiFiScan = 0;
String encodedBits = "101010";
int bitIndex = 0;
unsigned long lastBitTime = 0;
TaskHandle_t wifiTaskHandle;

// ============ 串口输出定时 ============
unsigned long lastSerialOutput = 0;
const unsigned long SERIAL_INTERVAL = 200;

// 【新增】SSID 自动打印定时器
unsigned long lastSSIDPrint = 0;
const unsigned long SSID_PRINT_INTERVAL = 60000; // 60秒

// ============ 静置动画参数 ============
unsigned long pauseUntil = 0;
int dir = 1;
int speedDelay = 50;

// ============ 颜色过渡 ============
int currentR = 0, currentG = 200, currentB = 200;
int targetR = 0, targetG = 200, targetB = 200;
int startR, startG, startB;
unsigned long colorTransitionStart = 0;
bool colorTransitionActive = false;
const unsigned long COLOR_TRANSITION_DURATION = 2000;

// ============ EEPROM 存储 ============
String knownSSIDs = ""; // 内存中累积的、不重复的历史 SSID 列表
int eepromWritePointer = 0;
bool eepromFull = false;

// ============ 分裂效果状态 ============
bool splitActive = false;
unsigned long splitEndTime = 0;
int splitCount = 0;
float splitPositions[3] = {0.0, 0.0, 0.0};
float splitVelocities[3] = {0.0, 0.0, 0.0};
float splitFrictions[3] = {0.0, 0.0, 0.0};
unsigned long splitStartTime = 0;
unsigned long splitDuration = 0;
unsigned long lastStrongMotionTime = 0; // 记录最后一次强运动时间
bool merging = false; // 是否正在合并
float mergeProgress[3] = {0.0, 0.0, 0.0}; // 合并进度

// ---------- 从 EEPROM 读取（修改后：不清除内存，仅追加和去重） ----------
void loadSSIDsFromEEPROM() {
  // knownSSIDs = ""; // 【已删除】不再清空，实现累积效果
  eepromWritePointer = 0;
  eepromFull = false;
  
  // 读取指针位置（存储在EEPROM开头4个字节）
  for (int i = 0; i < 4; i++) {
    eepromWritePointer |= (EEPROM.read(i) << (i * 8));
  }
  
  // 如果指针为0或超出范围，说明是第一次使用或数据无效
  if (eepromWritePointer < 4 || eepromWritePointer >= EEPROM_SIZE) {
    eepromWritePointer = 4; // 从第4个字节开始存储数据
    Serial.println("[EEPROM Loaded SSIDs] None (New Start)");
    return;
  }
  
  int readPos = 4;
  String tempSSIDs = "";
  int consecutiveNulls = 0;
  String eePromSSIDs = ""; // 临时变量，用于保存从 EEPROM 中读取到的所有 SSID
  
  // 从指针位置开始读取，实现循环读取
  for (int i = 0; i < EEPROM_SIZE - 4; i++) {
    int addr = (readPos + i) % (EEPROM_SIZE - 4) + 4;
    char c = (char)EEPROM.read(addr);
    
    if (c == 0 || (uint8_t)c == 0xFF) {
      consecutiveNulls++;
      if (consecutiveNulls > 10) break; // 连续多个空字符认为数据结束
      continue;
    }
    
    consecutiveNulls = 0;
    if (c == ',') {
      String ssid = tempSSIDs;
      tempSSIDs = "";
      // 从 EEPROM 中读取到的 SSID 追加到临时列表中
      if (ssid.length() > 0 && eePromSSIDs.indexOf(ssid + ",") == -1) {
        eePromSSIDs += ssid + ",";
      }
    } else {
      tempSSIDs += c;
    }
  }
  
  // 处理最后一个SSID
  if (tempSSIDs.length() > 0 && eePromSSIDs.indexOf(tempSSIDs + ",") == -1) {
    eePromSSIDs += tempSSIDs + ",";
  }

  // 【新增逻辑】将 EEPROM 中读取的 SSID 合并到内存的 knownSSIDs 中
  // 仅在 knownSSIDs 中不存在时才添加，确保内存中的 knownSSIDs 是 EEPROM 的超集
  int lastIndex = 0;
  for (int i = 0; i < eePromSSIDs.length(); i++) {
    if (eePromSSIDs[i] == ',') {
      String ssid = eePromSSIDs.substring(lastIndex, i);
      if (ssid.length() > 0 && knownSSIDs.indexOf(ssid + ",") == -1) {
        knownSSIDs += ssid + ",";
      }
      lastIndex = i + 1;
    }
  }

  // 打印启动时的加载结果
  Serial.println("[EEPROM Loaded SSIDs]");
  if (eePromSSIDs.length() == 0) Serial.println("None");
  else Serial.println(eePromSSIDs);
}

// ---------- 保存到 EEPROM ----------
void saveSSIDsToEEPROM(const String &ssid) {
  if (ssid.length() == 0) return;
  
  // 检查是否已存在于内存的 knownSSIDs 中
  if (knownSSIDs.indexOf(ssid + ",") != -1) return;
  
  // 添加到内存中的列表 (确保内存列表累积)
  knownSSIDs += ssid + ",";
  
  // 写入EEPROM (循环写入)
  for (int i = 0; i < ssid.length(); i++) {
    EEPROM.write(eepromWritePointer, ssid[i]);
    eepromWritePointer++;
    
    // 如果到达末尾，回到开始位置（跳过前4字节的指针存储区）
    if (eepromWritePointer >= EEPROM_SIZE) {
      eepromWritePointer = 4;
      eepromFull = true;
    }
  }
  
  // 写入分隔符
  EEPROM.write(eepromWritePointer, ',');
  eepromWritePointer++;
  
  if (eepromWritePointer >= EEPROM_SIZE) {
    eepromWritePointer = 4;
    eepromFull = true;
  }
  
  // 保存当前指针位置到前4个字节
  for (int i = 0; i < 4; i++) {
    EEPROM.write(i, (eepromWritePointer >> (i * 8)) & 0xFF);
  }
  
  EEPROM.commit();
}

// ---------- 添加去重 SSID ----------
void addUniqueSSID(const String &ssid) {
  if (ssid.length() == 0) return;
  saveSSIDsToEEPROM(ssid);
}

// ---------- 生成编码字符串 ----------
String generateEncodedBitsFromEEPROM() {
  if (knownSSIDs.length() == 0) return "101010";

  String parts[20]; // 增加数组大小以容纳更多SSID
  int count = 0;
  int lastIndex = 0;
  for (int i = 0; i < knownSSIDs.length(); i++) {
    if (knownSSIDs[i] == ',') {
      parts[count++] = knownSSIDs.substring(lastIndex, i);
      lastIndex = i + 1;
      if (count >= 20) break; // 增加最大数量
    }
  }

  if (count == 0) return "101010";

  String chosen = "";
  int groupCount = random(2, 4);
  for (int i = 0; i < groupCount; i++) {
    String s = parts[random(0, count)];
    if (s.length() > 6) s = s.substring(0, 6);
    chosen += s;
  }

  String bits = "";
  for (int i = 0; i < chosen.length(); i++) {
    byte c = chosen[i];
    for (int b = 7; b >= 0; b--) bits += ((c >> b) & 1) ? '1' : '0';
  }
  return bits;
}

// ---------- 异步 WiFi 扫描任务 ----------
void wifiScanTask(void *parameter) {
  for (;;) {
    WiFi.scanDelete();
    int n = WiFi.scanNetworks(false, true);

    // ✅ 一行打印扫描结果
    String scanLine = "scan result: ";
    if (n == 0) {
      scanLine += "No WiFi Found";
    } else {
      for (int i = 0; i < n; i++) {
        String ssid = WiFi.SSID(i);
        scanLine += ssid;
        if (i < n - 1) scanLine += ", ";
        addUniqueSSID(ssid); // 写入 EEPROM 并添加到内存累积列表
      }
    }
    Serial.println(scanLine);

    encodedBits = generateEncodedBitsFromEEPROM();
    bitIndex = 0;
    lastBitTime = millis();

    vTaskDelay(WIFI_SCAN_INTERVAL / portTICK_PERIOD_MS);
  }
}

// ---------- 初始化 ----------
void setup() {
  Serial.begin(115200);
  Wire.begin();
  mpu.initialize();
  strip.begin();
  strip.show();
  strip.setBrightness(180);

  EEPROM.begin(EEPROM_SIZE);
  loadSSIDsFromEEPROM(); // 在启动时加载 EEPROM 中的数据到 knownSSIDs 中
  
  // 初始化SSID打印定时器
  lastSSIDPrint = millis(); 

  if (mpu.testConnection()) Serial.println("MPU6050 OK");
  else Serial.println("MPU6050 Fail");

  WiFi.mode(WIFI_STA);
  WiFi.disconnect();
  delay(100);
  xTaskCreatePinnedToCore(wifiScanTask, "wifiScanTask", 4096, NULL, 1, &wifiTaskHandle, 0);
}

// ---------- 更新颜色过渡 ----------
void updateColorTransition() {
  if (!colorTransitionActive) return;
  unsigned long elapsed = millis() - colorTransitionStart;
  float t = min(1.0f, (float)elapsed / COLOR_TRANSITION_DURATION);
  currentR = startR + (targetR - startR) * t;
  currentG = startG + (targetG - startG) * t;
  currentB = startB + (targetB - startB) * t;
  if (t >= 1.0f) colorTransitionActive = false;
}

void startColorTransition(int r, int g, int b) {
  startR = currentR; startG = currentG; startB = currentB;
  targetR = r; targetG = g; targetB = b;
  colorTransitionStart = millis();
  colorTransitionActive = true;
}

// ---------- 更新分裂光点物理 ----------
void updateSplitParticles(float mainAccel) {
  if (!splitActive) return;
  
  unsigned long now = millis();
  
  for (int i = 0; i < splitCount; i++) {
    if (merging && mergeProgress[i] >= 1.0) {
      continue; // 这个光点已经完成合并
    }
    
    if (merging) {
      // 合并模式：向主光点移动
      mergeProgress[i] += 0.02; // 合并速度
      mergeProgress[i] = constrain(mergeProgress[i], 0.0, 1.0);
      
      // 线性插值到主光点位置
      float startPos = splitPositions[i];
      splitPositions[i] = startPos + (pos - startPos) * mergeProgress[i];
      
    } else {
      // 正常分裂模式物理
      float particleFriction = splitFrictions[i];
      float particleSpring = 0.025 + (i * 0.01); // 增大弹性差异
      
      // 应用主加速度加上各自的随机扰动（增大差异）
      float particleAccel = mainAccel * (0.7 + (i * 0.15)) + sin(now * 0.015 + i * 100) * 0.05;
      
      // 向中心点的弹性力
      float springToCenter = (pos - splitPositions[i]) * particleSpring * 0.3; // 减小向心力，让光点更自由
      
      // 更新速度和位置
      splitVelocities[i] += particleAccel + springToCenter;
      splitVelocities[i] *= particleFriction;
      splitVelocities[i] = constrain(splitVelocities[i], -maxVelocity * 1.2, maxVelocity * 1.2); // 增大速度范围
      splitPositions[i] += splitVelocities[i];
      
      // 边界处理
      if (splitPositions[i] <= 0) {
        splitPositions[i] = 0;
        splitVelocities[i] = -splitVelocities[i] * 0.5; // 减小反弹
      } else if (splitPositions[i] >= LED_COUNT - 1) {
        splitPositions[i] = LED_COUNT - 1;
        splitVelocities[i] = -splitVelocities[i] * 0.5;
      }
    }
  }
  
  // 检查是否所有光点都完成合并
  if (merging) {
    bool allMerged = true;
    for (int i = 0; i < splitCount; i++) {
      if (mergeProgress[i] < 1.0) {
        allMerged = false;
        break;
      }
    }
    if (allMerged) {
      splitActive = false;
      merging = false;
    }
  }
}

// ---------- 开始合并过程 ----------
void startMerging() {
  if (!splitActive || merging) return;
  
  merging = true;
  for (int i = 0; i < splitCount; i++) {
    mergeProgress[i] = 0.0;
  }
}

// ---------- 打印累积历史 SSID 列表（修改为单行格式） ----------
void printCumulativeSSIDs() {
  Serial.print("[SSID_LIST_START]");
  if (knownSSIDs.length() == 0) {
    Serial.print("None");
  } else {
    // 移除末尾多余的逗号（如果有的话）
    String printableSSIDs = knownSSIDs;
    if (printableSSIDs.endsWith(",")) {
      printableSSIDs.remove(printableSSIDs.length() - 1);
    }
    Serial.print(printableSSIDs);
  }
  Serial.println("[SSID_LIST_END]");
}

// ---------- 主循环 ----------
void loop() {
  unsigned long now = millis();
  updateColorTransition();

  // 【修改点 1】处理串口命令（调用新的累积打印函数）
  if (Serial.available()) {
    String cmd = Serial.readStringUntil('\n');
    cmd.trim();
    if (cmd == "Gen") {
      printCumulativeSSIDs();
    }
  }
  
  // 【修改点 2】每隔 60 秒自动打印 SSID（调用新的累积打印函数）
  if (now - lastSSIDPrint >= SSID_PRINT_INTERVAL) {
    printCumulativeSSIDs();
    lastSSIDPrint = now;
  }

  int16_t ax, ay, az, gx, gy, gz;
  mpu.getMotion6(&ax, &ay, &az, &gx, &gy, &gz);
  float accScale = 16384.0;
  smoothAccX = 0.9 * smoothAccX + 0.1 * ax / accScale;
  smoothAccY = 0.9 * smoothAccY + 0.1 * ay / accScale;
  smoothAccZ = 0.9 * smoothAccZ + 0.1 * az / accScale;

  float pitch = atan2(smoothAccY, sqrt(smoothAccX * smoothAccX + smoothAccZ * smoothAccZ)) * 180 / PI;
  float roll  = atan2(-smoothAccX, smoothAccZ) * 180 / PI;
  float diff = abs(pitch - lastPitch) + abs(roll - lastRoll);
  lastPitch = pitch; lastRoll = roll;

  bool wasMoving = isMoving;
  if (diff > 1.0) {
    isMoving = true;
    lastMotionTime = now;
  } else if (now - lastMotionTime > 3000) {
    isMoving = false;
  }

  if (isMoving != wasMoving) {
    if (isMoving) startColorTransition(255, 0, 0);
    else startColorTransition(0, 200, 200);
  }

  if (now - lastSerialOutput > SERIAL_INTERVAL) {
    lastSerialOutput = now;
    Serial.printf("Pitch: %.2f°, Roll: %.2f° | Acc(g): %.3f, %.3f, %.3f\n",
                  pitch, roll, smoothAccX, smoothAccY, smoothAccZ);
  }

  // --- 静置模式 ---
  if (!isMoving) {
    if (now > pauseUntil) {
      pos += dir;
      if (pos <= 0) { pos = 0; dir = 1; }
      else if (pos >= LED_COUNT - 1) { pos = LED_COUNT - 1; dir = -1; }
      if (random(0, 100) < 2) dir = -dir;
      int rollRand = random(0, 100);
      if (rollRand < 10) speedDelay = random(10, 20);
      else if (rollRand < 70) speedDelay = random(20, 70);
      else speedDelay = random(80, 150);
      if (random(0, 25) == 0) pauseUntil = now + random(1500, 5000);
    }

    if (now - lastBitTime > BIT_DURATION && encodedBits.length() > 0) {
      bitIndex = (bitIndex + 1) % encodedBits.length();
      lastBitTime = now;
    }
    char currentBit = encodedBits[bitIndex];
    float brightnessFactor = (currentBit == '1') ? 1.0 : MIN_BRIGHTNESS;

    strip.clear();
    int r = currentR * brightnessFactor;
    int g = currentG * brightnessFactor;
    int b = currentB * brightnessFactor;
    int mainIndex = (int)pos;
    strip.setPixelColor(mainIndex, strip.Color(r, g, b));
    if (mainIndex - 1 >= 0) strip.setPixelColor(mainIndex - 1, strip.Color(r * 0.4, g * 0.4, b * 0.4));
    if (mainIndex + 1 < LED_COUNT) strip.setPixelColor(mainIndex + 1, strip.Color(r * 0.4, g * 0.4, b * 0.4));
    strip.show();
    delay(speedDelay);
    return;
  }

  // --- 运动模式（强化物理模拟 + 液态分裂） ---
  {
    float rawAccel = pitch * 0.06 + smoothAccY * 0.1;
    smoothAccel = 0.8 * smoothAccel + 0.2 * rawAccel;

    // 根据倾斜幅度动态调整弹性和摩擦
    float angleFactor = constrain(fabs(pitch) / 45.0, 0.0, 1.5);
    float localSpring = springStrength * (1.0 + 0.8 * angleFactor);
    float localFriction = friction - 0.1 * angleFactor;
    localFriction = constrain(localFriction, 0.88, 0.99);

    // 计算加速度与弹簧力
    float spring = (LED_COUNT / 2.0 - pos) * localSpring;
    float effectiveAccel = smoothAccel + spring;

    // 更新主光点
    velocity += effectiveAccel;
    velocity *= localFriction;
    velocity = constrain(velocity, -maxVelocity, maxVelocity);
    pos += velocity;

    // 边界反弹
    if (pos <= 0) {
      pos = 0;
      velocity = -velocity * 0.7;
      velocity += 0.5;
    } else if (pos >= LED_COUNT - 1) {
      pos = LED_COUNT - 1;
      velocity = -velocity * 0.7;
      velocity -= 0.5;
    }

    // 检测分裂触发（阈值调整为1.0）
    float motionStrength = fabs(smoothAccel) + fabs(velocity) * 0.8;
    if (motionStrength > 1.0) { // 调整为1.0
      lastStrongMotionTime = now;
    }
    
    // 触发分裂（只有在非分裂状态且运动强度足够时）
    if (!splitActive && motionStrength > 5.5) {
      splitActive = true;
      merging = false;
      splitCount = random(2, 4);
      splitStartTime = now;
      splitDuration = (unsigned long)(800 + random(0, 1000) + (int)(motionStrength * 300));
      splitEndTime = splitStartTime + splitDuration;
      
      // 初始化分裂光点的独立参数（增大差异）
      for (int i = 0; i < splitCount; i++) {
        splitPositions[i] = pos + (random(-12, 13) / 2.0); // 增大初始偏移
        splitVelocities[i] = velocity * (0.4 + random(0, 12) / 10.0); // 更大速度差异
        splitFrictions[i] = 0.88 + (random(0, 15) / 100.0); // 更大摩擦差异
      }
    }

    // 检查是否需要开始合并（运动强度低于阈值1秒）
    if (splitActive && !merging && motionStrength < 1.0 && (now - lastStrongMotionTime) > 500) {
      startMerging();
    }

    // 更新分裂光点物理
    if (splitActive) {
      updateSplitParticles(effectiveAccel);
    }

    // 渲染
    strip.clear();
    
    // 渲染主光点
    int mainIndex = (int)constrain(pos, 0.0, (float)(LED_COUNT - 1));
    strip.setPixelColor(mainIndex, strip.Color(currentR, currentG, currentB));

    // 主光点尾迹
    int tailLength = 3;
    for (int i = 1; i <= tailLength; i++) {
      int fade = (int)(255.0 * pow(0.55, i));
      int left = mainIndex - i;
      int right = mainIndex + i;
      if (left >= 0) strip.setPixelColor(left, strip.Color(fade, 0, 0));
      if (right < LED_COUNT) strip.setPixelColor(right, strip.Color(fade, 0, 0));
    }

    // 渲染分裂光点
    if (splitActive) {
      float brightnessMul = 1.0;
      
      if (merging) {
        // 合并时亮度逐渐增强
        float maxMergeProgress = 0.0;
        for (int i = 0; i < splitCount; i++) {
          if (mergeProgress[i] > maxMergeProgress) maxMergeProgress = mergeProgress[i];
        }
        brightnessMul = 0.5 + maxMergeProgress * 0.5; // 从0.5到1.0
      } else {
        // 正常分裂时的亮度衰减
        float tNow = (float)(now - splitStartTime) / (float)max(1UL, splitDuration);
        float lifeProgress = constrain(tNow, 0.0, 1.0);
        brightnessMul = 1.0 - lifeProgress * 0.5f; // 减小衰减幅度
      }
      
      for (int i = 0; i < splitCount; i++) {
        if (merging && mergeProgress[i] >= 1.0) continue;
        
        int idx = (int)constrain(splitPositions[i], 0.0, (float)(LED_COUNT - 1));
        int r = (int)(currentR * brightnessMul);
        int g = (int)(currentG * brightnessMul);
        int b = (int)(currentB * brightnessMul);
        strip.setPixelColor(idx, strip.Color(r, g, b));
        
        // 分裂光点的尾迹
        for (int j = 1; j <= 2; j++) {
          int fade = (int)(255.0 * pow(0.6, j) * brightnessMul);
          int left = idx - j;
          int right = idx + j;
          if (left >= 0) strip.setPixelColor(left, strip.Color(fade, 0, 0));
          if (right < LED_COUNT) strip.setPixelColor(right, strip.Color(fade, 0, 0));
        }
      }
    }

    strip.show();
    delay(10);
  }
}