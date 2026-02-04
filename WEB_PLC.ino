/*
   ESP32 S3 WEB PLC 메인 프로그램 (AP모드)
   - 웹 기반 PLC 래더로직 실행/저장/배포 (LittleFS + AsyncWebServer + WebSocket)
   - AP 모드 + 웹서버, LED 상태 반영, PLC Scan 루프
   - 상태(RUN/STOP) 영구 저장(Preferences) : 재부팅 후에도 유지

   ESP32_PLC_Simplified.ino의 래더 로직을 통합한 버전
*/

#include <ArduinoJson.h>
#include <Arduino.h>
#include <vector>
#include <WiFi.h>
#include <AsyncTCP.h>
#include <ESPAsyncWebServer.h>
#include <FS.h>
#include <LittleFS.h>
#include <FastLED.h>
#include <stdarg.h>
#define FASTLED_ESP32_I2S true  // RMT 대신 I2S 사용으로 충돌 방지
#include <Preferences.h>

// Critical section mutex for memory access (protect dWords, mBits, qBits, timers, counters)
portMUX_TYPE memoryMux = portMUX_INITIALIZER_UNLOCKED;

// ============ CONFIGURATION ============
// WiFi 설정을 여기서 수정하세요
#define WIFI_SSID "ESP32_WEB_PLC"
#define WIFI_PASSWORD "12345678"

// Note: STA auto-connect macros removed — STA is managed via HTTP endpoints from web UI

#define WS_PORT 80

#define MAX_M_BITS 200
#define MAX_D_WORDS 100
#define MAX_I_BITS 32
#define MAX_Q_BITS 32
#define MAX_TIMERS 100
#define MAX_COUNTERS 100
#define MAX_NODES 200
#define MAX_LINKS 300

// ============ ENUMS ============
enum PLCStatus { STOP, RUN, ERROR, RESET };
enum NodeType {
  NODE_OPEN, NODE_CLOSE, NODE_RISING, NODE_FALLING, NODE_INVERT,
  NODE_COIL, NODE_SET, NODE_RESET, NODE_INSTRUCTION, NODE_NETWORK
};

// ============ STRUCTURES ============
struct Node {
  int id;
  int extId; // 외부(JSON)에서 온 원래 node id
  char networkId[16];  // Network address (e.g., "N0", "N1") for execution ordering
  NodeType type;
  char addr[16];
  char tag[16];
  uint32_t setpoint;
  char instruction[16];
  char args[32];
  int x, y;
};

struct Link {
  int fromNode;
  int toNode;
  char fromPort[8];
  char toPort[8];
};

struct Timer {
  char name[16];
  unsigned long startTime;
  unsigned long preset;
  unsigned long remaining;
  bool enabled;
  bool q;
  int mode; // 0=unknown,1=TON,2=TOFF,3=TP
};

struct Counter {
  char name[16];
  int current;
  int preset;
  bool q;
};

// ============ GLOBAL OBJECTS ============
// WebSocket and Web Server
AsyncWebServer server(80);
AsyncWebSocket ws("/ws");

// PLC Status
PLCStatus plcStatus = STOP;
String plcErrorMsg = "";

// Memory from ESP32_PLC_Simplified.ino
bool mBits[MAX_M_BITS];
uint32_t dWords[MAX_D_WORDS];
bool dRetentive[MAX_D_WORDS];
bool iBits[MAX_I_BITS];
bool qBits[MAX_Q_BITS];

// Logic from ESP32_PLC_Simplified.ino
Node nodes[MAX_NODES];
Link links[MAX_LINKS];
bool nodeOutputs[MAX_NODES];
bool nodePrevOutputs[MAX_NODES];
bool nodeInputs[MAX_NODES];
bool nodePrevContactValues[MAX_NODES]; // 이전 주소값 (Rising/Falling edge 감지용)
bool nodePrevSignalIn[MAX_NODES];      // SET/RESET의 이전 입력값 (한 번만 실행)
bool nodePrevInputs[MAX_NODES];        // 이전 스캔의 nodeInputs (rising-edge detection)
int nodeCount = 0;
int linkCount = 0;

// Timers
Timer timers[MAX_TIMERS];
int timerCount = 0;

// Counters
Counter counters[MAX_COUNTERS];
int counterCount = 0;

// Timing
unsigned long lastScanTime = 0;
const unsigned long SCAN_INTERVAL = 5;  // 5ms 주기로 스캔 속도 개선 (반응 속도 향상)
unsigned long lastStatusBroadcast = 0;
const unsigned long STATUS_BROADCAST_INTERVAL = 100;  // 메모리 상태는 100ms 주기로 전송

// Debug logging 제어
unsigned long lastDebugTime = 0;
const unsigned long DEBUG_INTERVAL = 5000;  // 5초 주기로 디버그 로그 출력
bool enableDebugLogging = false;  // executeScan 디버그 로깅 활성화 여부

// Centralized logging helpers
bool debugAllowed() {
  // Never print detailed debug when PLC is STOP
  if (plcStatus == STOP) return false;
  unsigned long now = millis();
  if (now - lastDebugTime >= DEBUG_INTERVAL) {
    lastDebugTime = now;
    return true;
  }
  return false;
}

void dbg(const char *fmt, ...) {
  if (!debugAllowed()) return;
  char buf[512];
  va_list ap;
  va_start(ap, fmt);
  vsnprintf(buf, sizeof(buf), fmt, ap);
  va_end(ap);
  Serial.printf("[DBG %lu] %s\n", millis(), buf);
}

void infof(const char *fmt, ...) {
  char buf[512];
  va_list ap;
  va_start(ap, fmt);
  vsnprintf(buf, sizeof(buf), fmt, ap);
  va_end(ap);
  Serial.printf("[INF %lu] %s\n", millis(), buf);
}

void warnf(const char *fmt, ...) {
  char buf[512];
  va_list ap;
  va_start(ap, fmt);
  vsnprintf(buf, sizeof(buf), fmt, ap);
  va_end(ap);
  Serial.printf("[WARN %lu] %s\n", millis(), buf);
}

// ============ Helpers: JSON parsing / ID mapping / Validation ============

// JSON helper: robustly parse integer-like variants (int or string)
int parseJsonInt(JsonVariant v) {
  if (v.is<int>()) return v.as<int>();
  if (v.is<long>()) return (int)v.as<long>();
  if (v.is<unsigned long>()) return (int)v.as<unsigned long>();
  if (v.is<const char*>()) return String(v.as<const char*>()).toInt();
  if (v.is<String>()) return v.as<String>().toInt();
  return 0;
}

// Map external node id to internal index (returns internal id or -1)
int extIdToIndex(int extId) {
  for (int k = 0; k < nodeCount; k++) {
    if (nodes[k].extId == extId) return nodes[k].id;
  }
  return -1;
}

// Safety helpers
bool isValidNodeId(int id) {
  return id >= 0 && id < nodeCount;
}

bool isValidLinkId(int id) {
  return id >= 0 && id < linkCount;
}

// WiFi STA 상태 (managed by /wifi/connect and /wifi/disconnect handlers)
bool staConnected = false;
IPAddress staIP;

// WiFi 스캔 상태 관리
bool wifiScanInProgress = false;
int lastScanResultCount = 0;

// JSON document for logic
DynamicJsonDocument logicDoc(8192);

// Preferences for persistence
Preferences prefs;

// One-time first-scan flag to run initialization MOVE instructions once after RUN starts
bool firstScan = true;
// LED settings
#define PLC_LED_PIN 10 // C3 10, S3 21
#define PLC_NUM_LEDS 1
CRGB plc_leds[PLC_NUM_LEDS];

// sendPlcStatus rate-limit
unsigned long lastStatusSent = 0;
const unsigned long statusIntervalMs = 200; // 200ms min interval (5Hz)

bool ledUpdateNeeded = false; // LED 업데이트 플래그

// ============ MEMORY FUNCTIONS ============
void initMemory() {
  memset(mBits, 0, sizeof(mBits));
  memset(dWords, 0, sizeof(dWords));
  memset(dRetentive, 0, sizeof(dRetentive));
  memset(iBits, 0, sizeof(iBits));
  memset(qBits, 0, sizeof(qBits));
  memset(nodePrevContactValues, 0, sizeof(nodePrevContactValues));
  memset(nodeInputs, 0, sizeof(nodeInputs));
  memset(nodeOutputs, 0, sizeof(nodeOutputs));
  memset(nodePrevOutputs, 0, sizeof(nodePrevOutputs));
  memset(nodePrevSignalIn, 0, sizeof(nodePrevSignalIn));
  memset(nodePrevInputs, 0, sizeof(nodePrevInputs));
  
  // 타이머와 카운터 초기화
  timerCount = 0;
  counterCount = 0;
  memset(timers, 0, sizeof(timers));
  memset(counters, 0, sizeof(counters));
}

String toUpper(String str) {
  str.toUpperCase();
  return str;
}

bool getMBit(String addr) {
  String upper = toUpper(addr);
  if (upper.startsWith("M")) {
    int index = upper.substring(1).toInt();
    if (index >= 0 && index < MAX_M_BITS) {
      portENTER_CRITICAL(&memoryMux);
      bool v = mBits[index];
      portEXIT_CRITICAL(&memoryMux);
      return v;
    }
  }
  return false;
}

void setMBit(String addr, bool value) {
  String upper = toUpper(addr);
  if (upper.startsWith("M")) {
    String numStr = upper.substring(1);
    numStr.trim();
    if (numStr.length() == 0) {
      warnf("setMBit: empty index in addr '%s' - ignored", upper.c_str());
      return;
    }
    bool allDigits = true;
    for (size_t i = 0; i < (size_t)numStr.length(); ++i) {
      if (!isDigit(numStr.charAt(i))) { allDigits = false; break; }
    }
    if (!allDigits) {
      warnf("setMBit: non-numeric index in addr '%s' - ignored", upper.c_str());
      return;
    }
    int index = numStr.toInt();
    if (index >= 0 && index < MAX_M_BITS) {
      portENTER_CRITICAL(&memoryMux);
      mBits[index] = value;
      portEXIT_CRITICAL(&memoryMux);
    } else {
      warnf("setMBit: index out of range %d for addr '%s' - ignored", index, upper.c_str());
    }
  }
}

bool getIBit(String addr) {
  String upper = toUpper(addr);
  if (upper.startsWith("I")) {
    int index = upper.substring(1).toInt();
    if (index >= 0 && index < MAX_I_BITS) {
      portENTER_CRITICAL(&memoryMux);
      bool v = iBits[index];
      portEXIT_CRITICAL(&memoryMux);
      return v;
    }
  }
  return false;
}

void setIBit(String addr, bool value) {
  String upper = toUpper(addr);
  if (upper.startsWith("I")) {
    int index = upper.substring(1).toInt();
    if (index >= 0 && index < MAX_I_BITS) {
      portENTER_CRITICAL(&memoryMux);
      iBits[index] = value;
      portEXIT_CRITICAL(&memoryMux);
    }
  }
}

bool getQBit(String addr) {
  String upper = toUpper(addr);
  if (upper.startsWith("Q")) {
    int index = upper.substring(1).toInt();
    if (index >= 0 && index < MAX_Q_BITS) {
      portENTER_CRITICAL(&memoryMux);
      bool v = qBits[index];
      portEXIT_CRITICAL(&memoryMux);
      return v;
    }
  }
  return false;
}

void setQBit(String addr, bool value) {
  String upper = toUpper(addr);
  if (upper.startsWith("Q")) {
    int index = upper.substring(1).toInt();
    if (index >= 0 && index < MAX_Q_BITS) {
      portENTER_CRITICAL(&memoryMux);
      qBits[index] = value;
      portEXIT_CRITICAL(&memoryMux);
    }
  }
}

uint32_t getDWord(String addr) {
  String upper = toUpper(addr);
  addr.trim();
  upper.trim();
  
  // D 메모리 주소 (D0, D1, ...)
  if (upper.startsWith("D")) {
    int index = upper.substring(1).toInt();
    if (index >= 0 && index < MAX_D_WORDS) {
      portENTER_CRITICAL(&memoryMux);
      uint32_t v = dWords[index];
      portEXIT_CRITICAL(&memoryMux);
      return v;
    }
  }
  // K 상수 표기법 (K10, K100, ...)
  else if (upper.startsWith("K")) {
    return upper.substring(1).toInt();
  }
  // 직접 숫자 상수 (1, 2, 100, ...)
  else if (isDigit(addr[0]) || (addr[0] == '-' && addr.length() > 1)) {
    return addr.toInt();
  }
  
  return 0;
}

void setDWord(String addr, uint32_t value) {
  String upper = toUpper(addr);
  if (upper.startsWith("D")) {
    int index = upper.substring(1).toInt();
    if (index >= 0 && index < MAX_D_WORDS) {
      portENTER_CRITICAL(&memoryMux);
      dWords[index] = value;
      portEXIT_CRITICAL(&memoryMux);
    }
  }
}

bool getBitFromWord(String addr) {
  // Parse D10.3 format (bit 3 of word D10)
    int dotIndex = addr.indexOf('.');
    if (dotIndex > 0) {
      String wordAddr = addr.substring(0, dotIndex);
      int bit = addr.substring(dotIndex + 1).toInt();
      uint32_t word = getDWord(wordAddr);
      return (word >> bit) & 1;
    }
  return false;
}

void setBitFromWord(String addr, bool value) {
  // Parse D10.3 format
    int dotIndex = addr.indexOf('.');
    if (dotIndex > 0) {
      String wordAddr = addr.substring(0, dotIndex);
      int bit = addr.substring(dotIndex + 1).toInt();
      uint32_t word = getDWord(wordAddr);

      if (value) {
        word |= (1 << bit);
      } else {
        word &= ~(1 << bit);
      }
      setDWord(wordAddr, word);
    }
}

void resetMemory() {
  // 기본 메모리 클리어
  memset(mBits, 0, sizeof(mBits));
  memset(dWords, 0, sizeof(dWords));
  // retain dRetentive flags as they represent configuration (do not clear here)
  memset(qBits, 0, sizeof(qBits));  // Q 출력도 초기화
  memset(iBits, 0, sizeof(iBits));  // I 입력도 초기화

  // 노드 상태 초기화
  memset(nodeOutputs, 0, sizeof(nodeOutputs));
  memset(nodePrevOutputs, 0, sizeof(nodePrevOutputs));
  memset(nodeInputs, 0, sizeof(nodeInputs));
  memset(nodePrevContactValues, 0, sizeof(nodePrevContactValues));
  memset(nodePrevSignalIn, 0, sizeof(nodePrevSignalIn));
  memset(nodePrevInputs, 0, sizeof(nodePrevInputs));

  // 타이머 초기화 및 제거
  for (int i = 0; i < timerCount; i++) {
    timers[i].startTime = 0;
    timers[i].preset = 0;
    timers[i].enabled = false;
    timers[i].q = false;
    timers[i].name[0] = '\0';
  }
  timerCount = 0;

  // 카운터 초기화 및 제거
  for (int i = 0; i < counterCount; i++) {
    counters[i].current = 0;
    counters[i].preset = 0;
    counters[i].q = false;
    counters[i].name[0] = '\0';
  }
  counterCount = 0;

  dbg("resetMemory: memory, timers, counters and node states cleared");
}

// Similar to resetMemory but PRESERVE D words (used during deploy so D values remain)
void resetRuntimePreserveD() {
  // Clear M, Q, I but keep D memory intact
  memset(mBits, 0, sizeof(mBits));
  // do NOT clear dWords here
  // do NOT clear dRetentive here
  memset(qBits, 0, sizeof(qBits));
  memset(iBits, 0, sizeof(iBits));
  memset(nodePrevContactValues, 0, sizeof(nodePrevContactValues));
  memset(nodeInputs, 0, sizeof(nodeInputs));
  memset(nodeOutputs, 0, sizeof(nodeOutputs));
  memset(nodePrevOutputs, 0, sizeof(nodePrevOutputs));
  memset(nodePrevSignalIn, 0, sizeof(nodePrevSignalIn));
  memset(nodePrevInputs, 0, sizeof(nodePrevInputs));

  // 타이머와 카운터 초기화
  for (int i = 0; i < timerCount; i++) {
    timers[i].startTime = 0;
    timers[i].preset = 0;
    timers[i].enabled = false;
    timers[i].q = false;
    timers[i].name[0] = '\0';
  }
  timerCount = 0;

  for (int i = 0; i < counterCount; i++) {
    counters[i].current = 0;
    counters[i].preset = 0;
    counters[i].q = false;
    counters[i].name[0] = '\0';
  }
  counterCount = 0;

  dbg("resetRuntimePreserveD: cleared runtime state but preserved D words");
}

// ============ LOGIC FUNCTIONS ============
bool evaluateContact(String addr) {
  String upper = toUpper(addr);

  if (upper.indexOf('.') > 0) {
    return getBitFromWord(upper);
  }

  if (upper.startsWith("I")) {
    int index = upper.substring(1).toInt();
    if (index >= 0 && index < MAX_I_BITS) return iBits[index];
  } else if (upper.startsWith("Q")) {
    int index = upper.substring(1).toInt();
    if (index >= 0 && index < MAX_Q_BITS) return qBits[index];
  } else if (upper.startsWith("M")) {
    return getMBit(upper);
  } else if (upper.startsWith("D")) {
    return getDWord(upper) != 0;
  } else if (upper.startsWith("T")) {
    // Timer output
    for (int i = 0; i < timerCount; i++) {
      if (String(timers[i].name) == upper) {
        return timers[i].q;
      }
    }
  } else if (upper.startsWith("C")) {
    // Counter output
    for (int i = 0; i < counterCount; i++) {
      if (String(counters[i].name) == upper) {
        return counters[i].q;
      }
    }
  }

  return false;
}

bool evaluateNode(Node& node) {
  switch(node.type) {
    case NODE_NETWORK:
      return true;
    case NODE_OPEN:
      return nodeInputs[node.id] && evaluateContact(node.addr);
    case NODE_CLOSE:
      return nodeInputs[node.id] && !evaluateContact(node.addr);
    case NODE_INVERT:
      return nodeInputs[node.id] && !evaluateContact(node.addr);
    case NODE_RISING: {
      bool current = evaluateContact(node.addr);
      bool prev = nodePrevContactValues[node.id];
      nodePrevContactValues[node.id] = current;
      return nodeInputs[node.id] && (!prev && current);
    }
    case NODE_FALLING: {
      bool current = evaluateContact(node.addr);
      bool prev = nodePrevContactValues[node.id];
      nodePrevContactValues[node.id] = current;
      return nodeInputs[node.id] && (prev && !current);
    }
    case NODE_COIL:
        return nodeInputs[node.id];
      case NODE_SET:
        return nodeInputs[node.id];
      case NODE_RESET:
        return nodeInputs[node.id];
    case NODE_INSTRUCTION:
      // For instructions like TON, return the timer output
      if (String(node.instruction) == "TON" || String(node.instruction) == "TOFF" || String(node.instruction) == "TP") {
        String args = String(node.args);
        int colonIndex = args.indexOf(':');
        if (colonIndex > 0) {
          String timerName = args.substring(0, colonIndex);
          for (int i = 0; i < timerCount; i++) {
            if (String(timers[i].name) == timerName) {
              return timers[i].q;
            }
          }
        }
      } else if (String(node.instruction) == "CTU" || String(node.instruction) == "CTD") {
        String args = String(node.args);
        int colonIndex = args.indexOf(':');
        if (colonIndex > 0) {
          String counterName = args.substring(0, colonIndex);
          for (int i = 0; i < counterCount; i++) {
            if (String(counters[i].name) == counterName) {
              return counters[i].q;
            }
          }
        }
      }
      // Comparison instructions (EQ, GT, GE, LT, LE, NE) are handled in executeLogic() second pass
      // Do not return their result here to avoid double processing
      return false;
    default:
      return false;
  }
}

void executeCoil(Node& node) {
  bool signalIn = nodeOutputs[node.id];
  bool prevSignalIn = nodePrevSignalIn[node.id];
  String upper = toUpper(node.addr);

  if (node.type == NODE_COIL) {
    if (upper.startsWith("M")) {
      setMBit(upper, signalIn);
    } else if (upper.startsWith("Q")) {
      int index = upper.substring(1).toInt();
      if (index >= 0 && index < MAX_Q_BITS) qBits[index] = signalIn;
    } else if (upper.startsWith("D")) {
      if (upper.indexOf('.') > 0) {
        setBitFromWord(upper, signalIn);
      } else {
        setDWord(upper, signalIn ? 1 : 0);
      }
    }
  } else if (node.type == NODE_SET) {
    // SET: level-triggered set (while input true, set the target; does not clear on release)
    if (signalIn) {
      if (upper.startsWith("M")) {
        setMBit(upper, true);
      } else if (upper.startsWith("Q")) {
        int index = upper.substring(1).toInt();
        if (index >= 0 && index < MAX_Q_BITS) {
          qBits[index] = true;
        }
      } else if (upper.startsWith("D")) {
        if (upper.indexOf('.') > 0) {
          setBitFromWord(upper, true);
        } else {
          setDWord(upper, 1);
        }
      }
    }
  } else if (node.type == NODE_RESET) {
    // RESET: level-triggered reset (while input true, clear the target)
    if (signalIn) {
      if (upper.startsWith("M")) {
        setMBit(upper, false);
      } else if (upper.startsWith("Q")) {
        int index = upper.substring(1).toInt();
        if (index >= 0 && index < MAX_Q_BITS) {
          qBits[index] = false;
        }
      } else if (upper.startsWith("D")) {
        if (upper.indexOf('.') > 0) {
          setBitFromWord(upper, false);
        } else {
          setDWord(upper, 0);
        }
      } else if (upper.startsWith("T")) {
        // Reset timer state (current/remaining and outputs)
        String tName = upper;
        for (int ti = 0; ti < timerCount; ti++) {
          if (toUpper(String(timers[ti].name)) == toUpper(tName)) {
            timers[ti].enabled = false;
            timers[ti].startTime = 0;
            timers[ti].q = false;
            timers[ti].remaining = 0;
          }
        }
      } else if (upper.startsWith("C")) {
        // Reset counter current value to 0 and clear q
        String cName = upper;
        for (int ci = 0; ci < counterCount; ci++) {
          if (String(counters[ci].name) == cName) {
            counters[ci].current = 0;
            counters[ci].q = false;
          }
        }
      }
    }
  }
  
  nodePrevSignalIn[node.id] = signalIn;
}

void executeInstruction(Node& node) {
  bool signalIn = nodeOutputs[node.id];
  String instr = String(node.instruction);
  String args = String(node.args);

    dbg("executeInstruction: nodeId=%d addr='%s' instr='%s' args='%s' signalIn=%d",
      node.id, node.addr, instr.c_str(), args.c_str(), signalIn ? 1 : 0);

  // TON - Timer On Delay
  if (instr == "TON") {
    int colonIndex = args.indexOf(':');
    if (colonIndex > 0) {
      String timerName = args.substring(0, colonIndex);
      // Normalize timer name to include leading 'T' if omitted (e.g., "1" -> "T1")
      if (timerName.length() > 0 && toupper(timerName.charAt(0)) != 'T') {
        timerName = String("T") + timerName;
      }
      String presetStr = args.substring(colonIndex + 1);
      unsigned long preset = getDWord(presetStr);  // 숫자, K 상수, D 메모리 모두 지원

      Timer* t = nullptr;
      for (int i = 0; i < timerCount; i++) {
        if (toUpper(String(timers[i].name)) == toUpper(timerName)) {
          t = &timers[i];
          break;
        }
      }
      if (!t) {
        warnf("TON: timer '%s' not found - timers must be created during deploy/logic load", timerName.c_str());
        nodeOutputs[node.id] = false;
        return;
      }

      if (t) {
        if (signalIn && !t->enabled) {
          // start timer
          t->startTime = millis();
          t->enabled = true;
          t->q = false;
        } else if (!signalIn) {
          t->enabled = false;
          t->q = false;
          t->startTime = 0;
        }

        if (t->enabled) {
          unsigned long elapsed = millis() - t->startTime;
          if (elapsed >= t->preset) {
            // Timer reached preset: set Q and clear remaining
            t->q = true;
            t->remaining = 0;
            // keep enabled as true while input remains true (TON holds the output)
          } else {
            t->q = false;
            t->remaining = t->preset - elapsed;
          }
        }

        // reflect timer output to instruction node output immediately
        nodeOutputs[node.id] = t->q;
      }
      return;
    } else {
      warnf("TON: invalid args '%s' (expected NAME:VALUE)", args.c_str());
      nodeOutputs[node.id] = false;
      return;
    }
  }

  // TOFF - Timer Off Delay
  // 입력 true: Q=true (즉시)
  // 입력 false: 지연 후 Q=false
  if (instr == "TOFF") {
    int colonIndex = args.indexOf(':');
    if (colonIndex > 0) {
      String timerName = args.substring(0, colonIndex);
      if (timerName.length() > 0 && toupper(timerName.charAt(0)) != 'T') {
        timerName = String("T") + timerName;
      }
      String presetStr = args.substring(colonIndex + 1);
      unsigned long preset = (unsigned long)getDWord(presetStr);  // allow D/K/number

      Timer* t = nullptr;
      for (int i = 0; i < timerCount; i++) {
        if (toUpper(String(timers[i].name)) == toUpper(timerName)) {
          t = &timers[i];
          break;
        }
      }
      if (!t) {
        warnf("TOFF: timer '%s' not found - timers must be created during deploy/logic load", timerName.c_str());
        nodeOutputs[node.id] = false;
        return;
      }

      if (t) {
        bool prevSignalIn = nodePrevInputs[node.id];  // 이전 스캔의 input 상태

        if (signalIn) {
          // 입력이 true: TOFF의 경우 입력이 있을 때는 Q=1 유지, remaining은 preset
          t->q = true;
          t->enabled = false;
          t->startTime = 0;
          t->remaining = t->preset;
        } else {
          // 입력이 false로 전환(유휴)될 때 카운트다운 시작(발생 엣지: prevSignalIn == true && signalIn == false)
          if (!t->enabled && prevSignalIn) {
            t->startTime = millis();
            t->enabled = true;
            t->q = true; // 카운트다운 동안 Q는 1
          }

          if (t->enabled) {
            unsigned long elapsed = millis() - t->startTime;
            if (elapsed >= t->preset) {
              t->q = false;
              t->enabled = false;
              t->remaining = 0;
            } else {
              t->remaining = t->preset - elapsed;
              t->q = true;
            }
          } else {
            // 입력이 false이고 카운트다운도 시작되지 않은 경우: Q는 false
            t->q = false;
            t->remaining = 0;
          }
        }

        nodeOutputs[node.id] = t->q;
      }
      return;
    } else {
      warnf("TOFF: invalid args '%s' (expected NAME:MS)", args.c_str());
      nodeOutputs[node.id] = false;
      return;
    }
  }

  // TP - Pulse Timer (rising edge generates fixed-duration pulse)
  if (instr == "TP") {
    int colonIndex = args.indexOf(':');
    if (colonIndex > 0) {
      String timerName = args.substring(0, colonIndex);
      if (timerName.length() > 0 && toupper(timerName.charAt(0)) != 'T') {
        timerName = String("T") + timerName;
      }
      String presetStr = args.substring(colonIndex + 1);
      unsigned long preset = getDWord(presetStr);  // 숫자, K 상수, D 메모리 모두 지원

      Timer* t = nullptr;
      for (int i = 0; i < timerCount; i++) {
        if (toUpper(String(timers[i].name)) == toUpper(timerName)) {
          t = &timers[i];
          break;
        }
      }
      if (!t) {
        warnf("TP: timer '%s' not found - timers must be created during deploy/logic load", timerName.c_str());
        nodeOutputs[node.id] = false;
        return;
      } else {
        dbg("TP: found timer '%s' preset=%lu (node=%d)", t->name, t->preset, node.id);
      }

      if (t) {
        bool prevSignal = nodePrevInputs[node.id];

        // Start pulse on rising edge only. Once started, do not cancel on input falling;
        // run to completion for the full preset duration.
          if (signalIn && !prevSignal && !t->enabled) {
          t->startTime = millis();
          t->enabled = true;
          t->q = true;
          t->remaining = t->preset;
          dbg("TP: pulse start '%s' at %lu (preset=%lu) q=1", t->name, t->startTime, t->preset);
        }

        if (t->enabled) {
          unsigned long elapsed = millis() - t->startTime;
            if (elapsed >= t->preset) {
            t->q = false;
            t->enabled = false;
            t->startTime = 0;
            t->remaining = 0;
            dbg("TP: pulse '%s' elapsed=%lu >= preset=%lu -> q=0, disabled", t->name, elapsed, t->preset);
          } else {
            t->remaining = t->preset - elapsed;
            t->q = true;
            dbg("TP: pulse '%s' counting, q=1 %lu/%lu", t->name, t->remaining, t->preset);
          }
        } else {
          // not enabled and no pulse running
          t->q = false;
          t->remaining = 0;
        }

        nodeOutputs[node.id] = t->q;
      }
      return;
    } else {
      warnf("TP: invalid args '%s' (expected NAME:MS)", args.c_str());
      nodeOutputs[node.id] = false;
      return;
    }
  }

  // CTU - Counter Up
  if (instr == "CTU") {
    int colonIndex = args.indexOf(':');
    if (colonIndex > 0) {
      String counterName = args.substring(0, colonIndex);
      String presetStr = args.substring(colonIndex + 1);
      int preset = getDWord(presetStr);  // 숫자, K 상수, D 메모리 모두 지원

      counterName.trim();
      if (counterName.length() == 0) {
        warnf("CTU: invalid counter name in args '%s'", args.c_str());
        nodeOutputs[node.id] = false;
        return;
      }

      Counter* c = nullptr;
      for (int i = 0; i < counterCount; i++) {
        if (String(counters[i].name) == counterName) {
          c = &counters[i];
          break;
        }
      }
      if (!c) {
        warnf("CTU: counter '%s' not found - counters must be created during deploy/logic load", counterName.c_str());
        nodeOutputs[node.id] = false;
        return;
      } else {
        dbg("CTU: found counter '%s' current=%d preset=%d", counterName.c_str(), c->current, c->preset);
      }

      if (c) {
        bool prevSignal = nodePrevInputs[node.id];
        if (signalIn && !prevSignal) {
          c->current++;
          dbg("CTU: counter '%s' increment -> current=%d", counterName.c_str(), c->current);
          if (c->current >= c->preset) {
            c->q = true;
            dbg("CTU: counter '%s' reached preset -> q=1", counterName.c_str());
          }
        }
        // Counter output is available via instruction output; use explicit COIL to link if needed
        nodeOutputs[node.id] = c->q;
      }
      return;
    } else {
      warnf("CTU: invalid args '%s' (expected NAME:PRESET)", args.c_str());
      nodeOutputs[node.id] = false;
      return;
    }
  }

  // CTD - Counter Down
  if (instr == "CTD") {
    int colonIndex = args.indexOf(':');
    if (colonIndex > 0) {
      String counterName = args.substring(0, colonIndex);
      String presetStr = args.substring(colonIndex + 1);
      int preset = getDWord(presetStr);  // 숫자, K 상수, D 메모리 모두 지원

      counterName.trim();
      if (counterName.length() == 0) {
        warnf("CTD: invalid counter name in args '%s'", args.c_str());
        nodeOutputs[node.id] = false;
        return;
      }

      Counter* c = nullptr;
      for (int i = 0; i < counterCount; i++) {
        if (String(counters[i].name) == counterName) {
          c = &counters[i];
          break;
        }
      }
      if (!c) {
        warnf("CTD: counter '%s' not found - counters must be created during deploy/logic load", counterName.c_str());
        nodeOutputs[node.id] = false;
        return;
      } else {
        dbg("CTD: found counter '%s' current=%d preset=%d", counterName.c_str(), c->current, c->preset);
      }

      if (c) {
        bool prevSignal = nodePrevInputs[node.id];
        if (signalIn && !prevSignal) {
          c->current--;
          dbg("CTD: counter '%s' decrement -> current=%d", counterName.c_str(), c->current);
          if (c->current <= 0) {
            c->q = true;
            dbg("CTD: counter '%s' reached 0 -> q=1", counterName.c_str());
          }
        }
        // Counter output is available via instruction output; use explicit COIL to link if needed
        nodeOutputs[node.id] = c->q;
      }
      return;
    } else {
      warnf("CTD: invalid args '%s' (expected NAME:PRESET)", args.c_str());
      nodeOutputs[node.id] = false;
      return;
    }
  }

  // Other instructions: arithmetic, logic, comparisons, move, etc.
  // Execute only if signalIn (i.e., rung condition true)
  if (signalIn) {
    if (instr == "ADD") {
      int colon1 = args.indexOf(':');
      int colon2 = args.indexOf(':', colon1 + 1);
      if (colon1 > 0 && colon2 > colon1) {
        String op1 = args.substring(0, colon1);
        String op2 = args.substring(colon1 + 1, colon2);
        String dest = args.substring(colon2 + 1);
        uint32_t val1 = getDWord(op1);
        uint32_t val2 = getDWord(op2);
        setDWord(dest, val1 + val2);
        dbg("ADD: %s = %u + %u -> %u", dest.c_str(), val1, val2, getDWord(dest));
      }
    } else if (instr == "SUB") {
      int colon1 = args.indexOf(':');
      int colon2 = args.indexOf(':', colon1 + 1);
      if (colon1 > 0 && colon2 > colon1) {
        String op1 = args.substring(0, colon1);
        String op2 = args.substring(colon1 + 1, colon2);
        String dest = args.substring(colon2 + 1);
        uint32_t val1 = getDWord(op1);
        uint32_t val2 = getDWord(op2);
        setDWord(dest, val1 - val2);
        dbg("SUB: %s = %u - %u -> %u", dest.c_str(), val1, val2, getDWord(dest));
      }
    } else if (instr == "MUL") {
      int colon1 = args.indexOf(':');
      int colon2 = args.indexOf(':', colon1 + 1);
      if (colon1 > 0 && colon2 > colon1) {
        String op1 = args.substring(0, colon1);
        String op2 = args.substring(colon1 + 1, colon2);
        String dest = args.substring(colon2 + 1);
        uint32_t val1 = getDWord(op1);
        uint32_t val2 = getDWord(op2);
        setDWord(dest, val1 * val2);
        dbg("MUL: %s = %u * %u -> %u", dest.c_str(), val1, val2, getDWord(dest));
      }
    } else if (instr == "DIV") {
      int colon1 = args.indexOf(':');
      int colon2 = args.indexOf(':', colon1 + 1);
      if (colon1 > 0 && colon2 > colon1) {
        String op1 = args.substring(0, colon1);
        String op2 = args.substring(colon1 + 1, colon2);
        String dest = args.substring(colon2 + 1);
        uint32_t val1 = getDWord(op1);
        uint32_t val2 = getDWord(op2);
        if (val2 != 0) setDWord(dest, val1 / val2);
        dbg("DIV: %s = %u / %u -> %u", dest.c_str(), val1, val2, getDWord(dest));
      }
    } else if (instr == "MOD") {
      int colon1 = args.indexOf(':');
      int colon2 = args.indexOf(':', colon1 + 1);
      if (colon1 > 0 && colon2 > colon1) {
        String op1 = args.substring(0, colon1);
        String op2 = args.substring(colon1 + 1, colon2);
        String dest = args.substring(colon2 + 1);
        uint32_t val1 = getDWord(op1);
        uint32_t val2 = getDWord(op2);
        if (val2 != 0) setDWord(dest, val1 % val2);
        dbg("MOD: %s = %u %% %u -> %u", dest.c_str(), val1, val2, getDWord(dest));
      }
    } else if (instr == "SHL" || instr == "SHR" || instr == "ROL" || instr == "ROR") {
      int colon = args.indexOf(':');
      if (colon > 0) {
        String dest = args.substring(0, colon);
        String src = args.substring(colon + 1);
        uint32_t val = getDWord(src);
        int shift = getDWord(dest);
        uint32_t res = val;
        if (instr == "SHL") res = val << shift;
        else if (instr == "SHR") res = val >> shift;
        else if (instr == "ROL") res = (val << shift) | (val >> (32 - shift));
        else if (instr == "ROR") res = (val >> shift) | (val << (32 - shift));
        setDWord(dest, res);
        dbg("%s: %s = %u (rot/shift %d)", instr.c_str(), dest.c_str(), getDWord(dest), shift);
      }
    } else if (instr == "AND" || instr == "OR" || instr == "XOR") {
      int colon1 = args.indexOf(':');
      int colon2 = args.indexOf(':', colon1 + 1);
      if (colon1 > 0 && colon2 > colon1) {
        String op1 = args.substring(0, colon1);
        String op2 = args.substring(colon1 + 1, colon2);
        String dest = args.substring(colon2 + 1);
        uint32_t val1 = getDWord(op1);
        uint32_t val2 = getDWord(op2);
        uint32_t res = val1;
        if (instr == "AND") res = val1 & val2;
        else if (instr == "OR") res = val1 | val2;
        else if (instr == "XOR") res = val1 ^ val2;
        setDWord(dest, res);
        dbg("%s: %s = %u", instr.c_str(), dest.c_str(), getDWord(dest));
      }
    } else if (instr == "NOT") {
      int colon = args.indexOf(':');
      if (colon > 0) {
        String dest = args.substring(0, colon);
        String src = args.substring(colon + 1);
        uint32_t val = getDWord(src);
        setDWord(dest, ~val);
        dbg("NOT: %s = ~%u -> %u", dest.c_str(), val, getDWord(dest));
      }
    } else if (instr == "EQ" || instr == "GT" || instr == "GE" || instr == "LT" || instr == "LE" || instr == "NE") {
      // 비교 명령어는 두 번째 패스에서 이미 실행되었으므로 여기서는 스킵
      dbg("%s: skipped in final pass (already executed in pass 2)", instr.c_str());
    } else if (instr == "MOVE") {
      int colon = args.indexOf(':');
      if (colon > 0) {
        String src = args.substring(0, colon);
        String dest = args.substring(colon + 1);
        uint32_t val = getDWord(src);
        setDWord(dest, val);
        dbg("MOVE: %s = %u (from %s)", dest.c_str(), val, src.c_str());
      }
    } else {
      dbg("Instruction '%s' executed (signalIn=1) args='%s'", instr.c_str(), args.c_str());
    }
  } else {
    // If not signalIn and instruction is comparison that sets nodeOutputs earlier, keep that behavior.
    // Otherwise leave nodeOutputs[node.id] as previously set by placeholder in executeScan.
    // Debug skip
    // Serial.printf("[DBG %lu] Instruction '%s' skipped (signalIn=0)\n", millis(), instr.c_str());
  }
}

void executeScan() {
  // 디버그 로깅 제어는 dbg()에서 처리합니다

  // Store previous outputs
  memcpy(nodePrevOutputs, nodeOutputs, sizeof(nodeOutputs));
  // Store previous inputs for edge detection
  memcpy(nodePrevInputs, nodeInputs, sizeof(nodeInputs));

  // Initialize nodeInputs and nodeOutputs
  memset(nodeInputs, 0, sizeof(nodeInputs));
  memset(nodeOutputs, 0, sizeof(nodeOutputs));

  // Network nodes have input = true
  for (int i = 0; i < nodeCount; i++) {
    if (nodes[i].type == NODE_NETWORK) {
      int nid = nodes[i].id;
      if (nid >= 0 && nid < MAX_NODES) {
        nodeInputs[nid] = true;
      } else {
        warnf("executeScan: node[%d] has invalid id=%d - skipping network input set", i, nid);
      }
    }
  }

  // Get all unique networkIds (network addresses) and collect them
  char networkIds[MAX_NODES][16];
  int networkIdCount = 0;
  for (int i = 0; i < nodeCount; i++) {
    if (strlen(nodes[i].networkId) > 0) {
      bool found = false;
      for (int j = 0; j < networkIdCount; j++) {
        if (strcmp(networkIds[j], nodes[i].networkId) == 0) {
          found = true;
          break;
        }
      }
      if (!found && networkIdCount < MAX_NODES) {
        strcpy(networkIds[networkIdCount++], nodes[i].networkId);
      }
    }
  }

  // Sort networkIds lexicographically (so N0 < N1 < N2, etc.)
  for (int i = 0; i < networkIdCount - 1; i++) {
    for (int j = i + 1; j < networkIdCount; j++) {
      if (strcmp(networkIds[i], networkIds[j]) > 0) {
        char temp[16];
        strcpy(temp, networkIds[i]);
        strcpy(networkIds[i], networkIds[j]);
        strcpy(networkIds[j], temp);
      }
    }
  }

  // Execute nodes by network order
  for (int n = 0; n < networkIdCount; n++) {
    const char* currentNetworkId = networkIds[n];

    // 1) First pass: evaluate NETWORK nodes and propagate their outputs immediately
    for (int i = 0; i < nodeCount; i++) {
      if (strcmp(nodes[i].networkId, currentNetworkId) != 0) continue;
      if (nodes[i].type != NODE_NETWORK) continue;

      int id = nodes[i].id;
      if (!isValidNodeId(id)) {
        warnf("executeScan: NETWORK node[%d] has invalid id=%d - skipped", i, id);
        continue;
      }
      nodeOutputs[id] = evaluateNode(nodes[i]);
      dbg("NETWORK node %d: output=%d", id, nodeOutputs[id] ? 1 : 0);

      // propagate outputs to connected nodes (OR logic for parallel branches)
      dbg("  Checking %d links for connections from node %d", linkCount, id);
      int propagateCount = 0;
      for (int j = 0; j < linkCount; j++) {
        dbg("    link[%d]: from=%d to=%d (checking against id=%d)", j, links[j].fromNode, links[j].toNode, id);
        if (links[j].fromNode == id) {
          int to = links[j].toNode;
          if (isValidNodeId(to)) {
            nodeInputs[to] = nodeInputs[to] || nodeOutputs[id];
            dbg("  >>> MATCHED! propagate to node %d: nodeInputs=%d", to, nodeInputs[to] ? 1 : 0);
            propagateCount++;
          } else {
            warnf("executeScan: link[%d] has invalid toNode=%d - skipped", j, to);
          }
        }
      }
      dbg("  Total propagated: %d", propagateCount);
    }

    // 2) Second pass: evaluate ALL non-NETWORK nodes to compute nodeOutputs
    //    For instruction nodes we do NOT execute them here; instead we set their nodeOutputs
    //    as the rung condition (nodeInputs[id]) so executeInstruction() can read correct signalIn later.
    //    Process nodes multiple times until no changes occur (topological sort for cyclic dependencies)
    bool changed = true;
    int iterations = 0;
    const int MAX_ITERATIONS = 10;  // Prevent infinite loops
    
    while (changed && iterations < MAX_ITERATIONS) {
      changed = false;
      iterations++;
      
      dbg("Network %s iteration %d (linkCount=%d nodeCount=%d)", currentNetworkId, iterations, linkCount, nodeCount);
      
      for (int i = 0; i < nodeCount; i++) {
        if (strcmp(nodes[i].networkId, currentNetworkId) != 0) continue;
        if (nodes[i].type == NODE_NETWORK) continue;

        int id = nodes[i].id;
        if (!isValidNodeId(id)) {
          warnf("executeScan: node[%d] has invalid id=%d - skipped", i, id);
          continue;
        }
        bool prevOutput = nodeOutputs[id];
        
        dbg("  Processing node[%d] id=%d type=%d networkId='%s' nodeInputs=%d", 
          i, id, (int)nodes[i].type, nodes[i].networkId, nodeInputs[id] ? 1 : 0);

        if (nodes[i].type == NODE_INSTRUCTION) {
          // 비교 명령어는 두 번째 패스에서 즉시 실행 (네트워크 전파 필요)
          String instr = String(nodes[i].instruction);
          if (instr == "EQ" || instr == "GT" || instr == "GE" || instr == "LT" || instr == "LE" || instr == "NE") {
            // 비교 명령어: 항상 비교를 실행하고 현재 입력 상태를 반영
            String args = String(nodes[i].args);
            int colon = args.indexOf(':');
            if (colon > 0) {
              String op1 = args.substring(0, colon);
              String op2 = args.substring(colon + 1);
              uint32_t val1 = getDWord(op1);
              uint32_t val2 = getDWord(op2);
              bool comparisonResult = false;
              if (instr == "EQ") comparisonResult = (val1 == val2);
              else if (instr == "GT") comparisonResult = (val1 > val2);
              else if (instr == "GE") comparisonResult = (val1 >= val2);
              else if (instr == "LT") comparisonResult = (val1 < val2);
              else if (instr == "LE") comparisonResult = (val1 <= val2);
              else if (instr == "NE") comparisonResult = (val1 != val2);
              // nodeOutputs: 순수 비교 결과만 저장 (UI 표시용)
              nodeOutputs[id] = comparisonResult;
              dbg("%s: %s (%u) vs %s (%u) = %d (pure), active=%d (PASS2)", 
                instr.c_str(), op1.c_str(), val1, op2.c_str(), val2, comparisonResult ? 1 : 0, (nodeInputs[id] && comparisonResult) ? 1 : 0);
            } else {
              nodeOutputs[id] = false;
            }
          } else {
            // 다른 명령어들은 최종 패스에서 실행하므로 placeholder 설정
            nodeOutputs[id] = nodeInputs[id];
          }
        } else {
          // Other nodes: evaluate normally (contacts, coils (logical output), edges, invert, set/reset)
          nodeOutputs[id] = evaluateNode(nodes[i]);
        }

        // Detect change
        if (nodeOutputs[id] != prevOutput) {
          changed = true;
        }
        // Detect terminal instruction nodes: treat non-comparison INSTRUCTION nodes as coils
        // (they do not forward outputs to subsequent links)
        if (nodes[i].type == NODE_INSTRUCTION) {
          String instr = String(nodes[i].instruction);
          if (!(instr == "EQ" || instr == "GT" || instr == "GE" || instr == "LT" || instr == "LE" || instr == "NE")) {
            dbg("Node %d is non-comparison INSTRUCTION ('%s') -> terminal, skipping propagation", id, instr.c_str());
            continue;
          }
        }

        // propagate outputs to connected nodes
        // 직렬 회로: 현재 노드의 활성 상태(nodeInputs && output)를 다음 노드의 input으로 전파
        for (int j = 0; j < linkCount; j++) {
          if (links[j].fromNode == id) {
            bool nodeActive = nodeInputs[id] && nodeOutputs[id];  // 현재 노드의 실제 활성 상태 (AND)
            int to = links[j].toNode;
            if (!isValidNodeId(to)) {
              warnf("executeScan: link[%d] has invalid toNode=%d - skipped", j, to);
              continue;
            }
            bool oldInput = nodeInputs[to];
            nodeInputs[to] = nodeInputs[to] || nodeActive;  // 다음 노드로 전파 (OR for parallel)
            if (nodeInputs[to] != oldInput) {
              dbg("  node %d (active=%d) propagate to %d: oldInput=%d -> newInput=%d", 
                id, nodeActive ? 1 : 0, to, oldInput ? 1 : 0, nodeInputs[to] ? 1 : 0);
            }
          }
        }
      }
    }
    
    if (iterations >= MAX_ITERATIONS) {
      warnf("Network %s exceeded max iterations (%d)", currentNetworkId, MAX_ITERATIONS);
    }
  }

  // 3) Final pass: execute coils and instructions (timers/counters are updated here)
  for (int n = 0; n < networkIdCount; n++) {
    const char* currentNetworkId = networkIds[n];
    for (int i = 0; i < nodeCount; i++) {
      if (strcmp(nodes[i].networkId, currentNetworkId) != 0) continue;

      if (nodes[i].type == NODE_COIL || nodes[i].type == NODE_SET || nodes[i].type == NODE_RESET) {
        executeCoil(nodes[i]);
      } else if (nodes[i].type == NODE_INSTRUCTION) {
        executeInstruction(nodes[i]);
      }
    }
  }
}

// ============ PERSISTENCE FUNCTIONS ============
// store only RUN/STOP state for persistence
void savePlcStatusToPrefs(PLCStatus s) {
  if (s == RUN || s == STOP) {
    prefs.putUInt("plc_status", (unsigned int)s);
    infof("savePlcStatusToPrefs: saved %d", (int)s);
  }
}

PLCStatus loadPlcStatusFromPrefs() {
  unsigned int v = prefs.getUInt("plc_status", (unsigned int)STOP);
  if (v <= RESET) return (PLCStatus)v;
  return STOP;
}

// Centralized setter to update status, LED and broadcast; optionally persist
void setPlcStatus(PLCStatus s, bool persist=true) {
  plcStatus = s;
  if (s == STOP) {
    // STOP 상태일 때 모든 M 비트(내부 메모리) 초기화
    memset(mBits, 0, sizeof(mBits));
    infof("STOP: M bits (internal memory) cleared");

    // STOP 상태일 때 모든 Q(출력) 비트 초기화
    memset(qBits, 0, sizeof(qBits));
    infof("STOP: Q outputs cleared");

    // D 메모리는 유지 (저장된 데이터/카운터는 STOP에서도 유지되어야 함)
    // memset(dWords, 0, sizeof(dWords));  // REMOVED: preserve D memory on STOP

    // STOP 상태일 때 노드 상태 초기화
    memset(nodeOutputs, 0, sizeof(nodeOutputs));
    memset(nodePrevOutputs, 0, sizeof(nodePrevOutputs));
    memset(nodeInputs, 0, sizeof(nodeInputs));
    memset(nodePrevContactValues, 0, sizeof(nodePrevContactValues));
    memset(nodePrevSignalIn, 0, sizeof(nodePrevSignalIn));
    memset(nodePrevInputs, 0, sizeof(nodePrevInputs));
    infof("STOP: node states cleared");

    // Stop timers (do not remove presets) and reset their startTime so current stops reporting
    for (int i = 0; i < timerCount; i++) {
      timers[i].enabled = false;
      timers[i].q = false;
      timers[i].startTime = 0;
    }

    // reset counters current (stop counting)
    for (int i = 0; i < counterCount; i++) {
      counters[i].current = 0;
      counters[i].q = false;
    }

    infof("STOP: timers and counters reset");
    // mark next RUN as first-scan so MOVE instructions are applied immediately
    firstScan = true;
  } else if (s == RUN) {
    // RUN 상태로 전환할 때 노드 상태 초기화 (신호 전파 재시작)
    memset(nodeOutputs, 0, sizeof(nodeOutputs));
    memset(nodePrevOutputs, 0, sizeof(nodePrevOutputs));
    memset(nodeInputs, 0, sizeof(nodeInputs));
    memset(nodePrevContactValues, 0, sizeof(nodePrevContactValues));
    memset(nodePrevSignalIn, 0, sizeof(nodePrevSignalIn));
    memset(nodePrevInputs, 0, sizeof(nodePrevInputs));
    infof("RUN: node states initialized for signal propagation");
    // allow immediate first-scan in loop to seed MOVE-based D values
    // (firstScan may already be true if previously stopped)
  }
  // LED 업데이트를 loop()에서 처리하도록 플래그 설정
  ledUpdateNeeded = true;
  sendPlcStatus(true);
  if (persist) savePlcStatusToPrefs(s);
  infof("setPlcStatus: %d (persist=%d)", (int)s, persist ? 1 : 0);
}

// Convenience to set error and broadcast log (keeps ERROR non-persistent)
void setPlcError(const String &msg) {
  plcErrorMsg = msg;
  // Use setPlcStatus so LED and broadcast update consistently; do not persist ERROR
  setPlcStatus(ERROR, false);
  warnf("setPlcError: %s", msg.c_str());
}

// ============ LOGGING FUNCTIONS ============
// Logging broadcast (device -> clients)
void broadcastLog(const String &type, const String &msg) {
  DynamicJsonDocument d(384);
  JsonObject l = d.createNestedObject("log");
  l["type"] = type;
  l["msg"] = msg;
  l["ts"] = millis();
  String out;
  serializeJson(d, out);
  ws.textAll(out);
  infof("LOG %s: %s", type.c_str(), msg.c_str());
}

// ============ LED FUNCTIONS ============
void updatePlcLed() {
  CRGB c = CRGB::Black;
  switch (plcStatus) {
    case RUN: c = CRGB::Green; break; // C3 Green, S3 Red
    case STOP: c = CRGB::Red; break; // C3 Red, S3 Green
    case ERROR: c = (millis() % 500 < 250 ? CRGB::Orange : CRGB::Black); break;
    case RESET: c = CRGB::Blue; break;
  }
  fill_solid(plc_leds, PLC_NUM_LEDS, c);
  FastLED.show();
}

// ============ WEBSOCKET FUNCTIONS ============
void sendPlcStatus(bool force) {
  unsigned long now = millis();
  if (!force && (now - lastStatusSent) < statusIntervalMs) {
    return;
  }
  lastStatusSent = now;

  DynamicJsonDocument d(4096);
  d["status"] = plcStatus == RUN ? "RUN" : plcStatus == STOP ? "STOP" :
                plcStatus == ERROR ? "ERROR" : "RESET";

  if (plcStatus == ERROR && !plcErrorMsg.isEmpty()) {
    d["error"] = plcErrorMsg;
  }

  JsonObject mem = d.createNestedObject("memory");

  // M 비트들 - 활성된 비트만 전송하도록 최적화
  JsonObject mObj = mem.createNestedObject("m");
  for (int i = 0; i < MAX_M_BITS; i++) {
    if (mBits[i]) {
      char key[8];
      snprintf(key, sizeof(key), "M%d", i);
      mObj[key] = true;
    }
  }

  // D 워드들 - 0이 아닌 값만 전송
  JsonObject dObj = mem.createNestedObject("d");
  for (int i = 0; i < MAX_D_WORDS; i++) {
    if (dWords[i] != 0) {
      char key[8];
      snprintf(key, sizeof(key), "D%d", i);
      dObj[key] = dWords[i];
    }
  }
  // retentive flags for D memory
  JsonObject dRetObj = mem.createNestedObject("d_ret");
  for (int i = 0; i < MAX_D_WORDS; i++) {
    if (dRetentive[i]) {
      char key[8]; snprintf(key, sizeof(key), "D%d", i);
      dRetObj[key] = true;
    }
  }

  // I 입력 - 활성된 비트만 전송
  JsonObject iObj = mem.createNestedObject("i");
  for (int i = 0; i < MAX_I_BITS; i++) {
    if (iBits[i]) {
      char key[8];
      snprintf(key, sizeof(key), "I%d", i);
      iObj[key] = true;
    }
  }

  // Q 출력 - 활성된 비트만 전송
  JsonObject qObj = mem.createNestedObject("q");
  for (int i = 0; i < MAX_Q_BITS; i++) {
    if (qBits[i]) {
      char key[8];
      snprintf(key, sizeof(key), "Q%d", i);
      qObj[key] = true;
    }
  }

  // T 타이머 - 생성된 타이머만 전송
  JsonObject tObj = mem.createNestedObject("t");
  for (int i = 0; i < timerCount; i++) {
    JsonObject t = tObj.createNestedObject(timers[i].name);
    t["q"] = timers[i].q;
    // Report timers: for TOFF and TP report remaining; otherwise report elapsed when enabled
    if (timers[i].mode == 2 || timers[i].mode == 3) {
      // TOFF/TP: report remaining (preset - elapsed while enabled), or preset when held
      t["current"] = timers[i].remaining;
    } else {
      if (timers[i].enabled) {
        unsigned long elapsed = millis() - timers[i].startTime;
        uint32_t current = (uint32_t)(elapsed >= timers[i].preset ? timers[i].preset : elapsed);
        t["current"] = current;
      } else {
        t["current"] = 0;
      }
    }
    t["preset"] = timers[i].preset;
    t["enabled"] = timers[i].enabled;
  }

  // Debug: include list of timer names and count for client diagnostics
  if (timerCount > 0) {
    JsonArray tList = mem.createNestedArray("_timers");
    for (int i = 0; i < timerCount; i++) tList.add(String(timers[i].name));
    mem["_timerCount"] = timerCount;
  } else {
    mem["_timerCount"] = 0;
  }

  // C 카운터 - 생성된 카운터만 전송
  JsonObject cObj = mem.createNestedObject("c");
  for (int i = 0; i < counterCount; i++) {
    JsonObject c = cObj.createNestedObject(counters[i].name);
    c["q"] = counters[i].q;
    c["current"] = counters[i].current;
    c["preset"] = counters[i].preset;
  }

  // Debug: include list of counter names and count for client diagnostics
  if (counterCount > 0) {
    JsonArray cList = mem.createNestedArray("_counters");
    for (int i = 0; i < counterCount; i++) cList.add(String(counters[i].name));
    mem["_counterCount"] = counterCount;
  } else {
    mem["_counterCount"] = 0;
  }

  // Node states - 노드별 활성 상태 (UI 표시용)
  dbg("Creating nodes object with %d nodes", nodeCount);
  JsonObject nodeObj = d.createNestedObject("nodes");
  JsonObject nodeObjExt = d.createNestedObject("nodesExt");
  for (int i = 0; i < nodeCount; i++) {
    char key[8];
    snprintf(key, sizeof(key), "%d", nodes[i].id);
    bool nodeVal = nodeOutputs[i];
    nodeObj[key] = nodeVal;
    // also publish under external/original id (extId) so UI can map to editor node ids
    char extKey[12];
    snprintf(extKey, sizeof(extKey), "%d", nodes[i].extId);
    nodeObjExt[extKey] = nodeVal;
  }
  // Provide node meta flags so clients can color nodes (comparisons + other command/coil nodes)
  JsonObject nodeFlags = d.createNestedObject("nodeFlags");
  JsonObject nodeFlagsExt = d.createNestedObject("nodeFlagsExt");
  for (int i = 0; i < nodeCount; i++) {
    // skip empty/uninitialized nodes
    char key[8];
    snprintf(key, sizeof(key), "%d", nodes[i].id);

    // Only create flags for non-NETWORK nodes to reduce payload
    if (nodes[i].type == NODE_NETWORK) continue;

    JsonObject meta = nodeFlags.createNestedObject(key);
    // also provide meta keyed by external id
    char extKey2[12]; snprintf(extKey2, sizeof(extKey2), "%d", nodes[i].extId);
    JsonObject metaExt = nodeFlagsExt.createNestedObject(extKey2);
    meta["active"] = nodeOutputs[i] ? 1 : 0; // convenient active flag for UI
    meta["type"] = (int)nodes[i].type;

    if (nodes[i].type == NODE_INSTRUCTION) {
      String instr = String(nodes[i].instruction);
      instr.toUpperCase();
      meta["isInstruction"] = true;
      if (instr == "EQ" || instr == "GT" || instr == "GE" || instr == "LT" || instr == "LE" || instr == "NE") {
        meta["isComparison"] = true;
        meta["comparisonResult"] = nodeOutputs[i] ? 1 : 0;
      }
    }

    if (nodes[i].type == NODE_COIL || nodes[i].type == NODE_SET || nodes[i].type == NODE_RESET) {
      meta["isCoil"] = true;
    }
    // copy common fields to metaExt
    if(metaExt){
      if(meta.containsKey("active")) metaExt["active"] = meta["active"];
      if(meta.containsKey("type")) metaExt["type"] = meta["type"];
      if(meta.containsKey("isInstruction")) metaExt["isInstruction"] = meta["isInstruction"];
      if(meta.containsKey("isComparison")) metaExt["isComparison"] = meta["isComparison"];
      if(meta.containsKey("comparisonResult")) metaExt["comparisonResult"] = meta["comparisonResult"];
      if(meta.containsKey("isCoil")) metaExt["isCoil"] = meta["isCoil"];
    }
  }

  String out;
  serializeJson(d, out);
  ws.textAll(out);
}

void handleLoad() {
  // 로직 로드 전에 networkId 재할당 (만약 -1이거나 비어있으면)
  if (logicDoc.containsKey("nodes") && logicDoc.containsKey("linkData")) {
    JsonArray nodesArray = logicDoc["nodes"];
    JsonArray linksArray = logicDoc["linkData"];
    bool needsAssignment = false;
    
    for (JsonObject nodeObj : nodesArray) {
      String netIdStr = nodeObj["networkId"].as<String>();
      if (netIdStr == "" || netIdStr == "-1") {
        needsAssignment = true;
        break;
      }
    }
    
    if (needsAssignment) {
      assignNetworkAddresses(nodesArray, linksArray);
    }
  }

  // Ensure networkId values are stored in consistent string format before sending to clients
  if (logicDoc.containsKey("nodes")) {
    coerceNetworkIdsToString(logicDoc["nodes"].as<JsonArray>());
  }
  
  String output;
  serializeJson(logicDoc, output);
  ws.textAll(output);
  infof("Logic sent to clients");
}

// ============ NETWORK ADDRESS ASSIGNMENT ============
// 네트워크 주소 자동 할당 함수
void assignNetworkAddresses(JsonArray nodesArray, JsonArray linksArray) {
  // nodeId -> networkId 매핑
  char networkMapping[MAX_NODES][16];
  memset(networkMapping, 0, sizeof(networkMapping));
  
  int networkIndex = 0;
  
  // Step 1: NETWORK 노드를 찾아서 그에 연결된 노드들 그룹화
  for (JsonObject nodeObj : nodesArray) {
    int nodeId = nodeObj["id"];
    String typeStr = nodeObj["type"];
    typeStr.toUpperCase();
    
    if (typeStr.indexOf("NETWORK") >= 0) {
      // NETWORK 노드 발견
      String networkAddr = nodeObj["addr"];
      char networkId[8];
      
      // networkId 생성
      if (networkAddr == "" || networkAddr == "N" || networkAddr.toInt() < 0) {
        sprintf(networkId, "N%d", networkIndex++);
      } else {
        networkAddr.toCharArray(networkId, sizeof(networkId));
      }
      
      // 이 NETWORK 노드에 연결된 모든 노드들 찾기
      strcpy(networkMapping[nodeId], networkId);
      
      // BFS로 연결된 모든 노드 찾기
      for (JsonObject linkObj : linksArray) {
        if ((int)linkObj["from"] == nodeId) {
          int toNode = linkObj["to"];
          strcpy(networkMapping[toNode], networkId);
        }
      }
    }
  }
  
  // Step 2: 아직 네트워크가 할당되지 않은 노드들 처리
  for (JsonObject nodeObj : nodesArray) {
    int nodeId = nodeObj["id"];
    if (strlen(networkMapping[nodeId]) == 0) {
      char buf[8];
      sprintf(buf, "N%d", networkIndex++);
      strcpy(networkMapping[nodeId], buf);
    }
  }
  
  // Step 3: JSON 문서 업데이트
  int idx = 0;
  for (JsonObject nodeObj : nodesArray) {
    int nodeId = nodeObj["id"];
    nodeObj["networkId"] = networkMapping[nodeId];
    idx++;
  }
  
  // 디버그 메시지
  infof("Network addresses assigned:");
  for (JsonObject nodeObj : nodesArray) {
    dbg("  Node %d: %s", (int)nodeObj["id"], nodeObj["networkId"].as<String>().c_str());
  }
}

// ============ NORMALIZE / COERCE HELPERS ============
// Ensure nodes[].networkId stored as a canonical string: "N<number>" or "-1" or user-provided string (uppercased)
void coerceNetworkIdsToString(JsonArray nodesArray) {
  for (JsonObject nodeObj : nodesArray) {
    String nid = nodeObj["networkId"].as<String>();
    nid.trim();
    if (nid.length() == 0) {
      nodeObj["networkId"] = String("-1");
      continue;
    }
    if (nid == "-1") {
      nodeObj["networkId"] = String("-1");
      continue;
    }
    // If already starts with N, normalize to uppercase "Nxx"
    if (nid.charAt(0) == 'N' || nid.charAt(0) == 'n') {
      nid.toUpperCase();
      nodeObj["networkId"] = nid;
      continue;
    }
    // If numeric string, convert to "N<number>" (non-negative => N#; negative => "-1")
    bool allDigits = true;
    int len = nid.length();
    for (int i = 0; i < len; ++i) {
      char c = nid.charAt(i);
      if (!isDigit(c) && !(i == 0 && c == '-')) {
        allDigits = false;
        break;
      }
    }
    if (allDigits) {
      int v = nid.toInt();
      if (v >= 0) {
        char buf[12];
        sprintf(buf, "N%d", v);
        nodeObj["networkId"] = String(buf);
      } else {
        nodeObj["networkId"] = String("-1");
      }
      continue;
    }
    // Otherwise keep string but uppercase for consistency
    nid.toUpperCase();
    nodeObj["networkId"] = nid;
  }
}

// Sync timers and counters from loaded logic (call after logicDoc is set)
void syncTimersAndCountersFromLogic() {
  if (!logicDoc.containsKey("nodes")) return;
  JsonArray nodesArray = logicDoc["nodes"];
  infof("syncTimersAndCountersFromLogic: checking %d nodes for timers/counters", nodesArray.size());
  
  // Track which timers/counters are referenced by the logic
  std::vector<String> usedTimers;
  std::vector<String> usedCounters;

  // Update timers
  for (JsonObject nodeObj : nodesArray) {
    String typeStr = nodeObj["type"] | "";
    typeStr.toUpperCase();
    if (typeStr.indexOf("INSTRUCTION") < 0) continue;

    String instr = nodeObj["instruction"] | "";
    instr.toUpperCase();
    String args = nodeObj["args"] | "";
    
    infof("  Found INSTRUCTION node: instr='%s' args='%s'", instr.c_str(), args.c_str());

    if (instr == "TON" || instr == "TOFF" || instr == "TP") {
      int colonIndex = args.indexOf(':');
      if (colonIndex <= 0) continue;
      String timerName = args.substring(0, colonIndex);
      // Normalize timer name to include 'T' prefix if user omitted it (e.g., "1" -> "T1")
      if (timerName.length() > 0 && toupper(timerName.charAt(0)) != 'T') {
        timerName = String("T") + timerName;
      }
      String presetStr = args.substring(colonIndex + 1);
      unsigned long preset = (unsigned long)getDWord(presetStr);
      if (timerName.length() == 0) continue;

      // record usage
      bool foundTimerName = false;
      for (auto &tn : usedTimers) if (toUpper(tn) == toUpper(timerName)) { foundTimerName = true; break; }
      if (!foundTimerName) usedTimers.push_back(timerName);

      // find existing timer (case-insensitive)
      Timer* t = nullptr;
      for (int i = 0; i < timerCount; i++) {
        if (toUpper(String(timers[i].name)) == toUpper(timerName)) {
          t = &timers[i];
          break;
        }
      }
      if (t) {
        // update preset only; keep enabled/startTime to preserve running behavior
        t->preset = preset;
        if (instr == "TON") t->mode = 1;
        else if (instr == "TOFF") t->mode = 2;
        else if (instr == "TP") t->mode = 3;
        dbg("syncTimers: updated timer '%s' preset=%lu", t->name, t->preset);
      } else {
        // create if not exist (disabled, startTime=0)
        if (timerCount < MAX_TIMERS) {
          t = &timers[timerCount++];
          String tn = toUpper(timerName);
          tn.toCharArray(t->name, sizeof(t->name));
          t->preset = preset;
          t->startTime = 0;
          t->enabled = false;
          t->q = false;
          t->remaining = preset;
          if (instr == "TON") t->mode = 1;
          else if (instr == "TOFF") t->mode = 2;
          else if (instr == "TP") t->mode = 3;
          dbg("syncTimers: created timer '%s' preset=%lu", t->name, t->preset);
        }
      }
    } else if (instr == "CTU" || instr == "CTD") {
      int colonIndex = args.indexOf(':');
      if (colonIndex <= 0) continue;
        String counterName = args.substring(0, colonIndex);
        // Normalize counter name to include 'C' prefix if omitted
        if (counterName.length() > 0 && toupper(counterName.charAt(0)) != 'C') {
          counterName = String("C") + counterName;
        }
      String presetStr = args.substring(colonIndex + 1);
      int preset = (int)getDWord(presetStr);
      if (counterName.length() == 0) continue;

        bool foundCounterName = false;
        for (auto &cn : usedCounters) if (String(cn) == String(counterName)) { foundCounterName = true; break; }
        if (!foundCounterName) usedCounters.push_back(counterName);

      Counter* c = nullptr;
      for (int i = 0; i < counterCount; i++) {
        if (String(counters[i].name) == counterName) {
          c = &counters[i];
          break;
        }
      }
      if (c) {
        c->preset = preset;
        dbg("syncCounters: updated counter '%s' preset=%d", c->name, c->preset);
      } else {
        if (counterCount < MAX_COUNTERS) {
          c = &counters[counterCount++];
          counterName.toCharArray(c->name, sizeof(c->name));
          c->preset = preset;
          // For CTD (counter down) initialize current to preset so it counts down from preset -> 0
          if (instr == "CTD") c->current = preset; else c->current = 0;
          c->q = false;
          dbg("syncCounters: created counter '%s' preset=%d current=%d", c->name, c->preset, c->current);
        }
      }
    }
  }

  // Remove timers that are no longer referenced
  for (int i = timerCount - 1; i >= 0; --i) {
    bool used = false;
    for (auto &tn : usedTimers) {
      if (toUpper(String(tn)) == toUpper(String(timers[i].name))) { used = true; break; }
    }
    if (!used) {
      dbg("syncTimers: removing unused timer '%s'", timers[i].name);
      // shift remaining timers down
      for (int j = i; j < timerCount - 1; ++j) timers[j] = timers[j+1];
      timerCount--;
    }
  }

  // Remove counters that are no longer referenced
  for (int i = counterCount - 1; i >= 0; --i) {
    bool used = false;
    for (auto &cn : usedCounters) {
      if (String(cn) == String(counters[i].name)) { used = true; break; }
    }
    if (!used) {
      dbg("syncCounters: removing unused counter '%s'", counters[i].name);
      for (int j = i; j < counterCount - 1; ++j) counters[j] = counters[j+1];
      counterCount--;
    }
  }

  // Final debug log: show how many timers/counters were created/updated
  infof("syncTimersAndCountersFromLogic: %d timers, %d counters active", timerCount, counterCount);
}

// Clear D words that are not referenced by the loaded logic (unless marked retentive)
void clearUnusedDWordsFromLogic() {
  if (!logicDoc.containsKey("nodes")) return;
  JsonArray nodesArray = logicDoc["nodes"];
  // mark used D indices
  bool usedD[MAX_D_WORDS];
  memset(usedD, 0, sizeof(usedD));

  for (JsonObject nodeObj : nodesArray) {
    String addr = nodeObj["addr"].as<String>();
    String args = nodeObj["args"].as<String>();
    // helper lambda to scan a string for D### occurrences
    auto scanForD = [&](const String &s){
      int len = s.length();
      for (int i = 0; i < len; ++i) {
        char c = s.charAt(i);
        if (c == 'D' || c == 'd') {
          int j = i + 1;
          // parse digits
          int val = 0;
          bool any = false;
          while (j < len && isDigit(s.charAt(j))) {
            any = true;
            val = val * 10 + (s.charAt(j) - '0');
            j++;
            if (val >= MAX_D_WORDS) break;
          }
          if (any && val >= 0 && val < MAX_D_WORDS) usedD[val] = true;
          i = j;
        }
      }
    };

    if (addr.length() > 0) scanForD(addr);
    if (args.length() > 0) scanForD(args);
  }

  int cleared = 0;
  for (int i = 0; i < MAX_D_WORDS; ++i) {
    if (!usedD[i] && !dRetentive[i] && dWords[i] != 0) {
      dWords[i] = 0;
      cleared++;
    }
  }
  if (cleared > 0) infof("clearUnusedDWordsFromLogic: cleared %d unused D words", cleared);
}

void handleSave(String jsonStr) {
  DynamicJsonDocument doc(8192);
  DeserializationError error = deserializeJson(doc, jsonStr);

  if (error) {
    warnf("JSON Error: %s", error.c_str());
    return;
  }

  // 네트워크 주소 자동 할당 (만약 비어있거나 -1이면)
  if (doc.containsKey("nodes") && doc.containsKey("linkData")) {
    JsonArray nodesArray = doc["nodes"];
    JsonArray linksArray = doc["linkData"];
    bool needsAssignment = false;
    
    for (JsonObject nodeObj : nodesArray) {
      String netIdStr = nodeObj["networkId"].as<String>();
      if (netIdStr == "" || netIdStr == "-1") {
        needsAssignment = true;
        break;
      }
    }
    
    if (needsAssignment) {
      assignNetworkAddresses(nodesArray, linksArray);
    }
  }

  // Clear old logic
  nodeCount = 0;
  linkCount = 0;
  memset(nodes, 0, sizeof(nodes));  // Clear old nodes array completely
  memset(links, 0, sizeof(links));  // Clear old links array completely
  memset(nodeOutputs, 0, sizeof(nodeOutputs));
  memset(nodePrevOutputs, 0, sizeof(nodePrevOutputs));
  memset(nodeInputs, 0, sizeof(nodeInputs));  // RUN 중 배포 시에도 입력 상태 초기화
  memset(nodePrevContactValues, 0, sizeof(nodePrevContactValues));
  memset(nodePrevSignalIn, 0, sizeof(nodePrevSignalIn));
  memset(nodePrevInputs, 0, sizeof(nodePrevInputs));
  infof("handleSave: cleared all nodes and links arrays");

  // Load nodes
  if (doc.containsKey("nodes")) {
    JsonArray nodesArray = doc["nodes"];
    int i = 0;
    for (JsonObject nodeObj : nodesArray) {
      if (i >= MAX_NODES) break;

      // Parse external ID but assign internal sequential id to avoid sparse/large IDs
      nodes[i].extId = parseJsonInt(nodeObj["id"]);
      nodes[i].id = i; // internal index id
      
      // Load networkId as string (e.g., "N0", "N1")
      String netIdStr = nodeObj["networkId"].as<String>();
      memset(nodes[i].networkId, 0, sizeof(nodes[i].networkId));
      netIdStr.toCharArray(nodes[i].networkId, sizeof(nodes[i].networkId));
      
      nodes[i].x = (int)nodeObj["x"];
      nodes[i].y = (int)nodeObj["y"];

      String typeStr = nodeObj["type"].as<String>();
      typeStr.toUpperCase();

      if (typeStr.indexOf("OPEN") >= 0) nodes[i].type = NODE_OPEN;
      else if (typeStr.indexOf("CLOSE") >= 0) nodes[i].type = NODE_CLOSE;
      else if (typeStr.indexOf("RISING") >= 0) nodes[i].type = NODE_RISING;
      else if (typeStr.indexOf("FALLING") >= 0) nodes[i].type = NODE_FALLING;
      else if (typeStr.indexOf("INVERT") >= 0) nodes[i].type = NODE_INVERT;
      else if (typeStr.indexOf("COIL") >= 0) nodes[i].type = NODE_COIL;
      // Check for RESET before SET because "RESET" contains "SET"
      else if (typeStr.indexOf("RESET") >= 0) nodes[i].type = NODE_RESET;
      else if (typeStr.indexOf("SET") >= 0) nodes[i].type = NODE_SET;
      else if (typeStr.indexOf("INSTRUCTION") >= 0) nodes[i].type = NODE_INSTRUCTION;
      else if (typeStr.indexOf("NETWORK") >= 0) nodes[i].type = NODE_NETWORK;
      else nodes[i].type = NODE_OPEN;

      String addr = nodeObj["addr"].as<String>();
      String tag = nodeObj["tag"].as<String>();
      String instruction = nodeObj["instruction"].as<String>();
      String args = nodeObj["args"].as<String>();

      addr.toCharArray(nodes[i].addr, sizeof(nodes[i].addr));
      tag.toCharArray(nodes[i].tag, sizeof(nodes[i].tag));
      instruction.toCharArray(nodes[i].instruction, sizeof(nodes[i].instruction));
      args.toCharArray(nodes[i].args, sizeof(nodes[i].args));

      nodes[i].setpoint = (uint32_t)nodeObj["setpoint"] | 0;

      nodeOutputs[nodes[i].id] = false;
      nodePrevOutputs[nodes[i].id] = false;

      i++;
    }
    nodeCount = i;
    infof("handleSave: Total %d nodes loaded", nodeCount);
    // Debug: count instruction nodes
    int instrCount = 0;
    for (int j = 0; j < nodeCount; j++) {
      if (nodes[j].type == NODE_INSTRUCTION) instrCount++;
    }
    infof("handleSave: of which %d are INSTRUCTION type", instrCount);
  }

  // Load links
  if (doc.containsKey("linkData")) {
    JsonArray linksArray = doc["linkData"];
    int i = 0;
    infof("handleSave: linkData found, total links in JSON: %d", linksArray.size());
    for (int idx = 0; idx < linksArray.size(); idx++) {
      if (i >= MAX_LINKS) break;

      JsonObject linkObj = linksArray[idx];
      
      // Parse external IDs and map to internal indices
      int fromNodeExt = parseJsonInt(linkObj["from"]);
      int toNodeExt = parseJsonInt(linkObj["to"]);

      int fromIndex = extIdToIndex(fromNodeExt);
      int toIndex = extIdToIndex(toNodeExt);
      if (fromIndex < 0 || toIndex < 0) {
        warnf("handleSave: Link[%d] refers to unknown extIds: from=%d(toIdx=%d) to=%d(toIdx=%d) - SKIPPED",
          idx, fromNodeExt, fromIndex, toNodeExt, toIndex);
        continue;
      }

      links[i].fromNode = fromIndex;
      links[i].toNode = toIndex;

      String fromPort = linkObj["fromPort"].as<String>();
      String toPort = linkObj["toPort"].as<String>();

      fromPort.toCharArray(links[i].fromPort, sizeof(links[i].fromPort));
      toPort.toCharArray(links[i].toPort, sizeof(links[i].toPort));

      i++;
    }
    linkCount = i;
    infof("handleSave: Total %d valid links loaded (out of %d in JSON)", linkCount, linksArray.size());
  }

  logicDoc = doc;

  // Ensure linkData has correct integer types before saving
  if (doc.containsKey("linkData")) {
    JsonArray linksArray = doc["linkData"];
    for (JsonObject linkObj : linksArray) {
      // Explicitly set as int to ensure proper serialization
      int from = linkObj["from"];
      int to = linkObj["to"];
      linkObj["from"] = from;
      linkObj["to"] = to;
    }
  }

  // Coerce networkId values to canonical string form before saving
  if (doc.containsKey("nodes")) {
    coerceNetworkIdsToString(doc["nodes"].as<JsonArray>());
  }

  // Save to LittleFS
  File file = LittleFS.open("/logic.json", "w");
  if (file) {
    serializeJson(doc, file);
    file.close();
    infof("Logic saved to storage");
  }
}

// WebSocket 이벤트 핸들러
void onWsEvent(AsyncWebSocket * server, AsyncWebSocketClient * client, AwsEventType type, void * arg, uint8_t *data, size_t len) {
  if(type == WS_EVT_CONNECT){
    dbg("WS_EVT_CONNECT: client=%u", client ? client->id() : 0);
    sendPlcStatus(true); // immediate on new client
  } else if(type == WS_EVT_DISCONNECT){
    dbg("WS_EVT_DISCONNECT: client=%u", client ? client->id() : 0);
  } else if(type == WS_EVT_DATA){
    AwsFrameInfo * info = (AwsFrameInfo*)arg;
    // Only process final text frames
    if (info->final && info->opcode == WS_TEXT && len < 2048) { // 메시지 크기 제한 2KB (JSON 호환)
      // 메시지를 char 배열로 직접 처리 (String 생성 최소화)
      char msgBuf[2048];
      if (len < sizeof(msgBuf)) {
        memcpy(msgBuf, data, len);
        msgBuf[len] = '\0';
        String msg(msgBuf);
        msg.trim();
        dbg("WS_EVT_DATA from client=%u: '%s'", client ? client->id() : 0, msg.c_str());

        bool needsStatusBroadcast = false;

        if(msg == "RUN") { 
          setPlcStatus(RUN, true); 
          infof("PLC status -> RUN"); 
          needsStatusBroadcast = true;
        }
        else if(msg == "STOP") { 
          setPlcStatus(STOP, true); 
          infof("PLC status -> STOP"); 
          needsStatusBroadcast = true;
        }
        else if(msg == "RESET") {
          resetMemory();
          plcErrorMsg = "";  // 에러 메시지 초기화
          setPlcStatus(STOP, true);  // RESET 후 STOP 상태로 전환 (메모리와 노드 상태 정리)
          infof("PLC RESET received: memory, error message and states cleared, status -> STOP");
          needsStatusBroadcast = true;
        } else if (msg.startsWith("SET ")) {
          int space1 = msg.indexOf(' ', 4);
          if (space1 > 4) {
            String addr = msg.substring(4, space1);
            addr.toUpperCase();
            int val = msg.substring(space1 + 1).toInt();
              if (addr.startsWith("M")) {
                    setMBit(addr, val ? 1 : 0);
              } else if (addr.startsWith("Q")) {
                setQBit(addr, val ? 1 : 0);
              } else if (addr.startsWith("I")) {
                setIBit(addr, val ? 1 : 0);
              } else if (addr.startsWith("D")) {
                setDWord(addr, val);
              }
            dbg("SET %s = %d", addr.c_str(), val);
            needsStatusBroadcast = true;
          }
        } else if (msg.startsWith("{")) {
          handleSave(msg);
          ws.textAll("{\"status\":\"saved\"}");
          broadcastLog("info", "Logic deployed successfully");
          needsStatusBroadcast = true;
        } else if (msg == "/load") {
          handleLoad();
          needsStatusBroadcast = true;
        } else {
          dbg("WS unknown command: %s", msg.c_str());
        }
        
        // 상태 변경이 있을 때만 브로드캐스트
        if (needsStatusBroadcast) {
          sendPlcStatus(true);
        }
      } else {
        warnf("WS message too large: %zu bytes", len);
      }
    } else {
      // ignore fragments / binary for now
    }
  } else {
    dbg("WS other event type=%d", (int)type);
  }
}

// ============ HTTP ENDPOINTS ============
// HTTP 엔드포인트 설정
void setupHttpEndpoints() {
  // 기본 웹 UI 제공
  server.on("/", HTTP_GET, [](AsyncWebServerRequest *request){
    request->send(LittleFS, "/index.html", "text/html");
  });

  // 기타 정적 파일들
  server.on("/style.css", HTTP_GET, [](AsyncWebServerRequest *request){
    request->send(LittleFS, "/style.css", "text/css");
  });

  server.on("/script.js", HTTP_GET, [](AsyncWebServerRequest *request){
    request->send(LittleFS, "/script.js", "application/javascript");
  });

  // 로직 로드 요청
  server.on("/load", HTTP_GET, [](AsyncWebServerRequest *request){
    if (LittleFS.exists("/logic.json")) {
      request->send(LittleFS, "/logic.json", "application/json");
    } else {
      request->send(404, "text/plain", "Logic file not found");
    }
  });

  // Trigger auto-connect using saved credentials (if any)
  server.on("/wifi/autoconnect", HTTP_GET, [](AsyncWebServerRequest *request){
    String savedSsid = prefs.getString("sta_ssid", "");
    String savedPass = prefs.getString("sta_pass", "");
    DynamicJsonDocument doc(256);
    if (savedSsid.length() == 0) {
      doc["success"] = false;
      doc["error"] = "No saved credentials";
      String resp; serializeJson(doc, resp);
      request->send(400, "application/json", resp);
      return;
    }
    // parse optional parameters: interval (ms) and attempts (count)
    unsigned long intervalMs = 5000; // default 5 seconds
    int attempts = 3; // default 3 attempts
    if (request->hasParam("interval")) {
      String v = request->getParam("interval")->value();
      unsigned long t = (unsigned long) v.toInt();
      if (t > 0) intervalMs = t;
    }
    if (request->hasParam("attempts")) {
      String v = request->getParam("attempts")->value();
      int a = v.toInt();
      if (a > 0) attempts = a;
    }

    if (WiFi.getMode() != WIFI_AP_STA) {
      WiFi.mode(WIFI_AP_STA);
      delay(200);
    }

    bool connected = false;
    for (int attempt = 1; attempt <= attempts; ++attempt) {
      dbg("AutoConnect attempt %d/%d using saved SSID=%s", attempt, attempts, savedSsid.c_str());
      WiFi.begin(savedSsid.c_str(), savedPass.c_str());
      unsigned long start = millis();
      while (WiFi.status() != WL_CONNECTED && (millis() - start) < intervalMs) {
        delay(200);
      }
      if (WiFi.status() == WL_CONNECTED) {
        connected = true;
        break;
      }
      // optional small pause before next attempt
      delay(200);
    }

    if (connected && WiFi.status() == WL_CONNECTED) {
      staConnected = true;
      staIP = WiFi.localIP();
      doc["success"] = true;
      doc["ip"] = staIP.toString();
      String resp; serializeJson(doc, resp);
      request->send(200, "application/json", resp);
      broadcastLog("system", String("Auto WiFi Connected: ") + staIP.toString());
    } else {
      staConnected = false;
      doc["success"] = false;
      doc["error"] = "Auto connect failed or timed out";
      doc["attempts"] = attempts;
      doc["interval_ms"] = intervalMs;
      String resp; serializeJson(doc, resp);
      request->send(200, "application/json", resp);
      broadcastLog("system", "Auto WiFi connect failed or timed out");
    }
  });

  // Verify 요청 (저장된 로직 확인용)
  server.on("/verify", HTTP_GET, [](AsyncWebServerRequest *request){
    if (LittleFS.exists("/logic.json")) {
      request->send(LittleFS, "/logic.json", "application/json");
    } else {
      request->send(404, "text/plain", "Logic file not found");
    }
  });

  // 로직 저장 요청 (Deploy)
  server.on("/save", HTTP_POST, [](AsyncWebServerRequest *request){
    infof("/save: request received");

    // capture previous PLC state so we can restore it after deploying
    PLCStatus prevStatus = plcStatus;

    // Optionally pause (you can omit stopping entirely) - here we stop temporarily but will restore prevStatus
    setPlcStatus(STOP, false); // keep non-persistent during deploy

    // Preserve M bits across deploy: backup, then restore after runtime reset.
    bool savedM[MAX_M_BITS];
    portENTER_CRITICAL(&memoryMux);
    memcpy(savedM, mBits, sizeof(mBits));
    portEXIT_CRITICAL(&memoryMux);

    // Clear runtime memory (Q/I/timers/counters) but PRESERVE D words so presets
    // that reference D memory remain effective after deploy
    resetRuntimePreserveD();

    // restore M bits we backed up
    portENTER_CRITICAL(&memoryMux);
    memcpy(mBits, savedM, sizeof(mBits));
    portEXIT_CRITICAL(&memoryMux);

    // JSON 데이터 수신
    if (request->hasParam("logic", true)) {
      String jsonData = request->getParam("logic", true)->value();
      infof("/save: JSON data received, len=%d", jsonData.length());

      // 파일에 저장
      File file = LittleFS.open("/logic.json", "w");
      if (file) {
        file.print(jsonData);
        file.close();
        infof("/save: file written successfully");

        // 로직 로드 (this sets logicDoc and populates nodes/links arrays)
        handleSave(jsonData);

        // Execute one immediate scan so MOVE instructions in the newly loaded logic
        // are applied to D memory before timers/counters are created/updated.
        // This ensures presets (which may be assigned via MOVE) are available
        // for syncTimersAndCountersFromLogic() and avoids requiring a second deploy.
        executeScan();

        // sync timers/counters from saved logic immediately so presets apply without full reset
        syncTimersAndCountersFromLogic();

        // Clear D words that are no longer referenced by the new logic (preserve retentive D)
        clearUnusedDWordsFromLogic();

        // restore previous PLC running state (RUN/STOP) so device stays in same mode after deploy
        // 배포 후 이전 상태를 persistent로 복원하여 재부팅 후에도 유지
        setPlcStatus(prevStatus, true);

        // If we restored to RUN, re-run a scan so nodeOutputs/nodeFlags reflect current memory
        // (setPlcStatus may clear transient node states; recompute to ensure UI shows correct active nodes)
        if (prevStatus == RUN) {
          executeScan();
        }

        request->send(200, "text/plain", "Logic saved and deployed");
        broadcastLog("info", "Logic deployed successfully");
        // Immediately push updated PLC status (timers/counters/memory/nodeFlags) so UI updates without a reset
        sendPlcStatus(true);
      } else {
        warnf("/save: failed to open file for writing");
        setPlcError("Failed to save logic file");
        // try to restore previous state anyway
        setPlcStatus(prevStatus, false);
        request->send(500, "text/plain", "Failed to save logic file");
      }
    } else {
      warnf("/save: no logic parameter");
      setPlcError("No logic data received");
      // restore previous state
      setPlcStatus(prevStatus, false);
      request->send(400, "text/plain", "No logic data received");
    }
  });

  // 상태 정보 요청
  server.on("/status", HTTP_GET, [](AsyncWebServerRequest *request){
    DynamicJsonDocument doc(512);
    doc["status"] = plcStatus == RUN ? "RUN" : plcStatus == STOP ? "STOP" :
                    plcStatus == ERROR ? "ERROR" : "RESET";
    doc["uptime"] = millis();
    doc["nodes"] = nodeCount;
    
    // WiFi 정보 추가
    JsonObject wifi = doc.createNestedObject("wifi");
    wifi["ap_ip"] = WiFi.softAPIP().toString();
    wifi["sta_connected"] = staConnected;
    if (staConnected) {
      wifi["sta_ip"] = staIP.toString();
      wifi["sta_ssid"] = WiFi.SSID();  // Connected SSID
      wifi["sta_rssi"] = WiFi.RSSI();  // Signal strength
    }
    // indicate whether STA credentials are saved in Preferences
    wifi["saved"] = prefs.getBool("sta_saved", false);

    String response;
    serializeJson(doc, response);
    request->send(200, "application/json", response);
  });

  // WiFi 스캔 요청
  server.on("/wifi/scan", HTTP_GET, [](AsyncWebServerRequest *request){
    infof("WiFi scan requested");
    
    // 현재 WiFi 모드 확인
    WiFiMode_t currentMode = WiFi.getMode();
    dbg("Current WiFi mode: %d (1=STA, 2=AP, 3=AP+STA)", currentMode);
    
    // AP+STA 모드가 아니면 변경
    if (currentMode != WIFI_AP_STA) {
      infof("Changing to AP+STA mode");
      WiFi.mode(WIFI_AP_STA);
      delay(200);
    }
    
    // 동기 스캔 (완료될 때까지 대기)
    infof("Starting WiFi scan...");
    int n = WiFi.scanNetworks(true);  // true = async mode를 시작
    
    // 스캔 완료 대기 (최대 15초)
    unsigned long scanStartTime = millis();
    const unsigned long SCAN_TIMEOUT = 15000;
    int scanResult = -1;
    
    while (millis() - scanStartTime < SCAN_TIMEOUT) {
      scanResult = WiFi.scanComplete();
      if (scanResult >= 0) {
        n = scanResult;
        break;
      }
      delay(100);
    }
    
    if (scanResult < 0) {
      warnf("WiFi scan timeout or failed!");
    } else {
      dbg("Scan complete: found %d networks", n);
    }
    
    DynamicJsonDocument doc(2048);
    JsonArray networks = doc.createNestedArray("networks");
    
    if (n >= 0) {
      for (int i = 0; i < n; ++i) {
        JsonObject net = networks.createNestedObject();
        String ssid = WiFi.SSID(i);
        int32_t rssi = WiFi.RSSI(i);
        uint8_t channel = WiFi.channel(i);
        uint8_t secure = WiFi.encryptionType(i);
        
        net["ssid"] = ssid.isEmpty() ? "(hidden)" : ssid;
        net["rssi"] = rssi;
        net["channel"] = channel;
        net["secure"] = (secure != WIFI_AUTH_OPEN) ? 1 : 0;
        
        dbg("  Network: %s, RSSI: %d, Secure: %d", 
                      ssid.isEmpty() ? "(hidden)" : ssid.c_str(), rssi, secure != WIFI_AUTH_OPEN);
      }
    } else {
      warnf("WiFi scan result is invalid");
      doc["error"] = "Scan failed - please try again";
    }
    
    // 스캔 결과 정리
    WiFi.scanDelete();
    
    String response;
    serializeJson(doc, response);
    dbg("Returning %d networks", networks.size());
    request->send(200, "application/json", response);
  });

  // WiFi 연결 요청
  server.on("/wifi/connect", HTTP_POST, [](AsyncWebServerRequest *request){
    if (request->hasParam("ssid", true) && request->hasParam("password", true)) {
      String ssid = request->getParam("ssid", true)->value();
      String password = request->getParam("password", true)->value();
      
      infof("WiFi connect requested: SSID=%s", ssid.c_str());
      
      // AP+STA 모드 확인
      if (WiFi.getMode() != WIFI_AP_STA) {
        infof("Ensuring AP+STA mode for connection");
        WiFi.mode(WIFI_AP_STA);
        delay(200);
      }
      
      // STA 연결 시도
      WiFi.begin(ssid.c_str(), password.c_str());
      
      // 15초(30회 * 500ms) 대기
      int attempts = 0;
      const int MAX_ATTEMPTS = 30;
      while (WiFi.status() != WL_CONNECTED && attempts < MAX_ATTEMPTS) {
        delay(500);
        attempts++;
        dbg("Connection attempt %d/%d, status=%d", attempts, MAX_ATTEMPTS, WiFi.status());
      }
      
      if (WiFi.status() == WL_CONNECTED) {
        staConnected = true;
        staIP = WiFi.localIP();
        int32_t rssi = WiFi.RSSI();
        infof("WiFi connected! IP: %s, RSSI: %d", staIP.toString().c_str(), rssi);
        
        DynamicJsonDocument doc(256);
        doc["success"] = true;
        doc["ip"] = staIP.toString();
        doc["rssi"] = rssi;
        doc["ssid"] = ssid;
        
        String response;
        serializeJson(doc, response);
        request->send(200, "application/json", response);
        broadcastLog("system", String("WiFi Connected: ") + staIP.toString());
        // Persist STA credentials only if client asked to save (save=1)
        if (request->hasParam("save", true)) {
          String saveVal = request->getParam("save", true)->value();
          if (saveVal == "1") {
            prefs.putString("sta_ssid", ssid);
            prefs.putString("sta_pass", password);
            prefs.putBool("sta_saved", true);
            infof("STA credentials saved per request");
          }
        }
      } else {
        staConnected = false;
        warnf("WiFi connection failed (status=%d)", WiFi.status());
        
        DynamicJsonDocument doc(256);
        doc["success"] = false;
        doc["error"] = "Connection timeout";
        doc["status"] = (int)WiFi.status();
        
        String response;
        serializeJson(doc, response);
        request->send(200, "application/json", response);
        broadcastLog("error", "WiFi Connection Failed");
      }
    } else {
      request->send(400, "application/json", "{\"success\":false,\"error\":\"Missing SSID or password\"}");
    }
  });

  // WiFi settings GET/POST (persist UI settings into Preferences)
  server.on("/wifi/settings", HTTP_GET, [](AsyncWebServerRequest *request){
    DynamicJsonDocument doc(256);
    // interval stored as string (ms) for simplicity
    String intervalStr = prefs.getString("wifi_retry_ms", "5000");
    int attempts = prefs.getInt("wifi_attempts", 3);
    bool saveDefault = prefs.getBool("wifi_save_default", true);
    doc["interval_ms"] = (unsigned long) intervalStr.toInt();
    doc["attempts"] = attempts;
    doc["save_default"] = saveDefault;
    String resp; serializeJson(doc, resp);
    request->send(200, "application/json", resp);
  });

  server.on("/wifi/settings", HTTP_POST, [](AsyncWebServerRequest *request){
    DynamicJsonDocument doc(256);
    // Accept form-encoded params: interval_ms, attempts, save_default
    if (request->hasParam("interval_ms", true)) {
      String v = request->getParam("interval_ms", true)->value();
      prefs.putString("wifi_retry_ms", v);
    }
    if (request->hasParam("attempts", true)) {
      int a = request->getParam("attempts", true)->value().toInt();
      prefs.putInt("wifi_attempts", a);
    }
    if (request->hasParam("save_default", true)) {
      String s = request->getParam("save_default", true)->value();
      prefs.putBool("wifi_save_default", s == "1");
    }
    doc["success"] = true;
    String resp; serializeJson(doc, resp);
    request->send(200, "application/json", resp);
  });

  // WiFi 연결 해제
  server.on("/wifi/disconnect", HTTP_GET, [](AsyncWebServerRequest *request){
    WiFi.disconnect(true);  // true = turn off WiFi radio
    staConnected = false;
    infof("WiFi disconnected");
    
    DynamicJsonDocument doc(256);
    doc["success"] = true;
    doc["message"] = "WiFi disconnected";
    
    String response;
    serializeJson(doc, response);
    request->send(200, "application/json", response);
    broadcastLog("system", "WiFi disconnected");
    // Optional: clear saved STA credentials when requested (e.g., /wifi/disconnect?forget=1)
    if (request->hasParam("forget")) {
      String v = request->getParam("forget")->value();
      if (v == "1") {
        prefs.remove("sta_ssid");
        prefs.remove("sta_pass");
        prefs.remove("sta_saved");
        infof("Cleared saved STA credentials (forget=1)");
        broadcastLog("system", "Saved STA credentials cleared");
      }
    }
  });
}

// Note: automatic STA connect/check logic removed. STA connections are handled
// exclusively through the HTTP endpoints (/wifi/connect, /wifi/disconnect)

// ============ LOGIC FILE FUNCTIONS ============
// 로직 파일 로드
void loadLogicFile() {
  dbg("loadLogicFile: start");
  if (LittleFS.exists("/logic.json")) {
    dbg("/logic.json exists, trying to open");
    File f = LittleFS.open("/logic.json", "r");
    if (f) {
      String js = f.readString(); f.close();
      dbg("loadLogicFile: file read, len=%d", (int)js.length());
      handleSave(js);
      infof("loadLogicFile: loaded successfully");
      return;
    } else {
      warnf("loadLogicFile: Failed to open file (open returned null)");
    }
  } else {
    dbg("loadLogicFile: /logic.json does not exist");
  }
  warnf("Logic Load Fail: 초기화");
  // Clear logic
  nodeCount = 0;
  linkCount = 0;
  memset(nodeOutputs, 0, sizeof(nodeOutputs));
  memset(nodePrevOutputs, 0, sizeof(nodePrevOutputs));
  setPlcStatus(STOP, false);
}

// ======= Simulator / test helper =======
// Runs a small hard-coded network to validate executeScan behavior.
void runSimulatorTest(AsyncWebServerRequest *request) {
  // Backup current runtime state
  Node oldNodes[MAX_NODES];
  Link oldLinks[MAX_LINKS];
  uint32_t oldD[MAX_D_WORDS];
  bool oldM[MAX_M_BITS];
  bool oldQ[MAX_Q_BITS];
  int oldNodeCount = nodeCount;
  int oldLinkCount = linkCount;

  memcpy(oldNodes, nodes, sizeof(nodes));
  memcpy(oldLinks, links, sizeof(links));
  memcpy(oldD, dWords, sizeof(dWords));
  memcpy(oldM, mBits, sizeof(mBits));
  memcpy(oldQ, qBits, sizeof(qBits));

  // Prepare test network from your example
  nodeCount = 6;
  linkCount = 5;
  // Network node (internal id 0)
  memset(&nodes[0], 0, sizeof(Node));
  nodes[0].id = 0; nodes[0].extId = 54; strcpy(nodes[0].networkId, "N1"); nodes[0].type = NODE_NETWORK;

  // SUB node (internal id 1) -> D2
  memset(&nodes[1], 0, sizeof(Node));
  nodes[1].id = 1; nodes[1].extId = 96; strcpy(nodes[1].networkId, "N1"); nodes[1].type = NODE_INSTRUCTION;
  strcpy(nodes[1].instruction, "SUB"); strcpy(nodes[1].args, "5:1:D2");

  // MUL node (internal id 2) -> D1
  memset(&nodes[2], 0, sizeof(Node));
  nodes[2].id = 2; nodes[2].extId = 97; strcpy(nodes[2].networkId, "N1"); nodes[2].type = NODE_INSTRUCTION;
  strcpy(nodes[2].instruction, "MUL"); strcpy(nodes[2].args, "1:5:D1");

  // DIV node (internal id 3) -> D3
  memset(&nodes[3], 0, sizeof(Node));
  nodes[3].id = 3; nodes[3].extId = 98; strcpy(nodes[3].networkId, "N1"); nodes[3].type = NODE_INSTRUCTION;
  strcpy(nodes[3].instruction, "DIV"); strcpy(nodes[3].args, "16:4:D3");

  // MOD node (internal id 4) -> D4
  memset(&nodes[4], 0, sizeof(Node));
  nodes[4].id = 4; nodes[4].extId = 100; strcpy(nodes[4].networkId, "N1"); nodes[4].type = NODE_INSTRUCTION;
  strcpy(nodes[4].instruction, "MOD"); strcpy(nodes[4].args, "17:5:D4");

  // ADD node (internal id 5) -> D0
  memset(&nodes[5], 0, sizeof(Node));
  nodes[5].id = 5; nodes[5].extId = 127; strcpy(nodes[5].networkId, "N1"); nodes[5].type = NODE_INSTRUCTION;
  strcpy(nodes[5].instruction, "ADD"); strcpy(nodes[5].args, "1:2:D0");

  // Links: from network node (0) to 1..5
  for (int i = 0; i < 5; ++i) {
    links[i].fromNode = 0;
    links[i].toNode = i+1;
    strcpy(links[i].fromPort, "out");
    strcpy(links[i].toPort, "in");
  }

  // Clear memories used in test
  for (int i = 0; i < MAX_D_WORDS; ++i) dWords[i] = 0;
  for (int i = 0; i < MAX_M_BITS; ++i) mBits[i] = false;
  for (int i = 0; i < MAX_Q_BITS; ++i) qBits[i] = false;

  // Run a few scans to stabilize
  plcStatus = RUN;
  for (int r = 0; r < 3; ++r) {
    executeScan();
  }

  // Collect results
  DynamicJsonDocument out(256);
  JsonObject mem = out.createNestedObject("memory");
  JsonObject d = mem.createNestedObject("d");
  d["D0"] = dWords[0];
  d["D1"] = dWords[1];
  d["D2"] = dWords[2];
  d["D3"] = dWords[3];
  d["D4"] = dWords[4];

  String resp;
  serializeJson(out, resp);
  if (request) request->send(200, "application/json", resp);
  infof("SIM Results: %s", resp.c_str());

  // Restore old state
  memcpy(nodes, oldNodes, sizeof(nodes));
  memcpy(links, oldLinks, sizeof(links));
  memcpy(dWords, oldD, sizeof(dWords));
  memcpy(mBits, oldM, sizeof(mBits));
  memcpy(qBits, oldQ, sizeof(qBits));
  nodeCount = oldNodeCount;
  linkCount = oldLinkCount;
  plcStatus = STOP;
}

// ============ SETUP ============
void setup() {
  Serial.begin(115200);
  delay(1000);

  infof("\n\nESP32 S3 WEB PLC v1.0");
  infof("AP Mode + WebSocket + Ladder Logic");
  infof("(ESP32_PLC_Simplified.ino logic integrated)");

  // Preferences 초기화
  prefs.begin("plc", false);
  // Load retentive D flags and values at startup
  for (int i = 0; i < MAX_D_WORDS; ++i) {
    char keyRet[16]; snprintf(keyRet, sizeof(keyRet), "DRET%d", i);
    bool r = prefs.getBool(keyRet, false);
    dRetentive[i] = r;
    if (r) {
      char keyD[16]; snprintf(keyD, sizeof(keyD), "D%d", i);
      unsigned int v = prefs.getUInt(keyD, 0);
      dWords[i] = (uint32_t)v;
    }
  }

  // FastLED 초기화
  FastLED.addLeds<WS2812B, PLC_LED_PIN, GRB>(plc_leds, PLC_NUM_LEDS);
  FastLED.setBrightness(50);
  fill_solid(plc_leds, PLC_NUM_LEDS, CRGB::Blue); FastLED.show();

  // LittleFS 초기화
  if (!LittleFS.begin(true)) {
    warnf("LittleFS mount failed");
    setPlcError("LittleFS mount failed");
    return;
  }
  infof("LittleFS mounted");

  // WiFi AP + STA 모드 설정
  infof("Setting WiFi mode to AP+STA");
  WiFi.mode(WIFI_AP_STA);
  delay(100);  // AP 모드 안정화 대기
  
  // AP 모드 시작
  if (WiFi.softAP(WIFI_SSID, WIFI_PASSWORD)) {
    infof("AP started: %s", WIFI_SSID);
    infof("AP IP: %s", WiFi.softAPIP().toString().c_str());
  } else {
    warnf("AP start failed");
    setPlcError("WiFi AP start failed");
    return;
  }
  
  delay(200);  // AP 시작 안정화 대기

  // --- 자동 STA 재연결: Preferences에 저장된 SSID/PW가 있으면 AP+STA 모드에서 자동으로 연결 시도
  String savedSsid = prefs.getString("sta_ssid", "");
  String savedPass = prefs.getString("sta_pass", "");
  if (savedSsid.length() > 0) {
  infof("Found saved STA credentials: SSID=%s, attempting auto-connect...", savedSsid.c_str());
    // STA 연결 시도 (논블로킹 방식)
    WiFi.begin(savedSsid.c_str(), savedPass.c_str());
    
    // 최대 10초 대기 (블로킹 시간 단축)
    unsigned long start = millis();
    const unsigned long AUTO_CONNECT_TIMEOUT = 10000;
    int dotCount = 0;
    
    while (WiFi.status() != WL_CONNECTED && (millis() - start) < AUTO_CONNECT_TIMEOUT) {
      delay(200);  // 더 짧은 대기 시간
      dbg(".");
      dotCount++;
      if (dotCount % 10 == 0) {
        dbg("[%lu ms]", millis() - start);
      }
    }
    dbg("");
    
    if (WiFi.status() == WL_CONNECTED) {
      staConnected = true;
      staIP = WiFi.localIP();
      infof("Auto STA connected IP: %s, RSSI: %d dBm", staIP.toString().c_str(), WiFi.RSSI());
      broadcastLog("system", String("Auto WiFi Connected: ") + staIP.toString());
    } else {
      staConnected = false;
      warnf("Auto STA connect failed or timed out");
      dbg("WiFi status: %d", WiFi.status());
      broadcastLog("system", "Auto WiFi connect failed or timed out");
      // 연결 실패 시 STA 모드 해제 (AP 안정성 향상)
      WiFi.disconnect(false);  // false = AP는 유지
      delay(100);
    }
  }


  // PLC 메모리 초기화
  initMemory();

  // Preferences에서 PLC 상태 로드
  PLCStatus savedStatus = loadPlcStatusFromPrefs();
  dbg("Loaded saved status: %d", (int)savedStatus);
  setPlcStatus(savedStatus, false); // don't persist again

  // 로직 파일 로드
  loadLogicFile();

  // WebSocket 설정
  ws.onEvent(onWsEvent);
  server.addHandler(&ws);

  // HTTP 엔드포인트 설정
  setupHttpEndpoints();

  // Simulator endpoint for testing executeScan behavior
  server.on("/simulate", HTTP_GET, [](AsyncWebServerRequest *request){
    runSimulatorTest(request);
  });

  // 서버 시작
  server.begin();
  infof("Web server started");

  // 초기 LED 상태
  fill_solid(plc_leds, PLC_NUM_LEDS, CRGB::Blue); FastLED.show();
  dbg("setup() done");
}

// ============ LOOP ============
void loop() {
  ws.cleanupClients();

  // Note: automatic STA periodic checking removed; STA status is updated
  // by the /wifi/connect and /wifi/disconnect handlers.

  // PLC 스캔 실행 (5ms 주기로 반응 속도 개선)
  if (plcStatus == RUN) {
    unsigned long now = millis();
    // If this is the first scan after RUN, execute one immediate scan to
    // ensure MOVE instructions are applied before normal cyclic scanning.
    if (firstScan) {
      firstScan = false;
      executeScan();
      lastStatusBroadcast = millis();
      sendPlcStatus(false);
    }
    if (now - lastScanTime >= SCAN_INTERVAL) {
      lastScanTime = now;
      executeScan();
      
      // 메모리 상태는 100ms 주기로 브로드캐스트 (네트워크 부하 감소)
      if (now - lastStatusBroadcast >= STATUS_BROADCAST_INTERVAL) {
        lastStatusBroadcast = now;
        sendPlcStatus(false);
      }
    }
  }

  // LED 업데이트 (필요시)
  if (ledUpdateNeeded) {
    updatePlcLed();
    ledUpdateNeeded = false;
  }
}

