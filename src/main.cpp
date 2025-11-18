#include <Arduino.h>
#include <NimBLEDevice.h>
#include <Preferences.h>

// ----------------------- CONFIG PINS & PWM -----------------------
static const int PIN_R = 4; //RED
static const int PIN_G = 5; //GREEN
static const int PIN_B = 6; //BLUE
static const int PIN_W = 7; //WHITE

// Si anode commune ou drivers inversés -> true (inverse la PWM)
static const bool COMMON_ANODE = false;

// PWM (LEDC)
static const int PWM_FREQ_HZ = 5000;
static const int PWM_RES_BITS = 8;    // 8 bits = 0..255
static const int CH_R = 0;
static const int CH_G = 1;
static const int CH_B = 2;
static const int CH_W = 3;

// ----------------------- BLE UUIDs (Nordic UART) -----------------
static const char* UART_SERVICE_UUID = "6E400001-B5A3-F393-E0A9-E50E24DCCA9E";
static const char* UART_RX_UUID      = "6E400002-B5A3-F393-E0A9-E50E24DCCA9E"; // write
static const char* UART_TX_UUID      = "6E400003-B5A3-F393-E0A9-E50E24DCCA9E"; // notify

NimBLEServer* pServer = nullptr;
NimBLECharacteristic* pTxChar = nullptr; // notify
NimBLECharacteristic* pRxChar = nullptr; // write
bool deviceConnected = false;

// ----------------------- NVS -----------------------
Preferences prefs;  // namespace: "rgbw"
static const char* NVS_NS = "rgbw";
static const char* NVS_KEY = "last"; // 4 bytes packed RGBA (W in A)

// ----------------------- State -----------------------
struct RGBW8 {
  uint8_t r, g, b, w;
};

RGBW8 current = { 0, 0, 0, 0 };

// ----------------------- Utils -----------------------
static inline uint8_t clamp8(int v) { return (uint8_t) max(0, min(255, v)); }

void applyPWM(const RGBW8& v) {
  auto drive = [&](int ch, int pin, uint8_t val) {
    uint32_t duty = COMMON_ANODE ? (255 - val) : val;
    ledcWrite(ch, duty);
  };
  drive(CH_R, PIN_R, v.r);
  drive(CH_G, PIN_G, v.g);
  drive(CH_B, PIN_B, v.b);
  drive(CH_W, PIN_W, v.w);
}

void saveToNVS(const RGBW8& v) {
  uint32_t packed = (uint32_t)v.r |
                    ((uint32_t)v.g << 8) |
                    ((uint32_t)v.b << 16) |
                    ((uint32_t)v.w << 24);
  prefs.putUInt(NVS_KEY, packed);
}

bool loadFromNVS(RGBW8& out) {
  if (!prefs.isKey(NVS_KEY)) return false;
  uint32_t packed = prefs.getUInt(NVS_KEY, 0);
  out.r = packed & 0xFF;
  out.g = (packed >> 8) & 0xFF;
  out.b = (packed >> 16) & 0xFF;
  out.w = (packed >> 24) & 0xFF;
  return true;
}

void notifyOK() {
  if (deviceConnected && pTxChar) {
    std::string ok = "OK\n";
    pTxChar->setValue(ok);
    pTxChar->notify();
  }
}

void notifyERR(const char* msg) {
  if (deviceConnected && pTxChar) {
    std::string s = "ERR:";
    s += msg;
    s += "\n";
    pTxChar->setValue(s);
    pTxChar->notify();
  }
}

// ----------------------- Parser -----------------------
std::string rxBuffer;

static bool parseRGBA(const std::string& s, RGBW8& out) {
  // s: "r,g,b,w" with ints 0..255
  int r, g, b, w;
  if (sscanf(s.c_str(), "%d,%d,%d,%d", &r, &g, &b, &w) == 4) {
    out.r = clamp8(r);
    out.g = clamp8(g);
    out.b = clamp8(b);
    out.w = clamp8(w);
    return true;
  }
  return false;
}

void handleCommand(const std::string& line) {
  // strip CR/LF/spaces
  std::string s;
  s.reserve(line.size());
  for (char c : line) if (c != '\r' && c != '\n') s.push_back(c);

  if (s.empty()) return;

  // LIVE:
  const std::string livePrefix = "LIVE:";
  if (s.rfind(livePrefix, 0) == 0) {
    RGBW8 v;
    if (!parseRGBA(s.substr(livePrefix.size()), v)) { notifyERR("FORMAT"); return; }
    current = v;
    applyPWM(current);
    return;
  }

  // SAVE:
  const std::string savePrefix = "SAVE:";
  if (s.rfind(savePrefix, 0) == 0) {
    RGBW8 v;
    if (!parseRGBA(s.substr(savePrefix.size()), v)) { notifyERR("FORMAT"); return; }
    current = v;
    applyPWM(current);
    saveToNVS(current);
    notifyOK();
    return;
  }

  // OFF (optionnel)
  if (s == "OFF") {
    current = {0,0,0,0};
    applyPWM(current);
    notifyOK();
    return;
  }

  // PING (optionnel)
  if (s == "PING") {
    notifyOK();
    return;
  }

  // inconnu
  notifyERR("UNKNOWN");
}

// ----------------------- BLE Callbacks -----------------------
class ServerCallbacks : public NimBLEServerCallbacks {
  void onConnect(NimBLEServer* s, ble_gap_conn_desc* desc) override {
    deviceConnected = true;
  }
  void onDisconnect(NimBLEServer* s) override {
    deviceConnected = false;
    // Re-advertise
    NimBLEDevice::startAdvertising();
  }
};

class RxCallbacks : public NimBLECharacteristicCallbacks {
  void onWrite(NimBLECharacteristic* c) override {
    std::string v = c->getValue(); // chunk
    if (v.empty()) return;
    rxBuffer.append(v);
    // Traite par lignes terminées par '\n'
    size_t pos;
    while ((pos = rxBuffer.find('\n')) != std::string::npos) {
      std::string line = rxBuffer.substr(0, pos + 1);
      rxBuffer.erase(0, pos + 1);
      handleCommand(line);
    }
  }
};

// ----------------------- Setup -----------------------
void setup() {
  Serial.begin(115200);
  delay(200);

  // PWM
  ledcSetup(CH_R, PWM_FREQ_HZ, PWM_RES_BITS);
  ledcSetup(CH_G, PWM_FREQ_HZ, PWM_RES_BITS);
  ledcSetup(CH_B, PWM_FREQ_HZ, PWM_RES_BITS);
  ledcSetup(CH_W, PWM_FREQ_HZ, PWM_RES_BITS);
  ledcAttachPin(PIN_R, CH_R);
  ledcAttachPin(PIN_G, CH_G);
  ledcAttachPin(PIN_B, CH_B);
  ledcAttachPin(PIN_W, CH_W);

  // NVS
  prefs.begin(NVS_NS, false);
  if (loadFromNVS(current)) {
    applyPWM(current);
  } else {
    current = {0,0,0,0};
    applyPWM(current);
  }

  // BLE
  NimBLEDevice::init("RGBW"); // nom fixé dans l’advertising ci-dessous
  NimBLEDevice::setPower(ESP_PWR_LVL_P9); // plus de portée

  pServer = NimBLEDevice::createServer();
  pServer->setCallbacks(new ServerCallbacks());

  NimBLEService* pService = pServer->createService(UART_SERVICE_UUID);

  pTxChar = pService->createCharacteristic(
    UART_TX_UUID,
    NIMBLE_PROPERTY::NOTIFY
  );

  pRxChar = pService->createCharacteristic(
    UART_RX_UUID,
    NIMBLE_PROPERTY::WRITE | NIMBLE_PROPERTY::WRITE_NR
  );
  pRxChar->setCallbacks(new RxCallbacks());

  pService->start();

  // Advertising name = "RGBW-XXXX"
  char name[16];
  uint32_t rnd = (uint32_t)esp_timer_get_time();
  sprintf(name, "RGBW-%04X", (unsigned)(rnd & 0xFFFF));
  NimBLEDevice::setDeviceName(name);

  NimBLEAdvertising* pAdv = NimBLEDevice::getAdvertising();
  pAdv->addServiceUUID(UART_SERVICE_UUID);
  pAdv->setAppearance(0x00);
  pAdv->setScanResponse(true);
  pAdv->setMinPreferred(0x06);
  pAdv->setMaxPreferred(0x12);
  pAdv->start();

  Serial.printf("BLE ready as %s\n", name);
}

void loop() {
  // rien à faire ici ; tout vient des callbacks BLE
}