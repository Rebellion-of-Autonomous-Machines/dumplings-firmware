#include <Arduino.h>
#include <DallasTemperature.h>
#include <DNSServer.h>
#include <ETH.h>
#include <ModbusTCP.h>
#include <OneWire.h>
#include <Preferences.h>
#include <WebServer.h>
#include <WiFi.h>
#include <Wire.h>
#include <esp_timer.h>

static const uint8_t I2C_SDA = 4;
static const uint8_t I2C_SCL = 5;
static const uint8_t RELAY_EXPANDER_1 = 0x24; // Channels 1-8
static const uint8_t RELAY_EXPANDER_2 = 0x25; // Channels 9-16
static const uint8_t INPUT_EXPANDER = 0x22;
static const uint8_t FLOAT_SENSOR_BIT = 7;
static const uint8_t UPPER_LEVEL_SENSOR_BIT = 6;
static const bool FLOAT_SENSOR_ACTIVE_LOW = true;
static const bool UPPER_LEVEL_ACTIVE_LOW = false;
static const uint32_t UPPER_LEVEL_DEBOUNCE_MS = 3000;
static const uint32_t ALARM_RESET_STABLE_MS = 3000;
static const uint32_t AUTO_FILL_INTERVAL_MS = 2UL * 60UL * 1000UL;
static const uint32_t MAX_FILL_STAGE_MS = 5UL * 60UL * 1000UL;
static const uint8_t DALLAS_PIN = 32;
static const uint32_t TEMPERATURE_READ_INTERVAL_MS = 1000;
static const uint32_t TEMPERATURE_ALARM_TIMEOUT_MS = 60UL * 1000UL;
static const float WATER_OVERHEAT_C = 105.0f;
static const float WATER_OVERHEAT_RESET_C = 103.0f;
static const float WATER_RAPID_RISE_C_PER_SECOND = 10.0f;
static const uint8_t DRIVE_COUNT = 3;
static const uint8_t RELAY_CHANNEL_COUNT = 16;
static const uint16_t RELAY_DEADTIME_MS = 120;
static const uint8_t FILL_VALVE_CHANNEL = 9;
static const uint8_t DRAIN_VALVE_CHANNEL = 10;
static const uint32_t VALVE_LOCK_MS = 4000;
static const uint8_t HEATER_PHASE_A_CHANNEL = 11;
static const uint8_t HEATER_PHASE_B_CHANNEL = 12;
static const uint8_t HEATER_PHASE_C_CHANNEL = 13;

static const uint8_t KC_ETH_PHY_ADDRESS = 0;
static const int8_t KC_ETH_POWER_PIN = -1;
static const uint8_t KC_ETH_MDC_PIN = 23;
static const uint8_t KC_ETH_MDIO_PIN = 18;
static const uint16_t MODBUS_TCP_PORT = 502;
static const uint32_t MODBUS_CLIENT_IDLE_TIMEOUT_MS = 3UL * 60UL * 1000UL;
static const IPAddress DEFAULT_ETHERNET_IP(192, 168, 86, 105);
static const IPAddress DEFAULT_ETHERNET_GATEWAY(192, 168, 86, 1);
static const IPAddress DEFAULT_ETHERNET_SUBNET(255, 255, 255, 0);

struct NetworkSettings {
  uint32_t marker;
  uint32_t ip;
  uint32_t subnet;
  uint32_t gateway;
  uint32_t dns;
  uint32_t useDhcp;
};

static const uint32_t NETWORK_SETTINGS_MARKER = 0x4E455431;
NetworkSettings networkSettings = {
  NETWORK_SETTINGS_MARKER,
  static_cast<uint32_t>(DEFAULT_ETHERNET_IP),
  static_cast<uint32_t>(DEFAULT_ETHERNET_SUBNET),
  static_cast<uint32_t>(DEFAULT_ETHERNET_GATEWAY),
  static_cast<uint32_t>(DEFAULT_ETHERNET_GATEWAY),
  0
};
bool networkApplyPending = false;
uint32_t networkApplyRequestedAtMs = 0;

const char* ap_ssid = "dumplings";
const char* ap_password = "clickclick";

uint32_t lowerTimeMs = 3500;
uint32_t raiseFullTimeMs = 3500;
uint32_t raiseBeforeShakeTimeMs = 1750;
uint32_t shakeUpTimeMs = 250;
uint32_t shakeDownTimeMs = 250;
uint8_t shakeCount = 8;

WebServer server(80);
DNSServer dnsServer;
class IdleTimeoutModbusTCP : public ModbusTCP {
 public:
  void task() {
    uint32_t nowMs = millis();
    for (uint8_t clientIndex = 0; clientIndex < MODBUSIP_MAX_CLIENTS; clientIndex++) {
      WiFiClient* client = tcpclient[clientIndex];
      if (!client || !client->connected()) {
        clientPorts[clientIndex] = 0;
        continue;
      }
      uint32_t clientIp = static_cast<uint32_t>(client->remoteIP());
      uint16_t clientPort = client->remotePort();
      if (clientPorts[clientIndex] != clientPort || clientIps[clientIndex] != clientIp) {
        clientIps[clientIndex] = clientIp;
        clientPorts[clientIndex] = clientPort;
        lastActivityMs[clientIndex] = nowMs;
      } else if (client->available() > 0) {
        lastActivityMs[clientIndex] = nowMs;
      } else if (nowMs - lastActivityMs[clientIndex] >= MODBUS_CLIENT_IDLE_TIMEOUT_MS) {
        client->stop();
        delete client;
        tcpclient[clientIndex] = nullptr;
        tcpServerConnection &= ~(1U << clientIndex);
        clientPorts[clientIndex] = 0;
      }
    }
    ModbusTCP::task();
  }

 private:
  uint32_t clientIps[MODBUSIP_MAX_CLIENTS] = {};
  uint16_t clientPorts[MODBUSIP_MAX_CLIENTS] = {};
  uint32_t lastActivityMs[MODBUSIP_MAX_CLIENTS] = {};
};

IdleTimeoutModbusTCP mb;
Preferences preferences;
OneWire oneWire(DALLAS_PIN);
DallasTemperature dallasSensors(&oneWire);

static const uint16_t DNS_PORT = 53;

enum ModbusReg : uint16_t {
  REG_STAT_MODE = 0,
  REG_STAT_ERROR = 1,
  REG_MAN_TEMPERATURE_C = 6,
  REG_HEATER_CONTROL = 7,
  REG_FILL_CONTROL = 8,
  REG_BASKET_BASE = 100,
  REG_BASKET_STRIDE = 100,
  REG_LOWER_TIME_MS = 400,
  REG_RAISE_FULL_TIME_MS = 401,
  REG_RAISE_BEFORE_SHAKE_MS = 402,
  REG_SHAKE_UP_TIME_MS = 403,
  REG_SHAKE_DOWN_TIME_MS = 404,
  REG_SHAKE_COUNT = 405,
  REG_VALVE_CONTROL = 406,
  REG_SERVICE_COMMAND = 407,
  REG_COMMAND_RESULT = 408,
  REG_PROTOCOL_VERSION = 409,
  REG_COMMAND_DRIVE = 410,
  REG_COOK_TEMPERATURE_X10 = 411,
  REG_COOK_TIME_BASE = 412,
  REG_THERMOSTAT_HYSTERESIS_X10 = 415,
  REG_THERMOSTAT_MIN_ON_SECONDS = 416,
  REG_THERMOSTAT_MIN_OFF_SECONDS = 417,
  REG_COOK_READY_DELTA_X10 = 418
};

enum ModbusInputReg : uint16_t {
  INPUT_UPTIME_HOURS = 0,
  INPUT_HEAT_HOURS = 1,
  INPUT_WATER_TEMPERATURE_X10 = 2,
  INPUT_WATER_LEVEL = 3,
  INPUT_FILL_ACTIVE = 4,
  INPUT_WATER_READY = 5,
  INPUT_HEAT_OPERATION = 6,
  INPUT_HEAT_ERROR = 7,
  INPUT_BASKET_BASE = 100,
  INPUT_BASKET_STRIDE = 100,
  INPUT_END_BASE = 420,
  INPUT_RELAY_BASE = 450,
  INPUT_TEMPERATURE_X10 = 470,
  INPUT_DALLAS_COUNT = 471,
  INPUT_FLOAT_SENSOR = 472,
  INPUT_VALVE_STATUS = 473,
  INPUT_HEATER_STATUS = 474,
  INPUT_GLOBAL_STATUS = 475,
  INPUT_FILL_STATE = 476,
  INPUT_DRAIN_STATE = 477,
  INPUT_HEATER_STATE = 478,
  INPUT_VALVE_LOCK_SECONDS = 479,
  INPUT_DRIVE_BASE = 480,
  INPUT_UPPER_LEVEL = 495,
  INPUT_AUTO_FILL_STATE = 496,
  INPUT_AUTO_FILL_NEXT_SECONDS = 497,
  INPUT_ALARM_RESET_READY = 498,
  INPUT_COOK_STATE_BASE = 499,
  INPUT_COOK_REMAINING_BASE = 502,
  INPUT_HEATING_ENABLE = 505,
  INPUT_CONTACTOR_LOCK_SECONDS = 506,
  INPUT_THERMOSTAT_ON_X10 = 507,
  INPUT_THERMOSTAT_OFF_X10 = 508,
  INPUT_TEMPERATURE_RATE_X100 = 509,
  INPUT_LEARNED_CYCLES = 510
};

enum ModbusCommand : uint16_t {
  CMD_NONE = 0,
  CMD_SAVE_SETTINGS = 4,
  CMD_STARTUP_RAISE = 5,
  CMD_RESET_ALARM = 6,
  CMD_START_COOK = 7,
  CMD_CANCEL_COOK = 8
};

enum ModbusCommandResult : uint16_t {
  CMD_RES_OK = 0,
  CMD_RES_UNKNOWN_CMD = 1,
  CMD_RES_BUSY = 2,
  CMD_RES_INVALID_ARG = 3
};

enum AlarmCode : uint8_t {
  ALARM_NONE = 0,
  ALARM_LEVEL_CONFLICT = 1,
  ALARM_LOWER_TIMEOUT = 2,
  ALARM_UPPER_TIMEOUT = 3,
  ALARM_DALLAS_BUS = 4,
  ALARM_DALLAS_RANGE = 5,
  ALARM_WATER_OVERHEAT = 6
};

enum LiftDirection : uint8_t {
  LIFT_STOP = 0,
  LIFT_UP = 1,
  LIFT_DOWN = 2
};

enum LiftSequence : uint8_t {
  SEQUENCE_IDLE = 0,
  SEQUENCE_LOWERING = 1,
  SEQUENCE_RAISE_INITIAL = 2,
  SEQUENCE_SHAKE_UP = 3,
  SEQUENCE_SHAKE_DOWN = 4,
  SEQUENCE_RAISE_FINAL = 5,
  SEQUENCE_DONE = 6
};

enum LiftPosition : uint8_t {
  POSITION_UNKNOWN = 0,
  POSITION_TOP = 1,
  POSITION_BOTTOM = 2
};

struct DriveConfig {
  uint8_t upChannel;
  uint8_t downChannel;
};

struct DriveState {
  LiftDirection direction;
  LiftSequence sequence;
  LiftPosition position;
  uint32_t stepStartedAtMs;
  uint32_t stepDurationMs;
  uint32_t sequenceFinishedAtMs;
  uint8_t completedShakeCycles;
};

enum CookState : uint8_t {
  COOK_IDLE = 0,
  COOK_WAIT_TEMPERATURE = 1,
  COOK_LOWERING = 2,
  COOK_RUNNING = 3,
  COOK_RAISING = 4,
  COOK_COMPLETE = 5
};

struct CookCycle {
  CookState state;
  uint16_t setSeconds;
  uint32_t remainingMs;
  uint32_t lastTickMs;
};

class ThermalAnticipation {
 public:
  void resetSamples() {
    hasSample = false;
    tracking = false;
    rateCPerSecond = 0.0f;
  }

  void sample(float temperatureC, uint32_t nowMs) {
    if (!isfinite(temperatureC)) {
      resetSamples();
      return;
    }
    if (!hasSample || nowMs - sampledAtMs > 5000) {
      sampledAtMs = nowMs;
      sampledTemperatureC = temperatureC;
      hasSample = true;
      return;
    }
    uint32_t elapsedMs = nowMs - sampledAtMs;
    if (elapsedMs < 2000) {
      return;
    }
    float measuredRate = (temperatureC - sampledTemperatureC) * 1000.0f / elapsedMs;
    sampledAtMs = nowMs;
    sampledTemperatureC = temperatureC;
    if (fabsf(measuredRate) > 1.0f) {
      resetSamples();
      return;
    }
    float weight = elapsedMs / (4000.0f + elapsedMs);
    rateCPerSecond += weight * (measuredRate - rateCPerSecond);
    if (!tracking) {
      return;
    }
    if (nowMs - switchedAtMs > 180000) {
      tracking = false;
      return;
    }
    if ((trackPeak && temperatureC > extremumC) || (!trackPeak && temperatureC < extremumC)) {
      extremumC = temperatureC;
      reversalSamples = 0;
    }
    bool reversed = trackPeak
      ? extremumC - temperatureC >= 0.2f && rateCPerSecond < -0.003f
      : temperatureC - extremumC >= 0.2f && rateCPerSecond > 0.003f;
    reversalSamples = reversed ? reversalSamples + 1 : 0;
    if (reversalSamples < 3) {
      return;
    }
    float travelC = fabsf(extremumC - switchTemperatureC);
    float measuredSeconds = fminf(180.0f, travelC / switchSpeedCPerSecond);
    float& estimate = trackPeak ? offLookaheadSeconds : onLookaheadSeconds;
    estimate += 0.25f * (measuredSeconds - estimate);
    if (learnedCycleCount < 65535) {
      learnedCycleCount++;
    }
    tracking = false;
  }

  void switched(bool switchedOn, float temperatureC, uint32_t nowMs) {
    tracking = false;
    float speed = switchedOn ? -rateCPerSecond : rateCPerSecond;
    if (!hasSample || !isfinite(temperatureC) || speed < 0.003f) {
      return;
    }
    tracking = true;
    trackPeak = !switchedOn;
    switchSpeedCPerSecond = speed;
    switchTemperatureC = temperatureC;
    extremumC = temperatureC;
    switchedAtMs = nowMs;
    reversalSamples = 0;
  }

  float offThreshold(float targetC) const {
    return targetC - fminf(3.0f, fmaxf(0.0f, rateCPerSecond * offLookaheadSeconds));
  }

  float onThreshold(float targetC, float hysteresisC) const {
    float advanceC = fminf(1.0f, fmaxf(0.0f, -rateCPerSecond * onLookaheadSeconds));
    return fminf(targetC, targetC - hysteresisC + advanceC);
  }

  float ratePerMinute() const { return rateCPerSecond * 60.0f; }
  uint16_t learnedCycles() const { return learnedCycleCount; }

 private:
  float rateCPerSecond = 0.0f;
  float sampledTemperatureC = 0.0f;
  float switchTemperatureC = 0.0f;
  float switchSpeedCPerSecond = 0.0f;
  float extremumC = 0.0f;
  float offLookaheadSeconds = 30.0f;
  float onLookaheadSeconds = 15.0f;
  uint32_t sampledAtMs = 0;
  uint32_t switchedAtMs = 0;
  uint16_t learnedCycleCount = 0;
  uint8_t reversalSamples = 0;
  bool hasSample = false;
  bool tracking = false;
  bool trackPeak = false;
};

DriveConfig driveConfigs[DRIVE_COUNT] = {
  {1, 2},
  {3, 4},
  {5, 6}
};

DriveState drives[DRIVE_COUNT];
CookCycle cookCycles[DRIVE_COUNT] = {
  {COOK_IDLE, 20, 0, 0},
  {COOK_IDLE, 20, 0, 0},
  {COOK_IDLE, 20, 0, 0}
};
uint16_t basketModes[DRIVE_COUNT] = {1, 1, 1};
ThermalAnticipation thermalAnticipation;
uint16_t cookTemperatureX10 = 980;
uint16_t thermostatHysteresisX10 = 20;
uint16_t thermostatMinOnSeconds = 60;
uint16_t thermostatMinOffSeconds = 60;
uint16_t cookReadyDeltaX10 = 20;
bool relayOn[RELAY_CHANNEL_COUNT] = {false};
bool floatSensorActive = false;
bool upperLevelActive = false;
bool upperLevelRawActive = false;
bool upperLevelCandidate = false;
bool upperLevelConfirmed = false;
bool upperSensorValid = false;
uint32_t upperLevelCandidateAtMs = 0;
bool levelConflictCandidate = false;
uint32_t levelConflictCandidateAtMs = 0;
uint8_t inputExpanderRaw = 0xFF;
bool fillValveOn = false;
bool drainValveOn = false;
uint32_t valveChangedAtMs[2] = {0, 0};
bool valveMotionStarted[2] = {false, false};
bool startupInProgress = true;
bool autoFillActive = false;
AlarmCode alarmCode = ALARM_NONE;
uint32_t alarmCauseClearedAtMs = 0;
bool lowerLevelReachedDuringFill = false;
uint32_t lowerLevelReachedAtMs = 0;
uint32_t lastAutoFillCheckMs = 0;
bool modbusReady = false;
bool heaterOn = false;
bool heatingEnabled = false;
uint16_t heatOperationStatus = 0;
uint16_t heatOperationError = 0;
uint64_t heaterOnAccumulatedUs = 0;
uint64_t heaterOnStartedAtUs = 0;
uint32_t contactorLastChangeMs = 0;
bool contactorHasSwitched = false;
bool ethernetStarted = false;
float waterTemperatureC = NAN;
float rawWaterTemperatureC = NAN;
uint32_t lastValidTemperatureMs = 0;
bool temperatureReadValid = false;
uint32_t temperatureMonitoringStartedMs = 0;
uint8_t dallasDeviceCount = 0;
uint32_t lastTemperatureReadMs = 0;
bool temperatureConversionPending = false;
uint32_t temperatureConversionStartMs = 0;

void syncModbusRegistersFromState();
void syncValveModbusRegisters();
void syncHeaterModbusRegisters();
bool driveBusy(uint8_t driveIndex);
bool heaterInterlockOk();
bool heaterStartAllowed();
void enforceHeaterInterlock();
void setHeater(bool enabled);
void enterAlarm(AlarmCode code);
bool canResetAlarm();
void resetAlarm();

bool parseIPv4(const String& text, IPAddress& address) {
  String value = text;
  value.trim();
  return address.fromString(value);
}

bool validNetworkSettings(const NetworkSettings& settings) {
  if (settings.marker != NETWORK_SETTINGS_MARKER || settings.useDhcp > 1) {
    return false;
  }
  IPAddress ip(settings.ip);
  IPAddress subnet(settings.subnet);
  IPAddress gateway(settings.gateway);
  IPAddress dns(settings.dns);
  uint32_t mask = (static_cast<uint32_t>(subnet[0]) << 24) |
                  (static_cast<uint32_t>(subnet[1]) << 16) |
                  (static_cast<uint32_t>(subnet[2]) << 8) | subnet[3];
  uint32_t wildcard = ~mask;
  if (mask == 0 || mask == 0xFFFFFFFF || (wildcard & (wildcard + 1)) != 0) {
    return false;
  }
  if (ip[0] == 0 || ip[0] >= 224 || gateway[0] == 0 || gateway[0] >= 224 ||
      dns[0] == 0 || dns[0] >= 224 || ip == gateway) {
    return false;
  }
  return (settings.ip & settings.subnet) == (settings.gateway & settings.subnet);
}

void loadNetworkSettings() {
  Preferences storage;
  if (!storage.begin("ethernet", true)) {
    return;
  }
  NetworkSettings saved;
  if (storage.getBytesLength("config") == sizeof(saved) &&
      storage.getBytes("config", &saved, sizeof(saved)) == sizeof(saved) &&
      validNetworkSettings(saved)) {
    networkSettings = saved;
  }
  storage.end();
}

bool saveNetworkSettings(const NetworkSettings& settings) {
  Preferences storage;
  if (!storage.begin("ethernet", false)) {
    return false;
  }
  bool saved = storage.putBytes("config", &settings, sizeof(settings)) == sizeof(settings);
  storage.end();
  return saved;
}

bool applyEthernetSettings() {
  if (networkSettings.useDhcp) {
    return ETH.config(IPAddress(0, 0, 0, 0), IPAddress(0, 0, 0, 0), IPAddress(0, 0, 0, 0));
  }
  return ETH.config(IPAddress(networkSettings.ip), IPAddress(networkSettings.gateway),
                    IPAddress(networkSettings.subnet), IPAddress(networkSettings.dns));
}

void onNetworkEvent(WiFiEvent_t event) {
  switch (event) {
    case ARDUINO_EVENT_ETH_START:
      Serial.println("Ethernet: started");
      break;
    case ARDUINO_EVENT_ETH_CONNECTED:
      Serial.println("Ethernet: cable link up");
      break;
    case ARDUINO_EVENT_ETH_GOT_IP:
      Serial.print("Ethernet IP: ");
      Serial.println(ETH.localIP());
      break;
    case ARDUINO_EVENT_ETH_DISCONNECTED:
      Serial.println("Ethernet: cable link down");
      break;
    case ARDUINO_EVENT_ETH_STOP:
      Serial.println("Ethernet: stopped");
      break;
    default:
      break;
  }
}

uint16_t clampU16(uint32_t value) {
  return value > 65535 ? 65535 : static_cast<uint16_t>(value);
}

uint16_t floatToI16Reg(float value, float scale) {
  int32_t scaled = static_cast<int32_t>(lroundf(value * scale));
  if (scaled < -32768) {
    scaled = -32768;
  }
  if (scaled > 32767) {
    scaled = 32767;
  }
  return static_cast<uint16_t>(static_cast<int16_t>(scaled));
}

bool validDriveIndex(uint8_t driveIndex) {
  return driveIndex < DRIVE_COUNT;
}

bool validTimingSettings(
  uint32_t lowerMs,
  uint32_t raiseFullMs,
  uint32_t raiseBeforeShakeMs,
  uint32_t shakeUpMs,
  uint32_t shakeDownMs,
  uint16_t shakes
) {
  return lowerMs > 0 &&
         raiseFullMs > 0 &&
         raiseBeforeShakeMs <= raiseFullMs &&
         shakeUpMs <= 65535 &&
         shakeDownMs <= 65535 &&
         shakes <= 100;
}

void loadTimingSettings() {
  preferences.begin("lift", true);
  uint32_t savedLowerTimeMs = preferences.getUInt("lower", lowerTimeMs);
  uint32_t savedRaiseFullTimeMs = preferences.getUInt("raiseFull", raiseFullTimeMs);
  uint32_t savedRaiseBeforeShakeTimeMs = preferences.getUInt("raisePre", raiseBeforeShakeTimeMs);
  uint32_t savedShakeUpTimeMs = preferences.getUInt("shakeUp", shakeUpTimeMs);
  uint32_t savedShakeDownTimeMs = preferences.getUInt("shakeDown", shakeDownTimeMs);
  uint16_t savedShakeCount = preferences.getUShort("shakeCnt", shakeCount);
  uint16_t savedCookTemperature = preferences.getUShort("cookTemp", cookTemperatureX10);
  uint16_t savedHysteresis = preferences.getUShort("hystX10", thermostatHysteresisX10);
  uint16_t savedMinOn = preferences.getUShort("minOn", thermostatMinOnSeconds);
  uint16_t savedMinOff = preferences.getUShort("minOff", thermostatMinOffSeconds);
  uint16_t savedReadyDelta = preferences.getUShort("readyDelta", cookReadyDeltaX10);
  uint16_t savedCookTimes[DRIVE_COUNT];
  for (uint8_t driveIndex = 0; driveIndex < DRIVE_COUNT; driveIndex++) {
    char key[12];
    snprintf(key, sizeof(key), "cookTime%u", driveIndex);
    savedCookTimes[driveIndex] = preferences.getUShort(key, cookCycles[driveIndex].setSeconds);
  }
  preferences.end();

  if (savedCookTemperature >= 300 && savedCookTemperature <= 1000) {
    cookTemperatureX10 = savedCookTemperature;
  }
  if (savedHysteresis >= 5 && savedHysteresis <= 100) {
    thermostatHysteresisX10 = savedHysteresis;
  }
  if (savedMinOn >= 30 && savedMinOn <= 600) {
    thermostatMinOnSeconds = savedMinOn;
  }
  if (savedMinOff >= 30 && savedMinOff <= 600) {
    thermostatMinOffSeconds = savedMinOff;
  }
  if (savedReadyDelta <= 30) {
    cookReadyDeltaX10 = savedReadyDelta;
  }
  for (uint8_t driveIndex = 0; driveIndex < DRIVE_COUNT; driveIndex++) {
    if (savedCookTimes[driveIndex] >= 1) {
      cookCycles[driveIndex].setSeconds = savedCookTimes[driveIndex];
    }
  }

  if (!validTimingSettings(
        savedLowerTimeMs,
        savedRaiseFullTimeMs,
        savedRaiseBeforeShakeTimeMs,
        savedShakeUpTimeMs,
        savedShakeDownTimeMs,
        savedShakeCount
      )) {
    return;
  }

  lowerTimeMs = savedLowerTimeMs;
  raiseFullTimeMs = savedRaiseFullTimeMs;
  raiseBeforeShakeTimeMs = savedRaiseBeforeShakeTimeMs;
  shakeUpTimeMs = savedShakeUpTimeMs;
  shakeDownTimeMs = savedShakeDownTimeMs;
  shakeCount = static_cast<uint8_t>(savedShakeCount);
}

void saveTimingSettings() {
  preferences.begin("lift", false);
  preferences.putUInt("lower", lowerTimeMs);
  preferences.putUInt("raiseFull", raiseFullTimeMs);
  preferences.putUInt("raisePre", raiseBeforeShakeTimeMs);
  preferences.putUInt("shakeUp", shakeUpTimeMs);
  preferences.putUInt("shakeDown", shakeDownTimeMs);
  preferences.putUShort("shakeCnt", shakeCount);
  preferences.putUShort("cookTemp", cookTemperatureX10);
  preferences.putUShort("hystX10", thermostatHysteresisX10);
  preferences.putUShort("minOn", thermostatMinOnSeconds);
  preferences.putUShort("minOff", thermostatMinOffSeconds);
  preferences.putUShort("readyDelta", cookReadyDeltaX10);
  for (uint8_t driveIndex = 0; driveIndex < DRIVE_COUNT; driveIndex++) {
    char key[12];
    snprintf(key, sizeof(key), "cookTime%u", driveIndex);
    preferences.putUShort(key, cookCycles[driveIndex].setSeconds);
  }
  preferences.end();
}

void writeExpander(uint8_t address, uint8_t value) {
  Wire.beginTransmission(address);
  Wire.write(value);
  Wire.endTransmission();
}

void initInputExpander() {
  Wire.beginTransmission(INPUT_EXPANDER);
  Wire.write(0xFF);
  Wire.endTransmission();
}

void updateFloatSensor() {
  Wire.requestFrom(INPUT_EXPANDER, static_cast<uint8_t>(1));
  if (Wire.available() < 1) {
    floatSensorActive = false;
    upperSensorValid = false;
    upperLevelRawActive = false;
    upperLevelConfirmed = false;
    upperLevelCandidateAtMs = 0;
    levelConflictCandidate = false;
    return;
  }

  inputExpanderRaw = Wire.read();
  upperSensorValid = true;
  bool bitState = bitRead(inputExpanderRaw, FLOAT_SENSOR_BIT);
  floatSensorActive = FLOAT_SENSOR_ACTIVE_LOW ? !bitState : bitState;
  bool upperBitState = bitRead(inputExpanderRaw, UPPER_LEVEL_SENSOR_BIT);
  bool upperSample = UPPER_LEVEL_ACTIVE_LOW ? !upperBitState : upperBitState;
  upperLevelRawActive = upperSample;
  uint32_t nowMs = millis();
  if (upperLevelCandidateAtMs == 0 || upperSample != upperLevelCandidate) {
    upperLevelCandidate = upperSample;
    upperLevelCandidateAtMs = nowMs;
  }
  if (nowMs - upperLevelCandidateAtMs >= UPPER_LEVEL_DEBOUNCE_MS) {
    upperLevelActive = upperLevelCandidate;
    upperLevelConfirmed = true;
  }
  bool conflictSample = upperSample && !floatSensorActive;
  if (conflictSample && !levelConflictCandidate) {
    levelConflictCandidateAtMs = nowMs;
  }
  levelConflictCandidate = conflictSample;
}

void updateDallasTemperature(uint32_t nowMs) {
  if (temperatureConversionPending) {
    if (nowMs - temperatureConversionStartMs < 750) {
      return;
    }

    float temperatureC = dallasSensors.getTempCByIndex(0);
    AlarmCode sensorAlarm = ALARM_NONE;
    if (!isfinite(temperatureC) || temperatureC == DEVICE_DISCONNECTED_C) {
      sensorAlarm = ALARM_DALLAS_BUS;
    } else if (temperatureC < 0.0f) {
      sensorAlarm = ALARM_DALLAS_RANGE;
    } else if (temperatureC >= WATER_OVERHEAT_C ||
               (lastValidTemperatureMs != 0 && nowMs > lastValidTemperatureMs &&
                (temperatureC - rawWaterTemperatureC) * 1000.0f /
                (nowMs - lastValidTemperatureMs) > WATER_RAPID_RISE_C_PER_SECOND)) {
      sensorAlarm = ALARM_WATER_OVERHEAT;
    }
    temperatureReadValid = sensorAlarm == ALARM_NONE;
    if (sensorAlarm != ALARM_NONE && sensorAlarm != ALARM_DALLAS_BUS) {
      waterTemperatureC = NAN;
      thermalAnticipation.resetSamples();
      rawWaterTemperatureC = temperatureC;
      lastValidTemperatureMs = 0;
      enterAlarm(sensorAlarm);
    } else if (sensorAlarm == ALARM_NONE) {
      rawWaterTemperatureC = temperatureC;
      waterTemperatureC = isfinite(waterTemperatureC)
        ? 0.25f * temperatureC + 0.75f * waterTemperatureC : temperatureC;
      lastValidTemperatureMs = nowMs;
      if (dallasDeviceCount == 0) {
        dallasSensors.begin();
        dallasDeviceCount = dallasSensors.getDeviceCount();
      }
      if (heatingEnabled && alarmCode == ALARM_NONE) {
        thermalAnticipation.sample(waterTemperatureC, nowMs);
      } else {
        thermalAnticipation.resetSamples();
      }
    }
    temperatureConversionPending = false;
    return;
  }

  if (lastTemperatureReadMs != 0 && nowMs - lastTemperatureReadMs < TEMPERATURE_READ_INTERVAL_MS) {
    return;
  }

  lastTemperatureReadMs = nowMs;
  dallasSensors.requestTemperatures();
  temperatureConversionStartMs = nowMs;
  temperatureConversionPending = true;
}

void writeRelayOutputs() {
  uint8_t expander1Value = 0xFF;
  uint8_t expander2Value = 0xFF;

  for (uint8_t logicalChannel = 1; logicalChannel <= RELAY_CHANNEL_COUNT; logicalChannel++) {
    if (!relayOn[logicalChannel - 1]) {
      continue;
    }

    uint8_t hardwareChannel = (RELAY_CHANNEL_COUNT + 1) - logicalChannel;
    if (hardwareChannel <= 8) {
      bitClear(expander1Value, hardwareChannel - 1);
    } else {
      bitClear(expander2Value, hardwareChannel - 9);
    }
  }

  writeExpander(RELAY_EXPANDER_1, expander1Value);
  writeExpander(RELAY_EXPANDER_2, expander2Value);
}

void setRelayChannel(uint8_t channel, bool enabled) {
  if (channel < 1 || channel > RELAY_CHANNEL_COUNT) {
    return;
  }

  relayOn[channel - 1] = enabled;
}

void setAllRelaysOff() {
  for (uint8_t i = 0; i < RELAY_CHANNEL_COUNT; i++) {
    relayOn[i] = false;
  }
  fillValveOn = false;
  drainValveOn = false;
  heaterOn = false;
  heatingEnabled = false;
  writeRelayOutputs();
}

void initializeRelayExpandersSafe() {
  Wire.begin(I2C_SDA, I2C_SCL);
  Wire.setClock(100000);
  initInputExpander();

  for (uint8_t i = 0; i < 3; i++) {
    setAllRelaysOff();
    delay(5);
  }
}

void writeDriveRelays(uint8_t driveIndex, bool upOn, bool downOn) {
  if (!validDriveIndex(driveIndex)) {
    return;
  }

  setRelayChannel(driveConfigs[driveIndex].upChannel, upOn);
  setRelayChannel(driveConfigs[driveIndex].downChannel, downOn);
  writeRelayOutputs();
}

void setFillValve(bool enabled) {
  bool changed = fillValveOn != enabled;
  fillValveOn = enabled;
  setRelayChannel(FILL_VALVE_CHANNEL, enabled);
  enforceHeaterInterlock();
  writeRelayOutputs();
  if (changed) {
    valveChangedAtMs[0] = millis();
    valveMotionStarted[0] = true;
    if (enabled) {
      lowerLevelReachedDuringFill = false;
      autoFillActive = false;
      lastAutoFillCheckMs = valveChangedAtMs[0];
    } else {
      lowerLevelReachedDuringFill = floatSensorActive;
      lowerLevelReachedAtMs = valveChangedAtMs[0];
    }
  }
  syncValveModbusRegisters();
}

void setDrainValve(bool enabled) {
  if (!enabled && (heatingEnabled || heaterOn)) {
    setHeater(false);
  }
  bool changed = drainValveOn != enabled;
  drainValveOn = enabled;
  setRelayChannel(DRAIN_VALVE_CHANNEL, enabled);
  enforceHeaterInterlock();
  writeRelayOutputs();
  if (changed) {
    valveChangedAtMs[1] = millis();
    valveMotionStarted[1] = true;
  }
  syncValveModbusRegisters();
}

uint32_t valveLockRemainingMs(uint8_t valveIndex) {
  if (valveIndex >= 2 || !valveMotionStarted[valveIndex]) {
    return 0;
  }
  uint32_t elapsedMs = millis() - valveChangedAtMs[valveIndex];
  return elapsedMs >= VALVE_LOCK_MS ? 0 : VALVE_LOCK_MS - elapsedMs;
}

bool canChangeValve(uint8_t valveIndex, bool enabled) {
  if (valveIndex >= 2) {
    return false;
  }
  bool currentState = valveIndex == 0 ? fillValveOn : drainValveOn;
  if (enabled == currentState) {
    return false;
  }
  if (valveIndex == 0) {
    if (enabled) {
      return true;
    }
    return upperSensorValid && upperLevelConfirmed && !upperLevelActive &&
           !upperLevelRawActive &&
           valveLockRemainingMs(0) == 0;
  }
  return valveLockRemainingMs(valveIndex) == 0;
}

bool requestValveState(uint8_t valveIndex, bool enabled) {
  if (!canChangeValve(valveIndex, enabled)) {
    return false;
  }
  if (valveIndex == 0) {
    setFillValve(enabled);
  } else {
    setDrainValve(enabled);
  }
  return true;
}

uint16_t valveStatusBits() {
  uint16_t bits = 0;
  if (fillValveOn) {
    bits |= (1U << 0);
  }
  if (drainValveOn) {
    bits |= (1U << 1);
  }
  return bits;
}

bool levelSensorConflict() {
  return upperSensorValid && levelConflictCandidate &&
         millis() - levelConflictCandidateAtMs >= UPPER_LEVEL_DEBOUNCE_MS;
}

bool alarmCauseCleared() {
  if (alarmCode == ALARM_DALLAS_BUS || alarmCode == ALARM_DALLAS_RANGE ||
      alarmCode == ALARM_WATER_OVERHEAT) {
    return temperatureReadValid && isfinite(rawWaterTemperatureC) &&
           isfinite(waterTemperatureC) &&
           rawWaterTemperatureC >= 0.0f &&
           rawWaterTemperatureC < WATER_OVERHEAT_RESET_C &&
           lastValidTemperatureMs != 0 &&
           millis() - lastValidTemperatureMs <= TEMPERATURE_ALARM_TIMEOUT_MS &&
           !levelSensorConflict();
  }
  if (!upperSensorValid || levelSensorConflict()) {
    return false;
  }
  if (alarmCode == ALARM_LOWER_TIMEOUT || alarmCode == ALARM_UPPER_TIMEOUT) {
    return true;
  }
  return alarmCode == ALARM_LEVEL_CONFLICT;
}

void updateAlarmResetReadiness(uint32_t nowMs) {
  if (!alarmCauseCleared()) {
    alarmCauseClearedAtMs = 0;
  } else if (alarmCauseClearedAtMs == 0) {
    alarmCauseClearedAtMs = nowMs;
  }
}

bool heaterInterlockOk() {
  return alarmCode == ALARM_NONE && drainValveOn && floatSensorActive &&
         !levelSensorConflict() &&
         isfinite(waterTemperatureC) && lastValidTemperatureMs != 0 &&
          millis() - lastValidTemperatureMs <= TEMPERATURE_ALARM_TIMEOUT_MS;
}

bool heaterStartAllowed() {
  return temperatureReadValid && heaterInterlockOk();
}

uint32_t autoFillNextCheckSeconds(uint32_t nowMs) {
  uint32_t elapsedMs = nowMs - lastAutoFillCheckMs;
  return elapsedMs >= AUTO_FILL_INTERVAL_MS ? 0 :
         (AUTO_FILL_INTERVAL_MS - elapsedMs + 999) / 1000;
}

void updateAutoFill(uint32_t nowMs) {
  if (alarmCode != ALARM_NONE) {
    return;
  }
  if (!fillValveOn) {
    if (!upperSensorValid || (upperLevelConfirmed && upperLevelActive)) {
      setFillValve(true);
      return;
    }
    AlarmCode timedOutStage = ALARM_NONE;
    if (!lowerLevelReachedDuringFill) {
      if (nowMs - valveChangedAtMs[0] >= MAX_FILL_STAGE_MS) {
        timedOutStage = ALARM_LOWER_TIMEOUT;
      } else if (floatSensorActive) {
        lowerLevelReachedDuringFill = true;
        lowerLevelReachedAtMs = nowMs;
      }
    }
    if (lowerLevelReachedDuringFill &&
        nowMs - lowerLevelReachedAtMs >= MAX_FILL_STAGE_MS) {
      timedOutStage = ALARM_UPPER_TIMEOUT;
    }
    if (timedOutStage != ALARM_NONE) {
      enterAlarm(timedOutStage);
      Serial.println(timedOutStage == ALARM_LOWER_TIMEOUT ?
        "Fill timeout: lower level not reached" : "Fill timeout: upper level not reached");
      return;
    }
  }
  if (startupInProgress || !upperSensorValid ||
      !upperLevelConfirmed || !fillValveOn || !drainValveOn ||
      autoFillNextCheckSeconds(nowMs) != 0) {
    return;
  }
  if (upperLevelActive) {
    lastAutoFillCheckMs = nowMs;
    return;
  }
  if (requestValveState(0, false)) {
    autoFillActive = true;
    lastAutoFillCheckMs = nowMs;
  }
}

uint16_t contactorLockRemainingSeconds(uint32_t nowMs) {
  if (!contactorHasSwitched) {
    return 0;
  }
  uint32_t minimumMs = static_cast<uint32_t>(heaterOn ? thermostatMinOnSeconds : thermostatMinOffSeconds) * 1000UL;
  uint32_t elapsedMs = nowMs - contactorLastChangeMs;
  return elapsedMs >= minimumMs ? 0 :
         static_cast<uint16_t>((minimumMs - elapsedMs + 999) / 1000);
}

void setHeaterContactor(bool enabled) {
  if (heaterOn == enabled) {
    return;
  }
  uint32_t nowMs = millis();
  uint64_t nowUs = static_cast<uint64_t>(esp_timer_get_time());
  if (heaterOn) {
    heaterOnAccumulatedUs += nowUs - heaterOnStartedAtUs;
  } else {
    heaterOnStartedAtUs = nowUs;
  }
  heaterOn = enabled;
  setRelayChannel(HEATER_PHASE_A_CHANNEL, enabled);
  setRelayChannel(HEATER_PHASE_B_CHANNEL, enabled);
  setRelayChannel(HEATER_PHASE_C_CHANNEL, enabled);
  writeRelayOutputs();
  contactorLastChangeMs = nowMs;
  contactorHasSwitched = true;
  if (heatingEnabled && isfinite(waterTemperatureC)) {
    thermalAnticipation.switched(enabled, waterTemperatureC, contactorLastChangeMs);
  } else {
    thermalAnticipation.resetSamples();
  }
}

void enforceHeaterInterlock() {
  if (!heaterInterlockOk()) {
    heatingEnabled = false;
    setHeaterContactor(false);
    syncHeaterModbusRegisters();
  }
}

bool anyCookRunning() {
  for (uint8_t driveIndex = 0; driveIndex < DRIVE_COUNT; driveIndex++) {
    if (cookCycles[driveIndex].state == COOK_RUNNING) {
      return true;
    }
  }
  return false;
}

uint16_t basketModeStatus(uint8_t driveIndex) {
  if (alarmCode != ALARM_NONE) {
    return 99;
  }
  CookState state = cookCycles[driveIndex].state;
  if (state >= COOK_WAIT_TEMPERATURE && state <= COOK_RUNNING) {
    return 11;
  }
  if (state == COOK_RAISING) {
    return basketModes[driveIndex] == 12 ? 12 : 11;
  }
  if (basketModes[driveIndex] == 12 && !driveBusy(driveIndex) &&
      drives[driveIndex].position == POSITION_TOP) {
    basketModes[driveIndex] = 19;
  }
  if (basketModes[driveIndex] == 19 && !driveBusy(driveIndex) &&
      drives[driveIndex].position == POSITION_TOP) {
    return 19;
  }
  if (driveBusy(driveIndex) || drives[driveIndex].position != POSITION_TOP) {
    return basketModes[driveIndex] == 12 ? 12 : 0;
  }
  return 1;
}

void updateThermostat(uint32_t nowMs) {
  if (!heatingEnabled) {
    setHeaterContactor(false);
    return;
  }
  if (!heaterInterlockOk()) {
    enforceHeaterInterlock();
    return;
  }
  if (rawWaterTemperatureC >= WATER_OVERHEAT_C) {
    enterAlarm(ALARM_WATER_OVERHEAT);
    return;
  }
  if (!temperatureReadValid) {
    return;
  }
  if (anyCookRunning()) {
    setHeaterContactor(true);
    return;
  }
  float targetC = cookTemperatureX10 / 10.0f;
  if (heaterOn && (waterTemperatureC >= targetC + 2.0f ||
                   rawWaterTemperatureC >= targetC + 3.0f)) {
    setHeaterContactor(false);
    return;
  }
  if (contactorLockRemainingSeconds(nowMs) != 0) {
    return;
  }
  float hysteresisC = thermostatHysteresisX10 / 10.0f;
  bool requestedOn = heaterOn
    ? waterTemperatureC < thermalAnticipation.offThreshold(targetC)
    : waterTemperatureC <= thermalAnticipation.onThreshold(targetC, hysteresisC);
  setHeaterContactor(requestedOn);
}

void setHeater(bool enabled) {
  heatingEnabled = enabled && heaterStartAllowed();
  if (!heatingEnabled) {
    setHeaterContactor(false);
  } else {
    updateThermostat(millis());
  }
  syncHeaterModbusRegisters();
}

void syncValveModbusRegisters() {
  if (!modbusReady) {
    return;
  }

  mb.Hreg(REG_VALVE_CONTROL, valveStatusBits());
  mb.Hreg(REG_FILL_CONTROL, fillValveOn ? 0 : 1);
}

void syncHeaterModbusRegisters() {
  if (!modbusReady) {
    return;
  }

  uint16_t value = heatingEnabled ? 1 : 0;
  mb.Hreg(REG_HEATER_CONTROL, value);
}

void stopDrive(uint8_t driveIndex) {
  if (!validDriveIndex(driveIndex)) {
    return;
  }

  writeDriveRelays(driveIndex, false, false);
  drives[driveIndex].direction = LIFT_STOP;
}

void setDriveDirectionSafe(uint8_t driveIndex, LiftDirection direction) {
  if (!validDriveIndex(driveIndex) || drives[driveIndex].direction == direction) {
    return;
  }

  stopDrive(driveIndex);
  delay(RELAY_DEADTIME_MS);

  if (direction == LIFT_UP) {
    writeDriveRelays(driveIndex, true, false);
  } else if (direction == LIFT_DOWN) {
    writeDriveRelays(driveIndex, false, true);
  }

  drives[driveIndex].direction = direction;
}

bool driveBusy(uint8_t driveIndex) {
  return validDriveIndex(driveIndex) &&
         drives[driveIndex].sequence != SEQUENCE_IDLE &&
         drives[driveIndex].sequence != SEQUENCE_DONE;
}

bool anyDriveBusy() {
  for (uint8_t i = 0; i < DRIVE_COUNT; i++) {
    if (driveBusy(i)) {
      return true;
    }
  }
  return false;
}

bool canLower(uint8_t driveIndex) {
  return validDriveIndex(driveIndex) && !driveBusy(driveIndex) && drives[driveIndex].position != POSITION_BOTTOM;
}

bool canRaise(uint8_t driveIndex) {
  return validDriveIndex(driveIndex) && !driveBusy(driveIndex) && drives[driveIndex].position != POSITION_TOP;
}

void resetDriveDoneState(uint8_t driveIndex) {
  drives[driveIndex].completedShakeCycles = 0;
  drives[driveIndex].sequenceFinishedAtMs = 0;
}

void startDriveStep(uint8_t driveIndex, LiftSequence sequence, LiftDirection direction, uint32_t durationMs) {
  DriveState& drive = drives[driveIndex];
  drive.sequence = sequence;
  drive.stepStartedAtMs = millis();
  drive.stepDurationMs = durationMs;
  setDriveDirectionSafe(driveIndex, direction);
}

void finishDriveSequence(uint8_t driveIndex) {
  DriveState& drive = drives[driveIndex];
  LiftSequence finishedSequence = drive.sequence;
  stopDrive(driveIndex);
  drive.sequence = SEQUENCE_DONE;
  drive.sequenceFinishedAtMs = millis();

  if (finishedSequence == SEQUENCE_LOWERING) {
    drive.position = POSITION_BOTTOM;
  } else if (finishedSequence == SEQUENCE_RAISE_FINAL) {
    drive.position = POSITION_TOP;
  }
}

void startLowerSequence(uint8_t driveIndex) {
  if (!canLower(driveIndex)) {
    return;
  }

  drives[driveIndex].position = POSITION_UNKNOWN;
  resetDriveDoneState(driveIndex);
  startDriveStep(driveIndex, SEQUENCE_LOWERING, LIFT_DOWN, lowerTimeMs);
}

void startRaiseSequence(uint8_t driveIndex) {
  if (!canRaise(driveIndex)) {
    return;
  }

  drives[driveIndex].position = POSITION_UNKNOWN;
  resetDriveDoneState(driveIndex);
  startDriveStep(driveIndex, SEQUENCE_RAISE_INITIAL, LIFT_UP, raiseBeforeShakeTimeMs);
}

void startStartupRaiseSequence(uint8_t driveIndex) {
  if (!canRaise(driveIndex)) {
    return;
  }

  drives[driveIndex].position = POSITION_UNKNOWN;
  resetDriveDoneState(driveIndex);
  startDriveStep(driveIndex, SEQUENCE_RAISE_FINAL, LIFT_UP, raiseFullTimeMs);
}

bool cookCycleActive(uint8_t driveIndex) {
  CookState state = cookCycles[driveIndex].state;
  return state >= COOK_WAIT_TEMPERATURE && state <= COOK_RAISING;
}

bool anyCookCycleActive() {
  for (uint8_t driveIndex = 0; driveIndex < DRIVE_COUNT; driveIndex++) {
    if (cookCycleActive(driveIndex)) {
      return true;
    }
  }
  return false;
}

bool cookTemperatureReady() {
  return temperatureReadValid && isfinite(waterTemperatureC) &&
         waterTemperatureC * 10.0f >= cookTemperatureX10 - cookReadyDeltaX10;
}

uint16_t heatRequestError() {
  if (alarmCode != ALARM_NONE) {
    return 10 + static_cast<uint16_t>(alarmCode);
  }
  if (!drainValveOn) {
    return 2;
  }
  if (!floatSensorActive) {
    return 1;
  }
  return 3;
}

void requestHeatOperation(bool enabled) {
  if (!enabled) {
    setHeater(false);
    heatOperationStatus = 0;
    heatOperationError = 0;
    return;
  }
  if (heatOperationStatus == 11 && heatingEnabled) {
    return;
  }
  if (!heaterStartAllowed()) {
    heatOperationStatus = 99;
    heatOperationError = heatRequestError();
    return;
  }
  setHeater(true);
  heatOperationStatus = waterTemperatureC * 10.0f >= cookTemperatureX10 ? 19 : 11;
  heatOperationError = 0;
}

void updateHeatOperation() {
  if (alarmCode != ALARM_NONE) {
    heatOperationStatus = 99;
    heatOperationError = heatRequestError();
  } else if ((heatOperationStatus == 11 || heatOperationStatus == 19) && !heatingEnabled) {
    heatOperationStatus = 99;
    heatOperationError = heatRequestError();
  } else if (heatOperationStatus == 11 && temperatureReadValid &&
             waterTemperatureC * 10.0f >= cookTemperatureX10) {
    heatOperationStatus = 19;
    heatOperationError = 0;
  }
}

bool canStartCook(uint8_t driveIndex) {
  return validDriveIndex(driveIndex) && !startupInProgress && alarmCode == ALARM_NONE &&
         heatingEnabled && heaterStartAllowed() && drainValveOn &&
         cookCycles[driveIndex].setSeconds > 0 &&
         shakeCount > 0 && shakeUpTimeMs > 0 && shakeDownTimeMs > 0 &&
         !cookCycleActive(driveIndex) && !driveBusy(driveIndex) &&
         drives[driveIndex].position == POSITION_TOP;
}

void startCook(uint8_t driveIndex) {
  CookCycle& cycle = cookCycles[driveIndex];
  basketModes[driveIndex] = 11;
  cycle.remainingMs = static_cast<uint32_t>(cycle.setSeconds) * 1000UL;
  cycle.lastTickMs = 0;
  cycle.state = COOK_WAIT_TEMPERATURE;
}

void cancelCook(uint8_t driveIndex) {
  CookCycle& cycle = cookCycles[driveIndex];
  basketModes[driveIndex] = 12;
  if (cycle.state == COOK_WAIT_TEMPERATURE) {
    cycle.state = COOK_IDLE;
  } else if (cycle.state == COOK_LOWERING || cycle.state == COOK_RUNNING) {
    drives[driveIndex].position = POSITION_UNKNOWN;
    resetDriveDoneState(driveIndex);
    startDriveStep(driveIndex, SEQUENCE_RAISE_INITIAL, LIFT_UP, raiseBeforeShakeTimeMs);
    cycle.state = COOK_RAISING;
  }
  cycle.remainingMs = 0;
  cycle.lastTickMs = 0;
}

void updateCookCycle(uint8_t driveIndex, uint32_t nowMs) {
  CookCycle& cycle = cookCycles[driveIndex];
  if (cycle.state == COOK_WAIT_TEMPERATURE) {
    if (!heatingEnabled || !heaterInterlockOk() || !drainValveOn) {
      cancelCook(driveIndex);
    } else if (cookTemperatureReady()) {
      startLowerSequence(driveIndex);
      cycle.state = COOK_LOWERING;
    }
  } else if (cycle.state == COOK_LOWERING) {
    if (!heatingEnabled || !heaterInterlockOk() || !drainValveOn) {
      cancelCook(driveIndex);
    } else if (!driveBusy(driveIndex)) {
      cycle.state = COOK_RUNNING;
      cycle.lastTickMs = nowMs;
      updateThermostat(nowMs);
    }
  } else if (cycle.state == COOK_RUNNING) {
    if (!heatingEnabled || !heaterInterlockOk() || !drainValveOn) {
      cancelCook(driveIndex);
    } else {
      uint32_t elapsedMs = nowMs - cycle.lastTickMs;
      cycle.lastTickMs = nowMs;
      cycle.remainingMs = elapsedMs >= cycle.remainingMs ? 0 : cycle.remainingMs - elapsedMs;
      if (cycle.remainingMs == 0) {
        startRaiseSequence(driveIndex);
        cycle.state = COOK_RAISING;
      }
    }
  } else if (cycle.state == COOK_RAISING && !driveBusy(driveIndex)) {
    cycle.state = COOK_COMPLETE;
    basketModes[driveIndex] = 19;
  }
}

void enterAlarm(AlarmCode code) {
  if (code == ALARM_NONE || alarmCode != ALARM_NONE) {
    return;
  }
  alarmCode = code;
  alarmCauseClearedAtMs = 0;
  for (uint8_t driveIndex = 0; driveIndex < DRIVE_COUNT; driveIndex++) {
    cookCycles[driveIndex].state = COOK_IDLE;
    cookCycles[driveIndex].lastTickMs = 0;
  }
  setHeater(false);
  setFillValve(true);
  setDrainValve(false);
  for (uint8_t driveIndex = 0; driveIndex < DRIVE_COUNT; driveIndex++) {
    DriveState& drive = drives[driveIndex];
    if ((!driveBusy(driveIndex) && drive.position == POSITION_TOP) ||
        (drive.sequence == SEQUENCE_RAISE_FINAL && drive.direction == LIFT_UP)) {
      continue;
    }
    drive.position = POSITION_UNKNOWN;
    resetDriveDoneState(driveIndex);
    startDriveStep(driveIndex, SEQUENCE_RAISE_FINAL, LIFT_UP, raiseFullTimeMs);
  }
  Serial.print("Alarm: ");
  Serial.println(static_cast<uint8_t>(code));
  if (modbusReady) {
    syncModbusRegistersFromState();
  }
}

bool canResetAlarm() {
  if (alarmCode == ALARM_NONE || startupInProgress || anyDriveBusy() ||
      valveLockRemainingMs(1) != 0 || !alarmCauseCleared() ||
      alarmCauseClearedAtMs == 0 ||
      millis() - alarmCauseClearedAtMs < ALARM_RESET_STABLE_MS) {
    return false;
  }
  for (uint8_t driveIndex = 0; driveIndex < DRIVE_COUNT; driveIndex++) {
    if (drives[driveIndex].position != POSITION_TOP) {
      return false;
    }
  }
  return true;
}

void resetAlarm() {
  if (!canResetAlarm()) {
    return;
  }
  startupInProgress = true;
  for (uint8_t driveIndex = 0; driveIndex < DRIVE_COUNT; driveIndex++) {
    cookCycles[driveIndex].state = COOK_IDLE;
    basketModes[driveIndex] = 1;
  }
  setHeater(false);
  heatOperationStatus = 0;
  heatOperationError = 0;
  setFillValve(true);
  setDrainValve(true);
  alarmCode = ALARM_NONE;
  alarmCauseClearedAtMs = 0;
  lastAutoFillCheckMs = millis();
  Serial.println("Alarm cleared: startup valve closing in progress");
  if (modbusReady) {
    syncModbusRegistersFromState();
  }
}

void updateDriveSequence(uint8_t driveIndex) {
  if (!validDriveIndex(driveIndex)) {
    return;
  }

  DriveState& drive = drives[driveIndex];
  if (!driveBusy(driveIndex)) {
    if (drive.sequence == SEQUENCE_DONE && millis() - drive.sequenceFinishedAtMs > 2500) {
      drive.sequence = SEQUENCE_IDLE;
    }
    return;
  }

  if (millis() - drive.stepStartedAtMs < drive.stepDurationMs) {
    return;
  }

  if (drive.sequence == SEQUENCE_LOWERING) {
    finishDriveSequence(driveIndex);
    return;
  }

  if (drive.sequence == SEQUENCE_RAISE_INITIAL) {
    if (shakeCount == 0) {
      uint32_t finalRaiseTimeMs = raiseFullTimeMs > raiseBeforeShakeTimeMs ? raiseFullTimeMs - raiseBeforeShakeTimeMs : 0;
      startDriveStep(driveIndex, SEQUENCE_RAISE_FINAL, LIFT_UP, finalRaiseTimeMs);
      return;
    }

    startDriveStep(driveIndex, SEQUENCE_SHAKE_DOWN, LIFT_DOWN, shakeDownTimeMs);
    return;
  }

  if (drive.sequence == SEQUENCE_SHAKE_DOWN) {
    startDriveStep(driveIndex, SEQUENCE_SHAKE_UP, LIFT_UP, shakeUpTimeMs);
    return;
  }

  if (drive.sequence == SEQUENCE_SHAKE_UP) {
    drive.completedShakeCycles++;
    if (drive.completedShakeCycles < shakeCount) {
      startDriveStep(driveIndex, SEQUENCE_SHAKE_DOWN, LIFT_DOWN, shakeDownTimeMs);
      return;
    }

    uint32_t finalRaiseTimeMs = raiseFullTimeMs > raiseBeforeShakeTimeMs ? raiseFullTimeMs - raiseBeforeShakeTimeMs : 0;
    startDriveStep(driveIndex, SEQUENCE_RAISE_FINAL, LIFT_UP, finalRaiseTimeMs);
    return;
  }

  if (drive.sequence == SEQUENCE_RAISE_FINAL) {
    finishDriveSequence(driveIndex);
  }
}

uint32_t remainingStepMs(uint8_t driveIndex) {
  if (!driveBusy(driveIndex)) {
    return 0;
  }

  DriveState& drive = drives[driveIndex];
  uint32_t elapsedMs = millis() - drive.stepStartedAtMs;
  if (elapsedMs >= drive.stepDurationMs) {
    return 0;
  }
  return drive.stepDurationMs - elapsedMs;
}

const char* directionText(LiftDirection direction) {
  if (direction == LIFT_UP) {
    return "up";
  }
  if (direction == LIFT_DOWN) {
    return "down";
  }
  return "stop";
}

const char* sequenceText(LiftSequence sequence) {
  if (sequence == SEQUENCE_LOWERING) {
    return "lowering";
  }
  if (sequence == SEQUENCE_RAISE_INITIAL) {
    return "raise_initial";
  }
  if (sequence == SEQUENCE_SHAKE_UP || sequence == SEQUENCE_SHAKE_DOWN) {
    return "shake";
  }
  if (sequence == SEQUENCE_RAISE_FINAL) {
    return "raise_final";
  }
  if (sequence == SEQUENCE_DONE) {
    return "done";
  }
  return "idle";
}

const char* positionText(LiftPosition position) {
  if (position == POSITION_TOP) {
    return "top";
  }
  if (position == POSITION_BOTTOM) {
    return "bottom";
  }
  return "unknown";
}

uint16_t driveStatusBits(uint8_t driveIndex) {
  uint16_t statusBits = 0;
  if (driveBusy(driveIndex)) {
    statusBits |= (1U << 0);
  }
  if (drives[driveIndex].sequence == SEQUENCE_DONE) {
    statusBits |= (1U << 1);
  }
  if (drives[driveIndex].position == POSITION_TOP) {
    statusBits |= (1U << 2);
  }
  if (drives[driveIndex].position == POSITION_BOTTOM) {
    statusBits |= (1U << 3);
  }
  if (relayOn[driveConfigs[driveIndex].upChannel - 1]) {
    statusBits |= (1U << 4);
  }
  if (relayOn[driveConfigs[driveIndex].downChannel - 1]) {
    statusBits |= (1U << 5);
  }
  return statusBits;
}

void syncModbusRegistersFromState() {
  uint16_t globalStatus = 0;
  if (anyDriveBusy()) {
    globalStatus |= (1U << 0);
  }
  if (heaterStartAllowed()) {
    globalStatus |= (1U << 1);
  }
  if (!heaterStartAllowed()) {
    globalStatus |= (1U << 2);
  }
  if (startupInProgress) {
    globalStatus |= (1U << 3);
  }
  if (alarmCode != ALARM_NONE) {
    globalStatus |= (1U << 4);
  }
  if (heatingEnabled) {
    globalStatus |= (1U << 5);
  }
  mb.Hreg(REG_STAT_MODE, alarmCode != ALARM_NONE ? 99 : 1);
  mb.Hreg(REG_STAT_ERROR, static_cast<uint16_t>(alarmCode));
  mb.Hreg(REG_MAN_TEMPERATURE_C, (cookTemperatureX10 + 5) / 10);
  mb.Hreg(REG_FILL_CONTROL, fillValveOn ? 0 : 1);
  mb.Hreg(REG_LOWER_TIME_MS, clampU16(lowerTimeMs));
  mb.Hreg(REG_RAISE_FULL_TIME_MS, clampU16(raiseFullTimeMs));
  mb.Hreg(REG_RAISE_BEFORE_SHAKE_MS, clampU16(raiseBeforeShakeTimeMs));
  mb.Hreg(REG_SHAKE_UP_TIME_MS, clampU16(shakeUpTimeMs));
  mb.Hreg(REG_SHAKE_DOWN_TIME_MS, clampU16(shakeDownTimeMs));
  mb.Hreg(REG_SHAKE_COUNT, shakeCount);
  mb.Hreg(REG_VALVE_CONTROL, valveStatusBits());
  uint16_t temperatureReg = 0x8000;
  if (temperatureReadValid && !isnan(waterTemperatureC)) {
    temperatureReg = floatToI16Reg(waterTemperatureC, 10.0f);
  }
  mb.Hreg(REG_HEATER_CONTROL, heatingEnabled ? 1 : 0);
  mb.Hreg(REG_PROTOCOL_VERSION, 7);
  mb.Hreg(REG_COOK_TEMPERATURE_X10, cookTemperatureX10);
  mb.Hreg(REG_THERMOSTAT_HYSTERESIS_X10, thermostatHysteresisX10);
  mb.Hreg(REG_THERMOSTAT_MIN_ON_SECONDS, thermostatMinOnSeconds);
  mb.Hreg(REG_THERMOSTAT_MIN_OFF_SECONDS, thermostatMinOffSeconds);
  mb.Hreg(REG_COOK_READY_DELTA_X10, cookReadyDeltaX10);
  for (uint8_t driveIndex = 0; driveIndex < DRIVE_COUNT; driveIndex++) {
    mb.Hreg(REG_COOK_TIME_BASE + driveIndex, cookCycles[driveIndex].setSeconds);
    uint16_t basketBase = REG_BASKET_BASE + driveIndex * REG_BASKET_STRIDE;
    mb.Hreg(basketBase, basketModeStatus(driveIndex));
    mb.Hreg(basketBase + 1, alarmCode == ALARM_NONE ? 0 : static_cast<uint16_t>(alarmCode));
    mb.Hreg(basketBase + 6, cookCycles[driveIndex].setSeconds);
    uint16_t inputBase = INPUT_BASKET_BASE + driveIndex * INPUT_BASKET_STRIDE;
    uint16_t stage = cookCycles[driveIndex].state;
    if (alarmCode != ALARM_NONE) {
      stage = 99;
    } else if (stage == COOK_RAISING && basketModes[driveIndex] == 12) {
      stage = 7;
    } else if (stage == COOK_IDLE && basketModes[driveIndex] == 12) {
      stage = 7;
    }
    mb.Ireg(inputBase, stage);
    mb.Ireg(inputBase + 1, clampU16((cookCycles[driveIndex].remainingMs + 999) / 1000));
    mb.Ireg(inputBase + 2, drives[driveIndex].position == POSITION_TOP ? 1 : 0);
    mb.Ireg(inputBase + 3, drives[driveIndex].position == POSITION_BOTTOM ? 1 : 0);
    mb.Ireg(INPUT_COOK_STATE_BASE + driveIndex, cookCycles[driveIndex].state);
    mb.Ireg(INPUT_COOK_REMAINING_BASE + driveIndex,
            clampU16((cookCycles[driveIndex].remainingMs + 999) / 1000));
  }

  uint64_t uptimeHours = static_cast<uint64_t>(esp_timer_get_time()) / 3600000000ULL;
  mb.Ireg(INPUT_UPTIME_HOURS, uptimeHours > 65535 ? 65535 : static_cast<uint16_t>(uptimeHours));
  uint64_t heatUs = heaterOnAccumulatedUs;
  if (heaterOn) {
    heatUs += static_cast<uint64_t>(esp_timer_get_time()) - heaterOnStartedAtUs;
  }
  uint64_t heatHours = heatUs / 3600000000ULL;
  mb.Ireg(INPUT_HEAT_HOURS, heatHours > 65535 ? 65535 : static_cast<uint16_t>(heatHours));
  for (uint8_t driveIndex = 0; driveIndex < DRIVE_COUNT; driveIndex++) {
    mb.Ireg(INPUT_END_BASE + driveIndex * 2, drives[driveIndex].position == POSITION_TOP ? 1 : 0);
    mb.Ireg(INPUT_END_BASE + driveIndex * 2 + 1, drives[driveIndex].position == POSITION_BOTTOM ? 1 : 0);
  }
  for (uint8_t channel = 0; channel < RELAY_CHANNEL_COUNT; channel++) {
    mb.Ireg(INPUT_RELAY_BASE + channel, relayOn[channel] ? 1 : 0);
  }
  mb.Ireg(INPUT_TEMPERATURE_X10, temperatureReg);
  mb.Ireg(INPUT_WATER_TEMPERATURE_X10, temperatureReg);
  mb.Ireg(INPUT_WATER_LEVEL, floatSensorActive ? 1 : 0);
  mb.Ireg(INPUT_FILL_ACTIVE, fillValveOn ? 0 : 1);
  mb.Ireg(INPUT_WATER_READY, heaterStartAllowed() && cookTemperatureReady() ? 1 : 0);
  mb.Ireg(INPUT_HEAT_OPERATION, heatOperationStatus);
  mb.Ireg(INPUT_HEAT_ERROR, heatOperationError);
  mb.Ireg(INPUT_DALLAS_COUNT, dallasDeviceCount);
  mb.Ireg(INPUT_FLOAT_SENSOR, floatSensorActive ? 1 : 0);
  mb.Ireg(INPUT_VALVE_STATUS, valveStatusBits());
  mb.Ireg(INPUT_HEATER_STATUS, heaterOn ? 1 : 0);
  mb.Ireg(INPUT_GLOBAL_STATUS, globalStatus);
  mb.Ireg(INPUT_FILL_STATE, fillValveOn ? 1 : 0);
  mb.Ireg(INPUT_DRAIN_STATE, drainValveOn ? 1 : 0);
  mb.Ireg(INPUT_HEATER_STATE, heaterOn ? 1 :
          (heatingEnabled ? 3 : (heaterStartAllowed() ? 0 : 2)));
  uint16_t fillLockSeconds = (valveLockRemainingMs(0) + 999) / 1000;
  uint16_t drainLockSeconds = (valveLockRemainingMs(1) + 999) / 1000;
  mb.Ireg(INPUT_VALVE_LOCK_SECONDS, fillLockSeconds | (drainLockSeconds << 8));

  for (uint8_t driveIndex = 0; driveIndex < DRIVE_COUNT; driveIndex++) {
    uint16_t base = INPUT_DRIVE_BASE + (driveIndex * 5);
    mb.Ireg(base + 0, driveStatusBits(driveIndex));
    mb.Ireg(base + 1, static_cast<uint16_t>(drives[driveIndex].sequence));
    mb.Ireg(base + 2, static_cast<uint16_t>(drives[driveIndex].direction));
    mb.Ireg(base + 3, clampU16(remainingStepMs(driveIndex)));
    mb.Ireg(base + 4, static_cast<uint16_t>(drives[driveIndex].position));
  }
  mb.Ireg(INPUT_UPPER_LEVEL, upperSensorValid ? (upperLevelRawActive ? 1 : 0) : 2);
  mb.Ireg(INPUT_AUTO_FILL_STATE, alarmCode != ALARM_NONE ? 2 : (autoFillActive ? 1 : 0));
  mb.Ireg(INPUT_AUTO_FILL_NEXT_SECONDS, clampU16(autoFillNextCheckSeconds(millis())));
  mb.Ireg(INPUT_ALARM_RESET_READY, canResetAlarm() ? 1 : 0);
  mb.Ireg(INPUT_HEATING_ENABLE, heatingEnabled ? 1 : 0);
  mb.Ireg(INPUT_CONTACTOR_LOCK_SECONDS, contactorLockRemainingSeconds(millis()));
  mb.Ireg(INPUT_THERMOSTAT_ON_X10,
          floatToI16Reg(thermalAnticipation.onThreshold(cookTemperatureX10 / 10.0f,
                         thermostatHysteresisX10 / 10.0f), 10.0f));
  mb.Ireg(INPUT_THERMOSTAT_OFF_X10,
          floatToI16Reg(thermalAnticipation.offThreshold(cookTemperatureX10 / 10.0f), 10.0f));
  mb.Ireg(INPUT_TEMPERATURE_RATE_X100,
          floatToI16Reg(thermalAnticipation.ratePerMinute(), 100.0f));
  mb.Ireg(INPUT_LEARNED_CYCLES, thermalAnticipation.learnedCycles());
}

void applyModbusWritableRegisters() {
  if (alarmCode != ALARM_NONE) {
    return;
  }
  bool requestedHeaterOn = mb.Hreg(REG_HEATER_CONTROL) != 0;
  if (requestedHeaterOn && !heatingEnabled && !heaterStartAllowed()) {
    mb.Hreg(REG_COMMAND_RESULT, CMD_RES_INVALID_ARG);
    setHeater(false);
  } else if (requestedHeaterOn != heatingEnabled) {
    setHeater(requestedHeaterOn);
  }

  uint32_t requestedLowerTimeMs = mb.Hreg(REG_LOWER_TIME_MS);
  uint32_t requestedRaiseFullTimeMs = mb.Hreg(REG_RAISE_FULL_TIME_MS);
  uint32_t requestedRaiseBeforeShakeMs = mb.Hreg(REG_RAISE_BEFORE_SHAKE_MS);
  uint32_t requestedShakeUpTimeMs = mb.Hreg(REG_SHAKE_UP_TIME_MS);
  uint32_t requestedShakeDownTimeMs = mb.Hreg(REG_SHAKE_DOWN_TIME_MS);
  uint16_t requestedShakeCount = mb.Hreg(REG_SHAKE_COUNT);

  bool changed = requestedLowerTimeMs != lowerTimeMs ||
                 requestedRaiseFullTimeMs != raiseFullTimeMs ||
                 requestedRaiseBeforeShakeMs != raiseBeforeShakeTimeMs ||
                 requestedShakeUpTimeMs != shakeUpTimeMs ||
                 requestedShakeDownTimeMs != shakeDownTimeMs ||
                 requestedShakeCount != shakeCount;

  if (!changed) {
    return;
  }

  if (anyDriveBusy() || anyCookCycleActive()) {
    mb.Hreg(REG_COMMAND_RESULT, CMD_RES_BUSY);
    return;
  }

  if (!validTimingSettings(
        requestedLowerTimeMs,
        requestedRaiseFullTimeMs,
        requestedRaiseBeforeShakeMs,
        requestedShakeUpTimeMs,
        requestedShakeDownTimeMs,
        requestedShakeCount
      )) {
    mb.Hreg(REG_COMMAND_RESULT, CMD_RES_INVALID_ARG);
    return;
  }

  lowerTimeMs = requestedLowerTimeMs;
  raiseFullTimeMs = requestedRaiseFullTimeMs;
  raiseBeforeShakeTimeMs = requestedRaiseBeforeShakeMs;
  shakeUpTimeMs = requestedShakeUpTimeMs;
  shakeDownTimeMs = requestedShakeDownTimeMs;
  shakeCount = static_cast<uint8_t>(requestedShakeCount);
  mb.Hreg(REG_COMMAND_RESULT, CMD_RES_OK);
}

uint16_t handleDriveCommand(uint16_t cmd, uint8_t driveIndex) {
  if (!validDriveIndex(driveIndex)) {
    return CMD_RES_INVALID_ARG;
  }

  if (cmd == CMD_STARTUP_RAISE) {
    if (driveBusy(driveIndex)) {
      return CMD_RES_BUSY;
    }
    if (!canRaise(driveIndex)) {
      return CMD_RES_INVALID_ARG;
    }
    startStartupRaiseSequence(driveIndex);
    return CMD_RES_OK;
  }

  return CMD_RES_UNKNOWN_CMD;
}

void handleModbusCommand() {
  uint16_t cmd = mb.Hreg(REG_SERVICE_COMMAND);
  if (cmd == CMD_NONE) {
    return;
  }

  uint16_t result = CMD_RES_OK;
  uint16_t driveArg = mb.Hreg(REG_COMMAND_DRIVE);

  if (alarmCode != ALARM_NONE && cmd != CMD_RESET_ALARM) {
    result = CMD_RES_BUSY;
  } else if (cmd == CMD_RESET_ALARM) {
    if (canResetAlarm()) {
      resetAlarm();
    } else {
      result = CMD_RES_INVALID_ARG;
    }
  } else if (cmd == CMD_SAVE_SETTINGS) {
    if (anyDriveBusy() || anyCookCycleActive()) {
      result = CMD_RES_BUSY;
    } else {
      saveTimingSettings();
    }
  } else if (cmd == CMD_STARTUP_RAISE) {
    if (driveArg >= 1 && driveArg <= DRIVE_COUNT) {
      result = handleDriveCommand(cmd, static_cast<uint8_t>(driveArg - 1));
    } else {
      result = CMD_RES_INVALID_ARG;
    }
  } else if (cmd == CMD_START_COOK || cmd == CMD_CANCEL_COOK) {
    if (driveArg < 1 || driveArg > DRIVE_COUNT) {
      result = CMD_RES_INVALID_ARG;
    } else {
      uint8_t driveIndex = static_cast<uint8_t>(driveArg - 1);
      if (cmd == CMD_START_COOK && canStartCook(driveIndex)) {
        startCook(driveIndex);
      } else if (cmd == CMD_CANCEL_COOK &&
                 cookCycles[driveIndex].state >= COOK_WAIT_TEMPERATURE &&
                 cookCycles[driveIndex].state <= COOK_RUNNING) {
        cancelCook(driveIndex);
      } else {
        result = CMD_RES_INVALID_ARG;
      }
    }
  } else {
    result = CMD_RES_UNKNOWN_CMD;
  }

  mb.Hreg(REG_COMMAND_RESULT, result);
  mb.Hreg(REG_SERVICE_COMMAND, CMD_NONE);
}

bool readableHoldingRange(uint16_t address, uint16_t count) {
  if (count == 0) {
    return false;
  }
  uint32_t end = static_cast<uint32_t>(address) + count;
  if ((address <= REG_STAT_ERROR && end <= REG_STAT_ERROR + 1) ||
      (address >= REG_MAN_TEMPERATURE_C && end <= REG_FILL_CONTROL + 1) ||
      (address >= REG_LOWER_TIME_MS && end <= REG_COOK_READY_DELTA_X10 + 1)) {
    return true;
  }
  for (uint8_t driveIndex = 0; driveIndex < DRIVE_COUNT; driveIndex++) {
    uint16_t base = REG_BASKET_BASE + driveIndex * REG_BASKET_STRIDE;
    if ((address >= base && end <= base + 2) ||
        (address == base + 6 && count == 1)) {
      return true;
    }
  }
  return false;
}

bool readableInputRange(uint16_t address, uint16_t count) {
  if (count == 0) {
    return false;
  }
  uint32_t end = static_cast<uint32_t>(address) + count;
  if (address <= INPUT_HEAT_ERROR && end <= INPUT_HEAT_ERROR + 1) {
    return true;
  }
  for (uint8_t driveIndex = 0; driveIndex < DRIVE_COUNT; driveIndex++) {
    uint16_t base = INPUT_BASKET_BASE + driveIndex * INPUT_BASKET_STRIDE;
    if (address >= base && end <= base + 4) {
      return true;
    }
  }
  return
         (address >= INPUT_END_BASE && end <= INPUT_END_BASE + DRIVE_COUNT * 2) ||
         (address >= INPUT_RELAY_BASE && end <= INPUT_RELAY_BASE + RELAY_CHANNEL_COUNT) ||
         (address >= INPUT_TEMPERATURE_X10 && end <= INPUT_VALVE_LOCK_SECONDS + 1) ||
          (address >= INPUT_DRIVE_BASE && end <= INPUT_LEARNED_CYCLES + 1);
}

Modbus::ResultCode validateModbusRequest(Modbus::FunctionCode function, const Modbus::RequestData data) {
  uint16_t address = data.reg.address;
  if (function == Modbus::FC_READ_REGS) {
    return readableHoldingRange(address, data.regCount) ? Modbus::EX_SUCCESS : Modbus::EX_ILLEGAL_ADDRESS;
  }
  if (function == Modbus::FC_READ_INPUT_REGS) {
    return readableInputRange(address, data.regCount) ? Modbus::EX_SUCCESS : Modbus::EX_ILLEGAL_ADDRESS;
  }
  if (function == Modbus::FC_WRITE_REGS) {
    return Modbus::EX_ILLEGAL_VALUE;
  }
  if (function != Modbus::FC_WRITE_REG) {
    return Modbus::EX_ILLEGAL_FUNCTION;
  }
  if (startupInProgress) {
    return Modbus::EX_SLAVE_DEVICE_BUSY;
  }
  uint16_t value = data.regCount;
  if (alarmCode != ALARM_NONE) {
    if (!((address == REG_SERVICE_COMMAND && value == CMD_RESET_ALARM) ||
          (address == REG_STAT_MODE && value == 1))) {
      return Modbus::EX_SLAVE_DEVICE_BUSY;
    }
    return canResetAlarm() ? Modbus::EX_SUCCESS : Modbus::EX_ILLEGAL_VALUE;
  }
  if (address == REG_SERVICE_COMMAND && value == CMD_RESET_ALARM) {
    return Modbus::EX_ILLEGAL_VALUE;
  }
  if (address >= 2 && address <= 5) {
    return Modbus::EX_ILLEGAL_VALUE;
  }
  if (address == REG_STAT_MODE) {
    return value == 1 ? Modbus::EX_SUCCESS : Modbus::EX_ILLEGAL_VALUE;
  }
  if (address == REG_MAN_TEMPERATURE_C) {
    return value >= 30 && value <= 100 ? Modbus::EX_SUCCESS : Modbus::EX_ILLEGAL_VALUE;
  }
  if (address == REG_FILL_CONTROL) {
    if (value > 1) {
      return Modbus::EX_ILLEGAL_VALUE;
    }
    if (value == 1 && upperSensorValid && upperLevelRawActive) {
      return Modbus::EX_SUCCESS;
    }
    bool currentlyOpen = !fillValveOn;
    return (value == currentlyOpen || canChangeValve(0, value == 0))
      ? Modbus::EX_SUCCESS : Modbus::EX_ILLEGAL_VALUE;
  }
  for (uint8_t driveIndex = 0; driveIndex < DRIVE_COUNT; driveIndex++) {
    uint16_t base = REG_BASKET_BASE + driveIndex * REG_BASKET_STRIDE;
    if (address < base || address > base + 6) {
      continue;
    }
    if (address == base + 6) {
      return value >= 1 && !cookCycleActive(driveIndex)
        ? Modbus::EX_SUCCESS : Modbus::EX_ILLEGAL_VALUE;
    }
    if (address != base) {
      return Modbus::EX_ILLEGAL_VALUE;
    }
    uint16_t mode = basketModeStatus(driveIndex);
    if (value == 1) {
      return !driveBusy(driveIndex) && drives[driveIndex].position == POSITION_TOP &&
             !cookCycleActive(driveIndex) ? Modbus::EX_SUCCESS : Modbus::EX_ILLEGAL_VALUE;
    }
    if (value == 11) {
      return mode == 1 && canStartCook(driveIndex)
        ? Modbus::EX_SUCCESS : Modbus::EX_ILLEGAL_VALUE;
    }
    if (value == 12) {
      return mode == 12 || mode == 19 || mode == 1 ||
             mode == 11 ||
             (!driveBusy(driveIndex) && canRaise(driveIndex))
        ? Modbus::EX_SUCCESS : Modbus::EX_ILLEGAL_VALUE;
    }
    return Modbus::EX_ILLEGAL_VALUE;
  }
  if (address == REG_STAT_ERROR || address == REG_COMMAND_RESULT || address == REG_PROTOCOL_VERSION) {
    return Modbus::EX_ILLEGAL_VALUE;
  }
  if (address >= REG_LOWER_TIME_MS && address <= REG_SHAKE_COUNT) {
    uint32_t lower = address == REG_LOWER_TIME_MS ? value : lowerTimeMs;
    uint32_t raiseFull = address == REG_RAISE_FULL_TIME_MS ? value : raiseFullTimeMs;
    uint32_t raiseBefore = address == REG_RAISE_BEFORE_SHAKE_MS ? value : raiseBeforeShakeTimeMs;
    uint32_t shakeUp = address == REG_SHAKE_UP_TIME_MS ? value : shakeUpTimeMs;
    uint32_t shakeDown = address == REG_SHAKE_DOWN_TIME_MS ? value : shakeDownTimeMs;
    uint16_t shakes = address == REG_SHAKE_COUNT ? value : shakeCount;
    return !anyDriveBusy() && !anyCookCycleActive() &&
           validTimingSettings(lower, raiseFull, raiseBefore, shakeUp, shakeDown, shakes)
             ? Modbus::EX_SUCCESS : Modbus::EX_ILLEGAL_VALUE;
  }
  if (address == REG_VALVE_CONTROL) {
    if (value > 3 || value == valveStatusBits()) {
      return Modbus::EX_ILLEGAL_VALUE;
    }
    bool fillChanged = (value & 1U) != (fillValveOn ? 1U : 0U);
    bool drainChanged = ((value >> 1) & 1U) != (drainValveOn ? 1U : 0U);
    if ((fillChanged && !canChangeValve(0, (value & 1U) != 0)) ||
        (drainChanged && !canChangeValve(1, (value & 2U) != 0))) {
      return Modbus::EX_ILLEGAL_VALUE;
    }
    return Modbus::EX_SUCCESS;
  }
  if (address == REG_HEATER_CONTROL) {
    return value <= 1 ? Modbus::EX_SUCCESS : Modbus::EX_ILLEGAL_VALUE;
  }
  if (address == REG_SERVICE_COMMAND) {
    return value == CMD_SAVE_SETTINGS && !anyDriveBusy() && !anyCookCycleActive()
      ? Modbus::EX_SUCCESS : Modbus::EX_ILLEGAL_VALUE;
  }
  if (address == REG_COMMAND_DRIVE) {
    return Modbus::EX_ILLEGAL_VALUE;
  }
  if (address == REG_COOK_TEMPERATURE_X10) {
    return value >= 300 && value <= 1000 ? Modbus::EX_SUCCESS : Modbus::EX_ILLEGAL_VALUE;
  }
  if (address == REG_THERMOSTAT_HYSTERESIS_X10) {
    return value >= 5 && value <= 100 ? Modbus::EX_SUCCESS : Modbus::EX_ILLEGAL_VALUE;
  }
  if (address == REG_THERMOSTAT_MIN_ON_SECONDS || address == REG_THERMOSTAT_MIN_OFF_SECONDS) {
    return value >= 30 && value <= 600 ? Modbus::EX_SUCCESS : Modbus::EX_ILLEGAL_VALUE;
  }
  if (address == REG_COOK_READY_DELTA_X10) {
    return value <= 30 ? Modbus::EX_SUCCESS : Modbus::EX_ILLEGAL_VALUE;
  }
  if (address >= REG_COOK_TIME_BASE && address < REG_COOK_TIME_BASE + DRIVE_COUNT) {
    return value >= 1 && !cookCycleActive(address - REG_COOK_TIME_BASE)
             ? Modbus::EX_SUCCESS : Modbus::EX_ILLEGAL_VALUE;
  }
  return Modbus::EX_ILLEGAL_ADDRESS;
}

Modbus::ResultCode onModbusRequestSuccess(Modbus::FunctionCode function, const Modbus::RequestData data) {
  if (function != Modbus::FC_WRITE_REG) {
    return Modbus::EX_SUCCESS;
  }
  uint16_t address = data.reg.address;
  uint16_t value = data.regCount;
  if (address == REG_STAT_MODE && alarmCode != ALARM_NONE) {
    resetAlarm();
  } else if (address == REG_MAN_TEMPERATURE_C) {
    cookTemperatureX10 = value * 10;
    if (heaterOn && !anyCookRunning() && isfinite(waterTemperatureC) &&
        waterTemperatureC * 10.0f >= cookTemperatureX10) {
      setHeaterContactor(false);
    }
  } else if (address == REG_HEATER_CONTROL) {
    requestHeatOperation(value != 0);
  } else if (address == REG_FILL_CONTROL) {
    if (value != static_cast<uint16_t>(!fillValveOn) &&
        !(value == 1 && upperSensorValid && upperLevelRawActive)) {
      requestValveState(0, value == 0);
    }
  } else if (address >= REG_BASKET_BASE &&
             address < REG_BASKET_BASE + DRIVE_COUNT * REG_BASKET_STRIDE) {
    uint8_t driveIndex = (address - REG_BASKET_BASE) / REG_BASKET_STRIDE;
    uint16_t offset = (address - REG_BASKET_BASE) % REG_BASKET_STRIDE;
    if (offset == 6) {
      cookCycles[driveIndex].setSeconds = value;
    } else if (offset == 0 && value == 1) {
      cookCycles[driveIndex].state = COOK_IDLE;
      cookCycles[driveIndex].remainingMs = 0;
      basketModes[driveIndex] = 1;
    } else if (offset == 0 && value == 11) {
      startCook(driveIndex);
    } else if (offset == 0 && value == 12) {
      CookState state = cookCycles[driveIndex].state;
      if (state >= COOK_WAIT_TEMPERATURE && state <= COOK_RUNNING) {
        cancelCook(driveIndex);
      } else if (state != COOK_RAISING && basketModeStatus(driveIndex) != 12 &&
                 canRaise(driveIndex)) {
        cookCycles[driveIndex].remainingMs = 0;
        basketModes[driveIndex] = 12;
        startStartupRaiseSequence(driveIndex);
      } else if (drives[driveIndex].position == POSITION_TOP) {
        cookCycles[driveIndex].remainingMs = 0;
        basketModes[driveIndex] = 19;
      }
    }
  } else if (address == REG_VALVE_CONTROL) {
    uint16_t value = data.regCount;
    bool fillRequested = (value & 1U) != 0;
    bool drainRequested = (value & 2U) != 0;
    if (fillRequested != fillValveOn) {
      requestValveState(0, fillRequested);
    }
    if (drainRequested != drainValveOn) {
      requestValveState(1, drainRequested);
    }
  } else if (address == REG_COOK_TEMPERATURE_X10) {
    cookTemperatureX10 = data.regCount;
    if (heaterOn && !anyCookRunning() && isfinite(waterTemperatureC) &&
        waterTemperatureC * 10.0f >= cookTemperatureX10) {
      setHeaterContactor(false);
    }
  } else if (address == REG_THERMOSTAT_HYSTERESIS_X10) {
    thermostatHysteresisX10 = data.regCount;
  } else if (address == REG_THERMOSTAT_MIN_ON_SECONDS) {
    thermostatMinOnSeconds = data.regCount;
  } else if (address == REG_THERMOSTAT_MIN_OFF_SECONDS) {
    thermostatMinOffSeconds = data.regCount;
  } else if (address == REG_COOK_READY_DELTA_X10) {
    cookReadyDeltaX10 = data.regCount;
  } else if (address >= REG_COOK_TIME_BASE &&
             address < REG_COOK_TIME_BASE + DRIVE_COUNT) {
    cookCycles[address - REG_COOK_TIME_BASE].setSeconds = value;
  }
  return Modbus::EX_SUCCESS;
}

void initDriveStates() {
  for (uint8_t i = 0; i < DRIVE_COUNT; i++) {
    drives[i].direction = LIFT_STOP;
    drives[i].sequence = SEQUENCE_IDLE;
    drives[i].position = POSITION_UNKNOWN;
    drives[i].stepStartedAtMs = 0;
    drives[i].stepDurationMs = 0;
    drives[i].sequenceFinishedAtMs = 0;
    drives[i].completedShakeCycles = 0;
  }
}

void closeValvesByDefault() {
  setFillValve(true);
  setDrainValve(true);
}

String driveJson(uint8_t driveIndex) {
  String json = "{";
  json += "\"index\":" + String(driveIndex + 1) + ",";
  json += "\"sequence\":\"" + String(sequenceText(drives[driveIndex].sequence)) + "\",";
  json += "\"direction\":\"" + String(directionText(drives[driveIndex].direction)) + "\",";
  json += "\"position\":\"" + String(positionText(drives[driveIndex].position)) + "\",";
  json += "\"remainingSeconds\":" + String((remainingStepMs(driveIndex) + 999) / 1000) + ",";
  json += "\"busy\":" + String(driveBusy(driveIndex) ? "true" : "false") + ",";
  json += "\"canLower\":" + String(canLower(driveIndex) ? "true" : "false") + ",";
  json += "\"canRaise\":" + String(canRaise(driveIndex) ? "true" : "false");
  json += ",\"cookState\":" + String(cookCycles[driveIndex].state);
  json += ",\"cookTimeSeconds\":" + String(cookCycles[driveIndex].setSeconds);
  json += ",\"cookRemainingSeconds\":" + String((cookCycles[driveIndex].remainingMs + 999) / 1000);
  json += ",\"canStartCook\":" + String(canStartCook(driveIndex) ? "true" : "false");
  json += ",\"canCancelCook\":" + String(cookCycles[driveIndex].state >= COOK_WAIT_TEMPERATURE &&
                                              cookCycles[driveIndex].state <= COOK_RUNNING ? "true" : "false");
  json += "}";
  return json;
}

String statusJson() {
  String json = "{";
  json += "\"anyBusy\":" + String(anyDriveBusy() ? "true" : "false") + ",";
  json += "\"startupReady\":" + String(startupInProgress ? "false" : "true") + ",";
  json += "\"ethernetStarted\":" + String(ethernetStarted ? "true" : "false") + ",";
  json += "\"ethernetLinkUp\":" + String(ETH.linkUp() ? "true" : "false") + ",";
  json += "\"ethernetIp\":\"" + ETH.localIP().toString() + "\",";
  json += "\"floatSensorActive\":" + String(floatSensorActive ? "true" : "false") + ",";
  json += "\"upperLevelActive\":" + String(upperLevelRawActive ? "true" : "false") + ",";
  json += "\"upperLevelValid\":" + String(upperSensorValid ? "true" : "false") + ",";
  json += "\"upperLevelConfirmed\":" + String(upperLevelConfirmed ? "true" : "false") + ",";
  json += "\"levelSensorConflict\":" + String(levelSensorConflict() ? "true" : "false") + ",";
  json += "\"alarmActive\":" + String(alarmCode != ALARM_NONE ? "true" : "false") + ",";
  json += "\"alarmCode\":" + String(static_cast<uint8_t>(alarmCode)) + ",";
  json += "\"alarmResetAllowed\":" + String(canResetAlarm() ? "true" : "false") + ",";
  json += "\"autoFillActive\":" + String(autoFillActive ? "true" : "false") + ",";
  bool fillTimeoutFault = alarmCode == ALARM_LOWER_TIMEOUT || alarmCode == ALARM_UPPER_TIMEOUT;
  json += "\"autoFillTimeoutFault\":" + String(fillTimeoutFault ? "true" : "false") + ",";
  json += "\"fillTimeoutFault\":" + String(fillTimeoutFault ? static_cast<uint8_t>(alarmCode) : 0) + ",";
  json += "\"autoFillNextCheckSeconds\":" + String(autoFillNextCheckSeconds(millis())) + ",";
  json += "\"heaterAllowed\":" + String(heaterStartAllowed() ? "true" : "false") + ",";
  json += "\"inputRaw\":" + String(inputExpanderRaw) + ",";
  json += "\"temperatureC\":";
  json += (!temperatureReadValid || isnan(waterTemperatureC))
    ? "null" : String(waterTemperatureC, 2);
  json += ",";
  json += "\"dallasDeviceCount\":" + String(dallasDeviceCount) + ",";
  json += "\"fillValveOn\":" + String(fillValveOn ? "true" : "false") + ",";
  json += "\"drainValveOn\":" + String(drainValveOn ? "true" : "false") + ",";
  json += "\"fillValveLockSeconds\":" + String((valveLockRemainingMs(0) + 999) / 1000) + ",";
  json += "\"drainValveLockSeconds\":" + String((valveLockRemainingMs(1) + 999) / 1000) + ",";
  json += "\"heaterOn\":" + String(heaterOn ? "true" : "false") + ",";
  json += "\"heatingEnabled\":" + String(heatingEnabled ? "true" : "false") + ",";
  json += "\"contactorLockSeconds\":" + String(contactorLockRemainingSeconds(millis())) + ",";
  json += "\"thermostatHysteresisX10\":" + String(thermostatHysteresisX10) + ",";
  json += "\"thermostatMinOnSeconds\":" + String(thermostatMinOnSeconds) + ",";
  json += "\"thermostatMinOffSeconds\":" + String(thermostatMinOffSeconds) + ",";
  json += "\"cookReadyDeltaX10\":" + String(cookReadyDeltaX10) + ",";
  json += "\"thermostatOnC\":" + String(thermalAnticipation.onThreshold(
            cookTemperatureX10 / 10.0f, thermostatHysteresisX10 / 10.0f), 2) + ",";
  json += "\"thermostatOffC\":" + String(thermalAnticipation.offThreshold(
            cookTemperatureX10 / 10.0f), 2) + ",";
  json += "\"temperatureRateCPerMinute\":" + String(thermalAnticipation.ratePerMinute(), 2) + ",";
  json += "\"learnedThermalCycles\":" + String(thermalAnticipation.learnedCycles()) + ",";
  json += "\"cookTemperatureX10\":" + String(cookTemperatureX10) + ",";
  json += "\"cookTemperatureReady\":" + String(cookTemperatureReady() ? "true" : "false") + ",";
  json += "\"drives\":[";
  for (uint8_t i = 0; i < DRIVE_COUNT; i++) {
    if (i > 0) {
      json += ",";
    }
    json += driveJson(i);
  }
  json += "]}";
  return json;
}

String generateHTML() {
  String html = R"rawliteral(
<!doctype html>
<html lang="ru">
<head>
  <meta charset="utf-8">
  <meta name="viewport" content="width=device-width,initial-scale=1">
  <title>Dumplings lift</title>
  <style>
    :root {
      --bg: #f3f4f6;
      --card: #ffffff;
      --txt: #111827;
      --muted: #4b5563;
      --line: #d1d5db;
      --up: #166534;
      --down: #b91c1c;
    }
    * { box-sizing: border-box; }
    body {
      margin: 0;
      min-height: 100vh;
      padding: 16px;
      font-family: "Segoe UI", Tahoma, sans-serif;
      color: var(--txt);
      background: #f3f4f6;
    }
    main {
      width: min(960px, 100%);
      margin: 0 auto;
    }
    h1 { margin: 0 0 16px; font-size: 26px; }
    .grid {
      display: grid;
      grid-template-columns: repeat(3, minmax(0, 1fr));
      gap: 12px;
    }
    .panel {
      background: var(--card);
      border: 1px solid var(--line);
      border-radius: 10px;
      padding: 16px;
      box-shadow: 0 10px 24px rgba(17, 24, 39, 0.08);
    }
    h2 { margin: 0 0 12px; font-size: 20px; }
    .status {
      margin-bottom: 10px;
      padding: 10px;
      border-radius: 8px;
      border: 1px solid var(--line);
      background: #f9fafb;
      color: var(--muted);
      font-size: 14px;
    }
    .status b { color: var(--txt); }
    .status.error { border-color: var(--down); background: #fef2f2; color: var(--down); font-weight: 700; }
    .status.error[hidden] { display: none; }
    #alarm-panel.error { border: 2px solid var(--down); }
    #alarm-reset { background: var(--down); }
    #alarm-reset-message { min-height: 20px; margin-top: 8px; }
    .buttons {
      display: grid;
      grid-template-columns: 1fr 1fr;
      gap: 8px;
      margin-top: 12px;
    }
    button {
      width: 100%;
      min-height: 52px;
      border: 0;
      border-radius: 8px;
      color: #fff;
      font-size: 18px;
      font-weight: 700;
      cursor: pointer;
    }
    button:disabled {
      opacity: 0.45;
      cursor: not-allowed;
    }
    .down { background: var(--down); }
    .up { background: var(--up); }
    .valves {
      display: grid;
      grid-template-columns: repeat(2, minmax(0, 1fr));
      gap: 12px;
      margin: 12px 0;
    }
    .valve-on { background: #1d4ed8; }
    .valve-off { background: #6b7280; }
    .heater-on { background: #b91c1c; }
    .heater-off { background: #6b7280; }
    .network-fields {
      display: grid;
      grid-template-columns: repeat(2, minmax(0, 1fr));
      gap: 10px;
    }
    .network-fields label { display: grid; gap: 4px; font-size: 14px; }
    .network-fields input, .network-fields select, .cook-time-input {
      min-width: 0;
      padding: 9px;
      border: 1px solid var(--line);
      border-radius: 6px;
      font: inherit;
    }
    .network-save { background: #1d4ed8; margin-top: 12px; }
    #network-message { margin-top: 8px; min-height: 20px; }
    @media (max-width: 760px) {
      .grid, .valves, .network-fields { grid-template-columns: 1fr; }
    }
  </style>
</head>
<body>
  <main>
    <h1>&#1055;&#1077;&#1083;&#1100;&#1084;&#1077;&#1085;&#1077;&#1074;&#1072;&#1088;&#1082;&#1072;</h1>
    <section id="alarm-panel" class="panel">
      <h2>Аварийный статус</h2>
      <div class="status" id="alarm-text" role="status">Загрузка состояния...</div>
      <details id="alarm-reset-confirm">
        <summary>Сбросить аварию</summary>
        <div class="status">Подтвердите сброс: слив закроется, ТЭН останется выключенным.</div>
        <form id="alarm-reset-form" action="/alarm/reset" method="post">
          <button id="alarm-reset" type="submit">Да, сбросить аварию</button>
        </form>
      </details>
      <div class="status" id="alarm-reset-hint">Сброс доступен после устранения причины и подъёма корзин.</div>
      <div id="alarm-reset-message" role="status"></div>
    </section>
    <div class="status">Режим: <b id="startup-status">)rawliteral";
  html += startupInProgress ? "Инициализация" : "Готов";
  html += R"rawliteral(</b></div>
    <div class="status">Ethernet: <b id="ethernet-link">)rawliteral";
  html += ETH.linkUp() ? "link up" : "link down";
  html += R"rawliteral(</b>, IP: <b id="ethernet-ip">)rawliteral";
  html += ETH.localIP().toString();
  html += R"rawliteral(</b>, Modbus TCP: 502</div>
    <div class="status">Нижний датчик уровня: <b id="float-sensor">)rawliteral";
  html += floatSensorActive ? "ok" : "low";
  html += R"rawliteral(</b></div>
    <div class="status">Верхний датчик уровня: <b id="upper-level">)rawliteral";
  html += upperSensorValid ? (upperLevelRawActive ? "Достигнут" : "Ниже верхнего") : "Нет данных";
  html += R"rawliteral(</b></div>
    <div class="status">Общее сырое значение датчиков (RAW): <b id="input-raw">)rawliteral";
  html += String(inputExpanderRaw);
  html += R"rawliteral(</b></div>
    <div id="level-error" class="status error" role="alert")rawliteral";
  if (!levelSensorConflict()) {
    html += " hidden";
  }
  html += R"rawliteral(>Ошибка датчиков уровня: верхний сработал, а нижний нет. Нагрев запрещён.</div>
    <div class="status">&#1058;&#1077;&#1084;&#1087;&#1077;&#1088;&#1072;&#1090;&#1091;&#1088;&#1072; &#1074;&#1086;&#1076;&#1099;: <b id="water-temperature">)rawliteral";
  html += isnan(waterTemperatureC) ? "N/A" : String(waterTemperatureC, 2);
  html += R"rawliteral(</b> &#176;C, Dallas: <b id="dallas-count">)rawliteral";
  html += String(dallasDeviceCount);
  html += R"rawliteral(</b></div>
    <section class="valves">
      <article class="panel">
        <h2>&#1047;&#1072;&#1083;&#1080;&#1074; &#1074;&#1086;&#1076;&#1099;</h2>
        <div class="status">&#1057;&#1086;&#1089;&#1090;&#1086;&#1103;&#1085;&#1080;&#1077;: <b id="fill-valve">)rawliteral";
  html += fillValveOn ? "closed" : "open";
  html += R"rawliteral(</b></div>
        <div class="status">Ожидание перед переключением: <b id="fill-lock">)rawliteral";
  html += String((valveLockRemainingMs(0) + 999) / 1000);
  html += R"rawliteral(</b> с</div>
        <div class="buttons">
          <form action="/valve" method="post">
            <input type="hidden" name="valve" value="fill">
            <input type="hidden" name="state" value="1">
            <button id="fill-close" class="valve-on" type="submit">&#1047;&#1072;&#1082;&#1088;&#1099;&#1090;&#1100;</button>
          </form>
          <form action="/valve" method="post">
            <input type="hidden" name="valve" value="fill">
            <input type="hidden" name="state" value="0">
            <button id="fill-open" class="valve-off" type="submit">&#1054;&#1090;&#1082;&#1088;&#1099;&#1090;&#1100;</button>
          </form>
        </div>
        <div class="status">Автодолив: <b id="auto-fill-status">Ожидание</b></div>
        <div class="status">До проверки: <b id="auto-fill-next">0</b> с</div>
      </article>
      <article class="panel">
        <h2>&#1057;&#1083;&#1080;&#1074; &#1074;&#1086;&#1076;&#1099;</h2>
        <div class="status">&#1057;&#1086;&#1089;&#1090;&#1086;&#1103;&#1085;&#1080;&#1077;: <b id="drain-valve">)rawliteral";
  html += drainValveOn ? "closed" : "open";
  html += R"rawliteral(</b></div>
        <div class="status">Ожидание перед переключением: <b id="drain-lock">)rawliteral";
  html += String((valveLockRemainingMs(1) + 999) / 1000);
  html += R"rawliteral(</b> с</div>
        <div class="buttons">
          <form action="/valve" method="post">
            <input type="hidden" name="valve" value="drain">
            <input type="hidden" name="state" value="1">
            <button id="drain-close" class="valve-on" type="submit">&#1047;&#1072;&#1082;&#1088;&#1099;&#1090;&#1100;</button>
          </form>
          <form action="/valve" method="post">
            <input type="hidden" name="valve" value="drain">
            <input type="hidden" name="state" value="0">
            <button id="drain-open" class="valve-off" type="submit">&#1054;&#1090;&#1082;&#1088;&#1099;&#1090;&#1100;</button>
          </form>
        </div>
      </article>
    </section>
    <div id="valve-command-message" role="status"></div>
    <section class="panel">
      <h2>&#1058;&#1069;&#1053;</h2>
      <div class="status">&#1057;&#1086;&#1089;&#1090;&#1086;&#1103;&#1085;&#1080;&#1077;: <b id="heater-state">)rawliteral";
  html += heaterOn ? "on" : "off";
  html += R"rawliteral(</b></div>
      <div class="status">&#1041;&#1083;&#1086;&#1082;&#1080;&#1088;&#1086;&#1074;&#1082;&#1072;: <b id="heater-interlock">)rawliteral";
  html += heaterStartAllowed() ? "ready" : "blocked";
  html += R"rawliteral(</b></div>
      <div class="buttons">
        <form action="/heater" method="post">
          <input type="hidden" name="state" value="1">
          <button id="heater-enable" class="heater-on" type="submit" )rawliteral";
  if (!heaterStartAllowed()) {
    html += "disabled";
  }
  html += R"rawliteral(>&#1042;&#1082;&#1083;&#1102;&#1095;&#1080;&#1090;&#1100; &#1058;&#1069;&#1053;</button>
        </form>
        <form action="/heater" method="post">
          <input type="hidden" name="state" value="0">
          <button id="heater-disable" class="heater-off" type="submit">&#1042;&#1099;&#1082;&#1083;&#1102;&#1095;&#1080;&#1090;&#1100; &#1058;&#1069;&#1053;</button>
        </form>
      </div>
    </section>
    <section class="panel">
      <h2>Термостат и сценарии варки</h2>
      <div class="status">Уставка и готовность: <b id="cook-temperature-status"></b></div>
      <div class="status">Контактор: <b id="contactor-state"></b>; блокировка переключения: <b id="contactor-lock"></b> с</div>
      <div class="status">Пороги вкл/выкл: <b id="thermostat-thresholds"></b> °C; скорость: <b id="thermostat-rate"></b> °C/мин; изучено циклов: <b id="thermostat-cycles"></b></div>
      <form action="/cook/temperature" method="post">
        <label>Общая уставка воды, °C (30–100):
          <input class="cook-time-input" id="cook-temperature-input" name="temperature"
                 type="number" min="30" max="100" step="0.1" value=")rawliteral";
  html += String(cookTemperatureX10 / 10.0f, 1);
  html += R"rawliteral("></label>
        <label>Гистерезис, °C (0,5–10):
          <input class="cook-time-input" id="thermostat-hysteresis" name="hysteresis"
                 type="number" min="0.5" max="10" step="0.1" value=")rawliteral";
  html += String(thermostatHysteresisX10 / 10.0f, 1);
  html += R"rawliteral("></label>
        <label>Мин. включение контактора, с (30–600):
          <input class="cook-time-input" id="thermostat-min-on" name="minOn"
                 type="number" min="30" max="600" step="1" value=")rawliteral";
  html += String(thermostatMinOnSeconds);
  html += R"rawliteral("></label>
        <label>Мин. выключение контактора, с (30–600):
          <input class="cook-time-input" id="thermostat-min-off" name="minOff"
                 type="number" min="30" max="600" step="1" value=")rawliteral";
  html += String(thermostatMinOffSeconds);
  html += R"rawliteral("></label>
        <label>Допуск начала варки ниже уставки, °C (0–3):
          <input class="cook-time-input" id="cook-ready-delta" name="readyDelta"
                 type="number" min="0" max="3" step="0.1" value=")rawliteral";
  html += String(cookReadyDeltaX10 / 10.0f, 1);
  html += R"rawliteral("></label>
        <button id="cook-temperature-save" type="submit">Применить настройки</button>
      </form>
      <form action="/thermostat/save" method="post">
        <button id="thermostat-save-memory" type="submit">Сохранить в память ESP32</button>
      </form>
      <div id="cook-command-message" role="status"></div>
    </section>
    <section class="grid">
)rawliteral";

  for (uint8_t i = 0; i < DRIVE_COUNT; i++) {
    html += R"rawliteral(
      <article class="panel">
        <h2>&#1055;&#1088;&#1080;&#1074;&#1086;&#1076; )rawliteral";
    html += String(i + 1);
    html += R"rawliteral(</h2>
        <div class="status">&#1057;&#1094;&#1077;&#1085;&#1072;&#1088;&#1080;&#1081;: <b id="sequence-)rawliteral";
    html += String(i);
    html += R"rawliteral(">)rawliteral";
    html += sequenceText(drives[i].sequence);
    html += R"rawliteral(</b></div>
        <div class="status">&#1055;&#1086;&#1083;&#1086;&#1078;&#1077;&#1085;&#1080;&#1077;: <b id="position-)rawliteral";
    html += String(i);
    html += R"rawliteral(">)rawliteral";
    html += positionText(drives[i].position);
    html += R"rawliteral(</b></div>
        <div class="status">&#1053;&#1072;&#1087;&#1088;&#1072;&#1074;&#1083;&#1077;&#1085;&#1080;&#1077;: <b id="direction-)rawliteral";
    html += String(i);
    html += R"rawliteral(">)rawliteral";
    html += directionText(drives[i].direction);
    html += R"rawliteral(</b></div>
        <div class="status">&#1054;&#1089;&#1090;&#1072;&#1083;&#1086;&#1089;&#1100;: <b id="remaining-)rawliteral";
    html += String(i);
    html += R"rawliteral(">)rawliteral";
    html += String((remainingStepMs(i) + 999) / 1000);
    html += R"rawliteral( &#1089;&#1077;&#1082;</b></div>
        <div class="buttons">
          <form action="/lower" method="post">
            <input type="hidden" name="drive" value=")rawliteral";
    html += String(i);
    html += R"rawliteral(">
            <button id="lower-)rawliteral";
    html += String(i);
    html += R"rawliteral(" class="down" type="submit" )rawliteral";
    if (!canLower(i)) {
      html += "disabled";
    }
    html += R"rawliteral(>&#1054;&#1087;&#1091;&#1089;&#1090;&#1080;&#1090;&#1100;</button>
          </form>
          <form action="/raise" method="post">
            <input type="hidden" name="drive" value=")rawliteral";
    html += String(i);
    html += R"rawliteral(">
            <button id="raise-)rawliteral";
    html += String(i);
    html += R"rawliteral(" class="up" type="submit" )rawliteral";
    if (!canRaise(i)) {
      html += "disabled";
    }
    html += R"rawliteral(>&#1055;&#1086;&#1076;&#1085;&#1103;&#1090;&#1100;</button>
          </form>
        </div>
        <div class="status">Варка: <b id="cook-state-)rawliteral";
    html += String(i);
    html += R"rawliteral("></b>; осталось <b id="cook-remaining-)rawliteral";
    html += String(i);
    html += R"rawliteral("></b> с</div>
        <form action="/cook/time" method="post">
          <input type="hidden" name="drive" value=")rawliteral";
    html += String(i);
    html += R"rawliteral(">
          <label>Время варки, с (1–65535): <input class="cook-time-input" id="cook-time-)rawliteral";
    html += String(i);
    html += R"rawliteral(" name="seconds" type="number" min="1" max="65535" value=")rawliteral";
    html += String(cookCycles[i].setSeconds);
    html += R"rawliteral("></label>
          <button id="cook-save-)rawliteral";
    html += String(i);
    html += R"rawliteral(" type="submit">Задать время</button>
        </form>
        <div class="buttons">
          <form action="/cook/start" method="post">
            <input type="hidden" name="drive" value=")rawliteral";
    html += String(i);
    html += R"rawliteral("><button id="cook-start-)rawliteral";
    html += String(i);
    html += R"rawliteral(" class="down" type="submit">Сварить</button></form>
          <form action="/cook/cancel" method="post">
            <input type="hidden" name="drive" value=")rawliteral";
    html += String(i);
    html += R"rawliteral("><button id="cook-cancel-)rawliteral";
    html += String(i);
    html += R"rawliteral(" class="up" type="submit">Отменить и поднять</button></form>
        </div>
      </article>
)rawliteral";
  }

  html += R"rawliteral(
    </section>
    <section class="panel" style="margin-top: 12px">
      <h2>Ethernet / Modbus TCP</h2>
      <form id="network-form" action="/network" method="post">
        <div class="network-fields">
          <label>Режим адресации
            <select id="network-mode" name="mode">
              <option value="static")rawliteral";
  if (!networkSettings.useDhcp) html += " selected";
  html += R"rawliteral(>Статический IP</option>
              <option value="dhcp")rawliteral";
  if (networkSettings.useDhcp) html += " selected";
  html += R"rawliteral(>DHCP</option>
            </select>
          </label>
          <label>IP-адрес <input class="static-network-field" name="ip" value=")rawliteral";
  html += IPAddress(networkSettings.ip).toString();
  html += R"rawliteral("></label>
          <label>Маска подсети <input class="static-network-field" name="subnet" value=")rawliteral";
  html += IPAddress(networkSettings.subnet).toString();
  html += R"rawliteral("></label>
          <label>Шлюз <input class="static-network-field" name="gateway" value=")rawliteral";
  html += IPAddress(networkSettings.gateway).toString();
  html += R"rawliteral("></label>
          <label>DNS <input class="static-network-field" name="dns" value=")rawliteral";
  html += IPAddress(networkSettings.dns).toString();
  html += R"rawliteral("></label>
        </div>
        <button id="network-save" class="network-save" type="submit">Сохранить и применить</button>
        <div id="network-message" role="status"></div>
      </form>
    </section>
  </main>
  <script>
    const sequences = {
      idle: '\u041e\u0436\u0438\u0434\u0430\u043d\u0438\u0435',
      lowering: '\u041e\u043f\u0443\u0441\u043a\u0430\u0435\u0442\u0441\u044f',
      raise_initial: '\u041f\u043e\u0434\u043d\u0438\u043c\u0430\u0435\u0442\u0441\u044f \u0434\u043e \u0432\u0441\u0442\u0440\u044f\u0445\u0438\u0432\u0430\u043d\u0438\u044f',
      shake: '\u0412\u0441\u0442\u0440\u044f\u0445\u0438\u0432\u0430\u043d\u0438\u0435',
      raise_final: '\u041f\u043e\u0434\u043d\u0438\u043c\u0430\u0435\u0442\u0441\u044f \u0434\u043e \u0432\u0435\u0440\u0445\u0430',
      done: '\u0413\u043e\u0442\u043e\u0432\u043e'
    };
    const directions = {
      stop: '\u0421\u0442\u043e\u043f',
      up: '\u0412\u0432\u0435\u0440\u0445',
      down: '\u0412\u043d\u0438\u0437'
    };
    const positions = {
      unknown: '\u041d\u0435\u0438\u0437\u0432\u0435\u0441\u0442\u043d\u043e',
      top: '\u0412\u0432\u0435\u0440\u0445\u0443',
      bottom: '\u0412\u043d\u0438\u0437\u0443'
    };

    async function refreshStatus() {
      try {
        const response = await fetch('/status', { cache: 'no-store' });
        if (!response.ok) return;
        const status = await response.json();
        const controlsReady = status.startupReady && !status.alarmActive;
        const alarmNames = {
          0: 'Аварий нет',
          1: 'Ошибка датчиков: верхний уровень есть, нижнего нет',
          2: 'Таймаут: нижний уровень не достигнут за 5 минут',
          3: 'Таймаут: верхний уровень не достигнут за 5 минут после нижнего',
          4: 'Нет связи с датчиком Dallas / ошибка шины 1-Wire',
          5: 'Недопустимая отрицательная температура воды',
          6: 'Перегрев или внезапный скачок температуры воды'
        };
        document.getElementById('alarm-panel').classList.toggle('error', status.alarmActive);
        document.getElementById('alarm-text').textContent = alarmNames[status.alarmCode] || 'Неизвестная авария';
        document.getElementById('alarm-reset').disabled = !status.alarmResetAllowed;
        document.getElementById('alarm-reset-hint').textContent = status.alarmActive
          ? 'Устраните причину, дождитесь 3 секунд устойчивых показаний, подъёма корзин и завершения хода слива.'
          : 'Аварий нет.';
        document.getElementById('startup-status').textContent = status.alarmActive
          ? 'Авария: управление заблокировано'
          : status.startupReady
          ? '\u0413\u043e\u0442\u043e\u0432'
          : '\u0418\u043d\u0438\u0446\u0438\u0430\u043b\u0438\u0437\u0430\u0446\u0438\u044f: \u043a\u043e\u043c\u0430\u043d\u0434\u044b \u043d\u0435\u0434\u043e\u0441\u0442\u0443\u043f\u043d\u044b';
        document.getElementById('network-save').disabled = !controlsReady;
        document.getElementById('ethernet-link').textContent = status.ethernetLinkUp
          ? 'Кабель подключен'
          : 'Нет связи по кабелю';
        document.getElementById('ethernet-ip').textContent = status.ethernetIp;
        document.getElementById('float-sensor').textContent = status.floatSensorActive
          ? '\u0412\u043e\u0434\u0430 \u043d\u0430 \u043d\u0443\u0436\u043d\u043e\u043c \u0443\u0440\u043e\u0432\u043d\u0435'
          : '\u0412\u043e\u0434\u044b \u043d\u0435\u0434\u043e\u0441\u0442\u0430\u0442\u043e\u0447\u043d\u043e';
        document.getElementById('upper-level').textContent = !status.upperLevelValid
          ? 'Нет данных с датчика'
          : status.upperLevelActive ? 'Верхний уровень достигнут' : 'Ниже верхнего уровня';
        document.getElementById('level-error').hidden = !status.levelSensorConflict;
        document.getElementById('input-raw').textContent = `0x${status.inputRaw.toString(16).padStart(2, '0').toUpperCase()}`;
        document.getElementById('water-temperature').textContent = status.temperatureC === null
          ? 'N/A'
          : status.temperatureC.toFixed(2);
        document.getElementById('dallas-count').textContent = status.dallasDeviceCount;
        document.getElementById('fill-valve').textContent = status.fillValveOn
          ? '\u0417\u0430\u043a\u0440\u044b\u0442'
          : '\u041e\u0442\u043a\u0440\u044b\u0442';
        document.getElementById('drain-valve').textContent = status.drainValveOn
          ? '\u0417\u0430\u043a\u0440\u044b\u0442'
          : '\u041e\u0442\u043a\u0440\u044b\u0442';
        document.getElementById('fill-lock').textContent = status.fillValveLockSeconds;
        document.getElementById('drain-lock').textContent = status.drainValveLockSeconds;
        document.getElementById('auto-fill-status').textContent = status.autoFillTimeoutFault
          ? status.fillTimeoutFault === 2
            ? 'Ошибка: нижний уровень не достигнут за 5 минут; автодолив отключён до сброса аварии'
            : 'Ошибка: верхний уровень не достигнут за 5 минут после нижнего; автодолив отключён до сброса аварии'
          : status.alarmActive ? 'Заблокирован аварией'
          : status.autoFillActive ? 'Подливает воду'
          : status.upperLevelValid && status.upperLevelActive
            ? 'Верхний уровень уже достигнут: открытие залива запрещено'
          : 'Ожидание';
        document.getElementById('auto-fill-next').textContent = status.autoFillNextCheckSeconds;
        document.getElementById('fill-close').disabled =
          !controlsReady || status.fillValveOn;
        document.getElementById('fill-open').disabled =
          !controlsReady || !status.fillValveOn || status.fillValveLockSeconds > 0 ||
          !status.upperLevelValid || !status.upperLevelConfirmed || status.upperLevelActive;
        document.getElementById('drain-close').disabled =
          !controlsReady || status.drainValveOn || status.drainValveLockSeconds > 0;
        document.getElementById('drain-open').disabled =
          !controlsReady || !status.drainValveOn || status.drainValveLockSeconds > 0;
        document.getElementById('heater-state').textContent = status.heatingEnabled
          ? 'Термостат включён'
          : 'Термостат выключен';
        document.getElementById('heater-interlock').textContent = status.heaterAllowed
          ? 'Готово: уровень воды и датчик температуры в норме'
          : status.levelSensorConflict
            ? 'Запрет: ошибка датчиков уровня'
            : !status.drainValveOn
              ? 'Запрет: слив открыт'
            : !status.floatSensorActive
              ? 'Запрет: нижний уровень воды недостаточен'
              : 'Запрет: ошибка датчика температуры';
        document.getElementById('heater-enable').disabled =
          !controlsReady || !status.heaterAllowed || status.heatingEnabled;
        document.getElementById('heater-disable').disabled = !controlsReady || !status.heatingEnabled;
        document.getElementById('contactor-state').textContent = status.heaterOn ? 'Включён' : 'Выключен';
        document.getElementById('contactor-lock').textContent = status.contactorLockSeconds;
        document.getElementById('thermostat-thresholds').textContent =
          `${status.thermostatOnC.toFixed(1)} / ${status.thermostatOffC.toFixed(1)}`;
        document.getElementById('thermostat-rate').textContent =
          status.temperatureRateCPerMinute.toFixed(2);
        document.getElementById('thermostat-cycles').textContent = status.learnedThermalCycles;
        document.getElementById('cook-temperature-status').textContent =
          `${(status.cookTemperatureX10 / 10).toFixed(1)} °C, запуск от ` +
          `${((status.cookTemperatureX10 - status.cookReadyDeltaX10) / 10).toFixed(1)} °C; ` +
          (status.cookTemperatureReady ? 'достигнута' : 'ожидание нагрева');
        const thermostatFields = {
          'cook-temperature-input': (status.cookTemperatureX10 / 10).toFixed(1),
          'thermostat-hysteresis': (status.thermostatHysteresisX10 / 10).toFixed(1),
          'thermostat-min-on': status.thermostatMinOnSeconds,
          'thermostat-min-off': status.thermostatMinOffSeconds,
          'cook-ready-delta': (status.cookReadyDeltaX10 / 10).toFixed(1)
        };
        Object.entries(thermostatFields).forEach(([id, value]) => {
          const field = document.getElementById(id);
          if (document.activeElement !== field) field.value = value;
        });
        document.getElementById('cook-temperature-save').disabled = !controlsReady;
        document.getElementById('thermostat-save-memory').disabled =
          !controlsReady || status.anyBusy || status.drives.some(drive => drive.cookState >= 1 && drive.cookState <= 4);
        status.drives.forEach((drive, index) => {
          document.getElementById(`sequence-${index}`).textContent = sequences[drive.sequence] || drive.sequence;
          document.getElementById(`position-${index}`).textContent = positions[drive.position] || drive.position;
          document.getElementById(`direction-${index}`).textContent = directions[drive.direction] || drive.direction;
          document.getElementById(`remaining-${index}`).textContent = `${drive.remainingSeconds} \u0441\u0435\u043a`;
          document.getElementById(`lower-${index}`).disabled =
            !controlsReady || !drive.canLower || drive.canCancelCook;
          document.getElementById(`raise-${index}`).disabled =
            !controlsReady || !drive.canRaise || drive.canCancelCook;
          document.getElementById(`cook-state-${index}`).textContent =
            ['Ожидание', 'Ожидание температуры', 'Опускается', 'Варится',
             'Поднимается', 'Готово'][drive.cookState];
          document.getElementById(`cook-remaining-${index}`).textContent =
            drive.cookRemainingSeconds;
          document.getElementById(`cook-time-${index}`).value =
            document.activeElement === document.getElementById(`cook-time-${index}`)
              ? document.getElementById(`cook-time-${index}`).value
              : drive.cookTimeSeconds;
          document.getElementById(`cook-start-${index}`).disabled =
            !controlsReady || !drive.canStartCook;
          document.getElementById(`cook-cancel-${index}`).disabled =
            !controlsReady || !drive.canCancelCook;
          document.getElementById(`cook-save-${index}`).disabled =
            !controlsReady || drive.canCancelCook || drive.cookState === 4;
        });
      } catch (error) {
      }
    }

    function updateNetworkMode() {
      const useDhcp = document.getElementById('network-mode').value === 'dhcp';
      document.querySelectorAll('.static-network-field').forEach((field) => {
        field.disabled = useDhcp;
      });
    }
    document.getElementById('network-mode').addEventListener('change', updateNetworkMode);
    updateNetworkMode();

    document.getElementById('alarm-reset-form').addEventListener('submit', async (event) => {
      event.preventDefault();
      const message = document.getElementById('alarm-reset-message');
      try {
        const response = await fetch('/alarm/reset', { method: 'POST', cache: 'no-store' });
        message.textContent = response.ok ? 'Авария сброшена. Дождитесь закрытия кранов.' : await response.text();
        message.style.color = response.ok ? 'var(--up)' : 'var(--down)';
        if (response.ok) document.getElementById('alarm-reset-confirm').open = false;
        await refreshStatus();
      } catch (error) {
        message.textContent = 'Нет связи с устройством';
        message.style.color = 'var(--down)';
      }
    });

    document.getElementById('network-form').addEventListener('submit', async (event) => {
      event.preventDefault();
      const form = event.currentTarget;
      const message = document.getElementById('network-message');
      try {
        const response = await fetch(form.action, {
          method: 'POST', body: new URLSearchParams(new FormData(form)), cache: 'no-store'
        });
        message.textContent = await response.text();
        message.style.color = response.ok ? 'var(--up)' : 'var(--down)';
      } catch (error) {
        message.textContent = 'Связь прервана. Проверьте новый IP или подключитесь к Wi-Fi dumplings.';
        message.style.color = 'var(--down)';
      }
    });

    document.querySelectorAll('form:not(#network-form):not(#alarm-reset-form)').forEach((form) => {
      form.addEventListener('submit', async (event) => {
        event.preventDefault();
        const action = form.getAttribute('action');
        const isValve = action === '/valve';
        const isCook = action.startsWith('/cook/') || action === '/thermostat/save';
        const message = document.getElementById(isCook ? 'cook-command-message' : 'valve-command-message');
        try {
          const body = new URLSearchParams(new FormData(form));
          const response = await fetch(form.action, {
            method: 'POST', body, cache: 'no-store'
          });
          if (isValve || isCook) {
            message.textContent = response.ok ? '' : await response.text();
            message.style.color = 'var(--down)';
          }
          await refreshStatus();
        } catch (error) {
          if (isValve || isCook) message.textContent = 'Нет связи с устройством';
        }
      });
    });

    setInterval(refreshStatus, 300);
    refreshStatus();
  </script>
</body>
</html>
)rawliteral";

  return html;
}

uint8_t webDriveArg() {
  if (!server.hasArg("drive")) {
    return 255;
  }
  int driveIndex = server.arg("drive").toInt();
  if (driveIndex < 0 || driveIndex >= DRIVE_COUNT) {
    return 255;
  }
  return static_cast<uint8_t>(driveIndex);
}

void handleRoot() {
  server.send(200, "text/html; charset=UTF-8", generateHTML());
}

void handleStatus() {
  server.send(200, "application/json; charset=UTF-8", statusJson());
}

bool rejectCommandDuringStartup() {
  if (startupInProgress) {
    server.sendHeader("Retry-After", "1");
    server.send(503, "text/plain; charset=UTF-8", "Инициализация: дождитесь закрытия кранов и подъёма приводов");
    return true;
  }
  if (alarmCode != ALARM_NONE) {
    server.send(423, "text/plain; charset=UTF-8", "Авария: управление заблокировано до сброса ошибки");
    return true;
  }
  return false;
}

void handleAlarmReset() {
  if (!canResetAlarm()) {
    server.send(409, "text/plain; charset=UTF-8",
                "Сброс невозможен: устраните причину аварии и дождитесь подъёма корзин и завершения хода слива");
    return;
  }
  resetAlarm();
  server.send(204, "text/plain", "");
}

void handleLower() {
  if (rejectCommandDuringStartup()) {
    return;
  }
  uint8_t driveIndex = webDriveArg();
  if (validDriveIndex(driveIndex) && cookCycleActive(driveIndex)) {
    server.send(409, "text/plain; charset=UTF-8", "Идёт сценарий варки этой корзины");
    return;
  }
  if (validDriveIndex(driveIndex)) {
    startLowerSequence(driveIndex);
  }
  server.send(204, "text/plain", "");
}

void handleRaise() {
  if (rejectCommandDuringStartup()) {
    return;
  }
  uint8_t driveIndex = webDriveArg();
  if (validDriveIndex(driveIndex) && cookCycleActive(driveIndex)) {
    server.send(409, "text/plain; charset=UTF-8", "Идёт сценарий варки этой корзины");
    return;
  }
  if (validDriveIndex(driveIndex)) {
    startRaiseSequence(driveIndex);
  }
  server.send(204, "text/plain", "");
}

void handleCookTime() {
  if (rejectCommandDuringStartup()) {
    return;
  }
  uint8_t driveIndex = webDriveArg();
  if (!validDriveIndex(driveIndex) || !server.hasArg("seconds")) {
    server.send(400, "text/plain; charset=UTF-8", "Неверная корзина или время");
    return;
  }
  String text = server.arg("seconds");
  long seconds = text.toInt();
  if (seconds < 1 || seconds > 65535 || text != String(seconds) || cookCycleActive(driveIndex)) {
    server.send(409, "text/plain; charset=UTF-8", "Время 1–65535 секунд; сценарий должен быть остановлен");
    return;
  }
  cookCycles[driveIndex].setSeconds = static_cast<uint16_t>(seconds);
  server.send(204, "text/plain", "");
}

bool parseTenthsWebArg(const char* name, uint16_t minimum, uint16_t maximum, uint16_t& result) {
  if (!server.hasArg(name)) {
    return false;
  }
  String text = server.arg(name);
  char* end = nullptr;
  float value = strtof(text.c_str(), &end);
  if (end == text.c_str() || *end != '\0' || !isfinite(value) ||
      value * 10.0f < minimum || value * 10.0f > maximum) {
    return false;
  }
  float tenths = value * 10.0f;
  uint16_t rounded = static_cast<uint16_t>(lroundf(tenths));
  if (fabsf(tenths - rounded) > 0.01f) {
    return false;
  }
  result = rounded;
  return true;
}

bool parseSecondsWebArg(const char* name, uint16_t& result) {
  if (!server.hasArg(name)) {
    return false;
  }
  String text = server.arg(name);
  long seconds = text.toInt();
  if (seconds < 30 || seconds > 600 || text != String(seconds)) {
    return false;
  }
  result = static_cast<uint16_t>(seconds);
  return true;
}

void handleCookTemperature() {
  if (rejectCommandDuringStartup()) {
    return;
  }
  uint16_t target;
  uint16_t hysteresis;
  uint16_t minimumOn;
  uint16_t minimumOff;
  uint16_t readyDelta;
  if (!parseTenthsWebArg("temperature", 300, 1000, target) ||
      !parseTenthsWebArg("hysteresis", 5, 100, hysteresis) ||
      !parseSecondsWebArg("minOn", minimumOn) ||
      !parseSecondsWebArg("minOff", minimumOff) ||
      !parseTenthsWebArg("readyDelta", 0, 30, readyDelta)) {
    server.send(400, "text/plain; charset=UTF-8", "Недопустимые параметры термостата");
    return;
  }
  cookTemperatureX10 = target;
  thermostatHysteresisX10 = hysteresis;
  thermostatMinOnSeconds = minimumOn;
  thermostatMinOffSeconds = minimumOff;
  cookReadyDeltaX10 = readyDelta;
  if (heaterOn && !anyCookRunning() && isfinite(waterTemperatureC) &&
      waterTemperatureC * 10.0f >= target) {
    setHeaterContactor(false);
  }
  server.send(204, "text/plain", "");
}

void handleThermostatSave() {
  if (rejectCommandDuringStartup()) {
    return;
  }
  if (anyDriveBusy() || anyCookCycleActive()) {
    server.send(409, "text/plain; charset=UTF-8", "Дождитесь окончания движения и варки");
    return;
  }
  saveTimingSettings();
  server.send(204, "text/plain", "");
}

void handleCookStart() {
  if (rejectCommandDuringStartup()) {
    return;
  }
  uint8_t driveIndex = webDriveArg();
  if (!canStartCook(driveIndex)) {
    server.send(409, "text/plain; charset=UTF-8", "Нужны включённый ТЭН, вода, закрытый слив, свободная поднятая корзина и настройки встряхивания");
    return;
  }
  startCook(driveIndex);
  server.send(204, "text/plain", "");
}

void handleCookCancel() {
  if (rejectCommandDuringStartup()) {
    return;
  }
  uint8_t driveIndex = webDriveArg();
  if (!validDriveIndex(driveIndex) || cookCycles[driveIndex].state < COOK_WAIT_TEMPERATURE ||
      cookCycles[driveIndex].state > COOK_RUNNING) {
    server.send(409, "text/plain; charset=UTF-8", "Нет сценария, который можно отменить");
    return;
  }
  cancelCook(driveIndex);
  server.send(204, "text/plain", "");
}

void handleValve() {
  if (rejectCommandDuringStartup()) {
    return;
  }
  if (!server.hasArg("valve") || !server.hasArg("state") ||
      (server.arg("state") != "0" && server.arg("state") != "1") ||
      (server.arg("valve") != "fill" && server.arg("valve") != "drain")) {
    server.send(400, "text/plain; charset=UTF-8", "Неверная команда крана");
    return;
  }
  uint8_t valveIndex = server.arg("valve") == "fill" ? 0 : 1;
  bool enabled = server.arg("state") == "1";
  if (!canChangeValve(valveIndex, enabled)) {
    if (valveIndex == 0 && !enabled && upperSensorValid && upperLevelRawActive) {
      server.send(409, "text/plain; charset=UTF-8", "Верхний уровень воды уже достигнут: залив запрещён");
      return;
    }
    if (valveIndex == 0 && !enabled && (!upperSensorValid || !upperLevelConfirmed)) {
      server.send(409, "text/plain; charset=UTF-8", "Нет достоверных данных верхнего датчика: залив запрещён");
      return;
    }
    uint32_t remainingSeconds = (valveLockRemainingMs(valveIndex) + 999) / 1000;
    String error = remainingSeconds > 0
      ? "Кран занят: повторите через " + String(remainingSeconds) + " с"
      : "Кран уже находится в запрошенном состоянии";
    server.send(409, "text/plain; charset=UTF-8", error);
    return;
  }
  requestValveState(valveIndex, enabled);
  server.send(204, "text/plain", "");
}

void handleHeater() {
  if (rejectCommandDuringStartup()) {
    return;
  }
  if (!server.hasArg("state") ||
      (server.arg("state") != "0" && server.arg("state") != "1")) {
    server.send(400, "text/plain; charset=UTF-8", "Недопустимая команда термостата");
    return;
  }
  bool enabled = server.arg("state") == "1";
  if (enabled && !heaterStartAllowed()) {
    server.send(409, "text/plain; charset=UTF-8", "Нагрев запрещён: закройте слив, проверьте уровень воды и датчик Dallas");
    return;
  }
  requestHeatOperation(enabled);
  server.send(204, "text/plain", "");
}

void handleNetworkSettings() {
  if (rejectCommandDuringStartup()) {
    return;
  }
  if (!server.hasArg("mode") || (server.arg("mode") != "static" && server.arg("mode") != "dhcp")) {
    server.send(400, "text/plain; charset=UTF-8", "Выберите статический IP или DHCP.");
    return;
  }

  NetworkSettings requested = networkSettings;
  requested.useDhcp = server.arg("mode") == "dhcp" ? 1 : 0;
  if (!requested.useDhcp) {
    IPAddress ip, subnet, gateway, dns;
    if (!server.hasArg("ip") || !server.hasArg("subnet") ||
        !server.hasArg("gateway") || !server.hasArg("dns") ||
        !parseIPv4(server.arg("ip"), ip) || !parseIPv4(server.arg("subnet"), subnet) ||
        !parseIPv4(server.arg("gateway"), gateway) || !parseIPv4(server.arg("dns"), dns)) {
      server.send(400, "text/plain; charset=UTF-8", "Проверьте формат IPv4-адресов.");
      return;
    }
    requested.ip = static_cast<uint32_t>(ip);
    requested.subnet = static_cast<uint32_t>(subnet);
    requested.gateway = static_cast<uint32_t>(gateway);
    requested.dns = static_cast<uint32_t>(dns);
  }
  if (!validNetworkSettings(requested)) {
    server.send(400, "text/plain; charset=UTF-8", "Недопустимые IP, маска или шлюз.");
    return;
  }
  if (!saveNetworkSettings(requested)) {
    server.send(500, "text/plain; charset=UTF-8", "Не удалось сохранить настройки в память ESP32.");
    return;
  }
  networkSettings = requested;
  networkApplyPending = true;
  networkApplyRequestedAtMs = millis();
  server.send(200, "text/plain; charset=UTF-8",
              "Настройки сохранены. Ethernet переключится примерно через секунду; подключитесь к новому IP.");
}

void handleRedirectToRoot() {
  server.sendHeader("Location", String("http://") + WiFi.softAPIP().toString() + "/", true);
  server.send(302, "text/plain", "");
}

void setup() {
  initializeRelayExpandersSafe();
  Serial.begin(115200);
  loadTimingSettings();
  loadNetworkSettings();
  initDriveStates();
  closeValvesByDefault();
  updateFloatSensor();
  dallasSensors.begin();
  dallasSensors.setWaitForConversion(false);
  dallasDeviceCount = dallasSensors.getDeviceCount();
  temperatureMonitoringStartedMs = millis();
  updateDallasTemperature(millis());

  WiFi.onEvent(onNetworkEvent);
  ethernetStarted = ETH.begin(KC_ETH_PHY_ADDRESS, KC_ETH_POWER_PIN, KC_ETH_MDC_PIN, KC_ETH_MDIO_PIN,
                               ETH_PHY_LAN8720, ETH_CLOCK_GPIO17_OUT);
  if (!ethernetStarted) {
    Serial.println("Ethernet: start failed");
  } else if (!applyEthernetSettings()) {
    Serial.println("Ethernet: IP configuration failed");
  }
  WiFi.softAP(ap_ssid, ap_password);
  delay(200);
  mb.server(MODBUS_TCP_PORT);
  mb.addHreg(REG_STAT_MODE, 1, REG_FILL_CONTROL + 1);
  for (uint8_t driveIndex = 0; driveIndex < DRIVE_COUNT; driveIndex++) {
    mb.addHreg(REG_BASKET_BASE + driveIndex * REG_BASKET_STRIDE, 0, 7);
    mb.addIreg(INPUT_BASKET_BASE + driveIndex * INPUT_BASKET_STRIDE, 0, 4);
  }
  mb.addHreg(REG_LOWER_TIME_MS, 0, REG_COOK_READY_DELTA_X10 - REG_LOWER_TIME_MS + 1);
  mb.addIreg(INPUT_UPTIME_HOURS, 0, INPUT_HEAT_ERROR + 1);
  mb.addIreg(INPUT_END_BASE, 0, INPUT_LEARNED_CYCLES - INPUT_END_BASE + 1);
  mb.onRequest(validateModbusRequest);
  mb.onRequestSuccess(onModbusRequestSuccess);
  modbusReady = true;
  mb.Hreg(REG_COMMAND_RESULT, CMD_RES_OK);
  syncModbusRegistersFromState();

  dnsServer.start(DNS_PORT, "*", WiFi.softAPIP());

  server.on("/", HTTP_GET, handleRoot);
  server.on("/status", HTTP_GET, handleStatus);
  server.on("/alarm/reset", HTTP_POST, handleAlarmReset);
  server.on("/lower", HTTP_POST, handleLower);
  server.on("/raise", HTTP_POST, handleRaise);
  server.on("/cook/time", HTTP_POST, handleCookTime);
  server.on("/cook/temperature", HTTP_POST, handleCookTemperature);
  server.on("/thermostat/save", HTTP_POST, handleThermostatSave);
  server.on("/cook/start", HTTP_POST, handleCookStart);
  server.on("/cook/cancel", HTTP_POST, handleCookCancel);
  server.on("/valve", HTTP_POST, handleValve);
  server.on("/heater", HTTP_POST, handleHeater);
  server.on("/network", HTTP_POST, handleNetworkSettings);
  server.on("/generate_204", HTTP_GET, handleRedirectToRoot);
  server.on("/hotspot-detect.html", HTTP_GET, handleRedirectToRoot);
  server.on("/fwlink", HTTP_GET, handleRedirectToRoot);
  server.onNotFound(handleRedirectToRoot);

  server.begin();

  for (uint8_t i = 0; i < DRIVE_COUNT; i++) {
    startStartupRaiseSequence(i);
  }
  syncModbusRegistersFromState();

  Serial.print("AP IP: ");
  Serial.println(WiFi.softAPIP());
  Serial.print("Modbus TCP port: ");
  Serial.println(MODBUS_TCP_PORT);
}

void loop() {
  static IPAddress lastEthernetIp;
  static bool lastEthernetLinkUp = false;
  bool ethernetLinkUp = ETH.linkUp();
  if (ethernetLinkUp != lastEthernetLinkUp) {
    Serial.println(ethernetLinkUp ? "Ethernet: cable link up" : "Ethernet: cable link down");
    lastEthernetLinkUp = ethernetLinkUp;
  }
  IPAddress ethernetIp = ETH.localIP();
  if (ethernetIp != lastEthernetIp) {
    Serial.print("Ethernet IP: ");
    Serial.println(ethernetIp);
    lastEthernetIp = ethernetIp;
  }
  for (uint8_t i = 0; i < DRIVE_COUNT; i++) {
    updateDriveSequence(i);
  }
  if (startupInProgress && !anyDriveBusy() &&
      valveLockRemainingMs(0) == 0 && valveLockRemainingMs(1) == 0) {
    startupInProgress = false;
    lastAutoFillCheckMs = millis();
    Serial.println("Startup complete: commands enabled");
  }

  uint32_t nowMs = millis();
  updateDallasTemperature(nowMs);
  uint32_t lastTemperatureMs = lastValidTemperatureMs == 0
    ? temperatureMonitoringStartedMs : lastValidTemperatureMs;
  bool temperatureTimedOut = nowMs - lastTemperatureMs >= TEMPERATURE_ALARM_TIMEOUT_MS;
  if (alarmCode == ALARM_NONE && temperatureTimedOut) {
    temperatureReadValid = false;
    waterTemperatureC = NAN;
    thermalAnticipation.resetSamples();
    enterAlarm(ALARM_DALLAS_BUS);
  }
  updateFloatSensor();
  if (levelSensorConflict()) {
    enterAlarm(ALARM_LEVEL_CONFLICT);
  }
  updateAlarmResetReadiness(millis());
  updateAutoFill(millis());
  updateThermostat(nowMs);
  for (uint8_t i = 0; i < DRIVE_COUNT; i++) {
    updateCookCycle(i, nowMs);
  }
  updateHeatOperation();
  mb.task();
  dnsServer.processNextRequest();
  handleModbusCommand();
  applyModbusWritableRegisters();
  syncModbusRegistersFromState();
  server.handleClient();
  if (networkApplyPending && millis() - networkApplyRequestedAtMs >= 1000) {
    networkApplyPending = false;
    if (!applyEthernetSettings()) {
      Serial.println("Ethernet: updated IP configuration failed");
    } else {
      Serial.print("Ethernet: updated IP mode: ");
      Serial.println(networkSettings.useDhcp ? "DHCP" : "static");
    }
  }
  mb.task();
}
