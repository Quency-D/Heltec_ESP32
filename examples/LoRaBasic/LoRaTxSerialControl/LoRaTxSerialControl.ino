#include "Arduino.h"
#include "LoRaWan_APP.h"
#include "HT_SSD1306Wire.h"
#include <Wire.h>

#include <ctype.h>
#include <errno.h>
#include <esp_rom_crc.h>
#include <limits.h>
#include <nvs.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#if defined(WIFI_LORA_32_V4) && defined(WIFI_LORA_32_V4_R8)
#error "LoRaTxSerialControl detected conflicting board macros."
#elif !defined(WIFI_LORA_32_V4) && !defined(WIFI_LORA_32_V4_R8)
#error "LoRaTxSerialControl supports only WiFi LoRa 32(V4) and WiFi LoRa 32(V4 R8)."
#endif

static constexpr size_t SERIAL_LINE_BUFFER_SIZE = 128;
static constexpr size_t SERIAL_READ_BUDGET = 32;
static constexpr size_t MAX_COMMAND_TOKENS = 6;
static constexpr size_t TX_PACKET_BUFFER_SIZE = 30;

static constexpr uint32_t SERIAL_BAUDRATE = 115200;
static constexpr uint32_t HOP_STEP_HZ = 100000;
static constexpr uint32_t TEST_FREQ_MIN_HZ = 860000000;
static constexpr uint32_t TEST_FREQ_MAX_HZ = 928000000;
static constexpr int8_t TEST_TX_POWER_MIN_DBM = -3;
static constexpr int8_t TEST_TX_POWER_MAX_DBM = 22;
static constexpr uint32_t TEST_INTERVAL_MIN_MS = 100;
static constexpr uint32_t TEST_INTERVAL_MAX_MS = 3600000;
static constexpr uint16_t LORA_BANDWIDTH_KHZ[] = {125, 250, 500};
static constexpr size_t LORA_BANDWIDTH_COUNT =
    sizeof(LORA_BANDWIDTH_KHZ) / sizeof(LORA_BANDWIDTH_KHZ[0]);
static constexpr uint8_t TEST_BANDWIDTH_MAX =
    static_cast<uint8_t>(LORA_BANDWIDTH_COUNT - 1);

static constexpr uint32_t DEFAULT_FREQUENCY_HZ = 865000000;
static constexpr uint8_t DEFAULT_BANDWIDTH = 0;
static constexpr int8_t DEFAULT_TX_POWER_DBM = 22;
static constexpr uint32_t DEFAULT_TX_INTERVAL_MS = 1000;
static constexpr bool DEFAULT_HOPPING_ENABLED = false;
static constexpr uint32_t DEFAULT_HOP_MIN_HZ = TEST_FREQ_MIN_HZ;
static constexpr uint32_t DEFAULT_HOP_MAX_HZ = TEST_FREQ_MAX_HZ;

static constexpr uint8_t LORA_SPREADING_FACTOR = 7;
static constexpr uint8_t LORA_CODING_RATE = 1;
static constexpr uint16_t LORA_PREAMBLE_LENGTH = 8;
static constexpr uint32_t LORA_FREQUENCY_DEVIATION_HZ = 0;
static constexpr bool LORA_FIXED_LENGTH_PAYLOAD = false;
static constexpr bool LORA_CRC_ENABLED = true;
static constexpr bool LORA_FREQUENCY_HOPPING_ENABLED = false;
static constexpr uint8_t LORA_HOP_PERIOD = 0;
static constexpr bool LORA_IQ_INVERSION_ON = false;
static constexpr uint32_t RADIO_TX_TIMEOUT_MS = 3000;
static constexpr uint32_t INVALID_TX_FREQUENCY_HZ = TEST_FREQ_MAX_HZ + 1;

static constexpr char CONFIG_NAMESPACE[] = "loratxserial";
static constexpr char CONFIG_KEY[] = "config";
static constexpr uint8_t CONFIG_VERSION = 1;

// Keep the stored fields fixed-width and padding-free. Validate the hop byte
// before treating it as a boolean.
struct LoRaTestConfig {
  uint32_t frequency;
  uint32_t txIntervalMs;
  uint32_t hopMinFrequency;
  uint32_t hopMaxFrequency;
  uint8_t version;
  uint8_t bandwidth;
  int8_t txPower;
  uint8_t hoppingEnabled;
};

struct StoredTxConfig {
  LoRaTestConfig config;
  uint32_t crc;
};

static_assert(sizeof(LoRaTestConfig) == 20 && sizeof(StoredTxConfig) == 24,
              "Unexpected LoRa TX config layout");

static constexpr LoRaTestConfig DEFAULT_CONFIG = {
    DEFAULT_FREQUENCY_HZ,
    DEFAULT_TX_INTERVAL_MS,
    DEFAULT_HOP_MIN_HZ,
    DEFAULT_HOP_MAX_HZ,
    CONFIG_VERSION,
    DEFAULT_BANDWIDTH,
    DEFAULT_TX_POWER_DBM,
    DEFAULT_HOPPING_ENABLED,
};

static LoRaTestConfig testConfig = DEFAULT_CONFIG;
static bool configSaved = false;

static constexpr uint8_t OLED_ADDRESS = 0x3C;
static constexpr uint32_t OLED_CLOCK_HZ = 500000;

class TxConfigOled : public SSD1306Wire {
 public:
  TxConfigOled() : SSD1306Wire(OLED_ADDRESS, OLED_CLOCK_HZ, SDA_OLED, SCL_OLED,
                               GEOMETRY_128_64, RST_OLED) {}

  bool responds() const {
    Wire.beginTransmission(OLED_ADDRESS);
    return Wire.endTransmission() == 0;
  }

  // init() calls this after resetting the panel, before writing the frame buffer.
  bool connect() override {
    return Wire.begin(SDA_OLED, SCL_OLED, OLED_CLOCK_HZ) && responds();
  }
};

static TxConfigOled configOled;
static bool oledReady = false;
static bool displayDirty = true;

static RadioEvents_t RadioEvents;
static char txpacket[TX_PACKET_BUFFER_SIZE];
static char serialBuffer[SERIAL_LINE_BUFFER_SIZE];
static size_t serialIndex = 0;
static bool discardSerialUntilEol = false;

static uint32_t txNumber = 0;
static uint32_t lastTxEndTime = 0;
static uint32_t lastTxFrequency = 0;
static bool txTestRunning = true;
static bool txInProgress = false;
static bool sendImmediately = true;
static bool txConfigDirty = false;

static uint32_t configCrc(const LoRaTestConfig &config);
static bool isValidConfig(const LoRaTestConfig &config);
static bool commitConfig(const LoRaTestConfig &next);
static void finishTx(void);
static void applyTxConfig(void);
static void processSerialInput(void);
static void processSerialCommand(char *command);
static void processLoRaTxTest(void);

static bool keywordEquals(const char *actual, const char *expected) {
  while (*actual != '\0' && *expected != '\0') {
    if (tolower(static_cast<unsigned char>(*actual)) !=
        tolower(static_cast<unsigned char>(*expected))) {
      return false;
    }
    ++actual;
    ++expected;
  }
  return *actual == '\0' && *expected == '\0';
}

static bool isUnsignedDecimal(const char *text) {
  if (text == nullptr || *text == '\0') {
    return false;
  }
  while (*text != '\0') {
    if (!isdigit(static_cast<unsigned char>(*text))) {
      return false;
    }
    ++text;
  }
  return true;
}

static bool isSignedDecimal(const char *text) {
  if (text == nullptr || *text == '\0') {
    return false;
  }
  if (*text == '-') {
    ++text;
  }
  return isUnsignedDecimal(text);
}

static bool parseUint32(const char *text, uint32_t *value) {
  if (!isUnsignedDecimal(text)) {
    return false;
  }

  errno = 0;
  char *end = nullptr;
  const unsigned long parsed = strtoul(text, &end, 10);
  if (errno == ERANGE || end == text || *end != '\0') {
    return false;
  }
#if ULONG_MAX > UINT32_MAX
  if (parsed > UINT32_MAX) {
    return false;
  }
#endif

  *value = static_cast<uint32_t>(parsed);
  return true;
}

static bool parseLong(const char *text, long *value) {
  if (!isSignedDecimal(text)) {
    return false;
  }

  errno = 0;
  char *end = nullptr;
  const long parsed = strtol(text, &end, 10);
  if (errno == ERANGE || end == text || *end != '\0') {
    return false;
  }

  *value = parsed;
  return true;
}

static bool isValidTestFrequency(uint32_t frequency) {
  return frequency >= TEST_FREQ_MIN_HZ &&
         frequency <= TEST_FREQ_MAX_HZ &&
         Radio.CheckRfFrequency(frequency);
}

static uint32_t getHopChannelCount(uint32_t minFrequency,
                                   uint32_t maxFrequency) {
  if (minFrequency > maxFrequency) {
    return 0;
  }
  return (maxFrequency - minFrequency) / HOP_STEP_HZ + 1;
}

static uint16_t getTestBandwidthKhz(uint8_t bandwidth) {
  return LORA_BANDWIDTH_KHZ[bandwidth];
}

static bool isValidTxPower(long power) {
  return power >= TEST_TX_POWER_MIN_DBM && power <= TEST_TX_POWER_MAX_DBM;
}

static bool isValidInterval(uint32_t intervalMs) {
  return intervalMs >= TEST_INTERVAL_MIN_MS && intervalMs <= TEST_INTERVAL_MAX_MS;
}

static bool isValidHopRange(uint32_t minHz, uint32_t maxHz, bool enabled) {
  return minHz <= maxHz && isValidTestFrequency(minHz) &&
         isValidTestFrequency(maxHz) &&
         (!enabled || getHopChannelCount(minHz, maxHz) >= 2);
}

static bool isValidConfig(const LoRaTestConfig &config) {
  return config.version == CONFIG_VERSION &&
         config.bandwidth <= TEST_BANDWIDTH_MAX &&
         isValidTxPower(config.txPower) &&
         isValidInterval(config.txIntervalMs) &&
         isValidTestFrequency(config.frequency) &&
         config.hoppingEnabled <= 1 &&
         isValidHopRange(config.hopMinFrequency, config.hopMaxFrequency,
                         config.hoppingEnabled);
}

static uint32_t configCrc(const LoRaTestConfig &config) {
  return esp_rom_crc32_le(0, reinterpret_cast<const uint8_t *>(&config),
                          sizeof(config));
}

// Only a missing namespace/key is a normal first boot. Leave bad data intact.
static bool loadConfig(void) {
  nvs_handle_t handle;
  esp_err_t err = nvs_open(CONFIG_NAMESPACE, NVS_READONLY, &handle);
  if (err == ESP_ERR_NVS_NOT_FOUND) return true;
  if (err != ESP_OK) return false;

  StoredTxConfig stored = {};
  size_t length = sizeof(stored);
  err = nvs_get_blob(handle, CONFIG_KEY, &stored, &length);
  nvs_close(handle);
  if (err == ESP_ERR_NVS_NOT_FOUND) return true;
  if (err != ESP_OK || length != sizeof(stored) ||
      stored.crc != configCrc(stored.config) || !isValidConfig(stored.config)) {
    return false;
  }
  testConfig = stored.config;
  configSaved = true;
  return true;
}

// Called only for a validated command. Publish the new settings after commit.
static bool commitConfig(const LoRaTestConfig &next) {
  const bool changed = memcmp(&next, &testConfig, sizeof(next)) != 0;
  if (!changed && configSaved) return true;

  const StoredTxConfig stored = {next, configCrc(next)};
  nvs_handle_t handle;
  esp_err_t err = nvs_open(CONFIG_NAMESPACE, NVS_READWRITE, &handle);
  if (err == ESP_OK) {
    err = nvs_set_blob(handle, CONFIG_KEY, &stored, sizeof(stored));
    if (err == ESP_OK) err = nvs_commit(handle);
    nvs_close(handle);
  }
  if (err != ESP_OK) {
    // The flash state is uncertain. Retry on the next setter.
    configSaved = false;
    Serial.printf("ERR save failed\r\n");
    return false;
  }

  if (next.bandwidth != testConfig.bandwidth ||
      next.txPower != testConfig.txPower) {
    txConfigDirty = true;
  }
  if (changed) displayDirty = true;
  testConfig = next;
  configSaved = true;
  return true;
}

static void setRunning(bool running) {
  if (txTestRunning == running) return;
  txTestRunning = running;
  sendImmediately = running;
  displayDirty = true;
}

static void refreshDisplay(void) {
  if (!oledReady || !displayDirty || txInProgress) return;
  if (!configOled.responds()) {
    oledReady = false;
    return;
  }

  char line[32];
  configOled.clear();
  configOled.drawString(2, 0, txTestRunning ? "RUN" : "STOP");
  configOled.drawString(36, 0, testConfig.hoppingEnabled ? "HOP" : "FIXED");
  snprintf(line, sizeof(line), "BW%ukHz",
           static_cast<unsigned>(getTestBandwidthKhz(testConfig.bandwidth)));
  configOled.drawString(126 - configOled.getStringWidth(line, strlen(line)),
                        0, line);

  snprintf(line, sizeof(line), "F %lu Hz",
           static_cast<unsigned long>(testConfig.frequency));
  configOled.drawString(2, 16, line);
  snprintf(line, sizeof(line), "H %lu-%lu",
           static_cast<unsigned long>(testConfig.hopMinFrequency),
           static_cast<unsigned long>(testConfig.hopMaxFrequency));
  configOled.drawString(2, 32, line);

  snprintf(line, sizeof(line), "P %d dBm", testConfig.txPower);
  configOled.drawString(2, 48, line);
  snprintf(line, sizeof(line), "%lu ms",
           static_cast<unsigned long>(testConfig.txIntervalMs));
  configOled.drawString(126 - configOled.getStringWidth(line, strlen(line)),
                        48, line);
  configOled.display();
  displayDirty = false;
}

static void applyTxConfig(void) {
  Radio.SetTxConfig(MODEM_LORA, testConfig.txPower,
                    LORA_FREQUENCY_DEVIATION_HZ,
                    testConfig.bandwidth, LORA_SPREADING_FACTOR,
                    LORA_CODING_RATE, LORA_PREAMBLE_LENGTH,
                    LORA_FIXED_LENGTH_PAYLOAD, LORA_CRC_ENABLED,
                    LORA_FREQUENCY_HOPPING_ENABLED, LORA_HOP_PERIOD,
                    LORA_IQ_INVERSION_ON, RADIO_TX_TIMEOUT_MS);
  txConfigDirty = false;
}

static uint32_t getNextTxFrequency(void) {
  if (!testConfig.hoppingEnabled) {
    return testConfig.frequency;
  }

  const uint32_t channelCount =
      getHopChannelCount(testConfig.hopMinFrequency,
                         testConfig.hopMaxFrequency);
  if (channelCount == 0 || channelCount > static_cast<uint32_t>(INT32_MAX)) {
    return INVALID_TX_FREQUENCY_HZ;
  }

  const uint32_t index = static_cast<uint32_t>(
      randr(0, static_cast<int32_t>(channelCount - 1)));
  const uint32_t frequency =
      testConfig.hopMinFrequency + index * HOP_STEP_HZ;
  if (frequency > testConfig.hopMaxFrequency) {
    return INVALID_TX_FREQUENCY_HZ;
  }
  return frequency;
}

// HWCDC can leave a reply pending at the host if the final USB packet is
// exactly 64 bytes. Drain the prefix so the last line is a separate short packet.
static void beginLastReplyLine(void) {
#if ARDUINO_USB_MODE && ARDUINO_USB_CDC_ON_BOOT
  Serial.flush();
#endif
}

static void printHelp(void) {
  Serial.printf("LoRa TX Test commands:\r\n");
  Serial.printf("\r\n");
  Serial.printf("lora help\r\n");
  Serial.printf("lora show\r\n");
  Serial.printf("lora start\r\n");
  Serial.printf("lora stop\r\n");
  Serial.printf("lora reset\r\n");
  Serial.printf("\r\n");
  Serial.printf("lora freq <Hz>\r\n");
  Serial.printf(
      "lora bw <index> (0=125 kHz, 1=250 kHz, 2=500 kHz)\r\n");
  Serial.printf("lora power <dBm>\r\n");
  Serial.printf("lora interval <ms>\r\n");
  Serial.printf("\r\n");
  Serial.printf("lora hop on\r\n");
  Serial.printf("lora hop off\r\n");
  beginLastReplyLine();
  Serial.printf("lora hop range <minHz> <maxHz>\r\n");
}

static void printCurrentConfig(void) {
  Serial.printf("LoRa TX Test:\r\n");
  Serial.printf("  State          : %s\r\n",
                txTestRunning ? "RUNNING" : "STOPPED");
  Serial.printf("  TX In Progress : %s\r\n",
                txInProgress ? "YES" : "NO");
  Serial.printf("  Mode           : %s\r\n",
                testConfig.hoppingEnabled ? "RANDOM" : "FIXED");
  Serial.printf("  Frequency      : %lu Hz\r\n",
                static_cast<unsigned long>(testConfig.frequency));
  Serial.printf("  Hop Range      : %lu - %lu Hz\r\n",
                static_cast<unsigned long>(testConfig.hopMinFrequency),
                static_cast<unsigned long>(testConfig.hopMaxFrequency));
  Serial.printf("  Bandwidth      : %u (%u kHz)\r\n",
                static_cast<unsigned int>(testConfig.bandwidth),
                static_cast<unsigned int>(
                    getTestBandwidthKhz(testConfig.bandwidth)));
  Serial.printf("  TX Power       : %d dBm\r\n", testConfig.txPower);
  beginLastReplyLine();
  Serial.printf("  Interval       : %lu ms\r\n",
                static_cast<unsigned long>(testConfig.txIntervalMs));
}

static size_t tokenizeCommand(char *command, char **tokens,
                              size_t tokenCapacity) {
  size_t tokenCount = 0;
  char *cursor = command;

  while (*cursor != '\0') {
    while (isspace(static_cast<unsigned char>(*cursor))) {
      ++cursor;
    }
    if (*cursor == '\0') {
      break;
    }
    if (tokenCount == tokenCapacity) {
      return tokenCapacity + 1;
    }

    tokens[tokenCount++] = cursor;
    while (*cursor != '\0' &&
           !isspace(static_cast<unsigned char>(*cursor))) {
      ++cursor;
    }
    if (*cursor != '\0') {
      *cursor++ = '\0';
    }
  }

  return tokenCount;
}

static void processHopCommand(char **tokens, size_t tokenCount) {
  if (tokenCount < 3) {
    Serial.printf("ERR missing parameter\r\n");
    return;
  }

  if (keywordEquals(tokens[2], "on") ||
      keywordEquals(tokens[2], "off")) {
    if (tokenCount > 3) {
      Serial.printf("ERR invalid parameter\r\n");
      return;
    }
    const bool enabled = keywordEquals(tokens[2], "on");
    if (!isValidHopRange(testConfig.hopMinFrequency, testConfig.hopMaxFrequency,
                         enabled)) {
      Serial.printf("ERR invalid hop range\r\n");
      return;
    }
    LoRaTestConfig next = testConfig;
    next.hoppingEnabled = enabled;
    if (!commitConfig(next)) return;
    Serial.printf("OK HOP=%s\r\n", enabled ? "ON" : "OFF");
    return;
  }

  if (keywordEquals(tokens[2], "range")) {
    if (tokenCount < 5) {
      Serial.printf("ERR missing parameter\r\n");
      return;
    }
    if (tokenCount > 5) {
      Serial.printf("ERR invalid parameter\r\n");
      return;
    }

    uint32_t minFrequency = 0;
    uint32_t maxFrequency = 0;
    if (!parseUint32(tokens[3], &minFrequency) ||
        !parseUint32(tokens[4], &maxFrequency)) {
      Serial.printf("ERR invalid parameter\r\n");
      return;
    }
    if (!isValidHopRange(minFrequency, maxFrequency, testConfig.hoppingEnabled)) {
      Serial.printf("ERR invalid hop range\r\n");
      return;
    }
    LoRaTestConfig next = testConfig;
    next.hopMinFrequency = minFrequency;
    next.hopMaxFrequency = maxFrequency;
    if (!commitConfig(next)) return;
    Serial.printf("OK HOP_RANGE=%lu-%lu\r\n",
                  static_cast<unsigned long>(minFrequency),
                  static_cast<unsigned long>(maxFrequency));
    return;
  }

  Serial.printf("ERR invalid parameter\r\n");
}

static void processSerialCommand(char *command) {
  char *tokens[MAX_COMMAND_TOKENS];
  const size_t tokenCount =
      tokenizeCommand(command, tokens, MAX_COMMAND_TOKENS);

  if (tokenCount == 0) {
    return;
  }
  if (tokenCount > MAX_COMMAND_TOKENS) {
    Serial.printf("ERR invalid parameter\r\n");
    return;
  }
  if (!keywordEquals(tokens[0], "lora")) {
    Serial.printf("ERR unknown command\r\n");
    return;
  }
  if (tokenCount < 2) {
    Serial.printf("ERR missing parameter\r\n");
    return;
  }

  if (keywordEquals(tokens[1], "help")) {
    if (tokenCount != 2) {
      Serial.printf("ERR invalid parameter\r\n");
      return;
    }
    printHelp();
    return;
  }

  if (keywordEquals(tokens[1], "show")) {
    if (tokenCount != 2) {
      Serial.printf("ERR invalid parameter\r\n");
      return;
    }
    printCurrentConfig();
    return;
  }

  if (keywordEquals(tokens[1], "start")) {
    if (tokenCount != 2) {
      Serial.printf("ERR invalid parameter\r\n");
      return;
    }
    setRunning(true);
    Serial.printf("OK TX_TEST=RUNNING\r\n");
    return;
  }

  if (keywordEquals(tokens[1], "stop")) {
    if (tokenCount != 2) {
      Serial.printf("ERR invalid parameter\r\n");
      return;
    }
    setRunning(false);
    Serial.printf("OK TX_TEST=STOPPED\r\n");
    return;
  }

  if (keywordEquals(tokens[1], "reset")) {
    if (tokenCount != 2) {
      Serial.printf("ERR invalid parameter\r\n");
      return;
    }
    if (!commitConfig(DEFAULT_CONFIG)) return;
    Serial.printf("OK RESET\r\n");
    return;
  }

  if (keywordEquals(tokens[1], "freq")) {
    if (tokenCount < 3) {
      Serial.printf("ERR missing parameter\r\n");
      return;
    }
    if (tokenCount > 3) {
      Serial.printf("ERR invalid parameter\r\n");
      return;
    }
    uint32_t frequency = 0;
    if (!parseUint32(tokens[2], &frequency)) {
      Serial.printf("ERR invalid parameter\r\n");
      return;
    }
    if (!isValidTestFrequency(frequency)) {
      Serial.printf("ERR invalid frequency\r\n");
      return;
    }
    LoRaTestConfig next = testConfig;
    next.frequency = frequency;
    if (!commitConfig(next)) return;
    Serial.printf("OK FREQ=%lu\r\n",
                  static_cast<unsigned long>(frequency));
    return;
  }

  if (keywordEquals(tokens[1], "bw")) {
    if (tokenCount < 3) {
      Serial.printf("ERR missing parameter\r\n");
      return;
    }
    if (tokenCount > 3) {
      Serial.printf("ERR invalid parameter\r\n");
      return;
    }
    uint32_t bandwidth = 0;
    if (!parseUint32(tokens[2], &bandwidth)) {
      Serial.printf("ERR invalid parameter\r\n");
      return;
    }
    if (bandwidth > TEST_BANDWIDTH_MAX) {
      Serial.printf("ERR invalid bandwidth\r\n");
      return;
    }
    LoRaTestConfig next = testConfig;
    next.bandwidth = static_cast<uint8_t>(bandwidth);
    if (!commitConfig(next)) return;
    Serial.printf("OK BW=%u (%u kHz)\r\n",
                  static_cast<unsigned int>(bandwidth),
                  static_cast<unsigned int>(getTestBandwidthKhz(
                      static_cast<uint8_t>(bandwidth))));
    return;
  }

  if (keywordEquals(tokens[1], "power")) {
    if (tokenCount < 3) {
      Serial.printf("ERR missing parameter\r\n");
      return;
    }
    if (tokenCount > 3) {
      Serial.printf("ERR invalid parameter\r\n");
      return;
    }
    long power = 0;
    if (!parseLong(tokens[2], &power)) {
      Serial.printf("ERR invalid parameter\r\n");
      return;
    }
    if (!isValidTxPower(power)) {
      Serial.printf("ERR invalid tx power\r\n");
      return;
    }
    LoRaTestConfig next = testConfig;
    next.txPower = static_cast<int8_t>(power);
    if (!commitConfig(next)) return;
    Serial.printf("OK POWER=%ld dBm\r\n", power);
    return;
  }

  if (keywordEquals(tokens[1], "interval")) {
    if (tokenCount < 3) {
      Serial.printf("ERR missing parameter\r\n");
      return;
    }
    if (tokenCount > 3) {
      Serial.printf("ERR invalid parameter\r\n");
      return;
    }
    uint32_t intervalMs = 0;
    if (!parseUint32(tokens[2], &intervalMs)) {
      Serial.printf("ERR invalid parameter\r\n");
      return;
    }
    if (!isValidInterval(intervalMs)) {
      Serial.printf("ERR invalid interval\r\n");
      return;
    }
    LoRaTestConfig next = testConfig;
    next.txIntervalMs = intervalMs;
    if (!commitConfig(next)) return;
    Serial.printf("OK INTERVAL=%lu ms\r\n",
                  static_cast<unsigned long>(intervalMs));
    return;
  }

  if (keywordEquals(tokens[1], "hop")) {
    processHopCommand(tokens, tokenCount);
    return;
  }

  Serial.printf("ERR unknown command\r\n");
}

static void processSerialInput(void) {
  size_t bytesRead = 0;
  while (bytesRead < SERIAL_READ_BUDGET && Serial.available() > 0) {
    const int input = Serial.read();
    if (input < 0) {
      break;
    }
    ++bytesRead;

    const char character = static_cast<char>(input);
    const bool endOfLine = character == '\r' || character == '\n';

    if (discardSerialUntilEol) {
      if (endOfLine) {
        discardSerialUntilEol = false;
        serialIndex = 0;
        Serial.printf("ERR command too long\r\n");
      }
      continue;
    }

    if (endOfLine) {
      // Never execute a truncated command such as "lora reset\0extra".
      if (memchr(serialBuffer, '\0', serialIndex) != nullptr) {
        Serial.printf("ERR invalid parameter\r\n");
      } else if (serialIndex > 0) {
        serialBuffer[serialIndex] = '\0';
        processSerialCommand(serialBuffer);
      }
      serialIndex = 0;
      continue;
    }

    if (serialIndex < SERIAL_LINE_BUFFER_SIZE - 1) {
      serialBuffer[serialIndex++] = character;
    } else {
      serialIndex = 0;
      discardSerialUntilEol = true;
    }
  }
}

static void sendTestPacket(void) {
  const uint32_t txFrequency = getNextTxFrequency();
  if (!isValidTestFrequency(txFrequency)) {
    setRunning(false);
    return;
  }

  if (txConfigDirty) {
    applyTxConfig();
  } else if (lastTxFrequency != 0) {
    Radio.Standby();  // Wake from warm sleep after the preceding packet.
  }
  // The SX1262 driver only calibrates on the first SetChannel call.
  if (lastTxFrequency != 0 &&
      (lastTxFrequency > 900000000U) != (txFrequency > 900000000U)) {
    SX126xCalibrateImage(txFrequency);
  }
  Radio.SetChannel(txFrequency);
  lastTxFrequency = txFrequency;

  ++txNumber;
  snprintf(txpacket, sizeof(txpacket), "hello %lu",
           static_cast<unsigned long>(txNumber));
  txInProgress = true;
  sendImmediately = false;
  Radio.Send(reinterpret_cast<uint8_t *>(txpacket),
             static_cast<uint8_t>(strlen(txpacket)));
}

static void processLoRaTxTest(void) {
  if (!txTestRunning || txInProgress) {
    return;
  }

  if (sendImmediately ||
      static_cast<uint32_t>(millis() - lastTxEndTime) >=
          testConfig.txIntervalMs) {
    sendTestPacket();
  }
}

static void finishTx(void) {
  if (!txInProgress) return;
  txInProgress = false;
  lastTxEndTime = millis();
  Radio.Sleep();  // Disable the external PA on both completion and timeout.
}

void setup(void) {
  Serial.begin(SERIAL_BAUDRATE);
  pinMode(Vext, OUTPUT);
  digitalWrite(Vext, LOW);
  Mcu.begin(HELTEC_BOARD, SLOW_CLK_TPYE);

  RadioEvents.TxDone = finishTx;
  RadioEvents.TxTimeout = finishTx;
  Radio.Init(&RadioEvents);
  const uint32_t randomSeed = Radio.Random();
  srand1(randomSeed);
  if (!loadConfig()) setRunning(false);
  applyTxConfig();
  oledReady = configOled.init();
  if (oledReady) configOled.setFont(ArialMT_Plain_10);
}

void loop(void) {
  Radio.IrqProcess();
  Mcu.timerhandler();
  processSerialInput();
  refreshDisplay();
  processLoRaTxTest();
}
