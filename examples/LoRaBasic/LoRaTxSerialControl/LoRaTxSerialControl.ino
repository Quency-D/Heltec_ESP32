#include "Arduino.h"
#include "LoRaWan_APP.h"

#include <ctype.h>
#include <errno.h>
#include <limits.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#if defined(HELTEC_RC32) && defined(WIFI_LORA_32_V3)
#error "LoRaTxSerialControl detected conflicting board macros."
#elif defined(HELTEC_RC32) || defined(WIFI_LORA_32_V3)
#define LORA_TX_TEST_SUPPORTED_BOARD 1
#else
#error "LoRaTxSerialControl supports only Heltec RC32 and WiFi LoRa 32(V3)."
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

struct LoRaTestConfig {
  uint32_t frequency;
  uint8_t bandwidth;
  int8_t txPower;
  uint32_t txIntervalMs;
  bool hoppingEnabled;
  uint32_t hopMinFrequency;
  uint32_t hopMaxFrequency;
};

static LoRaTestConfig testConfig = {
    DEFAULT_FREQUENCY_HZ,
    DEFAULT_BANDWIDTH,
    DEFAULT_TX_POWER_DBM,
    DEFAULT_TX_INTERVAL_MS,
    DEFAULT_HOPPING_ENABLED,
    DEFAULT_HOP_MIN_HZ,
    DEFAULT_HOP_MAX_HZ,
};

static RadioEvents_t RadioEvents;
static char txpacket[TX_PACKET_BUFFER_SIZE];
static char serialBuffer[SERIAL_LINE_BUFFER_SIZE];
static size_t serialIndex = 0;
static bool discardSerialUntilEol = false;

static uint32_t txNumber = 0;
static uint32_t lastTxEndTime = 0;
static bool txTestRunning = true;
static bool txInProgress = false;
static bool sendImmediately = true;
static bool txConfigDirty = false;

static void OnTxDone(void);
static void OnTxTimeout(void);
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

static bool setTestFrequency(uint32_t frequency) {
  if (!isValidTestFrequency(frequency)) {
    return false;
  }
  testConfig.frequency = frequency;
  return true;
}

static uint16_t getTestBandwidthKhz(uint8_t bandwidth) {
  return LORA_BANDWIDTH_KHZ[bandwidth];
}

static bool setTestBandwidth(uint32_t bandwidth) {
  if (bandwidth > TEST_BANDWIDTH_MAX) {
    return false;
  }
  const uint8_t nextBandwidth = static_cast<uint8_t>(bandwidth);
  if (testConfig.bandwidth != nextBandwidth) {
    testConfig.bandwidth = nextBandwidth;
    txConfigDirty = true;
  }
  return true;
}

static bool setTestTxPower(long power) {
  if (power < TEST_TX_POWER_MIN_DBM || power > TEST_TX_POWER_MAX_DBM) {
    return false;
  }
  const int8_t nextPower = static_cast<int8_t>(power);
  if (testConfig.txPower != nextPower) {
    testConfig.txPower = nextPower;
    txConfigDirty = true;
  }
  return true;
}

static bool setTestInterval(uint32_t intervalMs) {
  if (intervalMs < TEST_INTERVAL_MIN_MS ||
      intervalMs > TEST_INTERVAL_MAX_MS) {
    return false;
  }
  testConfig.txIntervalMs = intervalMs;
  return true;
}

static bool setHoppingEnabled(bool enabled) {
  if (enabled &&
      getHopChannelCount(testConfig.hopMinFrequency,
                         testConfig.hopMaxFrequency) < 2) {
    return false;
  }
  testConfig.hoppingEnabled = enabled;
  return true;
}

static bool setHoppingRange(uint32_t minFrequency,
                            uint32_t maxFrequency) {
  if (minFrequency > maxFrequency ||
      !isValidTestFrequency(minFrequency) ||
      !isValidTestFrequency(maxFrequency)) {
    return false;
  }
  if (testConfig.hoppingEnabled &&
      getHopChannelCount(minFrequency, maxFrequency) < 2) {
    return false;
  }

  testConfig.hopMinFrequency = minFrequency;
  testConfig.hopMaxFrequency = maxFrequency;
  return true;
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

static void printHelp(void) {
  Serial.printf("LoRa TX Test commands:\r\n");
  Serial.printf("\r\n");
  Serial.printf("lora help\r\n");
  Serial.printf("lora show\r\n");
  Serial.printf("lora start\r\n");
  Serial.printf("lora stop\r\n");
  Serial.printf("\r\n");
  Serial.printf("lora freq <Hz>\r\n");
  Serial.printf(
      "lora bw <index> (0=125 kHz, 1=250 kHz, 2=500 kHz)\r\n");
  Serial.printf("lora power <dBm>\r\n");
  Serial.printf("lora interval <ms>\r\n");
  Serial.printf("\r\n");
  Serial.printf("lora hop on\r\n");
  Serial.printf("lora hop off\r\n");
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
    if (!setHoppingEnabled(enabled)) {
      Serial.printf("ERR invalid hop range\r\n");
      return;
    }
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
    if (!setHoppingRange(minFrequency, maxFrequency)) {
      Serial.printf("ERR invalid hop range\r\n");
      return;
    }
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
    if (!txTestRunning) {
      txTestRunning = true;
      sendImmediately = true;
    }
    Serial.printf("OK TX_TEST=RUNNING\r\n");
    return;
  }

  if (keywordEquals(tokens[1], "stop")) {
    if (tokenCount != 2) {
      Serial.printf("ERR invalid parameter\r\n");
      return;
    }
    txTestRunning = false;
    sendImmediately = false;
    Serial.printf("OK TX_TEST=STOPPED\r\n");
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
    if (!setTestFrequency(frequency)) {
      Serial.printf("ERR invalid frequency\r\n");
      return;
    }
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
    if (!setTestBandwidth(bandwidth)) {
      Serial.printf("ERR invalid bandwidth\r\n");
      return;
    }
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
    if (!setTestTxPower(power)) {
      Serial.printf("ERR invalid tx power\r\n");
      return;
    }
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
    if (!setTestInterval(intervalMs)) {
      Serial.printf("ERR invalid interval\r\n");
      return;
    }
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
      if (serialIndex > 0) {
        serialBuffer[serialIndex] = '\0';
        processSerialCommand(serialBuffer);
        serialIndex = 0;
      }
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
  if (txConfigDirty) {
    applyTxConfig();
  }

  const uint32_t txFrequency = getNextTxFrequency();
  if (!isValidTestFrequency(txFrequency)) {
    Serial.printf("ERR internal invalid tx frequency F=%lu\r\n",
                  static_cast<unsigned long>(txFrequency));
    txTestRunning = false;
    sendImmediately = false;
    return;
  }

  Radio.SetChannel(txFrequency);

  ++txNumber;
  snprintf(txpacket, sizeof(txpacket), "hello %lu",
           static_cast<unsigned long>(txNumber));
  Serial.printf("TX #%lu F=%luHz BW=%u (%u kHz) P=%ddBm\r\n",
                static_cast<unsigned long>(txNumber),
                static_cast<unsigned long>(txFrequency),
                static_cast<unsigned int>(testConfig.bandwidth),
                static_cast<unsigned int>(
                    getTestBandwidthKhz(testConfig.bandwidth)),
                testConfig.txPower);

  Radio.Send(reinterpret_cast<uint8_t *>(txpacket),
             static_cast<uint8_t>(strlen(txpacket)));
  txInProgress = true;
  sendImmediately = false;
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

static void OnTxDone(void) {
  txInProgress = false;
  lastTxEndTime = millis();
  Serial.printf("TX done\r\n");
}

static void OnTxTimeout(void) {
  Radio.Sleep();
  txInProgress = false;
  lastTxEndTime = millis();
  Serial.printf("TX Timeout\r\n");
}

void setup(void) {
  Serial.begin(SERIAL_BAUDRATE);
  Mcu.begin(HELTEC_BOARD, SLOW_CLK_TPYE);

  RadioEvents.TxDone = OnTxDone;
  RadioEvents.TxTimeout = OnTxTimeout;

  Radio.Init(&RadioEvents);
  const uint32_t randomSeed = Radio.Random();
  srand1(randomSeed);
  applyTxConfig();

  Serial.printf("LoRa TX Test Ready\r\n");
  Serial.printf("Type:\r\n");
  Serial.printf("  lora help\r\n");
  Serial.printf("Current:\r\n");
  Serial.printf("  F=%luHz\r\n",
                static_cast<unsigned long>(testConfig.frequency));
  Serial.printf("  BW=%u (%u kHz)\r\n",
                static_cast<unsigned int>(testConfig.bandwidth),
                static_cast<unsigned int>(
                    getTestBandwidthKhz(testConfig.bandwidth)));
  Serial.printf("  P=%d dBm\r\n", testConfig.txPower);
  Serial.printf("  Interval=%lums\r\n",
                static_cast<unsigned long>(testConfig.txIntervalMs));
}

void loop(void) {
  Radio.IrqProcess();
  processSerialInput();
  processLoRaTxTest();
}
