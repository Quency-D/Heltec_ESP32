// Raw LoRa TX test for the V4 and V4 R8 with the onboard OLED and PRG key.
// TX starts at power-up. Connect a suitable antenna or RF load before power-up.
#include "Arduino.h"
#include "LoRaWan_APP.h"
#include "HT_SSD1306Wire.h"

#if defined(WIFI_LORA_32_V4) && defined(WIFI_LORA_32_V4_R8)
#error "Conflicting V4 and V4 R8 board definitions."
#elif !defined(WIFI_LORA_32_V4) && !defined(WIFI_LORA_32_V4_R8)
#error "Select Heltec WiFi LoRa 32(V4) or WiFi LoRa 32(V4 R8)."
#endif

static constexpr uint8_t kButtonPin = 0;
static constexpr uint32_t kDebounceMs = 25;
static constexpr uint32_t kHoldMs = 500;
static constexpr uint32_t kMenuIdleMs = 30000;
static constexpr int32_t kMinKHz = 860000;
static constexpr int32_t kMaxKHz = 928000;
static constexpr int32_t kStepKHz = 100;
static constexpr uint16_t kBandwidthKHz[] = {125, 250, 500};

// Frequencies stay in integer kHz until the Radio API boundary.
struct TxSetting {
  const char *label;
  int32_t value;
  int32_t minimum;
  int32_t maximum;
};

static TxSetting fixedKHz = {"Frequency", 865000, kMinKHz, kMaxKHz};
static TxSetting intervalMs = {"Interval", 1000, 100, 3600000};
static TxSetting bandwidth = {"Bandwidth", 0, 0, 2};
static TxSetting spreading = {"SF", 7, 5, 12};
static TxSetting coding = {"CR", 1, 1, 4};
static TxSetting powerDbm = {"Power", 22, -9, 22};
static TxSetting hopping = {"Random hop", 0, 0, 1};
static TxSetting hopMinKHz = {"Hop min", kMinKHz, kMinKHz, kMaxKHz};
static TxSetting hopMaxKHz = {"Hop max", kMaxKHz, kMinKHz, kMaxKHz};

static SSD1306Wire oled(0x3c, 500000, SDA_OLED, SCL_OLED, GEOMETRY_128_64, RST_OLED);
enum PageIndex { TxPage, RadioPage, HopPage };
enum ControlView { Overview, PageMenu, ChoiceList, Digits, ConfirmNumber };
static uint8_t page = TxPage;
static ControlView view = Overview;
static bool oledReady = false;
static bool redraw = true;

static RadioEvents_t radioEvents;
static bool running = true;
static bool sendNow = true;
static bool inFlight = false;
static bool configDirty = true;
static uint32_t endedAt = 0;
static uint32_t txCount = 0;
static int32_t lastKHz = 0;
static const char *txResult = "";

static bool validFrequency(int32_t khz) {
  return khz >= kMinKHz && khz <= kMaxKHz &&
         Radio.CheckRfFrequency(static_cast<uint32_t>(khz) * 1000U);
}

static void applyRadioConfig() {
  Radio.SetTxConfig(MODEM_LORA, powerDbm.value, 0, bandwidth.value,
                    spreading.value, coding.value, 8, false, true,
                    false, 0, false, 3000);
  configDirty = false;
}

static void finishTx(const char *result) {
  if (!inFlight) return;
  endedAt = millis();
  inFlight = false;
  txResult = result;
  Radio.Sleep();  // Also disable the external PA between packets.
  if (view == Overview && page == TxPage) redraw = true;
}

static void onPacketDone() {
  finishTx("Done");
}

static void onPacketTimeout() {
  finishTx("Timeout");
}

static void serviceTx(uint32_t now) {
  if (!running || inFlight) return;
  if (!sendNow && now - endedAt < static_cast<uint32_t>(intervalMs.value)) return;

  int32_t khz = fixedKHz.value;
  if (hopping.value) {
    const int32_t lastIndex = (hopMaxKHz.value - hopMinKHz.value) / kStepKHz;
    khz = hopMinKHz.value + randr(0, lastIndex) * kStepKHz;
  }
  if (!validFrequency(khz)) {
    running = false;
    txResult = "RF err";
    redraw = true;
    return;
  }

  if (configDirty) {
    applyRadioConfig();
  } else if (lastKHz != 0) {
    Radio.Standby();  // Wake from the warm sleep at the end of the last packet.
  }
  const uint32_t hz = static_cast<uint32_t>(khz) * 1000U;
  // SetChannel calibrates only on the first use. Match the driver's two bands.
  if (lastKHz != 0 && (lastKHz > 900000) != (khz > 900000)) {
    SX126xCalibrateImage(hz);
  }
  Radio.SetChannel(hz);
  static char payload[30];
  snprintf(payload, sizeof(payload), "hello %lu", static_cast<unsigned long>(++txCount));
  lastKHz = khz;
  inFlight = true;
  sendNow = false;
  Radio.Send(reinterpret_cast<uint8_t *>(payload), static_cast<uint8_t>(strlen(payload)));
  if (view == Overview && page == TxPage) redraw = true;
}

// Every menu starts with Back. Only the TX page also has a Start/Stop action.
struct ControlPage {
  const char *title;
  TxSetting *fields[4];
  uint8_t fieldCount;
};
static const ControlPage pages[] = {
    {"TX TEST", {&fixedKHz, &intervalMs}, 2},
    {"RADIO SETTINGS", {&bandwidth, &spreading, &coding, &powerDbm}, 4},
    {"RANDOM HOP", {&hopping, &hopMinKHz, &hopMaxKHz}, 3},
};
static constexpr uint8_t kPageCount = sizeof(pages) / sizeof(pages[0]);

static uint8_t selected = 0;
static TxSetting *editing = nullptr;
static int32_t draft = 0;
static int32_t place = 0;
static uint8_t digitIndex = 0;
static bool chooseBack = false;
static const char *editError = nullptr;
static uint32_t lastInputAt = 0;

static uint8_t firstField() {
  return page == TxPage ? 2 : 1;
}

static void startDigits() {
  place = editing == &intervalMs ? 1000000 : 100000;
  digitIndex = 0;
  chooseBack = false;
  view = Digits;
}

static void beginEdit() {
  editing = pages[page].fields[selected - firstField()];
  draft = editing->value;
  editError = nullptr;
  if (editing == &intervalMs || editing == &fixedKHz ||
      editing == &hopMinKHz || editing == &hopMaxKHz) {
    startDigits();
  } else {
    view = ChoiceList;
  }
}

static const char *validateDraft() {
  if (editing == &intervalMs) {
    return draft < editing->minimum || draft > editing->maximum
               ? "100 - 3600000 ms" : nullptr;
  }
  if (editing == &fixedKHz || editing == &hopMinKHz || editing == &hopMaxKHz) {
    if (!validFrequency(draft)) return "860 - 928 MHz";
  }
  const int32_t low = editing == &hopMinKHz ? draft : hopMinKHz.value;
  const int32_t high = editing == &hopMaxKHz ? draft : hopMaxKHz.value;
  const bool enabled = editing == &hopping ? draft != 0 : hopping.value != 0;
  if (high < low) return "Min exceeds max";
  if (enabled && high - low < kStepKHz) return "Need 100 kHz span";
  return nullptr;
}

static void commitEdit() {
  editError = validateDraft();
  if (editError) {
    if (view == ConfirmNumber) startDigits();
    return;
  }
  if (editing->value != draft) {
    editing->value = draft;
    if (editing == &bandwidth || editing == &spreading ||
        editing == &coding || editing == &powerDbm) {
      configDirty = true;
    }
  }
  view = Overview;
}

static void handlePress(bool held, uint32_t now) {
  lastInputAt = now;
  redraw = true;
  editError = nullptr;
  switch (view) {
    case Overview:
      if (held) {
        selected = 0;
        view = PageMenu;
      } else {
        page = (page + 1) % kPageCount;
      }
      break;
    case PageMenu:
      if (!held) {
        selected = (selected + 1) % (firstField() + pages[page].fieldCount);
      } else if (selected == 0) {
        view = Overview;
      } else if (page == TxPage && selected == 1) {
        running = !running;
        sendNow = running;  // Wait for any packet already on air to finish.
        view = Overview;
      } else {
        beginEdit();
      }
      break;
    case ChoiceList:
      // The extra position below the minimum is Back.
      if (!held) {
        draft = draft == editing->maximum ? editing->minimum - 1 : draft + 1;
      } else if (draft < editing->minimum) {
        view = PageMenu;
      } else {
        commitEdit();
      }
      break;
    case Digits:
      if (!held) {
        const int digit = (draft / place) % 10;
        draft += (digit == 9 ? -9 : 1) * place;
      } else if (place > 1) {
        place /= 10;
        ++digitIndex;
      } else {
        view = ConfirmNumber;
      }
      break;
    case ConfirmNumber:
      if (!held) {
        chooseBack = !chooseBack;
      } else if (chooseBack) {
        view = PageMenu;
      } else {
        commitEdit();
      }
      break;
  }
}

static void pollButton(uint32_t now) {
  static bool rawDown = false;
  static bool stableDown = false;
  static bool holdSent = false;
  static uint32_t changedAt = 0;
  static uint32_t pressedAt = 0;
  const bool down = digitalRead(kButtonPin) == LOW;
  if (down != rawDown) {
    rawDown = down;
    changedAt = now;
  }
  if (rawDown != stableDown && now - changedAt >= kDebounceMs) {
    stableDown = rawDown;
    if (stableDown) {
      pressedAt = changedAt;
      lastInputAt = now;
      holdSent = false;
    } else {
      lastInputAt = now;
      if (!holdSent) handlePress(changedAt - pressedAt >= kHoldMs, now);
    }
  }
  if (stableDown && rawDown && !holdSent && now - pressedAt >= kHoldMs) {
    holdSent = true;
    handlePress(true, now);
  }
  if (view != Overview && !stableDown && !rawDown && now - lastInputAt >= kMenuIdleMs) {
    view = Overview;  // A draft never changes the active settings.
    redraw = true;
  }
}

// Display helpers use the current font and the OLED's default left alignment.
static void rightText(int y, const char *text) {
  oled.drawString(126 - oled.getStringWidth(text, strlen(text)), y, text);
}

static void header(const char *title, const char *status) {
  oled.drawString(2, 0, title);
  rightText(0, status);
  oled.drawHorizontalLine(0, 13, 128);
}

static void formatMHz(char *text, size_t size, int32_t khz) {
  snprintf(text, size, "%03ld.%03ld MHz", static_cast<long>(khz / 1000),
           static_cast<long>(khz % 1000));
}

static void drawOverview() {
  char text[32];
  const char *title = pages[page].title;
  if (page == TxPage) {
    header(title, running ? (inFlight ? "TX" : "RUN") : (inFlight ? "STOP / TX" : "STOP"));
    formatMHz(text, sizeof(text), lastKHz);
    oled.setFont(ArialMT_Plain_16);
    oled.drawString((128 - oled.getStringWidth(text, strlen(text))) / 2, 15, text);
    oled.setFont(ArialMT_Plain_10);
    snprintf(text, sizeof(text), "TX #%lu", static_cast<unsigned long>(txCount));
    oled.drawString(2, 35, text);
    rightText(35, inFlight ? "Sending" : txResult);
    snprintf(text, sizeof(text), "Interval %ld ms", static_cast<long>(intervalMs.value));
    oled.drawString(2, 50, text);
  } else if (page == RadioPage) {
    header(title, hopping.value ? "HOP" : "FIXED");
    snprintf(text, sizeof(text), "BW %u kHz", static_cast<unsigned>(kBandwidthKHz[bandwidth.value]));
    oled.drawString(2, 17, text);
    snprintf(text, sizeof(text), "SF %ld", static_cast<long>(spreading.value));
    rightText(17, text);
    snprintf(text, sizeof(text), "CR 4/%ld", static_cast<long>(4 + coding.value));
    oled.drawString(2, 33, text);
    snprintf(text, sizeof(text), "P %ld dBm", static_cast<long>(powerDbm.value));
    rightText(33, text);
    oled.drawString(2, 49, "Fixed freq");
    formatMHz(text, sizeof(text), fixedKHz.value);
    rightText(49, text);
  } else {
    header(title, hopping.value ? "ON" : "OFF");
    oled.drawString(2, 17, "Min");
    formatMHz(text, sizeof(text), hopMinKHz.value);
    rightText(17, text);
    oled.drawString(2, 33, "Max");
    formatMHz(text, sizeof(text), hopMaxKHz.value);
    rightText(33, text);
    oled.drawString(2, 49, "Step");
    rightText(49, "100 kHz");
  }
}

static const char *menuLabel(uint8_t index) {
  if (index == 0) return "Back";
  if (page == TxPage && index == 1) return running ? "Stop TX" : "Start TX";
  return pages[page].fields[index - firstField()]->label;
}

static void choiceLabel(char *text, size_t size, uint8_t index) {
  const int value = editing->minimum + index - 1;
  if (index == 0) {
    snprintf(text, size, "Back");
  } else if (editing == &bandwidth) {
    snprintf(text, size, "%u kHz", static_cast<unsigned>(kBandwidthKHz[value]));
  } else if (editing == &spreading) {
    snprintf(text, size, "SF%d", value);
  } else if (editing == &coding) {
    snprintf(text, size, "4/%d", 4 + value);
  } else if (editing == &powerDbm) {
    snprintf(text, size, "%d dBm", value);
  } else {
    snprintf(text, size, "%s", value ? "ON" : "OFF");
  }
}

static void drawMenu() {
  const bool choices = view == ChoiceList;
  const uint8_t count = choices ? editing->maximum - editing->minimum + 2
                                : firstField() + pages[page].fieldCount;
  const uint8_t cursor = choices ? draft - editing->minimum + 1 : selected;
  char text[20];
  snprintf(text, sizeof(text), "%d/%d", cursor + 1, count);
  const char *title = choices ? editing->label : pages[page].title;
  header(editError ? editError : title, text);

  // Three rows fit below the title. Keep the highlighted row in view.
  const uint8_t top = cursor < 2 ? 0 : (cursor == count - 1 ? cursor - 2 : cursor - 1);
  for (uint8_t i = top; i < count && i < top + 3; ++i) {
    const int y = 16 + (i - top) * 16;
    if (i == cursor) {
      oled.fillRect(0, y, 128, 15);
      oled.setColor(BLACK);
    }
    if (choices) choiceLabel(text, sizeof(text), i);
    oled.drawString(4, y + 1, choices ? text : menuLabel(i));
    oled.setColor(WHITE);
  }
}

static void drawNumber() {
  const bool isTime = editing == &intervalMs;
  header(editError ? editError : editing->label, isTime ? "ms" : "MHz");
  char text[20];
  if (isTime) {
    snprintf(text, sizeof(text), "%07ld ms", static_cast<long>(draft));
  } else {
    formatMHz(text, sizeof(text), draft);
  }
  oled.setFont(ArialMT_Plain_16);
  const int x = (128 - oled.getStringWidth(text, strlen(text))) / 2;
  oled.drawString(x, 17, text);
  if (view == Digits) {
    const int pos = digitIndex + (!isTime && digitIndex >= 3 ? 1 : 0);
    const int left = x + oled.getStringWidth(text, pos);
    oled.fillRect(left, 36, oled.getStringWidth(text + pos, 1), 2);
  }
  oled.setFont(ArialMT_Plain_10);
  if (view == Digits) {
    oled.drawString(2, 48, "Tap +1");
    rightText(48, "Hold next");
  } else {
    oled.drawString(2, 48, chooseBack ? "Apply" : "> Apply <");
    rightText(48, chooseBack ? "> Back <" : "Back");
  }
}

static void drawScreen() {
  oled.clear();
  if (view == Overview) {
    drawOverview();
  } else if (view == PageMenu || view == ChoiceList) {
    drawMenu();
  } else {
    drawNumber();
  }
  oled.display();
  redraw = false;
}

void setup() {
  pinMode(kButtonPin, INPUT_PULLUP);
  pinMode(Vext, OUTPUT);
  digitalWrite(Vext, LOW);
  Serial.begin(15200);
  Mcu.begin(HELTEC_BOARD, SLOW_CLK_TPYE);
  radioEvents.TxDone = onPacketDone;
  radioEvents.TxTimeout = onPacketTimeout;
  Radio.Init(&radioEvents);
  srand1(Radio.Random());
  applyRadioConfig();
  oledReady = oled.init();
}

void loop() {
  Radio.IrqProcess();
  Mcu.timerhandler();
  const uint32_t now = millis();
  pollButton(now);
  serviceTx(now);
  if (oledReady && redraw) drawScreen();
}
