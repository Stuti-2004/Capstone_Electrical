/*
  RTC_OLED_Test.ino
  ESP32 + DS1307 RTC + 128x64 I2C OLED (shared I2C bus)

  Wiring
    OLED  VDD -> 3.3V   GND -> GND   SCK(SCL) -> GPIO22   SDA -> GPIO21
    RTC   VCC -> 5V     GND -> GND   SCL      -> GPIO22   SDA -> GPIO21
    (SQW on the RTC is not used)

  Libraries (Arduino IDE > Library Manager)
    - "RTClib" by Adafruit
    - "U8g2"   by olikraus
    (Wire and Preferences come with the ESP32 board package)

  How the time gets set
    - The FIRST boot after a new upload sets the RTC to the time this sketch
      was compiled, and remembers that it did so (in ESP32 flash).
    - Every boot after that (e.g. after you unplug and replug) does NOT touch
      the RTC, it just reads it. So if the clock is still correct after a
      power-off, the RTC + coin cell kept time on their own.

  Bottom line of the screen tells you what happened at boot:
    "Set from upload"  -> fresh upload, RTC was just set
    "Kept by RTC"      -> power-cycle test passed this step: RTC kept running
    "RTC was stopped!" -> RTC lost time while unpowered (check coin cell)
    "RTC not found"    -> no answer on I2C (check wiring / 5V on RTC VCC)
    "Bad RTC data"     -> RTC answers with garbage (bus speed, GND, coin cell)
*/

#include <Wire.h>
#include <RTClib.h>
#include <U8g2lib.h>
#include <Preferences.h>

#define SDA_PIN 21
#define SCL_PIN 22

// ---- OLED driver: keep ONE of these lines uncommented ----
// Most 0.96" 4-pin modules are SSD1306. If the screen shows noise or a
// shifted image, comment the SSD1306 line and use the SH1106 line instead.
U8G2_SSD1306_128X64_NONAME_F_HW_I2C display(U8G2_R0, U8X8_PIN_NONE);
// U8G2_SH1106_128X64_NONAME_F_HW_I2C display(U8G2_R0, U8X8_PIN_NONE);

RTC_DS1307 rtc;
Preferences prefs;

// Unique per compile, used to detect "first boot after an upload"
const char BUILD_ID[] = __DATE__ " " __TIME__;
const char *DAYS[] = {"Sun", "Mon", "Tue", "Wed", "Thu", "Fri", "Sat"};

bool rtcFound = false;
const char *bootStatus = "";
unsigned long lastDraw = 0;

// ---------------------------------------------------------------------------

void showMessage(const char *line1, const char *line2) {
  display.clearBuffer();
  display.setFont(u8g2_font_7x14B_tf);
  display.drawStr(0, 24, line1);
  display.setFont(u8g2_font_6x10_tf);
  display.drawStr(0, 44, line2);
  display.sendBuffer();
}

bool timeLooksValid(const DateTime &t) {
  return t.year() >= 2000 && t.year() <= 2099 &&
         t.month() >= 1 && t.month() <= 12 &&
         t.day() >= 1 && t.day() <= 31 &&
         t.hour() <= 23 && t.minute() <= 59 && t.second() <= 59;
}

void setRtcToCompileTime() {
  rtc.adjust(DateTime(F(__DATE__), F(__TIME__)));
}

// ---------------------------------------------------------------------------

void setup() {
  Serial.begin(115200);
  delay(300);
  Serial.println();
  Serial.println("=== RTC + OLED test ===");

  Wire.begin(SDA_PIN, SCL_PIN);
  Wire.setClock(100000);

  // IMPORTANT: the DS1307 only supports 100 kHz I2C. U8g2 defaults to
  // 400 kHz for this screen and would speed up the shared bus, which makes
  // the RTC return garbage. Force the screen to 100 kHz too.
  display.setBusClock(100000);
  display.begin();
  showMessage("Starting...", "");

  // I2C scan, so the Serial Monitor shows what is on the bus
  // (expect 0x3C or 0x3D = screen, 0x68 = DS1307)
  Serial.print("I2C devices found:");
  int found = 0;
  for (uint8_t addr = 1; addr < 127; addr++) {
    Wire.beginTransmission(addr);
    if (Wire.endTransmission() == 0) {
      Serial.printf(" 0x%02X", addr);
      found++;
    }
  }
  Serial.println(found ? "" : " none");

  if (!rtc.begin()) {
    rtcFound = false;
    bootStatus = "RTC not found";
    Serial.println("ERROR: RTC not found on I2C. Check SDA/SCL wiring and 5V on RTC VCC.");
    showMessage("RTC not found", "Check wiring / 5V");
    return;
  }
  rtcFound = true;

  prefs.begin("rtctest", false);
  String lastBuild = prefs.getString("build", "");

  if (lastBuild != BUILD_ID) {
    // First boot after a new upload: set the clock once
    setRtcToCompileTime();
    prefs.putString("build", BUILD_ID);
    bootStatus = "Set from upload";
    Serial.println("New upload detected -> RTC set to compile time.");
  } else if (!rtc.isrunning()) {
    // Same sketch, but the RTC oscillator stopped (lost time while unpowered)
    setRtcToCompileTime();
    bootStatus = "RTC was stopped!";
    Serial.println("WARNING: RTC was not running -> time was lost. Check the coin cell.");
    Serial.println("         Clock restarted from the old compile time (it will be wrong).");
  } else {
    // Normal power-cycle: leave the RTC alone and just read it
    bootStatus = "Kept by RTC";
    Serial.println("RTC kept running while unpowered. Time NOT changed.");
  }
  prefs.end();

  Serial.print("Boot status: ");
  Serial.println(bootStatus);
}

// ---------------------------------------------------------------------------

void loop() {
  if (!rtcFound) {
    delay(1000);
    return;
  }

  if (millis() - lastDraw < 1000) return;
  lastDraw = millis();

  DateTime now = rtc.now();

  if (!timeLooksValid(now)) {
    Serial.printf("Bad RTC data: %d-%d-%d %d:%d:%d (check wiring, GND, coin cell)\n",
                  now.year(), now.month(), now.day(),
                  now.hour(), now.minute(), now.second());
    showMessage("Bad RTC data", "See Serial Monitor");
    return;
  }

  char timeStr[12];
  char dateStr[20];
  char upStr[20];
  snprintf(timeStr, sizeof(timeStr), "%02d:%02d:%02d",
           now.hour(), now.minute(), now.second());
  snprintf(dateStr, sizeof(dateStr), "%s %04d-%02d-%02d",
           DAYS[now.dayOfTheWeek()], now.year(), now.month(), now.day());
  snprintf(upStr, sizeof(upStr), "Up %lus", millis() / 1000);

  // Screen
  display.clearBuffer();
  display.setFont(u8g2_font_6x10_tf);
  display.drawStr(0, 10, dateStr);

  display.setFont(u8g2_font_logisoso20_tn);
  int w = display.getStrWidth(timeStr);
  display.drawStr((128 - w) / 2, 40, timeStr);

  display.setFont(u8g2_font_6x10_tf);
  display.drawStr(0, 63, bootStatus);
  w = display.getStrWidth(upStr);
  if (display.getStrWidth(bootStatus) + w + 4 <= 128) {
    display.drawStr(128 - w, 52, upStr);
  }
  display.sendBuffer();

  // Serial
  Serial.print(dateStr);
  Serial.print("  ");
  Serial.print(timeStr);
  Serial.print("  [");
  Serial.print(bootStatus);
  Serial.println("]");
}
