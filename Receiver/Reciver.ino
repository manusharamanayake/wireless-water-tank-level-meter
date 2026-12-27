//  Water Level Meter - Receiver Unit
//  Created and Designed by Manusha Ramanayake
//  Email   : ramanayakemanusha@gmail.com
//
//  The transmitter (ultrasonic sensor under the tank lid) sends the water
//  level as ONE BYTE over an HC-12 radio link:
//      0 - 100   = water level in percent
//      101 - 109 = overflowing
//      >= 201    = reading below the sensor range (treated as empty)
//
//  Receiver features
//    - 16x2 LCD: bar graph (row 0), message + percentage (row 1)
//    - Green / Yellow / Red LEDs for the level
//    - Buzzer: low-level alarm and "tank full while refilling" alarm
//    - Button 1: turns the LCD backlight on for 30 s
//    - Button 2: mutes the buzzer
//
//  Wiring
//    LCD   : RS=D12  E=D11  D4=D2  D5=D3  D6=D4  D7=D5
//            Vo=A4 (held LOW = max contrast)   Backlight=A5   D13 = GND
//    HC-12 : TX -> D7 (Arduino RX)    RX -> D8 (Arduino TX)
//    Buttons : B1=D9 (backlight)   B2=D10 (mute)   (active HIGH, external pull-down)
//    LEDs    : Green=A1   Yellow=A2   Red=A0
//    Buzzer  : A3

#include <LiquidCrystal.h>    // LCD
#include <SoftwareSerial.h>   // HC-12 wireless module

// ============================================================
//  PINS
// ============================================================
const uint8_t HC12_RX_PIN       = 7;    // Arduino RX  <- HC-12 TX
const uint8_t HC12_TX_PIN       = 8;    // Arduino TX  -> HC-12 RX
const uint8_t BTN_BACKLIGHT_PIN = 9;
const uint8_t BTN_MUTE_PIN      = 10;
const uint8_t LED_RED_PIN       = A0;
const uint8_t LED_GREEN_PIN     = A1;
const uint8_t LED_YELLOW_PIN    = A2;
const uint8_t BUZZER_PIN        = A3;
const uint8_t CONTRAST_PIN      = A4;   // NOTE: A4 has no PWM, so it is just held LOW
const uint8_t BACKLIGHT_PIN     = A5;
const uint8_t GND_PIN           = 13;   // used as a ground pin for the LCD

SoftwareSerial HC12(HC12_RX_PIN, HC12_TX_PIN);
LiquidCrystal  lcd(12, 11, 2, 3, 4, 5);

// ============================================================
//  SETTINGS (change these to tune the behaviour)
// ============================================================

// --- Incoming data ---
const int LEVEL_MAX_VALID = 109;   // 0..109 are accepted as real levels
const int LEVEL_WRAP_MIN  = 201;   // >=201 means "below sensor range" -> empty
                                   // (110..200 is treated as noise and ignored)

// --- Level thresholds (percent) ---
const int LOW_LEVEL_1 = 15;        // red LED + 1st alarm below this
const int LOW_LEVEL_2 = 10;        // 2nd alarm (re-arms a muted buzzer)
const int LOW_LEVEL_3 = 5;         // 3rd alarm (re-arms a muted buzzer)
const int YELLOW_MAX  = 30;        // yellow LED from LOW_LEVEL_1 up to this
const int MSG_EMPTY_BELOW   = 8;   // below this: "Almost Empty", else "Refill"
const int MSG_FULL_FROM     = 95;  // from this: "Tank Full"
const int LEVEL_FULL        = 100; // above this: "Overflowing"
const int REFILL_BEEP_ABOVE = 90;  // refill beeps for levels 91..99
const int MUTE_LATCH_BELOW  = 110; // mute press is remembered for 91..109

// --- Timing (milliseconds) ---
const unsigned long BACKLIGHT_MS      = 30000UL;  // backlight stays on this long
const unsigned long REFILL_CONFIRM_MS = 17000UL;  // wait this long to confirm the level is still rising
const unsigned long REFILL_SHOW_MS    = 35000UL;  // how long "Refilling..." is shown
const unsigned long BEEP_ON_MS        = 300UL;    // length of each beep
const unsigned long LOW_BEEP_PERIOD   = 600UL;    // low-level alarm: 300 ms on, 300 ms off

const unsigned int BEEP_FREQ_HZ = 1000;           // buzzer tone frequency

// Button reads HIGH when pressed (external pull-down resistors).
// If you wire the buttons to GND with INPUT_PULLUP instead, change this to LOW
// and use INPUT_PULLUP in setup().
const uint8_t BUTTON_PRESSED = HIGH;

// ============================================================
//  STATE
// ============================================================
int  level   = 0;            // latest water level (percent)
bool hasData = false;        // becomes true when the first valid byte arrives
bool screenDirty = false;    // true when the LCD needs to be redrawn

// Backlight
unsigned long backlightStart = 0;

// Low-level alarm
int  lastLowStage = 0;       // deepest alarm stage reached (0 = none, 1..3)
bool lowMuted     = false;   // buzzer muted for the current alarm stage

// Refill detection
bool          refillTracking   = false;  // watching to see if the level keeps rising
unsigned long refillTrackStart = 0;
int           refillBaseLevel  = 0;      // level when the rise was first seen
bool          refillShowing    = false;  // "Refilling..." message is active
unsigned long refillShowStart  = 0;
bool          refillMuted      = false;  // refill beep muted

// Buzzer
unsigned long beepCycleStart = 0;        // start of the current beep cycle
bool          toneOn         = false;    // is the buzzer currently sounding?

// ============================================================
//  SETUP
// ============================================================
void setup() {
  pinMode(BTN_BACKLIGHT_PIN, INPUT);
  pinMode(BTN_MUTE_PIN, INPUT);
  pinMode(LED_RED_PIN, OUTPUT);
  pinMode(LED_YELLOW_PIN, OUTPUT);
  pinMode(LED_GREEN_PIN, OUTPUT);
  pinMode(BUZZER_PIN, OUTPUT);
  pinMode(CONTRAST_PIN, OUTPUT);
  pinMode(GND_PIN, OUTPUT);
  pinMode(BACKLIGHT_PIN, OUTPUT);

  digitalWrite(GND_PIN, LOW);        // ground for the LCD
  digitalWrite(CONTRAST_PIN, LOW);   // Vo to ground = maximum contrast

  lcd.begin(16, 2);
  HC12.begin(9600);
  createBarCharacters();

  // Boot-up message (stays until the first level arrives)
  lcd.setCursor(0, 0);
  lcd.print("    WELCOME     ");
  lcd.setCursor(0, 1);
  lcd.print("       -Manusha-");

  wakeBacklight(millis());
}

// ============================================================
//  MAIN LOOP  (no delay() anywhere, so everything runs "at once")
// ============================================================
void loop() {
  unsigned long now = millis();

  readRadio(now);          // receive new level bytes
  handleButtons(now);      // backlight button + mute button
  updateRefill(now);       // detect and time the "Refilling..." state
  updateLeds();            // green / yellow / red
  updateBuzzer(now);       // the ONLY place that touches the buzzer
  updateBacklight(now);    // switch the backlight off after the timeout

  if (screenDirty) drawScreen();   // redraw only when something changed
}

// ============================================================
//  RADIO
// ============================================================

// Reads every waiting byte and passes valid levels on.
void readRadio(unsigned long now) {
  while (HC12.available()) {
    int raw = HC12.read();
    if (raw < 0) break;

    int newLevel;
    if (raw <= LEVEL_MAX_VALID)  newLevel = raw;   // normal level
    else if (raw >= LEVEL_WRAP_MIN) newLevel = 0;  // below sensor range = empty
    else continue;                                 // 110..200: noise, ignore

    onNewLevel(newLevel, now);
  }
}

// Stores a new level and starts refill tracking if the level has risen.
void onNewLevel(int newLevel, unsigned long now) {
  // Level went up and we are not already watching -> start watching
  if (hasData && newLevel > level && !refillTracking) {
    refillTracking   = true;
    refillTrackStart = now;
    refillBaseLevel  = newLevel;
  }

  if (!hasData || newLevel != level) screenDirty = true;
  level   = newLevel;
  hasData = true;
}

// ============================================================
//  BUTTONS
// ============================================================
bool isPressed(uint8_t pin) {
  return digitalRead(pin) == BUTTON_PRESSED;
}

void handleButtons(unsigned long now) {
  // Button 1: turn the backlight on (restarts the 30 s timer)
  if (isPressed(BTN_BACKLIGHT_PIN)) wakeBacklight(now);

  if (!hasData) return;

  // ---- Button 2 for the LOW-LEVEL alarm ----
  // The alarm has 3 stages (below 15%, 10%, 5%). A muted buzzer is
  // switched back on every time the level drops into a deeper stage.
  int stage = lowStage();
  if (stage == 0) {
    lastLowStage = 0;          // level is OK again -> reset everything
    lowMuted     = false;
  } else {
    if (stage > lastLowStage) {   // entered a new, deeper stage
      lastLowStage = stage;
      lowMuted     = false;       // un-mute
      wakeBacklight(now);         // light the display to get attention
    }
    if (isPressed(BTN_MUTE_PIN)) lowMuted = true;
  }

  // ---- Button 2 for the REFILL (tank nearly full) alarm ----
  // A press is remembered while the level is 91..109 and forgotten after.
  if (level > REFILL_BEEP_ABOVE && level < MUTE_LATCH_BELOW) {
    if (isPressed(BTN_MUTE_PIN)) refillMuted = true;
  } else {
    refillMuted = false;
  }
}

// Returns 0 (no alarm), 1 (<15%), 2 (<10%) or 3 (<5%).
int lowStage() {
  if (level < LOW_LEVEL_3) return 3;
  if (level < LOW_LEVEL_2) return 2;
  if (level < LOW_LEVEL_1) return 1;
  return 0;
}

// ============================================================
//  REFILL DETECTION
// ============================================================
// When the level rises, wait REFILL_CONFIRM_MS. If it is still higher than
// when the rise was first seen, the tank is really being filled (this
// ignores small sensor ripples) and "Refilling..." is shown.
void updateRefill(unsigned long now) {
  if (!hasData) return;

  if (refillTracking && (now - refillTrackStart >= REFILL_CONFIRM_MS)) {
    refillTracking = false;
    if (level > refillBaseLevel) {
      refillShowStart = now;        // (re)start the display timer
      setRefillShowing(true);
    }
  }

  if (refillShowing) {
    wakeBacklight(now);             // keep the display lit while refilling
    if (level >= LEVEL_FULL || (now - refillShowStart >= REFILL_SHOW_MS)) {
      setRefillShowing(false);
    }
  }
}

void setRefillShowing(bool state) {
  if (refillShowing != state) {
    refillShowing = state;
    screenDirty   = true;           // the message on row 1 must change
  }
}

// ============================================================
//  LEDs
// ============================================================
void updateLeds() {
  bool red = false, yellow = false, green = false;

  if (hasData) {                       // all LEDs stay off until data arrives
    if (level < LOW_LEVEL_1)        red    = true;   // low
    else if (level <= YELLOW_MAX)   yellow = true;   // getting low
    else                            green  = true;   // OK
  }

  digitalWrite(LED_RED_PIN,    red);
  digitalWrite(LED_YELLOW_PIN, yellow);
  digitalWrite(LED_GREEN_PIN,  green);
}

// ============================================================
//  BUZZER
// ============================================================
// All buzzer decisions are made here, in one place. (Calling tone()/noTone()
// from several functions makes them cancel each other.)
//   Low-level alarm : 300 ms on / 300 ms off
//   Refill alarm    : beeps get faster as the level goes from 90% to 100%
void updateBuzzer(unsigned long now) {
  bool lowAlarm  = hasData && (lowStage() > 0) && !lowMuted;
  bool fillAlarm = hasData && refillShowing &&
                   (level > REFILL_BEEP_ABOVE) && (level < LEVEL_FULL) &&
                   !refillMuted;
  // To keep beeping at exactly 100% too, change "level < LEVEL_FULL" to "<=".

  bool wantTone = false;

  if (lowAlarm || fillAlarm) {
    unsigned long period = lowAlarm
        ? LOW_BEEP_PERIOD
        : (unsigned long)map(level, REFILL_BEEP_ABOVE, LEVEL_FULL, 700, 300);

    if (now - beepCycleStart >= period) beepCycleStart = now;   // new cycle
    wantTone = (now - beepCycleStart) < BEEP_ON_MS;             // beep at cycle start
  }

  // Only call tone()/noTone() when the state actually changes
  if (wantTone && !toneOn)  { tone(BUZZER_PIN, BEEP_FREQ_HZ); toneOn = true;  }
  if (!wantTone && toneOn)  { noTone(BUZZER_PIN);             toneOn = false; }
}

// ============================================================
//  BACKLIGHT
// ============================================================
void wakeBacklight(unsigned long now) {
  backlightStart = now;
}

void updateBacklight(unsigned long now) {
  digitalWrite(BACKLIGHT_PIN, (now - backlightStart) < BACKLIGHT_MS);
}

// ============================================================
//  LCD
// ============================================================

// Custom characters 0..4 = bar cells filled with 1..5 pixel columns
// (character 4 is a completely filled cell).
void createBarCharacters() {
  for (uint8_t cols = 1; cols <= 5; cols++) {
    byte pattern = (0x1F << (5 - cols)) & 0x1F;   // e.g. cols=2 -> B11000
    byte glyph[8];
    for (uint8_t row = 0; row < 8; row++) glyph[row] = pattern;
    lcd.createChar(cols - 1, glyph);
  }
}

void drawScreen() {
  screenDirty = false;
  drawBar();
  drawStatusRow();
}

// Row 0: bar graph. 16 cells x 5 pixel columns = 80 steps for 0..100%.
void drawBar() {
  int percent = constrain(level, 0, 100);
  int steps   = (percent * 16 * 5) / 100;   // 0..80
  int fullCells = steps / 5;                // completely filled cells
  int partial   = steps % 5;                // pixel columns in the last cell

  lcd.setCursor(0, 0);
  for (int cell = 0; cell < 16; cell++) {
    if (cell < fullCells)                    lcd.write((uint8_t)4);             // full cell
    else if (cell == fullCells && partial)   lcd.write((uint8_t)(partial - 1)); // partial cell
    else                                     lcd.print(' ');                    // empty cell
  }
}

// Row 1: message on the left (12 chars), percentage on the right (4 chars).
// Writing all 16 characters every time means no lcd.clear() is needed,
// so the display does not flicker.
void drawStatusRow() {
  char row[17];
  snprintf(row, sizeof(row), "%-12s%3d%%", statusMessage(), level);
  lcd.setCursor(0, 1);
  lcd.print(row);
}

// Short message for row 1.
const char* statusMessage() {
  if (refillShowing)              return "Refilling...";
  if (level < MSG_EMPTY_BELOW)    return "Almost Empty";
  if (level < LOW_LEVEL_1)        return "Refill";
  if (level < MSG_FULL_FROM)      return "Normal";
  if (level <= LEVEL_FULL)        return "Tank Full";
  return "Overflowing";
}
