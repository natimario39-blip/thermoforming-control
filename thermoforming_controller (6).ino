// THERMOFORMING MACHINE CONTROLLER - Arduino Mega 2560   (v17, pairs with HMI v16)
//
// v17: at start-up the controller reports its version (E,VER,17) and why it
//      restarted (E,RESET,POWER / USB-OR-BUTTON / BROWNOUT / WATCHDOG).
//      A BROWNOUT or repeated restarts mean the 5 V supply is dropping.
//
// v16: E-STOP input moved to pin 21 (pin 24 not used). After a fault or a
//      power loss, START forgets the old cycle, homes and starts from zero.
//      A space or ';' also separates commands ("MODE,DRYRUN STOP").
// v14: machine START button (pin 22):
//        short press         -> PRODUCTION, cycles repeat until STOP
//        hold 10 s, release  -> DRY RUN,    cycles repeat until STOP
//      DRY RUN lamp on pin 49 (ON while DRY RUN mode is selected).
//      HMI command RUN,<n>: the controller itself runs n cycles (0 = until STOP)
//      and finishes them even if the tablet is unplugged.
//      S status line has 4 extra fields: mode, autoRun, cycles done, cycles asked.
// v13: plug assist removed completely (pins 35, 36 and 49 are now free).
//      New cycle order:
//        1 FEED (roller, ends on roller limit pin 34, fault after 15 s)
//        2 CLAMP CLOSE      3 HEATER IN       4 HEATING (temp ready + soak)
//        5 HEATER OUT       6 MOLD UP         7 VACUUM FORMING
//        8 COOLING          9 MOLD DOWN      10 RELEASE PART
//       11 CLAMP OPEN (ends on clamp-open limit pin 27)   12 CYCLE DONE
//      Ready / home position: heater OUT, mold DOWN, clamp OPEN.
//      Production: clamp, heater and mold moves fault after 30 s without
//      their limit switch. DRY RUN: every travel/heating step lasts 30 s.
// v12: clamp is a 5/2 double-solenoid valve: CLAMP_SOL (pin 40) closes,
//      CLAMP_OPEN_SOL (pin 51) opens.
// v11: DRY RUN does not count production.
//
// Serial HMI protocol (9600 baud):
//   HMI -> Mega: MODE,DRYRUN | MODE,PRODUCTION | RUN,<n> | START | STOP | ESTOP | STATUS
//                CFG,<forming s>,<cooling s>,<target pieces>,<pieces/cycle>
//                COUNTRESET | POTMODE | HMIMODE | TEMP,<C> | SHUTDOWN_CONFIRM
//   Mega -> HMI: S,<state>,<outputMask>,<tempReady>,<faultCode>,<mode>,<autoRun>,<runDone>,<runAsked>
//                (every 200 ms; mode 0 = not chosen, 1 = production, 2 = dry run;
//                 runAsked 0 = repeat until STOP)
//                P,<cycles>,<target>,<pieces/cycle>,<total>,<forming s>,<cooling s>
//                E,BOOT | E,CYCLE | E,TARGET | E,RUNDONE | E,FAULT,<code> | E,...
//
// IMPORTANT:
// Test first with actuator, heater and motor power disconnected.
// Hardware E-STOP must independently remove hazardous power.
// USE_ESTOP_MONITOR = false: the E-STOP input (pin 21) is not used. The hardware E-STOP cuts the
// power, and after it START forgets the old cycle, homes and starts from zero.
// USE_ESTOP_MONITOR = true: pin 21 must be grounded through the E-STOP NC contact.

#include <EEPROM.h>

// ---------------- Pins ----------------
const byte START_BTN = 22;
const byte STOP_BTN = 23;
const byte ESTOP_MONITOR = 21;   // E-STOP NC contact to GND (pin 24 no longer used)

const byte CLAMP_CLOSED_LIMIT = 26;
const byte CLAMP_OPEN_LIMIT = 27;
const byte HEATER_IN_LIMIT = 28;
const byte HEATER_OUT_LIMIT = 29;
const byte MOLD_DOWN_LIMIT = 30;
const byte MOLD_UP_LIMIT = 31;
const byte TEMP_READY_SIGNAL = 32;
const byte RELEASE_LIMIT = 33;      // not used by the sequence
const byte ROLLER_LIMIT = 34;       // material fed
const byte TIME_POT = A1;

const byte CLAMP_SOL = 40;          // clamp valve, CLOSE coil
const byte HEATER_MOVE_IN = 41;
const byte HEATER_MOVE_OUT = 42;
const byte MOLD_DOWN_SOL = 43;
const byte MOLD_UP_SOL = 44;
const byte VACUUM_PUMP = 45;
const byte VACUUM_SOL = 46;
const byte RELEASE_SOL = 47;
const byte ALARM_BUZZER = 48;
const byte DRYRUN_LAMP = 49;        // indicator lamp: DRY RUN mode selected
const byte ROLLER_MOTOR = 50;
const byte CLAMP_OPEN_SOL = 51;     // clamp valve, OPEN coil

// Relay board type: false = relay ON when the pin is LOW (active-LOW board).
const bool RELAY_ACTIVE_HIGH = false;   // your relay board turns ON when the pin is LOW

const byte ESTOP_TRIPPED_LEVEL = HIGH;
const bool USE_ESTOP_MONITOR = false;   // false = E-STOP input is ignored
const bool TEMP_READY_ACTIVE_HIGH = true;

const byte RELAY_ON = RELAY_ACTIVE_HIGH ? HIGH : LOW;
const byte RELAY_OFF = RELAY_ACTIVE_HIGH ? LOW : HIGH;

// ---------------- Timing ----------------
const unsigned long DRY_STEP_MS = 30000;     // DRY RUN: each travel/heating step
const unsigned long DRY_HOME_MS = 2000;      // DRY RUN: each homing move
const unsigned long DRYRUN_HOLD_MS = 10000;  // hold START this long to choose DRY RUN

const unsigned long MOVE_TIMEOUT = 30000;    // production: clamp, heater, mold
const unsigned long ROLLER_TIMEOUT = 15000;  // production: roller feed (normally ~10 s)

const unsigned long SOAK_TIME = 5000;
const unsigned long HEAT_TIMEOUT = 300000;
const unsigned long RELEASE_TIME = 1000;
const unsigned long HEATER_SETTLE = 1000;
const unsigned long DEFAULT_COOL = 5000;
const unsigned long DONE_DWELL = 300;
const unsigned long DEBOUNCE_MS = 20;
const unsigned long STATUS_PERIOD = 200;

// ---------------- Production data ----------------
unsigned long formingTime = 10000;
unsigned long coolingTime = DEFAULT_COOL;

bool hmiTimes = true;
bool potMode = false;

uint16_t targetPieces = 0;
uint16_t piecesPerCycle = 6;

uint32_t completedCycles = 0;
uint32_t completedPieces = 0;

// ---------------- States ----------------
const byte ST_HOME = 0;
const byte ST_FEED = 1;
const byte ST_CLAMP_CLOSE = 2;
const byte ST_HEATER_IN = 3;
const byte ST_HEATING = 4;
const byte ST_HEATER_OUT = 5;
const byte ST_MOLD_UP = 6;
const byte ST_VACUUM = 7;
const byte ST_COOLING = 8;
const byte ST_MOLD_DOWN = 9;
const byte ST_RELEASE = 10;
const byte ST_CLAMP_OPEN = 11;
const byte ST_CYCLE_DONE = 12;
const byte ST_READY = 15;
const byte ST_FAULT = 16;
const byte ST_POWER_RECOVERY = 17;

// ---------------- Fault codes ----------------
const byte F_NONE = 0;
const byte F_ESTOP = 1;
const byte F_CLAMP = 2;          // clamp did not close
const byte F_HEATER_IN = 3;
const byte F_HEAT_TIMEOUT = 4;
const byte F_HEATER_OUT = 5;
const byte F_MOLD_UP = 6;
const byte F_MOLD_UP_LOST = 7;
const byte F_MOLD_DOWN = 8;
const byte F_ROLLER = 9;         // material feed did not reach its limit
const byte F_POWER = 10;
const byte F_HMI_ESTOP = 11;
const byte F_CLAMP_OPEN = 15;    // clamp did not open

// ---------------- Machine mode ----------------
enum Mode {
  MODE_PRODUCTION = 0,
  MODE_DRYRUN = 1
};

Mode machineMode = MODE_PRODUCTION;

byte state = ST_HOME;
byte faultCode = F_NONE;

unsigned long stateStart = 0;
unsigned long soakStart = 0;
unsigned long settleStart = 0;
unsigned long homeStepStart = 0;

bool soaking = false;
bool settling = false;
bool rollerSeenOff = false;
byte homeStep = 0;

// ---------------- Inputs ----------------
#define N_IN 12

enum {
  IN_START,
  IN_STOP,
  IN_ESTOP,
  IN_CLAMP_CLOSED,
  IN_CLAMP_OPEN,
  IN_HEATER_IN,
  IN_HEATER_OUT,
  IN_MOLD_DOWN,
  IN_MOLD_UP,
  IN_TEMP_READY,
  IN_RELEASE,
  IN_ROLLER
};

const byte IN_PIN[N_IN] = {
  START_BTN,
  STOP_BTN,
  ESTOP_MONITOR,
  CLAMP_CLOSED_LIMIT,
  CLAMP_OPEN_LIMIT,
  HEATER_IN_LIMIT,
  HEATER_OUT_LIMIT,
  MOLD_DOWN_LIMIT,
  MOLD_UP_LIMIT,
  TEMP_READY_SIGNAL,
  RELEASE_LIMIT,
  ROLLER_LIMIT
};

const byte IN_ACTIVE[N_IN] = {
  LOW,
  LOW,
  ESTOP_TRIPPED_LEVEL,
  LOW,
  LOW,
  LOW,
  LOW,
  LOW,
  LOW,
  (TEMP_READY_ACTIVE_HIGH ? HIGH : LOW),
  LOW,
  LOW
};

bool inRaw[N_IN];
bool inAct[N_IN];
unsigned long inTime[N_IN];

bool active(byte i) {
  return inAct[i];
}

void updateInputs(unsigned long now) {
  for (byte i = 0; i < N_IN; i++) {
    bool raw = digitalRead(IN_PIN[i]) == IN_ACTIVE[i];

    if (raw != inRaw[i]) {
      inRaw[i] = raw;
      inTime[i] = now;
    } else if (raw != inAct[i] &&
               now - inTime[i] >= DEBOUNCE_MS) {
      inAct[i] = raw;
    }
  }
}

// ---------------- Outputs ----------------
// Order = bit order of <outputMask> in the S status line (HMI depends on it).
#define N_OUT 12
#define BUZZER_INDEX 8
#define LAMP_INDEX 11

const byte OUT_PIN[N_OUT] = {
  CLAMP_SOL,        // bit 0
  HEATER_MOVE_IN,   // bit 1
  HEATER_MOVE_OUT,  // bit 2
  MOLD_DOWN_SOL,    // bit 3
  MOLD_UP_SOL,      // bit 4
  VACUUM_PUMP,      // bit 5
  VACUUM_SOL,       // bit 6
  RELEASE_SOL,      // bit 7
  ALARM_BUZZER,     // bit 8
  ROLLER_MOTOR,     // bit 9
  CLAMP_OPEN_SOL,   // bit 10
  DRYRUN_LAMP       // bit 11
};

void relay(byte pin, bool on) {
  digitalWrite(pin, on ? RELAY_ON : RELAY_OFF);
}

// 5/2 double-solenoid clamp valve. The valve holds its position with
// both coils off. Never energize both coils at the same time.
void clampCloseCoil(bool on) {
  if (on) relay(CLAMP_OPEN_SOL, false);
  relay(CLAMP_SOL, on);
}

void clampOpenCoil(bool on) {
  if (on) relay(CLAMP_SOL, false);
  relay(CLAMP_OPEN_SOL, on);
}

// Same rule for the heater and mold coil pairs.
void heaterInCoil(bool on) {
  if (on) relay(HEATER_MOVE_OUT, false);
  relay(HEATER_MOVE_IN, on);
}

void heaterOutCoil(bool on) {
  if (on) relay(HEATER_MOVE_IN, false);
  relay(HEATER_MOVE_OUT, on);
}

void moldUpCoil(bool on) {
  if (on) relay(MOLD_DOWN_SOL, false);
  relay(MOLD_UP_SOL, on);
}

void moldDownCoil(bool on) {
  if (on) relay(MOLD_UP_SOL, false);
  relay(MOLD_DOWN_SOL, on);
}

void allOutputsOff() {
  for (byte i = 0; i < N_OUT; i++) {
    if (i != BUZZER_INDEX && i != LAMP_INDEX) {
      relay(OUT_PIN[i], false);
    }
  }
}

// ---------------- EEPROM power journal ----------------
const int J_BASE = 16;
const int J_SLOTS = 256;

const byte J_IDLE = 0x00;
const byte J_RUN = 0x01;
const byte J_NONE = 0xFF;

int jHead = 0;
bool jRun = false;

byte journalLoad() {
  for (int i = 0; i < J_SLOTS; i++) {
    byte cur = EEPROM.read(J_BASE + i);
    byte nxt = EEPROM.read(J_BASE + ((i + 1) % J_SLOTS));

    if (cur != J_NONE && nxt == J_NONE) {
      jHead = (i + 1) % J_SLOTS;
      return cur;
    }
  }

  jHead = 0;
  return J_NONE;
}

void runFlag(bool r) {
  if (r == jRun) return;

  jRun = r;

  EEPROM.update(J_BASE + jHead, r ? J_RUN : J_IDLE);

  int nx = (jHead + 1) % J_SLOTS;
  EEPROM.update(J_BASE + nx, J_NONE);

  jHead = nx;
}

// ---------------- EEPROM production record ----------------
struct __attribute__((packed)) PersistRecord {
  uint16_t magic;
  uint32_t sequence;
  uint16_t formingSec;
  uint16_t coolingSec;
  uint16_t target;
  uint16_t pcs;
  uint32_t cycles;
  uint32_t totalPieces;
  uint8_t crc;
};

const uint16_t P_MAGIC = 0x5448;
const int P_BASE = 300;

uint32_t pSequence = 0;

int pSlots() {
  return (EEPROM.length() - P_BASE) / sizeof(PersistRecord);
}

// IMPORTANT:
// Byte-pointer arguments prevent Arduino auto-generated prototypes
// from referring to PersistRecord before its declaration.

uint8_t recordCrcBytes(const uint8_t *b) {
  uint8_t c = 0xA7;

  for (size_t i = 0; i < sizeof(PersistRecord) - 1; i++) {
    c ^= b[i];

    for (byte k = 0; k < 8; k++) {
      c = (c & 0x80) ? (c << 1) ^ 0x1D : c << 1;
    }
  }

  return c;
}

bool recordValidBytes(const uint8_t *data) {
  const PersistRecord &r = *(const PersistRecord *)data;

  return r.magic == P_MAGIC &&
         r.crc == recordCrcBytes(data) &&
         r.formingSec >= 1 &&
         r.formingSec <= 999 &&
         r.coolingSec >= 1 &&
         r.coolingSec <= 999 &&
         r.pcs >= 1 &&
         r.pcs <= 999;
}

void persistData() {
  PersistRecord r;

  r.magic = P_MAGIC;
  r.sequence = ++pSequence;
  r.formingSec = formingTime / 1000UL;
  r.coolingSec = coolingTime / 1000UL;
  r.target = targetPieces;
  r.pcs = piecesPerCycle;
  r.cycles = completedCycles;
  r.totalPieces = completedPieces;

  r.crc = recordCrcBytes((const uint8_t *)&r);

  int slots = pSlots();
  if (slots <= 0) return;

  int address =
    P_BASE + (pSequence % (uint32_t)slots) * sizeof(PersistRecord);

  EEPROM.put(address, r);
}

void loadData() {
  bool found = false;
  PersistRecord best;

  int slots = pSlots();

  for (int i = 0; i < slots; i++) {
    PersistRecord r;

    EEPROM.get(P_BASE + i * sizeof(PersistRecord), r);

    if (recordValidBytes((const uint8_t *)&r) &&
        (!found || (int32_t)(r.sequence - best.sequence) > 0)) {
      best = r;
      found = true;
    }
  }

  if (found) {
    pSequence = best.sequence;

    formingTime = (unsigned long)best.formingSec * 1000UL;
    coolingTime = (unsigned long)best.coolingSec * 1000UL;

    targetPieces = best.target;
    piecesPerCycle = best.pcs;

    completedCycles = best.cycles;
    completedPieces = best.totalPieces;

    hmiTimes = true;
  }
}

// ---------------- Serial status ----------------
void sendProduction() {
  Serial.print("P,");
  Serial.print(completedCycles);
  Serial.print(',');
  Serial.print(targetPieces);
  Serial.print(',');
  Serial.print(piecesPerCycle);
  Serial.print(',');
  Serial.print(completedPieces);
  Serial.print(',');
  Serial.print(formingTime / 1000UL);
  Serial.print(',');
  Serial.println(coolingTime / 1000UL);
}

// Automatic run: the controller starts the next cycle by itself.
bool autoRun = false;
uint16_t runAsked = 0;     // cycles asked for, 0 = repeat until STOP
uint16_t runDone = 0;      // cycles finished in this run

bool hmiStop = false;
bool hmiEstop = false;
bool statusNow = false;

bool modeLocked = false;
bool modeChosen = false;   // machine waits at HOME until the HMI picks a mode

void enterState(byte s);   // forward declaration (used by handleHmi)

bool idleState() {
  return state == ST_HOME || state == ST_READY;
}

// The parameter is a byte (not Mode): the Arduino tools copy function headers
// to the top of the file, before 'Mode' exists, and a Mode parameter breaks that.
void setMode(byte m) {
  machineMode = (m == MODE_DRYRUN) ? MODE_DRYRUN : MODE_PRODUCTION;
  modeChosen = true;
  if (state == ST_HOME) enterState(ST_HOME);   // restart homing in the new mode
  Serial.println(m == MODE_DRYRUN ? "E,MODE,DRYRUN" : "E,MODE,PRODUCTION");
}

bool faultState() {
  return state == ST_FAULT || state == ST_POWER_RECOVERY;
}

// START after a fault: forget the old cycle and go back to HOME.
void clearFault() {
  allOutputsOff();
  relay(ALARM_BUZZER, false);
  faultCode = F_NONE;
  modeLocked = false;
  runFlag(false);
  enterState(ST_HOME);
  Serial.println("E,FAULTCLEAR");
}

// Ask for n cycles (0 = until STOP). From HOME, READY or a fault, with a mode chosen.
bool requestRun(uint16_t n) {
  if (faultState() && !autoRun) clearFault();
  if (!idleState() || !modeChosen) {
    Serial.println("E,ERR,RUN");
    return false;
  }
  autoRun = true;
  runAsked = n;
  runDone = 0;
  Serial.print("E,RUN,");
  Serial.println(n);
  return true;
}

void stopRun() {
  autoRun = false;
}

// ---------------- HMI command handler ----------------
void handleHmi(char *cmd) {
  if (!strcmp(cmd, "START")) {
    requestRun(1);                       // one cycle
  }
  else if (!strncmp(cmd, "RUN,", 4)) {
    long n = atol(cmd + 4);
    if (n >= 0 && n <= 9999) requestRun((uint16_t)n);
    else Serial.println("E,ERR,RUN");
  }
  else if (!strcmp(cmd, "STOP")) {
    hmiStop = true;
  }
  else if (!strcmp(cmd, "ESTOP")) {
    hmiEstop = true;
  }
  else if (!strcmp(cmd, "STATUS")) {
    statusNow = true;
  }
  else if (!strncmp(cmd, "TEMP,", 5)) {
    // No temperature control in this controller: the external temperature
    // controller decides when TEMP_READY_SIGNAL is active.
    Serial.println("E,TEMP,EXTERNAL");
  }
  else if (!strcmp(cmd, "SHUTDOWN_CONFIRM")) {
    // HMI app is closing. The machine keeps its current state; use STOP/E-STOP.
    Serial.println("E,SHUTDOWN,OK");
  }
  else if (!strncmp(cmd, "MODE,", 5)) {
    bool ok = (state == ST_HOME || state == ST_READY ||
               state == ST_FAULT || state == ST_POWER_RECOVERY) && !autoRun;

    if (!ok) {
      Serial.println("E,ERR,MODE_LOCKED");
      return;
    }

    if (!strcmp(cmd + 5, "DRYRUN")) {
      setMode(MODE_DRYRUN);
    }
    else if (!strcmp(cmd + 5, "PRODUCTION")) {
      setMode(MODE_PRODUCTION);
    }
    else {
      Serial.println("E,ERR,MODE");
    }
  }
  else if (!strcmp(cmd, "COUNTRESET")) {
    if (state == ST_READY || state == ST_HOME) {
      completedCycles = 0;
      completedPieces = 0;

      persistData();
      sendProduction();

      Serial.println("E,COUNTRESET");
    }
    else {
      Serial.println("E,ERR,BUSY");
    }
  }
  else if (!strcmp(cmd, "POTMODE")) {
    if (state == ST_HOME || state == ST_READY) {
      potMode = true;
      hmiTimes = false;
      Serial.println("E,MODE,POT");
    }
    else {
      Serial.println("E,ERR,BUSY");
    }
  }
  else if (!strcmp(cmd, "HMIMODE")) {
    if (state == ST_HOME || state == ST_READY) {
      potMode = false;
      hmiTimes = true;
      Serial.println("E,MODE,HMI");
    }
    else {
      Serial.println("E,ERR,BUSY");
    }
  }
  else if (!strncmp(cmd, "CFG,", 4)) {
    char *a = cmd + 4;
    char *b = strchr(a, ',');

    long v = 0;
    long f = 0;
    long t = targetPieces;
    long pc = piecesPerCycle;

    if (b) {
      *b++ = 0;

      char *c = strchr(b, ',');

      if (c) {
        *c++ = 0;

        char *d = strchr(c, ',');

        if (d) {
          *d++ = 0;
          t = atol(c);
          pc = atol(d);
        }
        else {
          t = atol(c);
        }
      }

      v = atol(a);
      f = atol(b);
    }

    if (v >= 1 && v <= 999 &&
        f >= 1 && f <= 999 &&
        t >= 0 && t <= 5000 &&
        pc >= 1 && pc <= 999) {

      if (!potMode) {
        formingTime = (unsigned long)v * 1000UL;
      }

      coolingTime = (unsigned long)f * 1000UL;
      targetPieces = t;
      piecesPerCycle = pc;

      hmiTimes = !potMode;

      persistData();
      sendProduction();

      Serial.println("E,CFG,OK");
    }
    else {
      Serial.println("E,ERR,CFG");
    }
  }
  else {
    Serial.println("E,ERR,CMD");
  }
}

void readHmi() {
  static char buf[40];
  static byte n = 0;

  while (Serial.available()) {
    char c = Serial.read();

    // A space or ';' also ends a command, so "MODE,DRYRUN STOP" works as two commands.
    if (c == '\n' || c == '\r' || c == ' ' || c == ';') {
      if (n) {
        buf[n] = 0;
        handleHmi(buf);
        n = 0;
      }
    }
    else if (n < sizeof(buf) - 1) {
      buf[n++] = c;
    }
    else {
      n = 0;
    }
  }
}

void sendStatus(unsigned long now) {
  static unsigned long last = 0;

  if (!statusNow && now - last < STATUS_PERIOD) return;

  statusNow = false;
  last = now;

  sendProduction();

  unsigned int mask = 0;

  for (byte i = 0; i < N_OUT; i++) {
    if (digitalRead(OUT_PIN[i]) == RELAY_ON) {
      mask |= (1U << i);
    }
  }

  Serial.print("S,");
  Serial.print(state);
  Serial.print(',');
  Serial.print(mask);
  Serial.print(',');
  Serial.print(active(IN_TEMP_READY) ? 1 : 0);
  Serial.print(',');
  Serial.print(faultCode);
  Serial.print(',');
  Serial.print(modeChosen ? (machineMode == MODE_DRYRUN ? 2 : 1) : 0);
  Serial.print(',');
  Serial.print(autoRun ? 1 : 0);
  Serial.print(',');
  Serial.print(runDone);
  Serial.print(',');
  Serial.println(runAsked);
}

void enterState(byte s) {
  state = s;
  stateStart = millis();
  soaking = false;
  settling = false;
  rollerSeenOff = false;
  homeStep = 0;
  homeStepStart = stateStart;
}

void faultStop(byte code) {
  allOutputsOff();
  stopRun();

  faultCode = code;
  modeLocked = true;

  enterState(ST_FAULT);

  Serial.print("E,FAULT,");
  Serial.println(code);
}

// ---------------- Helpers ----------------
// Ready / home position: heater OUT, mold DOWN, clamp OPEN.
bool isHome() {
  return active(IN_HEATER_OUT) && active(IN_MOLD_DOWN) &&
         active(IN_CLAMP_OPEN);
}

bool travelDone(unsigned long duration) {
  return millis() - stateStart >= duration;
}

// A travel step ends on its limit switch (production) or after
// DRY_STEP_MS (dry run).
bool stepDone(byte limitInput) {
  if (machineMode == MODE_DRYRUN) return travelDone(DRY_STEP_MS);
  return active(limitInput);
}

// ---------------- Setup ----------------
// MCUSR holds why the chip restarted; read it before anything else.
byte resetCause = 0;

void reportReset() {
  Serial.println("E,VER,17");
  Serial.print("E,RESET");
  if (resetCause & (1 << BORF))  Serial.print(",BROWNOUT");
  if (resetCause & (1 << PORF))  Serial.print(",POWER");
  if (resetCause & (1 << EXTRF)) Serial.print(",USB-OR-BUTTON");
  if (resetCause & (1 << WDRF))  Serial.print(",WATCHDOG");
  if (!(resetCause & 0x0F))      Serial.print(",UNKNOWN");
  Serial.println();
}

void setup() {
  resetCause = MCUSR;
  MCUSR = 0;

  Serial.begin(9600);

  for (byte i = 0; i < N_OUT; i++) {
    digitalWrite(OUT_PIN[i], RELAY_OFF);
    pinMode(OUT_PIN[i], OUTPUT);
  }

  for (byte i = 0; i < N_IN; i++) {
    pinMode(
      IN_PIN[i],
      (i == IN_TEMP_READY && TEMP_READY_ACTIVE_HIGH) ? INPUT : INPUT_PULLUP
    );

    inRaw[i] = inAct[i] =
      (digitalRead(IN_PIN[i]) == IN_ACTIVE[i]);

    inTime[i] = millis();
  }

  loadData();

  byte last = journalLoad();
  jRun = (last == J_RUN);

  faultCode = F_NONE;

  if (!pSequence) {
    persistData();
  }

  // Power came back: forget the old cycle. All outputs stay off and the
  // machine waits; START homes it and begins from zero.
  if (jRun) {
    runFlag(false);
    Serial.println("E,POWERLOSS");
  }
  modeChosen = false;
  enterState(ST_HOME);

  reportReset();
  Serial.println("E,BOOT");
}

// ---------------- State: HOME ----------------
// Order: heater OUT first, then mold DOWN, then clamp OPEN.
void handleHome(unsigned long now, unsigned long el, bool startEdge) {
  allOutputsOff();

  if (!modeChosen) return;   // wait for the HMI to pick a mode

  unsigned long stepEl = now - homeStepStart;

  if (machineMode == MODE_DRYRUN) {
    if (homeStep == 0) heaterOutCoil(true);
    else if (homeStep == 1) moldDownCoil(true);
    else if (homeStep == 2) clampOpenCoil(true);

    if (stepEl >= DRY_HOME_MS) {
      homeStep++;
      homeStepStart = now;
      if (homeStep > 2) {
        allOutputsOff();
        enterState(ST_READY);
      }
    }
    return;
  }

  // Production: each move waits for its limit switch.
  if (homeStep == 0) {
    if (active(IN_HEATER_OUT)) { homeStep = 1; homeStepStart = now; }
    else {
      heaterOutCoil(true);
      if (stepEl > MOVE_TIMEOUT) faultStop(F_HEATER_OUT);
    }
  }
  else if (homeStep == 1) {
    if (active(IN_MOLD_DOWN)) { homeStep = 2; homeStepStart = now; }
    else {
      moldDownCoil(true);
      if (stepEl > MOVE_TIMEOUT) faultStop(F_MOLD_DOWN);
    }
  }
  else {
    if (active(IN_CLAMP_OPEN)) {
      allOutputsOff();
      enterState(ST_READY);
    }
    else {
      clampOpenCoil(true);
      if (stepEl > MOVE_TIMEOUT) faultStop(F_CLAMP_OPEN);
    }
  }
}

// ---------------- State: READY ----------------
void handleReady(unsigned long now, unsigned long el, bool startEdge) {
  allOutputsOff();
  modeLocked = false;

  if (machineMode == MODE_PRODUCTION && !isHome()) {
    enterState(ST_HOME);
    return;
  }

  if (autoRun) {
    if (machineMode == MODE_PRODUCTION &&
        targetPieces && completedPieces >= targetPieces) {
      stopRun();
      Serial.println("E,TARGET");
      return;
    }

    modeLocked = true;
    runFlag(true);
    enterState(ST_FEED);
  }
}

// ---------------- 1. FEED (roller) ----------------
// Production: the motor runs until the roller limit (pin 34) is reached.
// If the switch is already pressed at the start, it must first release,
// so a switch left pressed by the previous feed cannot end this one at once.
void handleFeed(unsigned long now, unsigned long el, bool startEdge) {
  relay(ROLLER_MOTOR, true);

  bool done;
  if (machineMode == MODE_DRYRUN) {
    done = travelDone(DRY_STEP_MS);
  }
  else {
    if (!active(IN_ROLLER)) rollerSeenOff = true;
    done = rollerSeenOff && active(IN_ROLLER);
  }

  if (done) {
    relay(ROLLER_MOTOR, false);
    enterState(ST_CLAMP_CLOSE);
  }
  else if (machineMode == MODE_PRODUCTION && el > ROLLER_TIMEOUT) {
    faultStop(F_ROLLER);
  }
}

// ---------------- 2. CLAMP CLOSE ----------------
void handleClampClose(unsigned long now, unsigned long el, bool startEdge) {
  clampCloseCoil(true);

  if (stepDone(IN_CLAMP_CLOSED)) {
    clampCloseCoil(false);
    enterState(ST_HEATER_IN);
  }
  else if (machineMode == MODE_PRODUCTION && el > MOVE_TIMEOUT) {
    faultStop(F_CLAMP);
  }
}

// ---------------- 3. HEATER IN ----------------
void handleHeaterIn(unsigned long now, unsigned long el, bool startEdge) {
  heaterInCoil(true);

  if (stepDone(IN_HEATER_IN)) {
    heaterInCoil(false);
    enterState(ST_HEATING);
  }
  else if (machineMode == MODE_PRODUCTION && el > MOVE_TIMEOUT) {
    faultStop(F_HEATER_IN);
  }
}

// ---------------- 4. HEATING ----------------
// Production: wait for the temperature controller's READY signal,
// then soak for SOAK_TIME.
void handleHeating(unsigned long now, unsigned long el, bool startEdge) {
  if (machineMode == MODE_DRYRUN) {
    if (el >= DRY_STEP_MS) {
      enterState(ST_HEATER_OUT);
    }
    return;
  }

  if (active(IN_TEMP_READY)) {
    if (!soaking) {
      soaking = true;
      soakStart = now;
    }
    else if (now - soakStart >= SOAK_TIME) {
      enterState(ST_HEATER_OUT);
      return;
    }
  }
  else {
    soaking = false;
  }

  if (el > HEAT_TIMEOUT) {
    faultStop(F_HEAT_TIMEOUT);
  }
}

// ---------------- 5. HEATER OUT ----------------
void handleHeaterOut(unsigned long now, unsigned long el, bool startEdge) {
  if (!settling) {
    heaterOutCoil(true);

    if (stepDone(IN_HEATER_OUT)) {
      heaterOutCoil(false);
      settling = true;
      settleStart = now;
    }
    else if (machineMode == MODE_PRODUCTION && el > MOVE_TIMEOUT) {
      faultStop(F_HEATER_OUT);
    }
  }
  else if (machineMode == MODE_PRODUCTION && !active(IN_HEATER_OUT)) {
    faultStop(F_HEATER_OUT);
  }
  else if (now - settleStart >= HEATER_SETTLE) {
    enterState(ST_MOLD_UP);
  }
}

// ---------------- 6. MOLD UP ----------------
void handleMoldUp(unsigned long now, unsigned long el, bool startEdge) {
  moldUpCoil(true);

  if (stepDone(IN_MOLD_UP)) {
    moldUpCoil(false);
    enterState(ST_VACUUM);
  }
  else if (machineMode == MODE_PRODUCTION && el > MOVE_TIMEOUT) {
    faultStop(F_MOLD_UP);
  }
}

// ---------------- 7. VACUUM FORMING ----------------
void handleVacuum(unsigned long now, unsigned long el, bool startEdge) {
  if (machineMode == MODE_PRODUCTION && !active(IN_MOLD_UP)) {
    faultStop(F_MOLD_UP_LOST);
    return;
  }

  relay(VACUUM_PUMP, true);
  relay(VACUUM_SOL, true);

  if (el >= formingTime) {
    relay(VACUUM_SOL, false);
    relay(VACUUM_PUMP, false);
    enterState(ST_COOLING);
  }
}

// ---------------- 8. COOLING ----------------
void handleCooling(unsigned long now, unsigned long el, bool startEdge) {
  if (el >= coolingTime) {
    enterState(ST_MOLD_DOWN);
  }
}

// ---------------- 9. MOLD DOWN ----------------
void handleMoldDown(unsigned long now, unsigned long el, bool startEdge) {
  moldDownCoil(true);

  if (stepDone(IN_MOLD_DOWN)) {
    moldDownCoil(false);
    enterState(ST_RELEASE);
  }
  else if (machineMode == MODE_PRODUCTION && el > MOVE_TIMEOUT) {
    faultStop(F_MOLD_DOWN);
  }
}

// ---------------- 10. RELEASE PART ----------------
void handleRelease(unsigned long now, unsigned long el, bool startEdge) {
  relay(RELEASE_SOL, true);

  if (el >= RELEASE_TIME) {
    relay(RELEASE_SOL, false);
    enterState(ST_CLAMP_OPEN);
  }
}

// ---------------- 11. CLAMP OPEN ----------------
// Production: ends only on the clamp-open limit switch (pin 27).
void handleClampOpen(unsigned long now, unsigned long el, bool startEdge) {
  clampOpenCoil(true);

  if (stepDone(IN_CLAMP_OPEN)) {
    clampOpenCoil(false);
    enterState(ST_CYCLE_DONE);
  }
  else if (machineMode == MODE_PRODUCTION && el > MOVE_TIMEOUT) {
    faultStop(F_CLAMP_OPEN);
  }
}

// ---------------- 12. CYCLE DONE ----------------
void handleCycleDone(unsigned long now, unsigned long el, bool startEdge) {
  allOutputsOff();

  if (el < DONE_DWELL) return;

  // Only real production cycles are counted and saved.
  if (machineMode == MODE_PRODUCTION) {
    completedCycles++;
    completedPieces += piecesPerCycle;

    persistData();
    sendProduction();
  }

  runFlag(false);
  modeLocked = false;
  enterState(ST_READY);

  runDone++;
  Serial.println("E,CYCLE");

  if (runAsked && runDone >= runAsked) {
    stopRun();
    Serial.println("E,RUNDONE");
  }

  if (machineMode == MODE_PRODUCTION &&
      targetPieces && completedPieces >= targetPieces) {
    Serial.println("E,TARGET");
  }
}

// ---------------- Fault and power recovery ----------------
void handleFault(unsigned long now, unsigned long el, bool startEdge) {
  allOutputsOff();
  relay(ALARM_BUZZER, true);
}

// ---------------- Machine START button ----------------
// Short press: PRODUCTION. Hold 10 s: DRY RUN (the lamp lights at 10 s as a
// sign, the run starts when the button is released). Repeats until STOP.
bool startDown = false;
bool startLong = false;
unsigned long startDownAt = 0;

void handleStartButton(unsigned long now) {
  bool down = active(IN_START);

  if (down && !startDown) {
    startDown = true;
    startLong = false;
    startDownAt = now;
  }

  if (down && startDown && !startLong && now - startDownAt >= DRYRUN_HOLD_MS) {
    startLong = true;
    if ((idleState() || faultState()) && !autoRun) setMode(MODE_DRYRUN);
  }

  if (!down && startDown) {
    startDown = false;
    if ((!idleState() && !faultState()) || autoRun) return;   // running: ignore
    if (faultState()) clearFault();          // forget the old cycle, home again
    if (!startLong) setMode(MODE_PRODUCTION);
    requestRun(0);                            // repeat until STOP
  }
}

// ---------------- Main loop ----------------
void loop() {
  unsigned long now = millis();

  static bool startPrev = false;

  updateInputs(now);
  readHmi();
  sendStatus(now);

  bool startEdge = active(IN_START) && !startPrev;
  startPrev = active(IN_START);

  // DRY RUN lamp follows the selected mode.
  relay(DRYRUN_LAMP, modeChosen && machineMode == MODE_DRYRUN);

  // Hardware E-stop must independently remove hazardous power.
  if (USE_ESTOP_MONITOR && active(IN_ESTOP)) {
    if (state != ST_FAULT && state != ST_POWER_RECOVERY) {
      faultStop(F_ESTOP);
    }

    allOutputsOff();
    relay(ALARM_BUZZER, true);

    stopRun();
    startDown = false;
    hmiStop = hmiEstop = false;
    return;
  }

  if (hmiEstop) {
    hmiEstop = false;

    if (state != ST_FAULT && state != ST_POWER_RECOVERY) {
      faultStop(F_HMI_ESTOP);
    }

    return;
  }

  if (active(IN_STOP) || hmiStop) {
    hmiStop = false;
    stopRun();
    startDown = false;

    allOutputsOff();
    relay(ALARM_BUZZER, false);

    faultCode = F_NONE;

    runFlag(false);
    modeLocked = false;

    enterState(ST_HOME);
    return;
  }

  handleStartButton(now);

  if (potMode) {
    formingTime = map(analogRead(TIME_POT), 0, 1023, 1000, 30000);
  }

  unsigned long el = now - stateStart;

  switch (state) {
    case ST_HOME:           handleHome(now, el, startEdge); break;
    case ST_READY:          handleReady(now, el, startEdge); break;
    case ST_FEED:           handleFeed(now, el, startEdge); break;
    case ST_CLAMP_CLOSE:    handleClampClose(now, el, startEdge); break;
    case ST_HEATER_IN:      handleHeaterIn(now, el, startEdge); break;
    case ST_HEATING:        handleHeating(now, el, startEdge); break;
    case ST_HEATER_OUT:     handleHeaterOut(now, el, startEdge); break;
    case ST_MOLD_UP:        handleMoldUp(now, el, startEdge); break;
    case ST_VACUUM:         handleVacuum(now, el, startEdge); break;
    case ST_COOLING:        handleCooling(now, el, startEdge); break;
    case ST_MOLD_DOWN:      handleMoldDown(now, el, startEdge); break;
    case ST_RELEASE:        handleRelease(now, el, startEdge); break;
    case ST_CLAMP_OPEN:     handleClampOpen(now, el, startEdge); break;
    case ST_CYCLE_DONE:     handleCycleDone(now, el, startEdge); break;
    case ST_FAULT:          handleFault(now, el, startEdge); break;
    case ST_POWER_RECOVERY: handleFault(now, el, startEdge); break;
  }
}
