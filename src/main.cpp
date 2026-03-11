// SliderCode+Homing - ESP32-S3 Stepper Motor Controller
// Ontvangt UART commando's van ControllerCode en stuurt stepper aan
// Protocol: "P:BUTTON\n" (press), "H:BUTTON\n" (hold), "R:BUTTON\n" (release)
//
// TMC2209 UART communicatie via Serial1 (aparte pins)
// Bij elke druk op TRIANGLE wisselt de microstepping mode cyclisch:
//   8 -> 16 -> 32 -> 64 -> 128 -> 256 -> 1 -> 2 -> 4 -> 8 -> ...
//
// HOMING: Bij opstarten wordt automatisch sensorless homing uitgevoerd
// via StallGuard op de TMC2209 DIAG pin. Na homing wordt de positie
// in mm getoond op de Serial Monitor.

#include <Arduino.h>
#include <FastAccelStepper.h>
#include <TMCStepper.h>

// ──────────────────────────────────────────────
// CONFIG - Pas hier je instellingen aan
// ──────────────────────────────────────────────

// Stepper STEP/DIR/ENABLE pinnen
constexpr uint8_t PIN_STEP   = 21;
constexpr uint8_t PIN_DIR    = 20;
constexpr uint8_t PIN_ENABLE = 18;

// Serial2 pinnen - communicatie met ControllerCode (PS5 controller)
constexpr uint8_t PIN_RX2    = 17;
constexpr uint8_t PIN_TX2    = 16;

// Serial1 pinnen - TMC2209 UART communicatie
// FYSETC TMC2209 UART header (GND, VCC, TX, RX):
//   Board TX --> ESP pin 7  (ESP Serial1 TX)
//   Board RX --> ESP pin 15 (ESP Serial1 RX)
constexpr uint8_t PIN_TMC_RX = 15;   // Serial1 RX <- Board RX
constexpr uint8_t PIN_TMC_TX = 7;    // Serial1 TX -> Board TX

// DIAG pin van TMC2209 - MOET aangesloten worden op deze ESP32 pin!
// De DIAG pin gaat HIGH wanneer StallGuard een stall detecteert.
constexpr uint8_t PIN_DIAG   = 6;

// TMC2209 UART configuratie
constexpr float    TMC_R_SENSE      = 0.11f;  // Sense weerstand FYSETC TMC2209
constexpr uint8_t  TMC_DRIVER_ADDR  = 0b00;   // Adres: MS1=LOW, MS2=LOW -> adres 0
constexpr uint16_t TMC_RMS_CURRENT  = 800;    // Motor stroom in mA

// Stepper parameters - normaal gebruik
constexpr uint32_t STEPPER_SPEED_HZ = 4000;
constexpr uint32_t STEPPER_ACCEL    = 2000;

// Homing parameters - StallGuard sensorless homing
// Pas STEPS_PER_MM aan op basis van je mechanica (tandwiel, riem, spindel)
constexpr float    STEPS_PER_MM      = 40.0f;   // Stappen per mm - AANPASSEN aan jouw mechanica!
constexpr uint32_t HOMING_SPEED_HZ   = 800;     // Langzamere snelheid tijdens homing
constexpr uint32_t HOMING_ACCEL      = 400;     // Lagere acceleratie tijdens homing
constexpr uint8_t  STALL_THRESHOLD   = 20;      // StallGuard drempel 0-255 (lager = gevoeliger)
constexpr float    HOMING_BACKOFF_MM = 3.0f;    // Terugbeweging na stall detectie (mm)
constexpr uint32_t HOMING_TIMEOUT_MS = 30000;   // Timeout voor homing (ms)

// Serieel baudrates
constexpr uint32_t SERIAL_BAUD   = 115200;
constexpr uint32_t SERIAL2_BAUD  = 9600;
constexpr uint32_t TMC_UART_BAUD = 115200;

// ──────────────────────────────────────────────
// TMC2209 driver object (via Serial1)
// ──────────────────────────────────────────────
TMC2209Stepper tmc(&Serial1, TMC_R_SENSE, TMC_DRIVER_ADDR);

// ──────────────────────────────────────────────
// Microstepping configuratie
// ──────────────────────────────────────────────
// TMC2209 ondersteunt: 1, 2, 4, 8, 16, 32, 64, 128, 256
const uint16_t MICROSTEP_MODES[] = { 8, 16, 32, 64, 128, 256, 1, 2, 4 };
const size_t   NUM_MODES = sizeof(MICROSTEP_MODES) / sizeof(MICROSTEP_MODES[0]);
size_t currentModeIndex = 0;

// ──────────────────────────────────────────────
// Stepper setup
// ──────────────────────────────────────────────
FastAccelStepperEngine engine = FastAccelStepperEngine();
FastAccelStepper *stepper = NULL;

// ──────────────────────────────────────────────
// Homing status - motor mag pas bewegen na homing
// ──────────────────────────────────────────────
bool homingDone = false;

// ──────────────────────────────────────────────
// Homing functie - StallGuard sensorless homing
// Beweegt motor richting home tot stall gedetecteerd wordt
// op de DIAG pin. Zet dan positie op 0 en doet een backoff.
// ──────────────────────────────────────────────
bool performHoming() {
  if (!stepper) {
    Serial.println("FOUT: Stepper niet beschikbaar voor homing!");
    return false;
  }

  Serial.println();
  Serial.println("=== HOMING GESTART ===");
  Serial.println("Motor beweegt naar home positie...");

  // StallGuard werkt ALLEEN in SpreadCycle modus (niet in StealthChop)
  tmc.en_spreadCycle(true);

  // Stel de StallGuard drempel in
  // Lagere waarde = gevoeliger (eerder stall), hogere waarde = minder gevoelig
  tmc.SGTHRS(STALL_THRESHOLD);
  Serial.print("StallGuard drempel: ");
  Serial.println(STALL_THRESHOLD);

  // Stel langzamere homing snelheid en acceleratie in
  stepper->setSpeedInHz(HOMING_SPEED_HZ);
  stepper->setAcceleration(HOMING_ACCEL);

  // Start de motor richting home (vooruit)
  stepper->runForward();

  // Wacht 300ms zodat motor op snelheid komt
  // Dit voorkomt valse stall detectie tijdens acceleratie
  delay(300);

  Serial.println("Wachten op stall detectie...");

  // Monitor de DIAG pin voor stall detectie, met timeout
  uint32_t startTime = millis();
  bool stallDetected = false;

  while (millis() - startTime < HOMING_TIMEOUT_MS) {
    if (digitalRead(PIN_DIAG) == HIGH) {
      stallDetected = true;
      break;
    }
    delay(1);  // Korte pauze om CPU niet te overbelasten
  }

  // Controleer of we een timeout hadden
  if (!stallDetected) {
    stepper->forceStop();
    Serial.println("FOUT: Homing timeout! Geen stall gedetecteerd.");
    Serial.println("Controleer:");
    Serial.println("  - Is de DIAG pin correct aangesloten?");
    Serial.println("  - Is STALL_THRESHOLD correct ingesteld?");
    Serial.println("  - Heeft de motor een obstakel om tegen te stallen?");
    return false;
  }

  // Stall gedetecteerd - stop de motor onmiddellijk
  stepper->forceStop();
  Serial.println("Stall gedetecteerd! Motor gestopt.");
  delay(100);

  // Zet huidige positie als nulpunt (home)
  stepper->setCurrentPosition(0);
  Serial.println("Positie op 0 gezet (home).");

  // Schakel terug naar StealthChop (stil) voor normaal gebruik
  tmc.en_spreadCycle(false);

  // Herstel normale snelheid en acceleratie
  stepper->setSpeedInHz(STEPPER_SPEED_HZ);
  stepper->setAcceleration(STEPPER_ACCEL);

  // Backoff: beweeg een stukje weg van de eindstop
  Serial.print("Backoff: ");
  Serial.print(HOMING_BACKOFF_MM, 1);
  Serial.println(" mm...");

  int32_t backoffSteps = (int32_t)(HOMING_BACKOFF_MM * STEPS_PER_MM);
  stepper->move(backoffSteps);

  // Wacht tot de backoff beweging klaar is
  while (stepper->isRunning()) {
    delay(1);
  }

  // Toon huidige positie in mm
  float posMM = (float)stepper->getCurrentPosition() / STEPS_PER_MM;
  Serial.print("x= ");
  Serial.print(posMM, 1);
  Serial.println(" mm");

  Serial.println("=== HOMING KLAAR ===");
  Serial.println();

  return true;
}

// ──────────────────────────────────────────────
// Handler functies - hier definieer je wat elke actie doet
// ──────────────────────────────────────────────
void moveRight() {
  if (stepper) stepper->runForward();
}

void moveLeft() {
  if (stepper) stepper->runBackward();
}

void stopStepper() {
  if (stepper) stepper->stopMove();
}

// Wissel naar de volgende microstepping mode (cyclisch)
void cycleMicrostep() {
  currentModeIndex = (currentModeIndex + 1) % NUM_MODES;
  uint16_t newMode = MICROSTEP_MODES[currentModeIndex];

  tmc.microsteps(newMode);

  uint16_t readBack = tmc.microsteps();
  Serial.print("MICROSTEP: ");
  Serial.print(newMode);
  Serial.print(" (readback: ");
  Serial.print(readBack);
  Serial.println(")");

  Serial2.print("MICROSTEP:");
  Serial2.println(newMode);
}

// ──────────────────────────────────────────────
// Command tabel - voeg hier nieuwe commando's toe
// Elke regel: { "P:KNOPNAAM", handlerFunctie }
// ──────────────────────────────────────────────
typedef void (*CommandHandler)();

struct Command {
  const char *message;
  CommandHandler handler;
};

const Command commandTable[] = {
  { "P:CIRCLE",   moveLeft      },
  { "H:CIRCLE",   moveLeft      },
  { "R:CIRCLE",   stopStepper   },
  { "P:SQUARE",   moveRight     },
  { "H:SQUARE",   moveRight     },
  { "R:SQUARE",   stopStepper   },
  { "P:TRIANGLE", cycleMicrostep },
  // === Voeg hier nieuwe commando's toe ===
};

const size_t NUM_COMMANDS = sizeof(commandTable) / sizeof(commandTable[0]);

// ──────────────────────────────────────────────
// Verwerk een binnenkomend UART bericht
// ──────────────────────────────────────────────
void handleMessage(const String &msg) {
  // Geen commando's verwerken voordat homing klaar is
  if (!homingDone) return;

  for (size_t i = 0; i < NUM_COMMANDS; i++) {
    if (msg == commandTable[i].message) {
      Serial.print("CMD: ");
      Serial.println(msg);
      commandTable[i].handler();
      return;
    }
  }
  Serial.print("UNKNOWN: ");
  Serial.println(msg);
}

// ──────────────────────────────────────────────
// Setup & Loop
// ──────────────────────────────────────────────
void setup() {
  Serial.begin(SERIAL_BAUD);
  Serial2.begin(SERIAL2_BAUD, SERIAL_8N1, PIN_RX2, PIN_TX2);

  // Serial1 voor TMC2209 UART
  Serial1.setRxBufferSize(256);
  Serial1.begin(TMC_UART_BAUD, SERIAL_8N1, PIN_TMC_RX, PIN_TMC_TX);
  delay(500);

  // ── TMC2209 initialisatie ──
  tmc.begin();
  tmc.toff(4);
  tmc.rms_current(TMC_RMS_CURRENT);
  tmc.pdn_disable(true);               // UART mode activeren
  tmc.mstep_reg_select(true);          // Microstepping via UART register
  tmc.microsteps(MICROSTEP_MODES[0]);  // Start op 8 microsteps
  tmc.en_spreadCycle(false);           // StealthChop (stil)

  // Buffer drain voor betrouwbare versie check
  Serial1.flush();
  while (Serial1.available()) Serial1.read();
  delay(100);

  uint8_t tmcVersion = tmc.version();
  if (tmcVersion == 0x21) {
    Serial.println("TMC2209 UART OK");
  } else {
    Serial.print("WAARSCHUWING: TMC2209 niet gevonden (versie: 0x");
    Serial.print(tmcVersion, HEX);
    Serial.println(")");
  }

  // ── Stepper motor initialisatie ──
  engine.init();
  stepper = engine.stepperConnectToPin(PIN_STEP);

  if (stepper) {
    stepper->setDirectionPin(PIN_DIR);
    stepper->setEnablePin(PIN_ENABLE);
    stepper->setAutoEnable(true);
    stepper->setSpeedInHz(STEPPER_SPEED_HZ);
    stepper->setAcceleration(STEPPER_ACCEL);
    Serial.println("Stepper ready");
  } else {
    Serial.println("ERROR: Stepper init failed!");
  }

  // ── DIAG pin configuratie voor StallGuard ──
  // PULLDOWN zodat de pin LOW is wanneer er geen stall is
  pinMode(PIN_DIAG, INPUT_PULLDOWN);

  // ── Automatische homing bij opstarten ──
  if (!performHoming()) {
    Serial.println("FATAAL: Homing mislukt! Systeem gestopt.");
    Serial.println("Reset de ESP32 om opnieuw te proberen.");
    while (true) {
      delay(1000);
    }
  }
  homingDone = true;
  Serial.println("Systeem klaar - wacht op commando's...");
}

void loop() {
  // Geen commando's verwerken voordat homing klaar is
  if (!homingDone) return;

  // Verwerk binnenkomende UART berichten van de controller
  if (Serial2.available()) {
    String msg = Serial2.readStringUntil('\n');
    msg.trim();
    if (msg.length() > 0) {
      handleMessage(msg);
    }
  }

  // ── Periodieke positie reporting (elke 500ms, alleen als motor beweegt) ──
  static uint32_t lastPosReport = 0;
  if (stepper && stepper->isRunning() && millis() - lastPosReport >= 500) {
    lastPosReport = millis();
    float posMM = (float)stepper->getCurrentPosition() / STEPS_PER_MM;
    Serial.print("x= ");
    Serial.print(posMM, 1);
    Serial.println(" mm");
  }
}
