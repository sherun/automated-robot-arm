#include <AccelStepper.h>

// ==========================================
// PINS
// ==========================================
#define STEPPER_IN1 13
#define STEPPER_IN2 15
#define STEPPER_IN3 14
#define STEPPER_IN4 27

#define LIMIT_SWITCH 4

// UART to Arduino: ESP32 RX=16, TX=17
#define ARDUINO_RX 16
#define ARDUINO_TX 17

AccelStepper magazine(
  AccelStepper::HALF4WIRE,
  STEPPER_IN1,
  STEPPER_IN3,
  STEPPER_IN2,
  STEPPER_IN4
);

// 4 slots x 90 degrees (slot 0 = HOME / EMPTY)
const long SLOT_POS[4] = {0, 1024, 2048, 3072};

bool magazineHomed = false;
unsigned long lastReadyBeaconMs = 0;

// ==========================================
// SERIAL
// ==========================================
void sendToArduino(const char* message) {
  Serial2.println(message);
  Serial2.flush();
  Serial.print("ESP32 -> Arduino: ");
  Serial.println(message);
}

// ==========================================
// HOME  (Rule 1: always use limit switch)
// ==========================================
bool homeMagazine() {
  Serial.println("Homing magazine...");

  magazine.setMaxSpeed(500);
  magazine.setSpeed(400);

  unsigned long homingStart = millis();
  while (digitalRead(LIMIT_SWITCH) == HIGH) {
    magazine.runSpeed();
    if (millis() - homingStart > 30000) {
      Serial.println("Homing timeout!");
      magazineHomed = false;
      return false;
    }
  }

  magazine.stop();
  magazine.setCurrentPosition(0);

  magazine.setMaxSpeed(1000);
  magazine.setAcceleration(500);

  magazineHomed = true;
  Serial.println("Magazine at HOME (slot 0)");
  return true;
}

// ==========================================
// ROTATE TO SLOT
// ==========================================
bool moveToSlot(int slot) {
  if (!magazineHomed) {
    Serial.println("Magazine not homed.");
    return false;
  }

  if (slot < 0 || slot > 3) {
    Serial.print("Invalid slot: ");
    Serial.println(slot);
    return false;
  }

  Serial.print("Rotating to slot ");
  Serial.println(slot);

  magazine.moveTo(SLOT_POS[slot]);

  unsigned long moveStart = millis();
  while (magazine.distanceToGo() != 0) {
    magazine.run();
    if (millis() - moveStart > 30000) {
      Serial.println("Rotation timeout!");
      return false;
    }
  }

  Serial.println("In position.");
  return true;
}

// ==========================================
// COMMAND HANDLER
// Spec: ROTATE_1/2/3, HOME -> DONE, ERROR, HOME_OK
// ==========================================
void handleCommand(const String& cmd) {
  Serial.print("Arduino -> ESP32: ");
  Serial.println(cmd);

  if (cmd == "HOME") {
    if (homeMagazine()) {
      sendToArduino("HOME_OK");
    } else {
      sendToArduino("ERROR");
    }
    return;
  }

  int slot = -1;
  if (cmd == "ROTATE_0") slot = 0;
  else if (cmd == "ROTATE_1") slot = 1;
  else if (cmd == "ROTATE_2") slot = 2;
  else if (cmd == "ROTATE_3") slot = 3;

  if (slot >= 0) {
    if (moveToSlot(slot)) {
      sendToArduino("DONE");
    } else {
      sendToArduino("ERROR");
    }
    return;
  }

  // Legacy debug command
  if (cmd.startsWith("ROTATE_S")) {
    slot = cmd.substring(8).toInt();
    if (moveToSlot(slot)) {
      sendToArduino("DONE");
    } else {
      sendToArduino("ERROR");
    }
  }
}

// ==========================================
// SETUP
// ==========================================
void setup() {
  Serial.begin(115200);
  Serial2.begin(9600, SERIAL_8N1, ARDUINO_RX, ARDUINO_TX);

  pinMode(LIMIT_SWITCH, INPUT_PULLUP);

  homeMagazine();
  sendToArduino("READY");

  Serial.println("ESP32 Magazine Ready.");
  Serial.println("Commands: ROTATE_0, ROTATE_1, ROTATE_2, ROTATE_3, HOME");
}

// ==========================================
// LOOP
// ==========================================
void loop() {
  if (Serial2.available()) {
    String cmd = Serial2.readStringUntil('\n');
    cmd.trim();
    if (cmd.length() > 0) {
      handleCommand(cmd);
    }
  }

  // Help Arduino link if it boots later.
  if (millis() < 30000 && millis() - lastReadyBeaconMs > 2000) {
    sendToArduino("READY");
    lastReadyBeaconMs = millis();
  }
}
