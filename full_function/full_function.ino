#include <SoftwareSerial.h>
#include <Wire.h>
#include <Adafruit_PWMServoDriver.h>
#include <SPI.h>
#include <MFRC522.h>

// ==========================================
// ESP32 UART  Arduino TX=9 -> ESP32 RX=16
//             Arduino RX=8 <- ESP32 TX=17
// ==========================================
SoftwareSerial espSerial(8, 9);
#define ESP_WAIT_TIMEOUT_MS 60000
#define ESP_LINK_TIMEOUT_MS 8000

// ==========================================
// PUSH BUTTONS
// ==========================================
#define BTN1_PIN 3
#define BTN2_PIN 4
#define BTN3_PIN 5

bool btn1Last = HIGH;
bool btn2Last = HIGH;
bool btn3Last = HIGH;

// ==========================================
// RFID
// ==========================================
#define RST_PIN 7
#define SS_PIN  10
MFRC522 mfrc522(SS_PIN, RST_PIN);

const char* tool1_UID = "5A 15 4F 2F 0B 41 89";
const char* tool2_UID = "5A C5 0C 2C 0B 41 89";
const char* tool3_UID = "5A 15 19 2F 0B 41 89";

#define RFID_VERIFY_TIMEOUT_MS 10000

// ==========================================
// 4DOF ARM
// ==========================================
Adafruit_PWMServoDriver pwm = Adafruit_PWMServoDriver();

#define SERVOMIN 150
#define SERVOMAX 600

#define BASE_CH      0
#define SHOULDER_CH  1
#define ELBOW_CH     2
#define GRIPPER_CH   3

#define DROP_ELBOW_PREP 110
#define DROP_BASE       98
#define DROP_SHOULDER   75
#define DROP_ELBOW      135
#define GRIP_RELEASE    115

#define VERIFY_BASE      74
#define VERIFY_SHOULDER  90
#define VERIFY_ELBOW     135
#define VERIFY_GRIPPER   95

int currentAngle[4] = {90, 90, 90, 90};
int targetAngle[4]  = {90, 90, 90, 90};

unsigned long lastMoveTime = 0;
const int stepInterval = 70;

bool pickActive = false;
int pickStep = 0;
unsigned long pickTimer = 0;

bool dropActive = false;
int dropStep = 0;
unsigned long dropTimer = 0;

bool emptyReturnActive = false;
int emptyReturnStep = 0;

int holderStatus = 0;
bool espLinked = false;
unsigned long espWaitStartMs = 0;

enum SysState {
  ST_IDLE,
  ST_ROTATE_MAGAZINE,
  ST_PICK_TOOL,
  ST_RFID_VERIFY,
  ST_PLACE_TOOL,
  ST_EMPTY_RETURN,
  ST_GOTO_EMPTY_BOX,
  ST_WAIT_EMPTY_BOX,
  ST_ARM_HOME
};

SysState sysState = ST_IDLE;

int requestedTool = 0;
unsigned long rfidVerifyStartMs = 0;
unsigned long lastRfidPollMs = 0;
bool retryFromEmptyBox = false;

// ==========================================
// SERVO ENGINE
// ==========================================
int angleToPulse(int angle) {
  return map(angle, 0, 180, SERVOMIN, SERVOMAX);
}

void writeServo(byte channel, int angle) {
  pwm.setPWM(channel, 0, angleToPulse(angle));
}

void setTarget(int b, int s, int e, int g) {
  targetAngle[BASE_CH] = b;
  targetAngle[SHOULDER_CH] = s;
  targetAngle[ELBOW_CH] = e;
  targetAngle[GRIPPER_CH] = g;
}

void updateMotion() {
  unsigned long now = millis();
  if (now - lastMoveTime < stepInterval) return;

  lastMoveTime = now;
  for (int i = 0; i < 4; i++) {
    if (currentAngle[i] < targetAngle[i]) currentAngle[i]++;
    else if (currentAngle[i] > targetAngle[i]) currentAngle[i]--;
  }

  writeServo(BASE_CH, currentAngle[BASE_CH]);
  writeServo(SHOULDER_CH, currentAngle[SHOULDER_CH]);
  writeServo(ELBOW_CH, currentAngle[ELBOW_CH]);
  writeServo(GRIPPER_CH, currentAngle[GRIPPER_CH]);
}

void homePosition() {
  setTarget(90, 90, 90, 90);
}

void moveToVerifyPose() {
  setTarget(VERIFY_BASE, VERIFY_SHOULDER, VERIFY_ELBOW, VERIFY_GRIPPER);
}

bool atTarget() {
  for (int i = 0; i < 4; i++) {
    if (currentAngle[i] != targetAngle[i]) return false;
  }
  return true;
}

bool jointAtTarget(byte channel) {
  return currentAngle[channel] == targetAngle[channel];
}

void moveOneJoint(byte channel, int angle) {
  angle = constrain(angle, 0, 180);
  for (int i = 0; i < 4; i++) {
    targetAngle[i] = (i == channel) ? angle : currentAngle[i];
  }
}

void cancelArmSequences() {
  pickActive = false;
  pickStep = 0;
  dropActive = false;
  dropStep = 0;
  emptyReturnActive = false;
  emptyReturnStep = 0;
}

void doPick() {
  switch (pickStep) {
    case 0:  moveOneJoint(BASE_CH, 74);      pickStep = 1;  break;
    case 1:  if (jointAtTarget(BASE_CH))      pickStep = 2;  break;
    case 2:  moveOneJoint(GRIPPER_CH, 110);   pickStep = 3;  break;
    case 3:  if (jointAtTarget(GRIPPER_CH))   pickStep = 4;  break;
    case 4:  moveOneJoint(ELBOW_CH, 110);    pickStep = 5;  break;
    case 5:  if (jointAtTarget(ELBOW_CH))     pickStep = 6;  break;
    case 6:  moveOneJoint(SHOULDER_CH, 95);   pickStep = 7;  break;
    case 7:  if (jointAtTarget(SHOULDER_CH))  pickStep = 8;  break;
    case 8:
      moveOneJoint(GRIPPER_CH, 95);
      pickTimer = millis();
      pickStep = 9;
      break;
    case 9:
      if (jointAtTarget(GRIPPER_CH) && millis() - pickTimer > 400) pickStep = 10;
      break;
    case 10: moveOneJoint(ELBOW_CH, 135);    pickStep = 11; break;
    case 11: if (jointAtTarget(ELBOW_CH))     pickStep = 12; break;
    case 12: moveOneJoint(SHOULDER_CH, 90);   pickStep = 13; break;
    case 13:
      if (jointAtTarget(SHOULDER_CH)) {
        pickActive = false;
        pickStep = 0;
      }
      break;
  }
}

void doDrop() {
  switch (dropStep) {
    case 0:  moveOneJoint(ELBOW_CH, DROP_ELBOW_PREP); dropStep = 1; break;
    case 1:  if (jointAtTarget(ELBOW_CH))             dropStep = 2; break;
    case 2:  moveOneJoint(BASE_CH, DROP_BASE);        dropStep = 3; break;
    case 3:  if (jointAtTarget(BASE_CH))              dropStep = 4; break;
    case 4:  moveOneJoint(SHOULDER_CH, DROP_SHOULDER); dropStep = 5; break;
    case 5:  if (jointAtTarget(SHOULDER_CH))          dropStep = 6; break;
    case 6:  moveOneJoint(ELBOW_CH, DROP_ELBOW);      dropStep = 7; break;
    case 7:
      if (jointAtTarget(ELBOW_CH)) {
        dropTimer = millis();
        dropStep = 8;
      }
      break;
    case 8:
      if (millis() - dropTimer > 400) {
        moveOneJoint(GRIPPER_CH, GRIP_RELEASE);
        dropStep = 9;
      }
      break;
    case 9:
      if (jointAtTarget(GRIPPER_CH)) {
        dropActive = false;
        dropStep = 0;
      }
      break;
  }
}

void doEmptyReturn() {
  switch (emptyReturnStep) {
    case 0:  moveOneJoint(BASE_CH, 74);       emptyReturnStep = 1;  break;
    case 1:  if (jointAtTarget(BASE_CH))       emptyReturnStep = 2;  break;
    case 2:  moveOneJoint(ELBOW_CH, 110);     emptyReturnStep = 3;  break;
    case 3:  if (jointAtTarget(ELBOW_CH))      emptyReturnStep = 4;  break;
    case 4:  moveOneJoint(SHOULDER_CH, 95);    emptyReturnStep = 5;  break;
    case 5:  if (jointAtTarget(SHOULDER_CH))   emptyReturnStep = 6;  break;
    case 6:
      moveOneJoint(GRIPPER_CH, 110);
      pickTimer = millis();
      emptyReturnStep = 7;
      break;
    case 7:
      if (jointAtTarget(GRIPPER_CH) && millis() - pickTimer > 400) emptyReturnStep = 8;
      break;
    case 8:  moveOneJoint(SHOULDER_CH, 90);    emptyReturnStep = 9;  break;
    case 9:  if (jointAtTarget(SHOULDER_CH))  emptyReturnStep = 10; break;
    case 10: moveOneJoint(ELBOW_CH, 135);     emptyReturnStep = 11; break;
    case 11:
      if (jointAtTarget(ELBOW_CH)) {
        emptyReturnActive = false;
        emptyReturnStep = 0;
      }
      break;
  }
}

// ==========================================
// ESP32 UART
// ==========================================
void clearEspWait() {
  espWaitStartMs = 0;
}

void sendEspCommand(const String& cmd) {
  Serial.print("Arduino -> ");
  Serial.println(cmd);
  espSerial.println(cmd);
  espWaitStartMs = millis();
  delay(20);
}

void sendRotate(int toolNum) {
  sendEspCommand("ROTATE_" + String(toolNum));
}

void sendRotateEmptyBox() {
  sendEspCommand("ROTATE_0");
}

void drainEspSerial() {
  while (espSerial.available()) espSerial.read();
}

bool readEspLine(String& line) {
  if (!espSerial.available()) return false;
  line = espSerial.readStringUntil('\n');
  line.trim();
  if (line.length() == 0) return false;
  Serial.print("ESP32 -> ");
  Serial.println(line);
  clearEspWait();
  return true;
}

bool linkEsp32() {
  Serial.println("Linking ESP32...");
  drainEspSerial();

  unsigned long start = millis();
  while (millis() - start < ESP_LINK_TIMEOUT_MS) {
    String line;
    while (readEspLine(line)) {
      if (line == "READY" || line == "HOME_OK") {
        espLinked = true;
        return true;
      }
    }
    sendEspCommand("HOME");
    delay(200);
  }
  return false;
}

void abortToIdle(const char* reason) {
  Serial.println(reason);
  cancelArmSequences();
  clearEspWait();
  homePosition();
  sysState = ST_ARM_HOME;
}

void handleEspResponse(const String& response) {
  if (response == "READY" || response == "HOME_OK") {
    espLinked = true;
    if (sysState == ST_IDLE) {
      Serial.println("ESP32 magazine ready.");
    }
    return;
  }

  if (response == "ERROR") {
    abortToIdle("ESP32 ERROR — magazine move failed.");
    return;
  }

  if (response == "DONE" && sysState == ST_ROTATE_MAGAZINE) {
    Serial.print("Magazine at slot ");
    Serial.print(requestedTool);
    Serial.println(" — starting pick...");
    pickActive = true;
    pickStep = 0;
    sysState = ST_PICK_TOOL;
    return;
  }

  if (response == "DONE" && sysState == ST_WAIT_EMPTY_BOX) {
    Serial.println("Magazine at EMPTY BOX (slot 0).");
    Serial.println("Trying pick from empty box (last chance)...");
    retryFromEmptyBox = true;
    pickActive = true;
    pickStep = 0;
    sysState = ST_PICK_TOOL;
    return;
  }
}

// ==========================================
// RFID
// ==========================================
String formatUid(byte* uid, byte size) {
  String result = "";
  for (byte i = 0; i < size; i++) {
    if (i > 0) result += " ";
    if (uid[i] < 0x10) result += "0";
    result += String(uid[i], HEX);
  }
  result.toUpperCase();
  return result;
}

int toolFromUid(const String& uid) {
  if (uid.equalsIgnoreCase(tool1_UID)) return 1;
  if (uid.equalsIgnoreCase(tool2_UID)) return 2;
  if (uid.equalsIgnoreCase(tool3_UID)) return 3;
  return 0;
}

int pollRfid() {
  if (!mfrc522.PICC_IsNewCardPresent()) return -1;
  if (!mfrc522.PICC_ReadCardSerial()) return -1;

  String uid = formatUid(mfrc522.uid.uidByte, mfrc522.uid.size);
  int tool = toolFromUid(uid);
  Serial.print("RFID: ");
  Serial.println(uid);
  mfrc522.PICC_HaltA();
  return tool == 0 ? 0 : tool;
}

// ==========================================
// BUTTONS
// ==========================================
bool buttonPressed(int pin, bool &lastState) {
  bool reading = digitalRead(pin);
  bool pressed = (reading == LOW && lastState == HIGH);
  lastState = reading;
  return pressed;
}

int pollButtons() {
  if (buttonPressed(BTN1_PIN, btn1Last)) return 1;
  if (buttonPressed(BTN2_PIN, btn2Last)) return 2;
  if (buttonPressed(BTN3_PIN, btn3Last)) return 3;
  return 0;
}

// ==========================================
// WORKFLOW
// ==========================================
void startDropSequence() {
  Serial.println("RFID OK — correct tool! Moving to place...");
  dropActive = true;
  dropStep = 0;
  sysState = ST_PLACE_TOOL;
}

void startToolRequest(int tool) {
  if (sysState != ST_IDLE) return;
  if (tool < 1 || tool > 3) return;

  if (!espLinked) {
    Serial.println("ESP32 not linked! Check UART wiring.");
    return;
  }

  requestedTool = tool;
  rfidVerifyStartMs = 0;
  retryFromEmptyBox = false;

  Serial.print("TOOL ");
  Serial.print(requestedTool);
  Serial.println(" requested — rotating magazine...");

  sendRotate(requestedTool);
  sysState = ST_ROTATE_MAGAZINE;
}

void finishAllEmpty() {
  holderStatus = 0;
  retryFromEmptyBox = false;
  Serial.println("EMPTY BOX also empty — no tool available.");
  cancelArmSequences();
  homePosition();
  sysState = ST_ARM_HOME;
}

void finishEmptySlot() {
  if (retryFromEmptyBox) {
    finishAllEmpty();
    return;
  }

  holderStatus = 0;
  Serial.print("SLOT ");
  Serial.print(requestedTool);
  Serial.println(" EMPTY — no tool in 10 sec");
  Serial.println("Moving arm home, then magazine to EMPTY BOX...");
  cancelArmSequences();
  homePosition();
  sysState = ST_GOTO_EMPTY_BOX;
}

void finishWrongTool(int found) {
  holderStatus = found;
  retryFromEmptyBox = false;
  Serial.print("WRONG TOOL in slot ");
  Serial.print(requestedTool);
  Serial.print(" (got tool ");
  Serial.print(found);
  Serial.println(") — returning to magazine");
  emptyReturnActive = true;
  emptyReturnStep = 0;
  sysState = ST_EMPTY_RETURN;
}

void processStateMachine() {
  if (espWaitStartMs > 0 && millis() - espWaitStartMs > ESP_WAIT_TIMEOUT_MS) {
    abortToIdle("ESP32 timeout — check TX9->ESP16, RX8<-ESP17, GND.");
    return;
  }

  switch (sysState) {
    case ST_IDLE:
    case ST_ROTATE_MAGAZINE:
      break;

    case ST_PICK_TOOL:
      if (!pickActive) {
        if (retryFromEmptyBox) {
          Serial.println("Empty box pick done — RFID verify (10 sec)...");
        } else {
          Serial.println("Pick done — RFID verify (10 sec)...");
        }
        moveToVerifyPose();
        rfidVerifyStartMs = millis();
        lastRfidPollMs = 0;
        sysState = ST_RFID_VERIFY;
      }
      break;

    case ST_RFID_VERIFY:
      if (millis() - lastRfidPollMs < 200) break;
      lastRfidPollMs = millis();

      {
        int found = pollRfid();

        if (found == requestedTool) {
          holderStatus = found;
          retryFromEmptyBox = false;
          startDropSequence();
          return;
        }

        if (found > 0) {
          retryFromEmptyBox = false;
          finishWrongTool(found);
          return;
        }

        if (millis() - rfidVerifyStartMs >= RFID_VERIFY_TIMEOUT_MS) {
          finishEmptySlot();
        }
      }
      break;

    case ST_PLACE_TOOL:
      if (!dropActive) {
        Serial.println("Tool placed. Arm homing...");
        homePosition();
        sysState = ST_ARM_HOME;
      }
      break;

    case ST_EMPTY_RETURN:
      if (!emptyReturnActive) {
        homePosition();
        sysState = ST_ARM_HOME;
      }
      break;

    case ST_GOTO_EMPTY_BOX:
      if (atTarget()) {
        sendRotateEmptyBox();
        sysState = ST_WAIT_EMPTY_BOX;
      }
      break;

    case ST_WAIT_EMPTY_BOX:
      break;

    case ST_ARM_HOME:
      if (atTarget()) {
        sysState = ST_IDLE;
        Serial.println("IDLE — ready for next button.");
      }
      break;

    default:
      break;
  }
}

// ==========================================
// SETUP
// ==========================================
void setup() {
  Serial.begin(9600);
  espSerial.begin(9600);

  pinMode(BTN1_PIN, INPUT_PULLUP);
  pinMode(BTN2_PIN, INPUT_PULLUP);
  pinMode(BTN3_PIN, INPUT_PULLUP);

  pwm.begin();
  pwm.setPWMFreq(50);
  delay(500);

  setTarget(90, 90, 90, 90);
  for (int i = 0; i < 4; i++) writeServo(i, 90);

  SPI.begin();
  mfrc522.PCD_Init();

  delay(500);
  espLinked = linkEsp32();

  Serial.println("=================================");
  Serial.println(" Tool Magazine + 4DOF Arm");
  Serial.println("=================================");
  if (espLinked) {
    Serial.println("ESP32 linked OK.");
  } else {
    Serial.println("WARNING: ESP32 not linked!");
    Serial.println("  Arduino TX 9  -> ESP32 GPIO 16");
    Serial.println("  Arduino RX 8  -> ESP32 GPIO 17");
    Serial.println("  Common GND");
  }
  Serial.println("BTN1=Tool1  BTN2=Tool2  BTN3=Tool3");
  Serial.println("Flow: ROTATE -> PICK -> RFID -> PLACE");
  Serial.println("Empty slot -> EMPTY BOX -> pick retry -> IDLE if still empty");
  Serial.println("State: IDLE");
}

// ==========================================
// LOOP
// ==========================================
void loop() {
  updateMotion();

  String line;
  while (readEspLine(line)) {
    handleEspResponse(line);
  }

  if (!espLinked && sysState == ST_IDLE) {
    static unsigned long lastTry = 0;
    if (millis() - lastTry > 3000) {
      sendEspCommand("HOME");
      lastTry = millis();
    }
  }

  if (sysState != ST_IDLE) {
    processStateMachine();
  } else {
    int btn = pollButtons();
    if (btn > 0) startToolRequest(btn);
  }

  if (pickActive) doPick();
  if (dropActive) doDrop();
  if (emptyReturnActive) doEmptyReturn();
}
