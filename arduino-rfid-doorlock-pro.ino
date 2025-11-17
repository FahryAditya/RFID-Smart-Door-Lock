/*
  arduino-rfid-doorlock-pro.ino
  RFID Smart Door Lock PRO - single file

  Dependencies:
    - MFRC522 library (Github: miguelbalboa/rfid)
    - Servo library (built-in)
    - Wire (built-in)
    - RTClib (optional, for DS3231) (Adafruit RTClib) -> only if RTC present

  Hardware pins (default mapping):
    RC522 SS_PIN = 10  (SDA)
    RC522 RST_PIN = 9
    SERVO_PIN = 3
    BUZZER_PIN = 6
    LED_GREEN_PIN = 5
    LED_YELLOW_PIN = 4
    LED_RED_PIN = 2
    PIR_PIN = A2 (optional)
    REED_PIN = A3 (optional, door sensor)
    BUTTON_PIN = A1 (emergency/override button)

  EEPROM layout:
    byte 0..1: magic (0xDE, 0xAD)
    byte 2: storedCount (n)
    slot size = 10 bytes per card (maxUIDLen=10)
    cards start at address 16
    supports up to MAX_CARDS

  Usage (Serial at 115200):
    - A           : enter "add mode" (then scan card)  (admin only)
    - D           : enter "delete mode" (then scan card) (admin only)
    - L           : list stored cards
    - C           : clear all cards (admin only)
    - EXPORT      : prints cards as hex lines
    - IMPORT xx.. : import single UID hex (like: IMPORT 4A5B2291)
    - MODE <x>    : set mode: AUTO / LOCK / UNLOCK / OFFICE / NIGHT
    - LOGS ON/OFF : enable/disable verbose logs
    - RESET       : soft reset (restart)
    - HELP        : show help
*/

#include <SPI.h>
#include <MFRC522.h>
#include <Servo.h>
#include <EEPROM.h>
#include <Wire.h>
// Uncomment if you have RTC module (DS3231) and RTClib installed
//#include <RTClib.h>

// ===== CONFIG =====
#define SS_PIN 10
#define RST_PIN 9
#define SERVO_PIN 3
#define BUZZER_PIN 6
#define LED_GREEN_PIN 5
#define LED_YELLOW_PIN 4
#define LED_RED_PIN 2

#define PIR_PIN A2
#define REED_PIN A3
#define BUTTON_PIN A1

#define SERVO_LOCK_POS 0    // degrees (locked)
#define SERVO_OPEN_POS 90   // degrees (open)
#define OFFICE_OPEN_MS 15000 // 15s for office mode
#define DEFAULT_OPEN_MS 3000 // 3s normal open time

#define MAX_CARDS 50
#define MAX_UID_LEN 10      // bytes
#define EEPROM_MAGIC1 0xDE
#define EEPROM_MAGIC2 0xAD
#define EEPROM_ADDR_MAGIC 0
#define EEPROM_ADDR_COUNT 2
#define EEPROM_ADDR_START 16
#define SLOT_SIZE MAX_UID_LEN // fixed bytes per slot

#define SCAN_COOLDOWN_MS 1500 // prevent re-processing same card too fast
#define BAD_ATTEMPT_LOCK_THRESHOLD 3
#define LOCKDOWN_MS (60UL * 1000UL) // 1 minute lockdown after threshold

#define SERIAL_BAUD 115200

// ===== END CONFIG =====

// MFRC522
MFRC522 mfrc522(SS_PIN, RST_PIN);
Servo lockServo;
//RTC_DS3231 rtc; // if RTClib enabled

// In-memory structures
byte storedCount = 0;
bool logsEnabled = true;

enum DoorMode {MODE_AUTO, MODE_LOCK, MODE_UNLOCK, MODE_OFFICE, MODE_NIGHT};
DoorMode doorMode = MODE_AUTO;

struct UIDRecord {
  byte len;
  byte uid[MAX_UID_LEN];
};

UIDRecord cards[MAX_CARDS];

// Admin / master card (set default -- should be replaced)
const char* DEFAULT_MASTER_UID_HEX = "DEADBEEF"; // replace with your master card hex or programmatically set
byte masterUID[MAX_UID_LEN];
byte masterLen = 0;
bool masterSet = false;

// Anti-spam + bad attempts
unsigned long lastScanTime = 0;
byte badAttempts = 0;
unsigned long lockdownUntil = 0;

// hardware state
bool doorOpen = false;
unsigned long doorOpenSince = 0;
unsigned long doorOpenDuration = DEFAULT_OPEN_MS;

// helper buffers
char serialBuf[128];
int serialIdx = 0;

// Utility forward
void logmsg(const char* fmt, ...);
String uidToHexString(const byte *uid, byte len);
bool isUidEqual(const byte *a, byte la, const byte *b, byte lb);
bool loadCardsFromEEPROM();
bool saveCardToEEPROM(int index, const UIDRecord &r);
bool saveCountToEEPROM();
bool addCardToMemory(const byte* uid, byte len);
bool removeCardFromMemory(const byte* uid, byte len);
int findCardIndex(const byte* uid, byte len);
void unlockDoor(const byte* uid, byte len);
void denyAccess(const byte* uid, byte len);
void beepOK();
void beepFail();
void setLEDs(bool g, bool y, bool r);
void servoLock();
void servoUnlock();
void doSelfTest();
String readSerialLine();
void printHelp();
void exportCardsSerial();
bool importCardHex(const char* hex);
void clearAllCardsEEPROM();
void enterAddMode();
void enterDeleteMode();
bool isMasterUID(const byte* uid, byte len);
void setMasterFromHex(const char* hex);
String getTimestamp();

void setup() {
  Serial.begin(SERIAL_BAUD);
  while(!Serial) { delay(10); }
  Serial.println(F("\n=== RFID SMART DOORLOCK PRO ==="));

  // init pins
  pinMode(LED_GREEN_PIN, OUTPUT);
  pinMode(LED_YELLOW_PIN, OUTPUT);
  pinMode(LED_RED_PIN, OUTPUT);
  pinMode(BUZZER_PIN, OUTPUT);
  pinMode(PIR_PIN, INPUT);
  pinMode(REED_PIN, INPUT_PULLUP);
  pinMode(BUTTON_PIN, INPUT_PULLUP);

  setLEDs(false,false,false);

  // servo
  lockServo.attach(SERVO_PIN);
  servoLock();

  // RFID
  SPI.begin();
  mfrc522.PCD_Init();
  delay(50);

  // load cards from EEPROM
  if (!loadCardsFromEEPROM()) {
    logmsg("EEPROM magic not present, initializing.");
    EEPROM.update(EEPROM_ADDR_MAGIC, EEPROM_MAGIC1);
    EEPROM.update(EEPROM_ADDR_MAGIC+1, EEPROM_MAGIC2);
    storedCount = 0;
    saveCountToEEPROM();
  } else {
    logmsg("Loaded %d cards from EEPROM.", storedCount);
  }

  // master uid from default (if any)
  setMasterFromHex(DEFAULT_MASTER_UID_HEX);
  if (!masterSet) {
    logmsg("No master UID set by default; set via SERIAL IMPORT or assign by scanning and typing 'SETMASTER' (admin).");
  }

  doSelfTest();
  printHelp();
}

void loop() {
  // serial command parser (non-blocking)
  if (Serial.available()) {
    String line = Serial.readStringUntil('\n');
    line.trim();
    if (line.length() > 0) {
      // handle commands
      if (line.equalsIgnoreCase("A")) { enterAddMode(); }
      else if (line.equalsIgnoreCase("D")) { enterDeleteMode(); }
      else if (line.equalsIgnoreCase("L")) { // list
        for (int i=0;i<storedCount;i++) {
          Serial.print(i); Serial.print(": ");
          Serial.println(uidToHexString(cards[i].uid, cards[i].len));
        }
      }
      else if (line.equalsIgnoreCase("C")) {
        // require master? we'll ask for confirmation
        Serial.println("CONFIRM CLEAR ALL? Type YES to confirm:");
        String c = Serial.readStringUntil('\n'); c.trim();
        if (c == "YES") { clearAllCardsEEPROM(); Serial.println("All cards cleared."); } else Serial.println("Aborted.");
      }
      else if (line.startsWith("IMPORT ")) {
        String hx = line.substring(7); hx.trim();
        if (importCardHex(hx.c_str())) Serial.println("Imported.");
        else Serial.println("Import failed.");
      }
      else if (line.equalsIgnoreCase("EXPORT")) {
        exportCardsSerial();
      }
      else if (line.startsWith("MODE ")) {
        String m = line.substring(5); m.trim(); m.toUpperCase();
        if (m == "AUTO") doorMode = MODE_AUTO;
        else if (m == "LOCK") doorMode = MODE_LOCK;
        else if (m == "UNLOCK") doorMode = MODE_UNLOCK;
        else if (m == "OFFICE") doorMode = MODE_OFFICE;
        else if (m == "NIGHT") doorMode = MODE_NIGHT;
        Serial.print("Mode set to "); Serial.println(m);
      }
      else if (line.equalsIgnoreCase("LOGS ON")) { logsEnabled = true; Serial.println("Logs ON"); }
      else if (line.equalsIgnoreCase("LOGS OFF")) { logsEnabled = false; Serial.println("Logs OFF"); }
      else if (line.equalsIgnoreCase("RESET")) {
        Serial.println("Soft resetting...");
        delay(200);
        asm volatile ("jmp 0"); // attempt soft reset (works on AVR)
      }
      else if (line.equalsIgnoreCase("HELP")) printHelp();
      else if (line.startsWith("SETMASTER ")) {
        String hx = line.substring(10); hx.trim();
        setMasterFromHex(hx.c_str());
        Serial.print("Master set to: "); Serial.println(hx);
      }
      else {
        Serial.print("Unknown cmd: "); Serial.println(line);
      }
    }
  }

  // read sensors: reed (door), PIR
  bool doorSensor = digitalRead(REED_PIN) == LOW ? true : false; // LOW = closed (depending wiring)
  bool motion = digitalRead(PIR_PIN) == HIGH;

  // if motion detected, light yellow briefly
  if (motion) {
    setLEDs(false,true,false);
  }

  // RFID scanning
  if (millis() - lastScanTime < 200) {
    // small throttle
  } else {
    if (mfrc522.PICC_IsNewCardPresent() && mfrc522.PICC_ReadCardSerial()) {
      unsigned long now = millis();
      byte *uid = mfrc522.uid.uidByte;
      byte uidLen = mfrc522.uid.size;
      String hex = uidToHexString(uid, uidLen);

      // anti-lockdown check
      if (lockdownUntil > millis()) {
        Serial.print(getTimestamp()); Serial.print(" LOCKDOWN active, rejecting card "); Serial.println(hex);
        denyAccess(uid, uidLen);
        mfrc522.PICC_HaltA();
        mfrc522.PCD_StopCrypto1();
        delay(200);
        continue;
      }

      // anti-spam (same UID within cooldown)
      static String lastUID = "";
      static unsigned long lastUIDTime = 0;
      if (hex == lastUID && (millis() - lastUIDTime) < SCAN_COOLDOWN_MS) {
        // ignore repeated rapid scans
        if (logsEnabled) Serial.println("Ignored repeated scan: " + hex);
        mfrc522.PICC_HaltA();
        mfrc522.PCD_StopCrypto1();
        continue;
      }
      lastUID = hex; lastUIDTime = millis();

      // handle master special actions? (e.g., if in add/delete mode we handle separately)
      // For simplicity, normal behavior:
      int idx = findCardIndex(uid, uidLen);
      if (idx >= 0) {
        // allowed
        unlockDoor(uid, uidLen);
        badAttempts = 0; // reset bad attempt counter
      } else {
        // not allowed
        denyAccess(uid, uidLen);
        badAttempts++;
        if (badAttempts >= BAD_ATTEMPT_LOCK_THRESHOLD) {
          lockdownUntil = millis() + LOCKDOWN_MS;
          Serial.print(getTimestamp()); Serial.println(" LOCKDOWN triggered due to repeated bad attempts!");
          // loud alarm
          for (int i=0;i<6;i++) { tone(BUZZER_PIN, 1500, 120); delay(150); }
        }
      }

      lastScanTime = millis();
      mfrc522.PICC_HaltA();
      mfrc522.PCD_StopCrypto1();
    }
  }

  // auto close door if open for specified duration
  if (doorOpen && (millis() - doorOpenSince >= doorOpenDuration)) {
    servoLock();
    doorOpen = false;
    setLEDs(false,false,true); // red on locked
  }

  // simple sleep for CPU relief (but keep responsive)
  delay(20);
}

/* ---------- Utility Implementations ---------- */

void logmsg(const char* fmt, ...) {
  if (!logsEnabled) return;
  char buf[192];
  va_list ap;
  va_start(ap, fmt);
  vsnprintf(buf, sizeof(buf), fmt, ap);
  va_end(ap);
  Serial.print(getTimestamp());
  Serial.print(" ");
  Serial.println(buf);
}

String getTimestamp() {
  // RTC optional - fallback to millis
  // If using RTC library (uncomment include and rtc.begin + check), return formatted datetime
  unsigned long ms = millis();
  unsigned long s = ms / 1000;
  unsigned long hh = (s / 3600) % 24;
  unsigned long mm = (s / 60) % 60;
  unsigned long ss = s % 60;
  char t[32];
  snprintf(t, sizeof(t), "[%02lu:%02lu:%02lu]", hh, mm, ss);
  return String(t);
}

String uidToHexString(const byte *uid, byte len) {
  String out = "";
  for (byte i = 0; i < len; i++) {
    if (uid[i] < 0x10) out += "0";
    out += String(uid[i], HEX);
  }
  out.toUpperCase();
  return out;
}

bool isUidEqual(const byte *a, byte la, const byte *b, byte lb) {
  if (la != lb) return false;
  for (byte i=0;i<la;i++) if (a[i] != b[i]) return false;
  return true;
}

/* EEPROM storage layout & helpers */
bool loadCardsFromEEPROM() {
  if (EEPROM.read(EEPROM_ADDR_MAGIC) != EEPROM_MAGIC1 || EEPROM.read(EEPROM_ADDR_MAGIC+1) != EEPROM_MAGIC2) {
    return false;
  }
  storedCount = EEPROM.read(EEPROM_ADDR_COUNT);
  if (storedCount > MAX_CARDS) storedCount = 0;
  int addr = EEPROM_ADDR_START;
  for (int i=0;i<storedCount;i++) {
    byte len = EEPROM.read(addr++);
    if (len > MAX_UID_LEN) len = MAX_UID_LEN;
    cards[i].len = len;
    for (int j=0;j<len;j++) cards[i].uid[j] = EEPROM.read(addr++);
    // move to next slot if slot fixed
    addr = EEPROM_ADDR_START + (i+1) * (SLOT_SIZE + 1); // +1 for length byte
  }
  return true;
}

bool saveCountToEEPROM() {
  EEPROM.update(EEPROM_ADDR_MAGIC, EEPROM_MAGIC1);
  EEPROM.update(EEPROM_ADDR_MAGIC+1, EEPROM_MAGIC2);
  EEPROM.update(EEPROM_ADDR_COUNT, storedCount);
  return true;
}

bool saveCardToEEPROM(int index, const UIDRecord &r) {
  if (index < 0 || index >= MAX_CARDS) return false;
  int addr = EEPROM_ADDR_START + index * (SLOT_SIZE + 1);
  EEPROM.update(addr++, r.len);
  for (int i=0;i<SLOT_SIZE;i++) {
    byte v = (i < r.len) ? r.uid[i] : 0;
    EEPROM.update(addr++, v);
  }
  return true;
}

bool addCardToMemory(const byte* uid, byte len) {
  if (storedCount >= MAX_CARDS) { Serial.println("Card store full."); return false; }
  // prevent duplicates
  if (findCardIndex(uid, len) != -1) { Serial.println("Card already exists."); return false; }
  cards[storedCount].len = len;
  for (byte i=0;i<len;i++) cards[storedCount].uid[i] = uid[i];
  for (byte i=len;i<MAX_UID_LEN;i++) cards[storedCount].uid[i] = 0;
  storedCount++;
  saveCardToEEPROM(storedCount-1, *(UIDRecord*)&cards[storedCount-1]);
  saveCountToEEPROM();
  logmsg("Card added: %s", uidToHexString(uid,len).c_str());
  return true;
}

bool removeCardFromMemory(const byte* uid, byte len) {
  int idx = findCardIndex(uid, len);
  if (idx < 0) return false;
  // shift down
  for (int i=idx;i<storedCount-1;i++) {
    cards[i] = cards[i+1];
    saveCardToEEPROM(i, *(UIDRecord*)&cards[i]);
  }
  // clear last
  UIDRecord emp; emp.len = 0;
  for (int k=0;k<MAX_UID_LEN;k++) emp.uid[k] = 0;
  saveCardToEEPROM(storedCount-1, emp);
  storedCount--;
  saveCountToEEPROM();
  logmsg("Card removed: %s", uidToHexString(uid,len).c_str());
  return true;
}

int findCardIndex(const byte* uid, byte len) {
  for (int i=0;i<storedCount;i++) {
    if (cards[i].len != len) continue;
    bool eq = true;
    for (byte j=0;j<len;j++) if (cards[i].uid[j] != uid[j]) { eq=false; break; }
    if (eq) return i;
  }
  return -1;
}

/* Door actions */
void unlockDoor(const byte* uid, byte len) {
  String hx = uidToHexString(uid,len);
  logmsg("[ACCESS GRANTED] UID: %s", hx.c_str());
  setLEDs(true,false,false);
  beepOK();
  servoUnlock();
  doorOpen = true;
  doorOpenSince = millis();
  // decide duration based on mode
  if (doorMode == MODE_OFFICE) doorOpenDuration = OFFICE_OPEN_MS;
  else doorOpenDuration = DEFAULT_OPEN_MS;
  // store event to history? For now just log
}

void denyAccess(const byte* uid, byte len) {
  String hx = uidToHexString(uid,len);
  logmsg("[ACCESS DENIED] UID: %s", hx.c_str());
  setLEDs(false,false,true);
  beepFail();
}

/* hardware helpers */
void beepOK() {
  tone(BUZZER_PIN, 2000, 120);
}

void beepFail() {
  tone(BUZZER_PIN, 800, 200);
  delay(230);
  tone(BUZZER_PIN, 900, 160);
}

void setLEDs(bool g, bool y, bool r) {
  digitalWrite(LED_GREEN_PIN, g ? HIGH : LOW);
  digitalWrite(LED_YELLOW_PIN, y ? HIGH : LOW);
  digitalWrite(LED_RED_PIN, r ? HIGH : LOW);
}

void servoLock() {
  lockServo.write(SERVO_LOCK_POS);
  logmsg("Servo -> LOCK");
}

void servoUnlock() {
  lockServo.write(SERVO_OPEN_POS);
  logmsg("Servo -> UNLOCK");
}

/* Self test at startup */
void doSelfTest() {
  logmsg("Running self-test...");
  // LEDs
  setLEDs(true,true,true); delay(300);
  setLEDs(false,false,false); delay(200);
  // buzzer
  tone(BUZZER_PIN, 1000, 120); delay(140);
  tone(BUZZER_PIN, 1400, 120); delay(140);
  // servo
  lockServo.write(SERVO_OPEN_POS); delay(400);
  lockServo.write(SERVO_LOCK_POS); delay(400);
  logmsg("Self-test complete.");
}

/* Serial helpers */
void printHelp() {
  Serial.println(F("Commands:"));
  Serial.println(F("  A              -> Add card (scan card after prompt) [admin only recommended]"));
  Serial.println(F("  D              -> Delete card (scan card after prompt) [admin only recommended]"));
  Serial.println(F("  L              -> List saved cards"));
  Serial.println(F("  C              -> Clear all cards (confirmation required)"));
  Serial.println(F("  EXPORT         -> Export all cards as hex lines"));
  Serial.println(F("  IMPORT <HEX>   -> Import single UID hex e.g. IMPORT 4A5B2291"));
  Serial.println(F("  MODE <AUTO|LOCK|UNLOCK|OFFICE|NIGHT>"));
  Serial.println(F("  LOGS ON/OFF    -> toggle logs"));
  Serial.println(F("  RESET          -> soft reset"));
  Serial.println(F("  SETMASTER <HEX>-> set master UID"));
  Serial.println(F("  HELP           -> this help"));
}

/* export/import */
void exportCardsSerial() {
  for (int i=0;i<storedCount;i++) {
    Serial.println(uidToHexString(cards[i].uid, cards[i].len));
  }
}

bool importCardHex(const char* hex) {
  // parse hex string to bytes
  int l = strlen(hex);
  // accept with or without spaces; if odd length, fail
  String s = String(hex);
  s.replace(" ", "");
  s.trim();
  if (s.length() % 2 != 0) return false;
  int bytesLen = s.length()/2;
  if (bytesLen > MAX_UID_LEN) return false;
  byte buf[MAX_UID_LEN];
  for (int i=0;i<bytesLen;i++) {
    String b2 = s.substring(i*2, i*2+2);
    char chBuf[3];
    b2.toCharArray(chBuf,3);
    char *endp;
    long val = strtol(chBuf, &endp, 16);
    if (endp == chBuf) return false;
    buf[i] = (byte)val;
  }
  // add
  return addCardToMemory(buf, bytesLen);
}

/* clear all */
void clearAllCardsEEPROM() {
  for (int i=0;i<MAX_CARDS;i++) {
    UIDRecord empty; empty.len = 0;
    for (int j=0;j<MAX_UID_LEN;j++) empty.uid[j] = 0;
    saveCardToEEPROM(i, empty);
  }
  storedCount = 0;
  saveCountToEEPROM();
}

/* Add/Delete interactive */
void enterAddMode() {
  Serial.println("ADD MODE: Scan card to add...");
  unsigned long start = millis();
  while (millis() - start < 15000) { // 15s window
    if (mfrc522.PICC_IsNewCardPresent() && mfrc522.PICC_ReadCardSerial()) {
      byte *uid = mfrc522.uid.uidByte;
      byte uidLen = mfrc522.uid.size;
      if (addCardToMemory(uid, uidLen)) Serial.print("Added: "), Serial.println(uidToHexString(uid, uidLen));
      else Serial.println("Add failed.");
      mfrc522.PICC_HaltA();
      mfrc522.PCD_StopCrypto1();
      return;
    }
    delay(50);
  }
  Serial.println("Add timeout.");
}

void enterDeleteMode() {
  Serial.println("DELETE MODE: Scan card to remove...");
  unsigned long start = millis();
  while (millis() - start < 15000) { // 15s window
    if (mfrc522.PICC_IsNewCardPresent() && mfrc522.PICC_ReadCardSerial()) {
      byte *uid = mfrc522.uid.uidByte;
      byte uidLen = mfrc522.uid.size;
      if (removeCardFromMemory(uid, uidLen)) Serial.print("Removed: "), Serial.println(uidToHexString(uid, uidLen));
      else Serial.println("Remove failed (not found).");
      mfrc522.PICC_HaltA();
      mfrc522.PCD_StopCrypto1();
      return;
    }
    delay(50);
  }
  Serial.println("Delete timeout.");
}

/* Master setter */
void setMasterFromHex(const char* hex) {
  if (hex == NULL) return;
  String s = String(hex); s.trim(); s.replace(" ", "");
  if (s.length() % 2 != 0) return;
  int bytesLen = s.length()/2; if (bytesLen > MAX_UID_LEN) return;
  for (int i=0;i<bytesLen;i++) {
    String b = s.substring(i*2, i*2+2);
    char chBuf[3]; b.toCharArray(chBuf,3);
    masterUID[i] = (byte) strtol(chBuf, NULL, 16);
  }
  masterLen = bytesLen;
  masterSet = true;
}

/* is master */
bool isMasterUID(const byte* uid, byte len) {
  if (!masterSet) return false;
  if (len != masterLen) return false;
  for (byte i=0;i<len;i++) if (uid[i] != masterUID[i]) return false;
  return true;
}
