/*
   DERN2153 Microcontroller - Final Report Code
   Project : Occupancy-Based Energy-Saving and Pet-Friendly Security
             System for a Home Bedroom
   Board   : ESP32 DevKit V1 (Wokwi simulation)
   Group   : Law Yee Theng (D122510290)
             Mursyid Bin Mohd Sabri (D122510254)
             Muhammad Waliyuddin Bin Rohanamizam (D122510071)
             Nur Kamaliah Aqeelah Binti Roslan (D122510035)

   Interfaces & Peripherals:
     - I2C (SDA = GPIO21, SCL = GPIO22, addr 0x27): 20x4 LCD status display
     - UART (115200 baud): Serial Monitor command interface & telemetry log
     - WiFi + Blynk IoT Cloud: Remote monitoring, mode switching, and alerts
     - Sensors & Actuators: DHT22, LDR, PIR, HC-SR04 (ceiling-mounted),
       pushbutton, LED, relay (fan), servo (window), and piezo buzzer

   Operating Modes:
     - HOME   : Automatic energy-saving control of light, fan, and window
     - AWAY   : Pet-friendly security mode (alarm only when PIR AND
              ceiling ultrasonic indicate a tall person/intruder)
     - MANUAL : Disables automatic control; user drives outputs via UART/Blynk
*/

// Blynk IoT Cloud credentials and template configuration
#define BLYNK_TEMPLATE_ID   "TMPL6aO-kpjv3"
#define BLYNK_TEMPLATE_NAME "SmartHome"
#define BLYNK_AUTH_TOKEN    "8FQIuFVerkCdK5eUWK9Xg5Bp2avVl8NX"

// Core and peripheral libraries
#include <Wire.h>              // I2C bus driver for LCD backpack
#include <LiquidCrystal_I2C.h> // 20x4 character LCD over I2C
#include <DHT.h>               // DHT22 digital temperature/humidity sensor
#include <ESP32Servo.h>        // PWM servo control compatible with ESP32
#include <WiFi.h>              // ESP32 station WiFi connectivity
#include <BlynkSimpleEsp32.h>  // Blynk IoT client for ESP32

// GPIO pin assignments
#define DHT_PIN    4   // DHT22 single-wire data pin
#define LDR_PIN    34  // Analog input (ADC1) for ambient light level
#define PIR_PIN    27  // Digital input from PIR motion sensor
#define BTN_PIN    26  // Pushbutton input (active-LOW with internal pull-up)
#define LED_PIN    25  // Room light indicator/actuator output
#define RELAY_PIN  32  // Relay control output for bedroom fan
#define SERVO_PIN  18  // Servo PWM signal pin for window mechanism
#define BUZZER_PIN 19  // Piezo buzzer output for security alarm
#define TRIG_PIN   13  // HC-SR04 ultrasonic trigger output
#define ECHO_PIN   14  // HC-SR04 ultrasonic echo input

#define DHT_TYPE DHT22 // Specify DHT22 sensor variant

// System operating mode constants
#define MODE_HOME   0  // Automated occupancy + environment control
#define MODE_AWAY   1  // Intruder detection mode (filters out short pets)
#define MODE_MANUAL 2  // Direct manual control via Serial Monitor or Blynk

// Wokwi simulated open WiFi network credentials
char ssid[] = "Wokwi-GUEST";
char pass[] = "";

// Thresholds and timing constants (all intervals in milliseconds unless noted)
const int   DARK_LIMIT        = 2000; // ADC reading above this threshold is treated as dark
const float FAN_TEMP          = 30.0; // Temperature (C) at or above which fan turns ON in HOME mode
const float WINDOW_TEMP       = 35.0; // Temperature (C) at or above which window opens in HOME mode

// Ceiling-mounted ultrasonic geometry for pet vs. human discrimination
const int CEILING_HEIGHT      = 250;  // Mounting height from ceiling sensor to floor (cm)
const int MIN_PERSON_HEIGHT   = 120;  // Minimum height (cm) to classify object as a person
const int PERSON_DIST         = CEILING_HEIGHT - MIN_PERSON_HEIGHT; // 130 cm distance threshold
const int MIN_VALID_DIST      = 20;   // Discard readings below 20 cm as sensor/mounting noise

const unsigned long EMPTY_DELAY    = 10000; // Room marked unoccupied after 10 s without PIR motion
const unsigned long DHT_INTERVAL   = 2000;  // Minimum 2 s sampling interval for DHT22
const unsigned long LCD_INTERVAL   = 500;   // LCD refresh rate (2 Hz)
const unsigned long BEEP_INTERVAL  = 300;   // Buzzer toggle period during active alarm
const unsigned long BUTTON_DELAY   = 200;   // Debounce window for mode button presses
const unsigned long DIST_INTERVAL  = 100;   // Ultrasonic distance sampling interval
const unsigned long CLOSE_HOLD     = 3000;  // Hold tall-object detection for 3 s to pair with PIR
const long          BLYNK_INTERVAL = 2000;  // Periodic cloud telemetry upload interval

// Hardware and service instances
LiquidCrystal_I2C lcd(0x27, 20, 4); // I2C address 0x27, 20 columns by 4 rows
DHT dht(DHT_PIN, DHT_TYPE);         // DHT22 sensor instance
Servo windowServo;                  // Window actuator servo instance
BlynkTimer timer;                   // Non-blocking timer for periodic Blynk tasks

// Active system mode (starts in HOME mode on boot)
int mode = MODE_HOME;

// Latest sensor readings and occupancy state
float temperature   = 25.0; // Ambient temperature in degrees Celsius
float humidity      = 50.0; // Relative humidity percentage
int   ldrValue      = 0;    // Raw ADC light reading (0-4095 on ESP32)
int   pirState      = LOW;  // Current digital state of PIR sensor
int   distanceCm    = 999;  // Measured distance in cm (999 indicates out-of-range / no echo)
bool  personPresent = false;// True while room is considered occupied in HOME mode

// Actuator and alarm state flags
bool lightOn    = false; // Room light state
bool fanOn      = false; // Fan relay state
bool windowOpen = false; // Desired window position (true = open, false = closed)
bool lastWindow = false; // Tracks last commanded servo position to avoid redundant writes
bool alarmOn    = false; // True when AWAY mode security alarm is triggered
bool buzzerOn   = false; // Tracks alternating ON/OFF state of buzzer tone

// Button debounce state
int lastButtonState = HIGH; // INPUT_PULLUP reads HIGH when button is unpressed

// Timestamps (from millis()) used for non-blocking scheduling and timeouts
unsigned long lastMotionTime = 0; // Last timestamp when PIR detected motion
unsigned long lastDhtTime    = 0; // Last DHT22 read timestamp
unsigned long lastLcdTime    = 0; // Last LCD refresh timestamp
unsigned long lastBeepTime   = 0; // Last buzzer state toggle timestamp
unsigned long lastButtonTime = 0; // Last accepted button press timestamp
unsigned long lastDistTime   = 0; // Last ultrasonic measurement timestamp
unsigned long lastCloseTime  = 0; // Last timestamp when a tall object (< PERSON_DIST) was seen
unsigned long alarmStartTime = 0; // Timestamp when current alarm sequence started

// ---------------- Sensor Functions ----------------

// Returns true if ambient light reading exceeds DARK_LIMIT
bool isDark() {
  return ldrValue > DARK_LIMIT;
}

// Triggers an ultrasonic pulse and returns distance in cm, or 999 if echo times out
int readDistance() {
  digitalWrite(TRIG_PIN, LOW);
  delayMicroseconds(2);
  digitalWrite(TRIG_PIN, HIGH);
  delayMicroseconds(10); // 10 us trigger pulse required by HC-SR04
  digitalWrite(TRIG_PIN, LOW);

  // 12 ms timeout (~2 m max range) prevents blocking the main loop
  long duration = pulseIn(ECHO_PIN, HIGH, 12000);
  if (duration == 0) return 999; // No echo returned (e.g., open floor at 250 cm)

  // Convert round-trip time (us) to one-way distance (cm) using ~0.034 cm/us speed of sound
  return (int)(duration * 0.034 / 2);
}

// Returns true if a tall object was detected under the ceiling sensor within CLOSE_HOLD
bool closeRecently() {
  return lastCloseTime != 0 && (millis() - lastCloseTime < CLOSE_HOLD);
}

// Polls LDR, PIR, ultrasonic distance, and (throttled) DHT22 sensor
void readSensors() {
  ldrValue = analogRead(LDR_PIN);
  pirState = digitalRead(PIR_PIN);

  // Sample ceiling ultrasonic distance every 100 ms
  if (millis() - lastDistTime >= DIST_INTERVAL) {
    lastDistTime = millis();
    distanceCm = readDistance();

    // A distance between 20 cm and 130 cm from a 250 cm ceiling means an object >= 120 cm tall is below
    if (distanceCm >= MIN_VALID_DIST && distanceCm < PERSON_DIST) {
      lastCloseTime = millis();
    }
  }

  // Read DHT22 every 2 s to respect sensor conversion time
  if (millis() - lastDhtTime >= DHT_INTERVAL) {
    lastDhtTime = millis();
    float t = dht.readTemperature();
    float h = dht.readHumidity();
    if (!isnan(t)) temperature = t; // Keep previous valid reading on NaN error
    if (!isnan(h)) humidity = h;
  }
}

// Updates room occupancy state using PIR motion and EMPTY_DELAY timeout
void checkPerson() {
  if (pirState == HIGH) {
    personPresent = true;
    lastMotionTime = millis();
  }

  // Clear occupancy once no motion has been seen for EMPTY_DELAY ms
  if (personPresent && (millis() - lastMotionTime >= EMPTY_DELAY)) {
    personPresent = false;
  }
}

// Combines PIR motion with recent tall-object detection to ignore pets
bool intruderDetected() {
  return (pirState == HIGH) && closeRecently();
}

// Sends a push alert event to Blynk when an intruder is detected in AWAY mode
void sendAlarm() {
  if (Blynk.connected()) {
    Blynk.logEvent("intruder_alert", "Intruder detected at home!");
  }
}

// ---------------- Control Logic ----------------

// Computes target actuator and alarm states based on current mode and sensor data
void controlDevices() {
  if (mode == MODE_HOME) {
    // Energy-saving rules: light and fan only run when the bedroom is occupied
    lightOn    = personPresent && isDark();
    fanOn      = personPresent && (temperature >= FAN_TEMP);
    windowOpen = (temperature >= WINDOW_TEMP);
    alarmOn    = false;
  }
  else if (mode == MODE_AWAY) {
    // Turn off comfort appliances while away
    lightOn    = false;
    fanOn      = false;
    windowOpen = false;

    // Trigger alarm only when both PIR motion and tall-object ultrasonic criteria are met
    if (intruderDetected() && !alarmOn) {
      alarmOn = true;
      alarmStartTime = millis();
      sendAlarm();
    }

    // Automatically clear alarm once intruder detection is no longer active
    if (alarmOn && !intruderDetected()) {
      alarmOn = false;
    }
  }
  // In MODE_MANUAL, lightOn, fanOn, and windowOpen are controlled via UART or Blynk widgets
}

// ---------------- Output Actuators ----------------

// Drives physical outputs (LED, fan relay, window servo, and buzzer)
void setOutputs() {
  digitalWrite(LED_PIN, lightOn ? HIGH : LOW);
  digitalWrite(RELAY_PIN, fanOn ? HIGH : LOW);

  // Command the servo only when windowOpen changes to reduce jitter and wear
  if (windowOpen != lastWindow) {
    lastWindow = windowOpen;
    windowServo.write(windowOpen ? 90 : 0); // 90 deg = open, 0 deg = closed
  }

  // Non-blocking pulsed 1000 Hz alarm tone while alarmOn is true
  if (alarmOn) {
    if (millis() - lastBeepTime >= BEEP_INTERVAL) {
      lastBeepTime = millis();
      buzzerOn = !buzzerOn;
      if (buzzerOn) {
        tone(BUZZER_PIN, 1000);
      } else {
        noTone(BUZZER_PIN);
      }
    }
  }
  else if (buzzerOn) {
    // Ensure buzzer is silenced immediately when alarm turns off
    buzzerOn = false;
    noTone(BUZZER_PIN);
  }
}

// ---------------- Mode & Button Handling ----------------

// Prints the active mode name to the Serial Monitor
void printMode() {
  if (mode == MODE_HOME) Serial.println("HOME");
  else if (mode == MODE_AWAY) Serial.println("AWAY");
  else Serial.println("MANUAL");
}

// Transitions to a new operating mode and clears any active alarm
void changeMode(int newMode) {
  mode = newMode;
  alarmOn = false;
  Serial.print("Mode changed to ");
  printMode();
}

// Toggles between HOME and AWAY modes on a debounced button press (HIGH -> LOW)
void readButton() {
  int state = digitalRead(BTN_PIN);

  if (state == LOW && lastButtonState == HIGH && (millis() - lastButtonTime > BUTTON_DELAY)) {
    lastButtonTime = millis();
    if (mode == MODE_HOME) {
      changeMode(MODE_AWAY);
    } else {
      changeMode(MODE_HOME);
    }
  }

  lastButtonState = state;
}

// ---------------- UART Serial Interface ----------------

// Prints a formatted snapshot of all sensors, states, and connectivity to Serial Monitor
void printStatus() {
  Serial.println("----- STATUS -----");
  Serial.print("Mode: ");     printMode();
  Serial.print("Person: ");   Serial.println(personPresent ? "YES" : "NO");
  Serial.print("PIR: ");      Serial.println(pirState == HIGH ? "MOTION" : "NONE");
  Serial.print("Temp: ");     Serial.print(temperature, 1); Serial.println(" C");
  Serial.print("Humidity: "); Serial.print(humidity, 0);    Serial.println(" %");
  Serial.print("LDR: ");      Serial.println(ldrValue);
  Serial.print("Distance: "); Serial.print(distanceCm);  Serial.println(" cm");
  Serial.print("Light: ");    Serial.println(lightOn ? "ON" : "OFF");
  Serial.print("Fan: ");      Serial.println(fanOn ? "ON" : "OFF");
  Serial.print("Window: ");   Serial.println(windowOpen ? "OPEN" : "CLOSED");
  Serial.print("Alarm: ");    Serial.println(alarmOn ? "ON" : "OFF");
  Serial.print("Blynk: ");    Serial.println(Blynk.connected() ? "CONNECTED" : "OFFLINE");
  Serial.println("------------------");
}

// Prints supported single-character UART commands
void printHelp() {
  Serial.println("H=Home A=Away M=Manual S=Status X=Stop alarm");
  Serial.println("Manual mode: 1/0=Light on/off F/f=Fan on/off W/w=Window open/close");
}

// Processes single-character commands received over UART
void readSerial() {
  if (Serial.available() > 0) {
    char cmd = Serial.read();

    if (cmd == '\n' || cmd == '\r') return; // Ignore line endings

    Serial.print("Command: ");
    Serial.println(cmd);

    if (cmd == 'H') changeMode(MODE_HOME);
    else if (cmd == 'A') changeMode(MODE_AWAY);
    else if (cmd == 'M') changeMode(MODE_MANUAL);
    else if (cmd == 'S') printStatus();
    else if (cmd == 'X') {
      alarmOn = false;
      Serial.println("Alarm stopped");
    }
    else if (mode == MODE_MANUAL) {
      // Direct device overrides are permitted only in MANUAL mode
      if (cmd == '1') lightOn = true;
      else if (cmd == '0') lightOn = false;
      else if (cmd == 'F') fanOn = true;
      else if (cmd == 'f') fanOn = false;
      else if (cmd == 'W') windowOpen = true;
      else if (cmd == 'w') windowOpen = false;
      else printHelp();
    }
    else {
      Serial.println("Press M for MANUAL mode first");
    }
  }
}

// ---------------- Blynk IoT Handlers ----------------

// Publishes sensor readings, mode, and actuator states to Blynk virtual pins V0-V9
void sendTelemetry() {
  if (!Blynk.connected()) return;

  Blynk.virtualWrite(V0, temperature);
  Blynk.virtualWrite(V1, humidity);
  Blynk.virtualWrite(V2, ldrValue);
  Blynk.virtualWrite(V3, distanceCm);
  Blynk.virtualWrite(V4, mode);
  Blynk.virtualWrite(V5, personPresent ? 1 : 0);
  Blynk.virtualWrite(V6, alarmOn ? 1 : 0);
  Blynk.virtualWrite(V7, lightOn ? 1 : 0);
  Blynk.virtualWrite(V8, fanOn ? 1 : 0);
  Blynk.virtualWrite(V9, windowOpen ? 1 : 0);
}

// Syncs telemetry immediately upon establishing a Blynk Cloud connection
BLYNK_CONNECTED() {
  Serial.println("Blynk connected");
  sendTelemetry();
}

// V4: Remote mode selector (0 = HOME, 1 = AWAY, 2 = MANUAL)
BLYNK_WRITE(V4) {
  int m = param.asInt();
  if (m >= MODE_HOME && m <= MODE_MANUAL && m != mode) {
    changeMode(m);
  }
}

// V7: Remote light switch (active only in MANUAL mode)
BLYNK_WRITE(V7) {
  int v = param.asInt();
  if (mode == MODE_MANUAL) {
    lightOn = (v == 1);
  } else {
    Serial.println("Switch to MANUAL first");
    Blynk.virtualWrite(V7, lightOn ? 1 : 0); // Revert widget state to actual light state
  }
}

// V8: Remote fan switch (active only in MANUAL mode)
BLYNK_WRITE(V8) {
  int v = param.asInt();
  if (mode == MODE_MANUAL) {
    fanOn = (v == 1);
  } else {
    Serial.println("Switch to MANUAL first");
    Blynk.virtualWrite(V8, fanOn ? 1 : 0); // Revert widget state to actual fan state
  }
}

// V9: Remote window switch (active only in MANUAL mode)
BLYNK_WRITE(V9) {
  int v = param.asInt();
  if (mode == MODE_MANUAL) {
    windowOpen = (v == 1);
  } else {
    Serial.println("Switch to MANUAL first");
    Blynk.virtualWrite(V9, windowOpen ? 1 : 0); // Revert widget state to actual window state
  }
}

// V10: Remote alarm reset / stop button
BLYNK_WRITE(V10) {
  if (param.asInt() == 1) {
    alarmOn = false;
    Serial.println("Alarm stopped from Blynk");
  }
}

// ---------------- I2C LCD Display ----------------

// Periodically updates all 4 rows of the 20x4 LCD with current system status
void updateLCD() {
  if (millis() - lastLcdTime < LCD_INTERVAL) return;
  lastLcdTime = millis();

  // Row 0: Operating mode and room occupancy status
  lcd.setCursor(0, 0);
  lcd.print("Mode:");
  if (mode == MODE_HOME) lcd.print("HOME  ");
  else if (mode == MODE_AWAY) lcd.print("AWAY  ");
  else lcd.print("MANUAL");
  lcd.print(" Occ:");
  lcd.print(personPresent ? "YES" : "NO ");

  // Row 1: Temperature (C), humidity (%), and ultrasonic distance (cm)
  lcd.setCursor(0, 1);
  lcd.print("T:");
  lcd.print(temperature, 1);
  lcd.print("C H:");
  lcd.print(humidity, 0);
  lcd.print(" D:");
  lcd.print(distanceCm);
  lcd.print("  ");

  // Row 2: Raw LDR value and lighting classification
  lcd.setCursor(0, 2);
  lcd.print("Light:");
  lcd.print(ldrValue);
  lcd.print("    ");
  lcd.setCursor(11, 2);
  lcd.print(isDark() ? "DARK  " : "BRIGHT");

  // Row 3: Compact actuator status (L = Light, F = Fan, W = Window, A = Alarm)
  lcd.setCursor(0, 3);
  lcd.print("L:");
  lcd.print(lightOn ? "ON " : "OFF");
  lcd.print(" F:");
  lcd.print(fanOn ? "ON " : "OFF");
  lcd.print(" W:");
  lcd.print(windowOpen ? "OP" : "CL");
  lcd.print(" A:");
  lcd.print(alarmOn ? "Y" : "N");
}

// ---------------- Setup & Main Loop ----------------

// Initializes pins, actuators, sensors, I2C LCD, Serial, and non-blocking WiFi/Blynk
void setup() {
  Serial.begin(115200);

  pinMode(LED_PIN, OUTPUT);
  pinMode(RELAY_PIN, OUTPUT);
  pinMode(BUZZER_PIN, OUTPUT);
  pinMode(PIR_PIN, INPUT);
  pinMode(LDR_PIN, INPUT);
  pinMode(BTN_PIN, INPUT_PULLUP);
  pinMode(TRIG_PIN, OUTPUT);
  pinMode(ECHO_PIN, INPUT);

  digitalWrite(RELAY_PIN, LOW); // Ensure fan relay starts de-energized

  windowServo.attach(SERVO_PIN);
  windowServo.write(0);         // Close window on startup

  dht.begin();
  Wire.begin(21, 22);           // Initialize ESP32 I2C bus on SDA=GPIO21, SCL=GPIO22
  lcd.init();
  lcd.backlight();
  lcd.setCursor(0, 0);
  lcd.print("Smart Room");

  // Non-blocking WiFi/Blynk startup allows local control even when offline
  WiFi.begin(ssid, pass);
  Blynk.config(BLYNK_AUTH_TOKEN);
  timer.setInterval(BLYNK_INTERVAL, sendTelemetry);

  Serial.println("Smart Room ready");
  printHelp();
}

// Main cooperative loop: reads inputs, updates logic, drives outputs, and services Blynk
void loop() {
  readButton();
  readSerial();
  readSensors();
  checkPerson();
  controlDevices();
  setOutputs();
  updateLCD();

  static unsigned long lastAttempt = 0;

  if (WiFi.status() == WL_CONNECTED) {
    // Retry Blynk connection at most once every 5 s if disconnected
    if (!Blynk.connected() && (millis() - lastAttempt >= 5000)) {
      lastAttempt = millis();
      Blynk.connect(1000);
    }
    if (Blynk.connected()) {
      Blynk.run();
    }
  }

  timer.run(); // Executes scheduled BlynkTimer callbacks (e.g., sendTelemetry)
}
