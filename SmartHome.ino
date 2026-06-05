#include <ESP8266WiFi.h>
#include <Servo.h>
#include <math.h>

// ======= PIN DEFINITIONS =======
const int PIN_THERMISTOR = A0;              // Shared analog input for thermistor
const int PIN_LDR = A0;                     // Shared analog input for LDR via external mux/divider
const int PIN_PIR = D5;                     // PIR motion sensor
const int PIN_DOORBELL_BUTTON = D6;         // Doorbell button
const int PIN_MODE_BUTTON = D7;             // Mode toggle button
const int PIN_SERVO = D8;                   // Servo motor for door
const int PIN_BUZZER = D3;                  // Piezo buzzer
const int PIN_COOLING_LED = D0;             // Cooling / fan indicator LED
const int PIN_INDOOR_LED = D1;              // Indoor lighting LED
const int PIN_INTRUSION_LED = D2;           // Intrusion alert LED
const int PIN_WELCOME_LED = D4;             // Welcome LED (green)
const int PIN_SECURITY_LED = BUILTIN_LED;    // Security mode LED (red) - built-in LED used here

// ======= THRESHOLDS & TIMINGS =======
#define TEMP_THRESHOLD_C 30.0
#define LIGHT_THRESHOLD 400
#define LIGHT_HYSTERESIS_PERCENT 5
#define THERMISTOR_READ_INTERVAL_MS 2000
#define LDR_READ_INTERVAL_MS 1000
#define DASHBOARD_INTERVAL_MS 5000
#define MODE_DEBOUNCE_MS 50
#define INTRUSION_NORMAL_FLASH_MS 500
#define INTRUSION_SECURITY_FLASH_MS 100
define
#define INTRUSION_ALARM_DURATION_MS 5000
#define DOOR_OPEN_DURATION_MS 5000
#define DOOR_TRANSITION_MS 100
#define WIFI_RETRY_INTERVAL_MS 5000

// ======= THERMISTOR CONSTANTS =======
#define THERMISTOR_NOMINAL 10000.0   // 10K thermistor
#define SERIES_RESISTOR 10000.0      // 10K series resistor
#define NOMINAL_TEMPERATURE 25.0     // 25°C nominal temperature
#define BETA_COEFFICIENT 3950.0

// ======= WIFI CREDENTIALS =======
const char* WIFI_SSID = "SmartHome_AP";
const char* WIFI_PASSWORD = "";          // Open stub network for non-blocking WiFi

// ======= SYSTEM STATE =======
enum SystemState {
  NORMAL_MODE,
  SECURITY_MODE
};

SystemState currentSystemState = NORMAL_MODE;

// ======= DOOR / ENTRY MANAGEMENT ========
enum DoorState {
  DOOR_IDLE,
  DOOR_OPENING,
  DOOR_HOLD,
  DOOR_CLOSING
};

DoorState doorState = DOOR_IDLE;
unsigned long doorStateTimestamp = 0;

// ======= BUZZER PATTERN SUPPORT ========
enum BuzzerMode {
  BUZZER_OFF,
  BUZZER_PATTERN,
  BUZZER_CONTINUOUS
};

struct BuzzerController {
  BuzzerMode mode = BUZZER_OFF;
  int beeps = 0;
  int beepIndex = 0;
  bool pulseOn = false;
  unsigned long lastTransition = 0;
  unsigned long onDuration = 0;
  unsigned long offDuration = 0;
};

BuzzerController buzzer;

// ======= INTRUSION MANAGEMENT ========
enum IntrusionMode {
  INTRUSION_NONE,
  INTRUSION_NORMAL,
  INTRUSION_SECURITY
};

IntrusionMode intrusionMode = INTRUSION_NONE;
bool intrusionActive = false;
unsigned long intrusionStartMs = 0;
bool intrusionLedState = false;
unsigned long intrusionLastFlashMs = 0;

// ======= MODE TOGGLE SUPPORT ========
int lastModeButtonState = HIGH;
unsigned long lastModeDebounceMs = 0;

// ======= TIMING TRACKERS ========
unsigned long lastThermistorMs = 0;
unsigned long lastLdrMs = 0;
unsigned long lastDashboardMs = 0;
unsigned long lastWiFiRetryMs = 0;

// ======= SENSOR & ACTUATOR VARIABLES ========
float currentTemperatureC = 0.0;
int currentLightValue = 0;
bool pirMotionDetected = false;
Servo doorServo;

// ======= FUNCTION DECLARATIONS ========
void handleClimate();
void handleLight();
void handleIntrusion();
void handleDoorbell();
void handleModeToggle();
void handleWiFi();
void updateBuzzer();
void serialDashboard();
int readThermistorRaw();
int readLdrRaw();
float convertThermistorToC(int raw);
void triggerBuzzerPattern(int count, unsigned long onTime, unsigned long offTime);
void triggerBuzzerContinuous();
void stopBuzzer();
void applyModeLedState();

// ======= SETUP ========
void setup() {
  Serial.begin(115200);
  Serial.println("[SmartHome] Initializing system...");

  pinMode(PIN_PIR, INPUT);
  pinMode(PIN_DOORBELL_BUTTON, INPUT_PULLUP);
  pinMode(PIN_MODE_BUTTON, INPUT_PULLUP);
  pinMode(PIN_COOLING_LED, OUTPUT);
  pinMode(PIN_INDOOR_LED, OUTPUT);
  pinMode(PIN_INTRUSION_LED, OUTPUT);
  pinMode(PIN_WELCOME_LED, OUTPUT);
  pinMode(PIN_SECURITY_LED, OUTPUT);
  pinMode(PIN_BUZZER, OUTPUT);

  digitalWrite(PIN_COOLING_LED, LOW);
  digitalWrite(PIN_INDOOR_LED, LOW);
  digitalWrite(PIN_INTRUSION_LED, LOW);
  digitalWrite(PIN_WELCOME_LED, LOW);
  digitalWrite(PIN_SECURITY_LED, LOW);

  doorServo.attach(PIN_SERVO);
  doorServo.write(0);

  WiFi.mode(WIFI_STA);
  WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
  lastWiFiRetryMs = millis();

  applyModeLedState();
  Serial.println("[SmartHome] Setup complete.");
}

// ======= MAIN LOOP ========
void loop() {
  unsigned long now = millis();

  handleModeToggle();
  handleWiFi();
  handleClimate();
  handleLight();
  handleIntrusion();
  handleDoorbell();
  updateBuzzer();

  if (now - lastDashboardMs >= DASHBOARD_INTERVAL_MS) {
    serialDashboard();
    lastDashboardMs = now;
  }
}

// ======= MODULE 1: ADAPTIVE CLIMATE CONTROL ========
// Periodically reads the thermistor and triggers cooling alerts.
void handleClimate() {
  unsigned long now = millis();
  if (now - lastThermistorMs < THERMISTOR_READ_INTERVAL_MS) {
    return;
  }
  lastThermistorMs = now;

  int rawTemp = readThermistorRaw();
  currentTemperatureC = convertThermistorToC(rawTemp);
  Serial.print("[Climate] Thermistor raw=" );
  Serial.print(rawTemp);
  Serial.print(" tempC=");
  Serial.println(currentTemperatureC, 2);

  if (currentTemperatureC > TEMP_THRESHOLD_C) {
    digitalWrite(PIN_COOLING_LED, HIGH);
    if (buzzer.mode == BUZZER_OFF) {
      triggerBuzzerPattern(3, 200, 200);
    }
  } else {
    digitalWrite(PIN_COOLING_LED, LOW);
    if (buzzer.mode == BUZZER_PATTERN) {
      stopBuzzer();
    }
  }
}

// ======= MODULE 2: INTELLIGENT AMBIENT ILLUMINATION ========
// Reads the light sensor and manages indoor lighting with hysteresis.
void handleLight() {
  unsigned long now = millis();
  if (now - lastLdrMs < LDR_READ_INTERVAL_MS) {
    return;
  }
  lastLdrMs = now;

  int rawLight = readLdrRaw();
  currentLightValue = rawLight;
  Serial.print("[Light] LDR raw=");
  Serial.println(rawLight);

  float thresholdHigh = LIGHT_THRESHOLD * (1.0 + LIGHT_HYSTERESIS_PERCENT / 100.0);
  float thresholdLow = LIGHT_THRESHOLD * (1.0 - LIGHT_HYSTERESIS_PERCENT / 100.0);

  static bool indoorLedOn = false;
  if (!indoorLedOn && rawLight < thresholdLow) {
    indoorLedOn = true;
    digitalWrite(PIN_INDOOR_LED, HIGH);
  } else if (indoorLedOn && rawLight > thresholdHigh) {
    indoorLedOn = false;
    digitalWrite(PIN_INDOOR_LED, LOW);
  }
}

// ======= MODULE 3: PROACTIVE INTRUSION DETECTION ========
// Monitors PIR and triggers alerts based on normal/security mode.
void handleIntrusion() {
  unsigned long now = millis();
  bool motion = digitalRead(PIN_PIR) == HIGH;

  if (!intrusionActive && motion) {
    intrusionActive = true;
    intrusionStartMs = now;
    intrusionLastFlashMs = now;
    intrusionLedState = true;
    digitalWrite(PIN_INTRUSION_LED, HIGH);
    pirMotionDetected = true;

    if (currentSystemState == SECURITY_MODE) {
      intrusionMode = INTRUSION_SECURITY;
      triggerBuzzerContinuous();
    } else {
      intrusionMode = INTRUSION_NORMAL;
      triggerBuzzerPattern(2, 150, 150);
    }
  }

  if (intrusionActive) {
    unsigned long flashInterval = (intrusionMode == INTRUSION_SECURITY)
                                   ? INTRUSION_SECURITY_FLASH_MS
                                   : INTRUSION_NORMAL_FLASH_MS;

    if (now - intrusionLastFlashMs >= flashInterval) {
      intrusionLastFlashMs = now;
      intrusionLedState = !intrusionLedState;
      digitalWrite(PIN_INTRUSION_LED, intrusionLedState ? HIGH : LOW);
    }

    if (now - intrusionStartMs >= INTRUSION_ALARM_DURATION_MS) {
      intrusionActive = false;
      intrusionMode = INTRUSION_NONE;
      digitalWrite(PIN_INTRUSION_LED, LOW);
      stopBuzzer();
    }
  } else {
    if (!motion) {
      pirMotionDetected = false;
    }
  }
}

// ======= MODULE 4: AUTOMATED ACCESS & ENTRY MANAGEMENT ========
// Runs a non-blocking door open/close sequence on button press.
void handleDoorbell() {
  unsigned long now = millis();
  bool pressed = digitalRead(PIN_DOORBELL_BUTTON) == LOW;

  switch (doorState) {
    case DOOR_IDLE:
      if (pressed) {
        doorState = DOOR_OPENING;
        doorStateTimestamp = now;
        digitalWrite(PIN_WELCOME_LED, HIGH);
        doorServo.write(90);
      }
      break;

    case DOOR_OPENING:
      if (now - doorStateTimestamp >= DOOR_TRANSITION_MS) {
        doorState = DOOR_HOLD;
        doorStateTimestamp = now;
      }
      break;

    case DOOR_HOLD:
      if (now - doorStateTimestamp >= DOOR_OPEN_DURATION_MS) {
        doorState = DOOR_CLOSING;
        doorStateTimestamp = now;
        doorServo.write(0);
      }
      break;

    case DOOR_CLOSING:
      if (now - doorStateTimestamp >= DOOR_TRANSITION_MS) {
        doorState = DOOR_IDLE;
        digitalWrite(PIN_WELCOME_LED, LOW);
      }
      break;
  }
}

// ======= MODULE 5: GLOBAL STATE & SECURITY GOVERNANCE ========
// Debounces the mode toggle button and updates security state LEDs.
void handleModeToggle() {
  int reading = digitalRead(PIN_MODE_BUTTON);
  unsigned long now = millis();

  if (reading != lastModeButtonState) {
    lastModeDebounceMs = now;
  }

  if ((now - lastModeDebounceMs) > MODE_DEBOUNCE_MS) {
    if (reading == LOW && lastModeButtonState == HIGH) {
      currentSystemState = (currentSystemState == NORMAL_MODE)
                           ? SECURITY_MODE
                           : NORMAL_MODE;
      applyModeLedState();
      Serial.print("[Mode] System state changed to ");
      Serial.println(currentSystemState == SECURITY_MODE ? "SECURITY_MODE" : "NORMAL_MODE");
    }
  }

  lastModeButtonState = reading;
}

// ======= AUXILIARY MODULE: WIFI STUB ========
// Attempts non-blocking WiFi connect to the stub SSID.
void handleWiFi() {
  unsigned long now = millis();
  if (WiFi.status() == WL_CONNECTED) {
    return;
  }

  if (now - lastWiFiRetryMs >= WIFI_RETRY_INTERVAL_MS) {
    lastWiFiRetryMs = now;
    WiFi.reconnect();
    Serial.println("[WiFi] Retrying connection...");
  }
}

// ======= BUZZER MANAGEMENT ========
// Controls buzzer patterns and continuous alarms without blocking.
void updateBuzzer() {
  unsigned long now = millis();

  if (buzzer.mode == BUZZER_PATTERN) {
    if (buzzer.beepIndex >= buzzer.beeps) {
      stopBuzzer();
      return;
    }

    if (buzzer.pulseOn) {
      if (now - buzzer.lastTransition >= buzzer.onDuration) {
        buzzer.pulseOn = false;
        buzzer.lastTransition = now;
        noTone(PIN_BUZZER);
      }
    } else {
      if (now - buzzer.lastTransition >= buzzer.offDuration) {
        buzzer.pulseOn = true;
        buzzer.lastTransition = now;
        tone(PIN_BUZZER, 2000);
        buzzer.beepIndex++;
      }
    }
  }
}

void triggerBuzzerPattern(int count, unsigned long onTime, unsigned long offTime) {
  buzzer.mode = BUZZER_PATTERN;
  buzzer.beeps = count;
  buzzer.beepIndex = 0;
  buzzer.pulseOn = false;
  buzzer.onDuration = onTime;
  buzzer.offDuration = offTime;
  buzzer.lastTransition = millis();
}

void triggerBuzzerContinuous() {
  buzzer.mode = BUZZER_CONTINUOUS;
  tone(PIN_BUZZER, 1500);
}

void stopBuzzer() {
  buzzer.mode = BUZZER_OFF;
  buzzer.beeps = 0;
  buzzer.beepIndex = 0;
  buzzer.pulseOn = false;
  noTone(PIN_BUZZER);
}

// ======= SENSOR READING HELPERS ========
// Reads the shared analog pin for the thermistor.
int readThermistorRaw() {
  return analogRead(PIN_THERMISTOR);
}

// Reads the shared analog pin for the LDR.
int readLdrRaw() {
  return analogRead(PIN_LDR);
}

// Converts raw thermistor ADC value to temperature in Celsius.
float convertThermistorToC(int rawValue) {
  if (rawValue <= 0) {
    return 0.0;
  }

  float voltage = rawValue * (3.3 / 1023.0);
  float resistance = SERIES_RESISTOR * (3.3 / voltage - 1.0);
  float steinhart = resistance / THERMISTOR_NOMINAL;
  steinhart = log(steinhart);
  steinhart /= BETA_COEFFICIENT;
  steinhart += 1.0 / (NOMINAL_TEMPERATURE + 273.15);
  steinhart = 1.0 / steinhart;
  return steinhart - 273.15;
}

// ======= LED STATE HELPERS ========
// Applies the output state for the normal/security LED indicators.
void applyModeLedState() {
  if (currentSystemState == SECURITY_MODE) {
    digitalWrite(PIN_SECURITY_LED, HIGH);
    digitalWrite(PIN_WELCOME_LED, LOW);
  } else {
    digitalWrite(PIN_SECURITY_LED, LOW);
    digitalWrite(PIN_WELCOME_LED, LOW);
  }
}

// ======= SERIAL DASHBOARD ========
// Prints sensor values and system state every 5 seconds.
void serialDashboard() {
  Serial.println("\n================ Smart Home Dashboard ================");
  Serial.print("Temperature: ");
  Serial.print(currentTemperatureC, 2);
  Serial.println(" °C");

  Serial.print("Ambient Light: ");
  Serial.println(currentLightValue);

  Serial.print("System Mode: ");
  Serial.println(currentSystemState == SECURITY_MODE ? "SECURITY" : "NORMAL");

  Serial.print("Intrusion Active: ");
  Serial.println(intrusionActive ? "YES" : "NO");

  Serial.print("PIR Motion Detected: ");
  Serial.println(pirMotionDetected ? "YES" : "NO");

  Serial.print("Door State: ");
  switch (doorState) {
    case DOOR_IDLE:
      Serial.println("IDLE");
      break;
    case DOOR_OPENING:
      Serial.println("OPENING");
      break;
    case DOOR_HOLD:
      Serial.println("HOLD OPEN");
      break;
    case DOOR_CLOSING:
      Serial.println("CLOSING");
      break;
  }

  Serial.print("WiFi Status: ");
  Serial.println(WiFi.status() == WL_CONNECTED ? "CONNECTED" : "DISCONNECTED");
  Serial.println("======================================================\n");
}
