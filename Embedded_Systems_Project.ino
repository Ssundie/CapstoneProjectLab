#include <Adafruit_NeoPixel.h>

#include <Servo.h>

#include <Wire.h>

#include <Adafruit_INA219.h>

#include <math.h>   // for isfinite()


// =======================

// Inter-task sample struct

// =======================

struct Sample {

  uint32_t timestampMs;

  float    motorCurrent_mA;

  float    ledCurrent_mA;

  bool     objectPresent;

};


Sample latestSample;


// Simple ring buffer queue for logging

const uint8_t QUEUE_SIZE = 32;

Sample        sampleQueue[QUEUE_SIZE];

volatile uint8_t qHead = 0;

volatile uint8_t qTail = 0;


bool sampleQueueIsEmpty() {

  return (qHead == qTail);

}


bool sampleQueueIsFull() {

  return ((uint8_t)(qHead + 1) % QUEUE_SIZE) == qTail;

}


bool sampleQueuePush(const Sample &s) {

  if (sampleQueueIsFull()) return false;

  sampleQueue[qHead] = s;

  qHead = (uint8_t)(qHead + 1) % QUEUE_SIZE;

  return true;

}


bool sampleQueuePop(Sample &out) {

  if (sampleQueueIsEmpty()) return false;

  out = sampleQueue[qTail];

  qTail = (uint8_t)(qTail + 1) % QUEUE_SIZE;

  return true;

}


// =======================

// NeoPixel config

// =======================

#define LED_PIN    PA0

#define NUM_LEDS   3

Adafruit_NeoPixel strip(NUM_LEDS, LED_PIN, NEO_GRB + NEO_KHZ800);


// =======================

// IR sensor config with DEBOUNCING

// =======================

#define IR_PIN      PA1


int IR_ACTIVE_LEVEL;

int IR_INACTIVE_LEVEL;


// Debouncing parameters

const uint8_t DEBOUNCE_SAMPLES   = 3;

const uint8_t DEBOUNCE_THRESHOLD = 2;


uint8_t irSampleBuffer[DEBOUNCE_SAMPLES];

uint8_t irBufferIndex = 0;

bool    irDebouncedState = false;  // last stable state


// =======================

// SG90 Servo config

// =======================

#define SERVO_PIN        PA3

const int SERVO_CLOSED  = 10;

const int SERVO_OPEN    = 110;

Servo gateServo;


// =======================

// Relay config

// =======================

#define RELAY_PIN PB3

const bool ACTIVE_HIGH = true;


void relayOn() {

  digitalWrite(RELAY_PIN, ACTIVE_HIGH ? HIGH : LOW);

}


void relayOff() {

  digitalWrite(RELAY_PIN, ACTIVE_HIGH ? LOW : HIGH);

}


// =======================

// Current sensors (INA219)

// =======================

Adafruit_INA219 inaMotor(0x40);

Adafruit_INA219 inaLed(0x41);


bool motorInaOK = false;

bool ledInaOK   = false;


// Overcurrent config

float MOTOR_OVERCURRENT_LIMIT_MA = 1000.0f;

const uint8_t  OVERCURRENT_CONSECUTIVE_SAMPLES = 5;

const uint32_t FAULT_DURATION_MS = 10000;

const uint32_t FAULT_COOLDOWN_MS = 3000; // (not used yet but ready)


bool     overcurrentActive        = false;

uint32_t overcurrentStartMs       = 0;

uint8_t  overcurrentSampleCounter = 0;

uint8_t  faultCount               = 0;


// =======================

// Gate state machine

// =======================

enum GateState {

  GATE_CLOSED,

  GATE_OPEN,

  GATE_WAIT_YELLOW,

  GATE_CLOSING

};


GateState gateState = GATE_CLOSED;


uint32_t yellowStartMs   = 0;

uint32_t closingStartMs  = 0;


const uint32_t YELLOW_DURATION_MS   = 5000;

const uint32_t GATE_CLOSING_TIME_MS = 2000;


// =======================

// LED helper functions

// =======================

void setTrafficRed() {

  strip.setPixelColor(0, strip.Color(255, 0, 0));

  strip.setPixelColor(1, strip.Color(0, 0, 0));

  strip.setPixelColor(2, strip.Color(0, 0, 0));

  strip.show();

}


void setTrafficGreen() {

  strip.setPixelColor(0, strip.Color(0, 0, 0));

  strip.setPixelColor(1, strip.Color(0, 0, 0));

  strip.setPixelColor(2, strip.Color(0, 255, 0));

  strip.show();

}


void setTrafficYellow() {

  strip.setPixelColor(0, strip.Color(0, 0, 0));

  strip.setPixelColor(1, strip.Color(255, 255, 0));

  strip.setPixelColor(2, strip.Color(0, 0, 0));

  strip.show();

}


void setTrafficOver() {

  strip.setPixelColor(0, strip.Color(255, 0, 0));

  strip.setPixelColor(1, strip.Color(255, 0, 0));

  strip.setPixelColor(2, strip.Color(255, 0, 0));

  strip.show();

}


// =======================

// IR Debouncing Function

// =======================

bool readIRDebounced() {

  int raw = digitalRead(IR_PIN);

  bool currentReading = (raw == IR_ACTIVE_LEVEL);

  

  irSampleBuffer[irBufferIndex] = currentReading ? 1 : 0;

  irBufferIndex = (irBufferIndex + 1) % DEBOUNCE_SAMPLES;

  

  uint8_t objectCount = 0;

  for (uint8_t i = 0; i < DEBOUNCE_SAMPLES; i++) {

    objectCount += irSampleBuffer[i];

  }

  

  if (objectCount >= DEBOUNCE_THRESHOLD) {

    irDebouncedState = true;

  } else if (objectCount <= (DEBOUNCE_SAMPLES - DEBOUNCE_THRESHOLD)) {

    irDebouncedState = false;

  }

  return irDebouncedState;

}


// =======================

// RTOS-like infrastructure

// =======================

typedef void (*TaskFunc)(void);


struct Task {

  TaskFunc func;

  uint32_t periodMs;

  uint32_t lastRunMs;

};


void taskSampleSensors();

void taskGateControl();

void taskLogging();


Task tasks[] = {

  { taskSampleSensors, 10,   0 },

  { taskGateControl,   10,   0 },

  { taskLogging,       500,  0 }

};


const uint8_t NUM_TASKS = sizeof(tasks) / sizeof(tasks[0]);


// =======================

// Setup

// =======================

void setup() {

  Serial.begin(115200);   // USB debug (if available)

  delay(100);


  // UART for BLE / external reader (HC-08 on PA9/PA10)

  Serial1.begin(9600);    // HC-08 default baud

  delay(50);

  Serial1.println("STM32 gate controller streaming CSV");


  strip.begin();

  strip.show();


  pinMode(IR_PIN, INPUT);


  // Auto-calibrate IR polarity

  int idleLevel = digitalRead(IR_PIN);

  IR_INACTIVE_LEVEL = idleLevel;

  IR_ACTIVE_LEVEL   = (idleLevel == HIGH) ? LOW : HIGH;


  Serial.print("IR idle level detected as: ");

  Serial.println(idleLevel == HIGH ? "HIGH" : "LOW");

  Serial.print("IR_ACTIVE_LEVEL set to: ");

  Serial.println(IR_ACTIVE_LEVEL == HIGH ? "HIGH" : "LOW");

  

  for (uint8_t i = 0; i < DEBOUNCE_SAMPLES; i++) {

    irSampleBuffer[i] = 0;

  }

  irDebouncedState = false;


  gateServo.attach(SERVO_PIN);

  gateServo.write(SERVO_CLOSED);


  pinMode(RELAY_PIN, OUTPUT);

  relayOff();


  Wire.begin();


  // Initialize INA219 sensors and record OK flags

  motorInaOK = inaMotor.begin();

  if (!motorInaOK) {

    Serial.println("Failed to find INA219 (motor). Check wiring/address!");

  } else {

    Serial.println("INA219 motor sensor OK.");

    // Optional calibration:

    // inaMotor.setCalibration_32V_2A();

  }


  ledInaOK = inaLed.begin();

  if (!ledInaOK) {

    Serial.println("Failed to find INA219 (LED). Check wiring/address!");

  } else {

    Serial.println("INA219 LED sensor OK.");

    // inaLed.setCalibration_32V_2A();

  }


  gateState = GATE_CLOSED;

  setTrafficRed();


  uint32_t now = millis();

  for (uint8_t i = 0; i < NUM_TASKS; ++i) {

    tasks[i].lastRunMs = now;

  }

  

  Serial.println("Gate controller initialized with IR debouncing.");

    // Send INA status over BLE once at startup (comment line, Python will ignore)

  Serial1.print("# INA status: motorInaOK=");

  Serial1.print(motorInaOK ? 1 : 0);

  Serial1.print(" ledInaOK=");

  Serial1.println(ledInaOK ? 1 : 0);


}


// =======================

// Main loop: cooperative scheduler

// =======================

void loop() {

  uint32_t now = millis();


  for (uint8_t i = 0; i < NUM_TASKS; ++i) {

    if ((now - tasks[i].lastRunMs) >= tasks[i].periodMs) {

      tasks[i].lastRunMs = now;

      tasks[i].func();

    }

  }

}


// =======================

// Task: Sensor Sampling

// =======================

void taskSampleSensors() {

  uint32_t now = millis();


  bool objectPresent = readIRDebounced();


  float motorCurrent_mA = 0.0f;

  float ledCurrent_mA   = 0.0f;


  // Read motor INA if OK and clamp non-finite

  if (motorInaOK) {

    motorCurrent_mA = inaMotor.getCurrent_mA();

    if (!isfinite(motorCurrent_mA)) {

      Serial.println("WARN: motor INA returned non-finite value, clamping to 0.");

      motorCurrent_mA = 0.0f;

    }

  }


  // Read LED INA if OK and clamp non-finite

  if (ledInaOK) {

    ledCurrent_mA = inaLed.getCurrent_mA();

    if (!isfinite(ledCurrent_mA)) {

      Serial.println("WARN: LED INA returned non-finite value, clamping to 0.");

      ledCurrent_mA = 0.0f;

    }

  }


  Sample s;

  s.timestampMs      = now;

  s.motorCurrent_mA  = motorCurrent_mA;

  s.ledCurrent_mA    = ledCurrent_mA;

  s.objectPresent    = objectPresent;


  latestSample = s;

  sampleQueuePush(s);


  // IMMEDIATE overcurrent detection (only if sensor is valid)

  if (!overcurrentActive && motorInaOK && isfinite(motorCurrent_mA)) {

    if (motorCurrent_mA > MOTOR_OVERCURRENT_LIMIT_MA) {

      if (overcurrentSampleCounter < 255) {

        overcurrentSampleCounter++;

      }

      if (overcurrentSampleCounter >= OVERCURRENT_CONSECUTIVE_SAMPLES) {

        overcurrentActive  = true;

        overcurrentStartMs = now;

        faultCount++;

        

        relayOn();  // Kill power NOW

        

        Serial.print("OVERCURRENT FAULT #");

        Serial.print(faultCount);

        Serial.print(" - Current: ");

        Serial.print(motorCurrent_mA);

        Serial.println(" mA - MOTOR STOPPED");

      }

    } else {

      overcurrentSampleCounter = 0;

    }

  }

}


// =======================

// Task: Gate Control (State Machine)

// =======================

void taskGateControl() {

  uint32_t now = millis();

  bool objectPresent = latestSample.objectPresent;


  if (overcurrentActive) {

    relayOn();          // Keep relay active (power cut)

    setTrafficOver();   // All red LEDs


    uint32_t faultElapsed = now - overcurrentStartMs;

    

    static uint32_t lastCountdownMs = 0;

    if (now - lastCountdownMs >= 1000) {

      uint32_t remaining = (FAULT_DURATION_MS - faultElapsed) / 1000;

      Serial.print("FAULT LOCKOUT: ");

      Serial.print(remaining);

      Serial.println("s remaining");

      lastCountdownMs = now;

    }


    if (faultElapsed >= FAULT_DURATION_MS) {

      overcurrentActive        = false;

      overcurrentSampleCounter = 0;


      Serial.println("Fault timeout expired: attempting recovery...");

      

      relayOff();  // Restore power

      delay(100);

      gateServo.attach(SERVO_PIN);

      delay(50);

      

      gateServo.write(SERVO_CLOSED);

      gateState = GATE_CLOSED;

      setTrafficRed();

      

      Serial.println("Recovery complete - system CLOSED and ready.");

      

      if (faultCount >= 3) {

        Serial.println("WARNING: Multiple overcurrent faults detected!");

        Serial.println("Check for mechanical obstruction or servo damage.");

      }

    }

    return;

  }


  // Normal operation

  switch (gateState) {

    case GATE_CLOSED:

      if (objectPresent) {

        Serial.println("Object detected: opening gate.");

        relayOff();

        gateServo.write(SERVO_OPEN);

        setTrafficGreen();

        gateState = GATE_OPEN;

      }

      break;


    case GATE_OPEN:

      if (!objectPresent) {

        Serial.println("Object left: transitioning to YELLOW.");

        setTrafficYellow();

        yellowStartMs = now;

        gateState     = GATE_WAIT_YELLOW;

      }

      break;


    case GATE_WAIT_YELLOW:

      if ((now - yellowStartMs) >= YELLOW_DURATION_MS) {

        Serial.println("Yellow phase over: starting to CLOSE (red).");

        setTrafficRed();

        gateServo.write(SERVO_CLOSED);

        closingStartMs = now;

        gateState      = GATE_CLOSING;

      }

      break;


    case GATE_CLOSING:

      if (objectPresent) {

        Serial.println("Object detected during closing: reopening.");

        gateServo.write(SERVO_OPEN);

        setTrafficGreen();

        gateState = GATE_OPEN;

      } else if ((now - closingStartMs) >= GATE_CLOSING_TIME_MS) {

        Serial.println("Gate closed.");

        gateState = GATE_CLOSED;

      }

      break;

  }

}


// =======================

// Task: Logging / UI

// =======================

void taskLogging() {

  Sample s;

  while (sampleQueuePop(s)) {

    // Debug to USB serial

    Serial.print("t=");

    Serial.print(s.timestampMs);

    Serial.print(" ms | IR: ");

    Serial.print(s.objectPresent ? "OBJECT" : "CLEAR");

    Serial.print(" | Motor I = ");

    Serial.print(s.motorCurrent_mA, 1);

    Serial.print(" mA | LED I = ");

    Serial.print(s.ledCurrent_mA, 1);

    Serial.print(" mA");

    if (overcurrentActive) {

      Serial.print(" | FAULT: OVERCURRENT");

    }

    Serial.println();


    // Compact CSV for PC/BLE GUI:

    // t_ms,motor_mA,led_mA,objectPresent,overcurrent

    Serial1.print(s.timestampMs);

    Serial1.print(',');

    Serial1.print(s.motorCurrent_mA, 1);

    Serial1.print(',');

    Serial1.print(s.ledCurrent_mA, 1);

    Serial1.print(',');

    Serial1.print(s.objectPresent ? 1 : 0);

    Serial1.print(',');

    Serial1.println(overcurrentActive ? 1 : 0);

  }