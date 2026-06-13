#include <Wire.h>
#include <Adafruit_MMA8451.h>
#include <Adafruit_Sensor.h>

Adafruit_MMA8451 mma = Adafruit_MMA8451();

int stepCount = 0;

float prevFiltered = 0;
float filtered = 0;

bool wasAboveThreshold = false;

const float ALPHA = 0.85;          // smoothing; higher = smoother
const float STEP_THRESHOLD = 1.2;  // increase if too sensitive
const int MIN_STEP_INTERVAL = 80; // ms; prevents double-counting

unsigned long lastStepTime = 0;

void setup() {
  Serial.begin(9600);

  if (!mma.begin()) {
    Serial.println("Sensor not found!");
    while (1);
  }

  mma.setRange(MMA8451_RANGE_2_G);

  Serial.println("Step counter ready.");
}

void loop() {
  sensors_event_t event;
  mma.getEvent(&event);

  float x = event.acceleration.x;
  float y = event.acceleration.y;
  float z = event.acceleration.z;

  // Total acceleration magnitude
  float total = sqrt(x * x + y * y + z * z);

  // Remove gravity: still sensor should be near 0
  float motion = abs(total - 9.8);

  // Smooth the motion signal
  filtered = ALPHA * prevFiltered + (1 - ALPHA) * motion;
  prevFiltered = filtered;

  unsigned long now = millis();

  // Count one step when signal crosses threshold upward
  if (filtered > STEP_THRESHOLD && !wasAboveThreshold) {
    if (now - lastStepTime > MIN_STEP_INTERVAL) {
      stepCount++;
      lastStepTime = now;

      Serial.print("Step detected! Count = ");
      Serial.println(stepCount);
    }

    wasAboveThreshold = true;
  }

  if (filtered < STEP_THRESHOLD) {
    wasAboveThreshold = false;
  }

  delay(5); // 50 Hz
}