#include <Arduino.h>
#include <Wire.h>
#include <VL53L1X.h>

// -------------------------------------------------------------------
// CONFIGURATION & HARDWARE PINS
// -------------------------------------------------------------------
#define XSHUT_LEFT   D0
#define XSHUT_CENTER D1
#define XSHUT_RIGHT  D2

// Warning Distance Threshold: ~3 Feet = 914 mm
const int WARNING_THRESHOLD_MM = 914;

// Camera FOV Resolution (default FOMO image dimensions)
const int EI_CAMERA_WIDTH  = 96;
const int EI_CAMERA_HEIGHT = 96;

// I2C Address re-assignments for ToF array
const uint8_t ADDR_LEFT   = 0x30;
const uint8_t ADDR_CENTER = 0x31;
const uint8_t ADDR_RIGHT  = 0x32;

// Sensor Driver Instances
VL53L1X sensorLeft;
VL53L1X sensorCenter;
VL53L1X sensorRight;

// Thread-safe storage for distance readings (in mm)
volatile int distLeft = 8000, distCenter = 8000, distRight = 8000;

// Spatial Direction Categories
enum Direction { DIR_NONE, DIR_LEFT, DIR_CENTER, DIR_RIGHT };

// Unified spatial alert container
struct SpatialAlert {
  bool active;
  String objectClass;
  Direction direction;
  float distanceFeet;
};

// -------------------------------------------------------------------
// STEP 1: HARDWARE & TOF INITIALIZATION
// -------------------------------------------------------------------
void initToFSensors() {
  Wire.begin();
  
  pinMode(XSHUT_LEFT, OUTPUT);
  pinMode(XSHUT_CENTER, OUTPUT);
  pinMode(XSHUT_RIGHT, OUTPUT);

  // Put all ToF sensors into hardware reset
  digitalWrite(XSHUT_LEFT, LOW);
  digitalWrite(XSHUT_CENTER, LOW);
  digitalWrite(XSHUT_RIGHT, LOW);
  delay(10);

  // 1. Boot & Re-address Left Sensor
  digitalWrite(XSHUT_LEFT, HIGH);
  delay(10);
  sensorLeft.setTimeout(500);
  if (sensorLeft.init()) {
    sensorLeft.setAddress(ADDR_LEFT);
    sensorLeft.setDistanceMode(VL53L1X::Medium);
    sensorLeft.startContinuous(50);
  }

  // 2. Boot & Re-address Center Sensor
  digitalWrite(XSHUT_CENTER, HIGH);
  delay(10);
  sensorCenter.setTimeout(500);
  if (sensorCenter.init()) {
    sensorCenter.setAddress(ADDR_CENTER);
    sensorCenter.setDistanceMode(VL53L1X::Medium);
    sensorCenter.startContinuous(50);
  }

  // 3. Boot & Re-address Right Sensor
  digitalWrite(XSHUT_RIGHT, HIGH);
  delay(10);
  sensorRight.setTimeout(500);
  if (sensorRight.init()) {
    sensorRight.setAddress(ADDR_RIGHT);
    sensorRight.setDistanceMode(VL53L1X::Medium);
    sensorRight.startContinuous(50);
  }
}

// Dedicated background task on Core 0 to poll ToF sensors concurrently
void TaskToFReadings(void *pvParameters) {
  for (;;) {
    distLeft   = sensorLeft.read();
    distCenter = sensorCenter.read();
    distRight  = sensorRight.read();
    vTaskDelay(pdMS_TO_TICKS(40)); // 25 Hz sampling rate
  }
}

// -------------------------------------------------------------------
// STEP 2: SPATIAL FUSION ENGINE
// -------------------------------------------------------------------

// Map camera centroid X (0 to 95) to visual sector
Direction getVisualDirection(uint32_t x_centroid) {
  int sectorWidth = EI_CAMERA_WIDTH / 3; // 32 pixels per sector
  if (x_centroid < sectorWidth) {
    return DIR_LEFT;
  } else if (x_centroid < sectorWidth * 2) {
    return DIR_CENTER;
  } else {
    return DIR_RIGHT;
  }
}

// Fetch distance for the requested sector
int getDistanceForDirection(Direction dir) {
  switch (dir) {
    case DIR_LEFT:   return distLeft;
    case DIR_CENTER: return distCenter;
    case DIR_RIGHT:  return distRight;
    default:         return 8000;
  }
}

// Fuse Camera ML detection + ToF range data
SpatialAlert processSpatialFusion(String label, uint32_t x_centroid, uint32_t y_centroid) {
  SpatialAlert alert;
  alert.active = false;
  alert.objectClass = label;

  Direction visualDir = getVisualDirection(x_centroid);
  int distanceMm = getDistanceForDirection(visualDir);

  if (distanceMm <= WARNING_THRESHOLD_MM) {
    alert.active = true;
    alert.direction = visualDir;
    alert.distanceFeet = (float)distanceMm / 304.8f; // mm -> Feet
  }

  return alert;
}

// Output trigger signal (Serial console / Haptics / Audio)
void emitUserAlert(const SpatialAlert &alert) {
  String dirText = "";
  switch (alert.direction) {
    case DIR_LEFT:   dirText = "on your LEFT"; break;
    case DIR_CENTER: dirText = "IN FRONT of you"; break;
    case DIR_RIGHT:  dirText = "on your RIGHT"; break;
    default: return;
  }

  Serial.printf("[SPATIAL WARNING] %s detected %s at ~%.1f feet!\n",
                alert.objectClass.c_str(),
                dirText.c_str(),
                alert.distanceFeet);
}

// -------------------------------------------------------------------
// MAIN SYSTEM SETUP & EXECUTION LOOP
// -------------------------------------------------------------------
void setup() {
  Serial.begin(115200);
  while (!Serial && millis() < 3000); // Wait for Serial connection

  Serial.println("==========================================");
  Serial.println("XIAO ESP32-S3 Spatial Awareness System");
  Serial.println("==========================================");

  // Initialize ToF distance array
  initToFSensors();

  // Pin ToF sensor task to ESP32 Core 0 (leaving Core 1 for Camera/ML)
  xTaskCreatePinnedToCore(
    TaskToFReadings,
    "ToF_Task",
    2048,
    NULL,
    1,
    NULL,
    0
  );

  Serial.println("[SYSTEM READY] Spatial Fusion Engine active.");
}

void loop() {
  // --- CAMERA ML INFERENCE STUB ---
  // When your model is ready, capture frames and process bounding boxes:
  //
  // for (size_t i = 0; i < EI_CLASSIFIER_OBJECT_DETECTION_COUNT; i++) {
  //   auto bb = result.bounding_boxes[i];
  //   if (bb.value > 0.6) { // Confidence threshold > 60%
  //     SpatialAlert alert = processSpatialFusion(bb.label, bb.x, bb.y);
  //     if (alert.active) {
  //       emitUserAlert(alert);
  //     }
  //   }
  // }

  vTaskDelay(pdMS_TO_TICKS(100)); // ~10 FPS main loop
}