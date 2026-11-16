#include <Arduino.h>
#include <Wire.h>
#include <VL53L1X.h>
#include "esp_camera.h"
#include "img_converters.h"
#include <ESP32-CAM_Detection_FOMO_V12_inferencing.h>

#undef EI_CLASSIFIER_OBJECT_DETECTION_THRESHOLD
#define EI_CLASSIFIER_OBJECT_DETECTION_THRESHOLD 0.35 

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
#define EI_CAMERA_FRAME_BYTE_SIZE 3 // RGB888 (3 bytes per pixel)

// XIAO ESP32-S3 Sense Camera Pinout (OV2640)
#define PWDN_GPIO_NUM     -1
#define RESET_GPIO_NUM    -1
#define XCLK_GPIO_NUM     10
#define SIOD_GPIO_NUM     40
#define SIOC_GPIO_NUM     39
#define Y9_GPIO_NUM       48
#define Y8_GPIO_NUM       11
#define Y7_GPIO_NUM       12
#define Y6_GPIO_NUM       14
#define Y5_GPIO_NUM       16
#define Y4_GPIO_NUM       18
#define Y3_GPIO_NUM       17
#define Y2_GPIO_NUM       15
#define VSYNC_GPIO_NUM    38
#define HREF_GPIO_NUM     47
#define PCLK_GPIO_NUM     13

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

// Camera & Edge Impulse Frame Buffer (allocated in PSRAM)
static bool is_camera_initialized = false;
uint8_t *snapshot_buf = nullptr;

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
  } else {
    Serial.println("[WARN] Left VL53L1X failed to initialize");
  }

  // 2. Boot & Re-address Center Sensor
  digitalWrite(XSHUT_CENTER, HIGH);
  delay(10);
  sensorCenter.setTimeout(500);
  if (sensorCenter.init()) {
    sensorCenter.setAddress(ADDR_CENTER);
    sensorCenter.setDistanceMode(VL53L1X::Medium);
    sensorCenter.startContinuous(50);
  } else {
    Serial.println("[WARN] Center VL53L1X failed to initialize");
  }

  // 3. Boot & Re-address Right Sensor
  digitalWrite(XSHUT_RIGHT, HIGH);
  delay(10);
  sensorRight.setTimeout(500);
  if (sensorRight.init()) {
    sensorRight.setAddress(ADDR_RIGHT);
    sensorRight.setDistanceMode(VL53L1X::Medium);
    sensorRight.startContinuous(50);
  } else {
    Serial.println("[WARN] Right VL53L1X failed to initialize");
  }
}

// Dedicated background task on Core 0 to poll ToF sensors concurrently
void TaskToFReadings(void *pvParameters) {
  for (;;) {
    if (sensorLeft.getAddress() == ADDR_LEFT)     distLeft   = sensorLeft.read();
    if (sensorCenter.getAddress() == ADDR_CENTER) distCenter = sensorCenter.read();
    if (sensorRight.getAddress() == ADDR_RIGHT)   distRight  = sensorRight.read();
    vTaskDelay(pdMS_TO_TICKS(40)); // 25 Hz sampling rate
  }
}

// -------------------------------------------------------------------
// STEP 2: OV2640 CAMERA & EDGE IMPULSE IMAGE PIPELINE
// -------------------------------------------------------------------
bool initCamera() {
  if (is_camera_initialized) return true;

  camera_config_t config;
  config.ledc_channel = LEDC_CHANNEL_0;
  config.ledc_timer   = LEDC_TIMER_0;
  config.pin_d0       = Y2_GPIO_NUM;
  config.pin_d1       = Y3_GPIO_NUM;
  config.pin_d2       = Y4_GPIO_NUM;
  config.pin_d3       = Y5_GPIO_NUM;
  config.pin_d4       = Y6_GPIO_NUM;
  config.pin_d5       = Y7_GPIO_NUM;
  config.pin_d6       = Y8_GPIO_NUM;
  config.pin_d7       = Y9_GPIO_NUM;
  config.pin_xclk     = XCLK_GPIO_NUM;
  config.pin_pclk     = PCLK_GPIO_NUM;
  config.pin_vsync    = VSYNC_GPIO_NUM;
  config.pin_href     = HREF_GPIO_NUM;
  config.pin_sccb_sda = SIOD_GPIO_NUM;
  config.pin_sccb_scl = SIOC_GPIO_NUM;
  config.pin_pwdn     = PWDN_GPIO_NUM;
  config.pin_reset    = RESET_GPIO_NUM;
  config.xclk_freq_hz = 20000000;
  config.frame_size   = FRAMESIZE_96X96;     // Native 96x96 matches FOMO input directly
  config.pixel_format = PIXFORMAT_JPEG;      // JPEG + fmt2rgb888 is fastest & avoids DMA overflow
  config.grab_mode    = CAMERA_GRAB_LATEST;
  config.fb_location  = CAMERA_FB_IN_PSRAM;
  config.jpeg_quality = 12;
  config.fb_count     = 2;

  esp_err_t err = esp_camera_init(&config);
  if (err != ESP_OK) {
    Serial.printf("[ERROR] Camera init failed with error 0x%x\n", err);
    return false;
  }

  // Flip/mirror if camera is mounted upside down (adjust if needed)
  sensor_t *s = esp_camera_sensor_get();
  if (s != nullptr) {
    s->set_vflip(s, 1);
    s->set_hmirror(s, 1);
  }

  is_camera_initialized = true;
  return true;
}

bool captureCameraFrame(uint8_t *out_buf) {
  if (!is_camera_initialized) return false;

  camera_fb_t *fb = esp_camera_fb_get();
  if (!fb) {
    Serial.println("[ERROR] Camera capture failed");
    return false;
  }

  // Convert 96x96 JPEG frame directly to RGB888 buffer for Edge Impulse
  bool converted = fmt2rgb888(fb->buf, fb->len, PIXFORMAT_JPEG, out_buf);
  esp_camera_fb_return(fb);

  if (!converted) {
    Serial.println("[ERROR] JPEG to RGB888 conversion failed");
    return false;
  }
  return true;
}

// Callback used by Edge Impulse SDK to read pixels from snapshot_buf
static int ei_camera_get_data(size_t offset, size_t length, float *out_ptr) {
  size_t pixel_ix = offset * 3;
  size_t pixels_left = length;
  size_t out_ptr_ix = 0;

  while (pixels_left != 0) {
    // Pack RGB888 bytes into 24-bit hex format expected by Edge Impulse
    out_ptr[out_ptr_ix] = (snapshot_buf[pixel_ix + 2] << 16) +
                          (snapshot_buf[pixel_ix + 1] << 8) +
                          snapshot_buf[pixel_ix];
    out_ptr_ix++;
    pixel_ix += 3;
    pixels_left--;
  }
  return 0;
}

// -------------------------------------------------------------------
// STEP 3: SPATIAL FUSION ENGINE
// -------------------------------------------------------------------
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

int getDistanceForDirection(Direction dir) {
  switch (dir) {
    case DIR_LEFT:   return distLeft;
    case DIR_CENTER: return distCenter;
    case DIR_RIGHT:  return distRight;
    default:         return 8000;
  }
}

SpatialAlert processSpatialFusion(String label, uint32_t x_centroid, uint32_t y_centroid) {
  SpatialAlert alert;
  alert.active = false;
  alert.objectClass = label;

  Direction visualDir = getVisualDirection(x_centroid);
  int distanceMm = getDistanceForDirection(visualDir);

  // Trigger if ToF confirms object is within 3 feet (914 mm)
  // OR if it's STAIRS/LEDGE (which may slope away from a horizontal ToF beam)
  if (distanceMm <= WARNING_THRESHOLD_MM || label == "STAIRS" || label == "LEDGE") {
    alert.active = true;
    alert.direction = visualDir;
    alert.distanceFeet = (distanceMm < 8000) ? ((float)distanceMm / 304.8f) : 3.0f;
  }

  return alert;
}

void emitUserAlert(const SpatialAlert &alert, float confidence) {
  String dirText = "";
  switch (alert.direction) {
    case DIR_LEFT:   dirText = "on your LEFT"; break;
    case DIR_CENTER: dirText = "IN FRONT of you"; break;
    case DIR_RIGHT:  dirText = "on your RIGHT"; break;
    default: return;
  }

  Serial.printf("[SPATIAL WARNING] %s (%.0f%%) detected %s at ~%.1f feet!\n",
                alert.objectClass.c_str(),
                confidence * 100.0f,
                dirText.c_str(),
                alert.distanceFeet);
}

// -------------------------------------------------------------------
// MAIN SYSTEM SETUP & EXECUTION LOOP
// -------------------------------------------------------------------
void setup() {
  Serial.begin(115200);
  while (!Serial && millis() < 3000);

  Serial.println("==========================================");
  Serial.println("XIAO ESP32-S3 Spatial Awareness System");
  Serial.println("==========================================");

  // Allocate RGB888 snapshot buffer in PSRAM
  snapshot_buf = (uint8_t *)ps_malloc(EI_CAMERA_WIDTH * EI_CAMERA_HEIGHT * EI_CAMERA_FRAME_BYTE_SIZE);
  if (!snapshot_buf) {
    Serial.println("[FATAL] Failed to allocate snapshot buffer in PSRAM! Enable OPI PSRAM in platformio.ini.");
    while (1) delay(1000);
  }

  // Initialize OV2640 Camera
  if (!initCamera()) {
    Serial.println("[FATAL] Camera initialization failed!");
    while (1) delay(1000);
  }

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

  Serial.println("[SYSTEM READY] Camera + FOMO + 3x ToF Fusion active.");
}

void loop() {
  // 1. Capture 96x96 frame into snapshot_buf
  if (!captureCameraFrame(snapshot_buf)) {
    vTaskDelay(pdMS_TO_TICKS(50));
    return;
  }

  // 2. Wrap buffer in Edge Impulse signal structure
  ei::signal_t signal;
  signal.total_length = EI_CAMERA_WIDTH * EI_CAMERA_HEIGHT;
  signal.get_data = &ei_camera_get_data;

  // 3. Run FOMO object detection inference
  ei_impulse_result_t result = { 0 };
  EI_IMPULSE_ERROR err = run_classifier(&signal, &result, false);
  if (err != EI_IMPULSE_OK) {
    Serial.printf("[ERROR] run_classifier failed (%d)\n", err);
    return;
  }

  // 4. Process detected bounding boxes & fuse with ToF distance
  for (uint32_t i = 0; i < result.bounding_boxes_count; i++) {
    ei_impulse_result_bounding_box_t bb = result.bounding_boxes[i];
    if (bb.value < EI_CLASSIFIER_OBJECT_DETECTION_THRESHOLD) {
      continue;
    }

    // FOMO returns top-left (x, y) and (width, height); compute center X/Y
    uint32_t x_center = bb.x + (bb.width / 2);
    uint32_t y_center = bb.y + (bb.height / 2);

    SpatialAlert alert = processSpatialFusion(String(bb.label), x_center, y_center);
    if (alert.active) {
      emitUserAlert(alert, bb.value);
    }
  }

  vTaskDelay(pdMS_TO_TICKS(20)); // Yield briefly between inference frames
}