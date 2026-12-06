#include <Arduino.h>
#include <WiFi.h>
#include <WebServer.h>
#include "esp_camera.h"

#include <SPI.h>
#include <TFT_eSPI.h>
#include <TJpg_Decoder.h>

// =====================================================
// WIFI
// =====================================================

const char *ssid = "Duong Giang Ho";
const char *password = "55556666";

WebServer server(80);

// =====================================================
// TFT + TOUCH  (CHUNG 1 BUS SPI)
// =====================================================
//
// Đấu dây (module 2.4" ILI9341 + XPT2046):
//   SCK  và T_CLK  -> GPIO 40   (nối chung 2 chân vào cùng GPIO)
//   SDI  và T_DIN  -> GPIO 41   (MOSI, nối chung)
//   T_DO           -> GPIO 42   (MISO cảm ứng)
//   SDO (TFT)      -> ĐỂ HỞ, không nối
//   CS             -> GPIO 3
//   DC             -> GPIO 38
//   RESET          -> GPIO 39
//   LED (backlight)-> GPIO 21
//   T_CS           -> GPIO 47
//   T_IRQ          -> không cần nối
//
// Tránh: 4-13, 15-18 (camera), 35-37 (PSRAM octal N16R8),
//        19/20 (USB).
//
// LƯU Ý: TFT_eSPI đọc chân từ build_flags / User_Setup.h,
// KHÔNG đọc từ file này. Các #define bên dưới chỉ để kiểm tra:
// nếu platformio.ini không khớp, biên dịch sẽ báo lỗi ngay.

#define TFT_SCLK_PIN 40
#define TFT_MOSI_PIN 41
#define TFT_MISO_PIN 42

#define TFT_CS_PIN 3
#define TFT_DC_PIN 38
#define TFT_RST_PIN 39
#define TFT_LED_PIN 21

#define TOUCH_CS_PIN 47

#if !defined(TFT_SCLK) || (TFT_SCLK != TFT_SCLK_PIN)
#error "TFT_SCLK trong platformio.ini/User_Setup phai = 40"
#endif
#if !defined(TFT_MOSI) || (TFT_MOSI != TFT_MOSI_PIN)
#error "TFT_MOSI trong platformio.ini/User_Setup phai = 41"
#endif
#if !defined(TFT_MISO) || (TFT_MISO != TFT_MISO_PIN)
#error "TFT_MISO trong platformio.ini/User_Setup phai = 42"
#endif
#if !defined(TFT_CS) || (TFT_CS != TFT_CS_PIN)
#error "TFT_CS trong platformio.ini/User_Setup phai = 3"
#endif
#if !defined(TFT_DC) || (TFT_DC != TFT_DC_PIN)
#error "TFT_DC trong platformio.ini/User_Setup phai = 38"
#endif
#if !defined(TFT_RST) || (TFT_RST != TFT_RST_PIN)
#error "TFT_RST trong platformio.ini/User_Setup phai = 39"
#endif
#if !defined(TOUCH_CS) || (TOUCH_CS != TOUCH_CS_PIN)
#error "TOUCH_CS trong platformio.ini/User_Setup phai = 47"
#endif

TFT_eSPI tft = TFT_eSPI();

// Calibration cảm ứng.
// Lần đầu để USE_STORED_CAL = false: máy sẽ hiện hướng dẫn chạm
// 4 góc, rồi in 5 số ra Serial. Chép 5 số đó vào calData và
// đổi USE_STORED_CAL thành true.
#define USE_STORED_CAL false
uint16_t calData[5] = {0, 0, 0, 0, 0};

// Bố cục màn hình 320x240 (rotation 1)
#define PREVIEW_X 80
#define PREVIEW_Y 22
#define PREVIEW_MAX_W 200
#define PREVIEW_MAX_H 150

#define BTN_Y 178
#define BTN_H 36

// =====================================================
// CAMERA GPIO - GIỮ NGUYÊN FILE GỐC
// =====================================================

#define PWDN_GPIO_NUM -1
#define RESET_GPIO_NUM -1

#define XCLK_GPIO_NUM 15
#define SIOD_GPIO_NUM 4
#define SIOC_GPIO_NUM 5

#define Y9_GPIO_NUM 16
#define Y8_GPIO_NUM 17
#define Y7_GPIO_NUM 18
#define Y6_GPIO_NUM 12
#define Y5_GPIO_NUM 10
#define Y4_GPIO_NUM 8
#define Y3_GPIO_NUM 9
#define Y2_GPIO_NUM 11

#define VSYNC_GPIO_NUM 6
#define HREF_GPIO_NUM 7
#define PCLK_GPIO_NUM 13

// =====================================================
// LED
// =====================================================

// Chưa xác định GPIO LED trên bo camera.
// Thay -1 bằng GPIO LED thực tế nếu cần.
#define LED_GPIO_NUM -1
#define LED_ACTIVE_HIGH true

bool ledState = false;

// =====================================================
// CAMERA SETTINGS
// =====================================================

framesize_t currentFrameSize = FRAMESIZE_VGA;

int currentBrightness = 0;
int currentContrast = 1;
int currentSaturation = 0;

bool cameraReady = false;

// =====================================================
// CAMERA INITIALIZATION
// =====================================================

bool initCamera()
{
  camera_config_t config = {};

  config.ledc_channel = LEDC_CHANNEL_0;
  config.ledc_timer = LEDC_TIMER_0;

  config.pin_d0 = Y2_GPIO_NUM;
  config.pin_d1 = Y3_GPIO_NUM;
  config.pin_d2 = Y4_GPIO_NUM;
  config.pin_d3 = Y5_GPIO_NUM;
  config.pin_d4 = Y6_GPIO_NUM;
  config.pin_d5 = Y7_GPIO_NUM;
  config.pin_d6 = Y8_GPIO_NUM;
  config.pin_d7 = Y9_GPIO_NUM;

  config.pin_xclk = XCLK_GPIO_NUM;
  config.pin_pclk = PCLK_GPIO_NUM;
  config.pin_vsync = VSYNC_GPIO_NUM;
  config.pin_href = HREF_GPIO_NUM;

  config.pin_sccb_sda = SIOD_GPIO_NUM;
  config.pin_sccb_scl = SIOC_GPIO_NUM;

  config.pin_pwdn = PWDN_GPIO_NUM;
  config.pin_reset = RESET_GPIO_NUM;

  config.xclk_freq_hz = 20000000;
  config.pixel_format = PIXFORMAT_JPEG;

  config.frame_size = currentFrameSize;
  config.jpeg_quality = 15; // Smaller JPEG = less Wi-Fi transfer time; image quality is slightly lower.

  config.fb_count = 2;
  config.grab_mode = CAMERA_GRAB_LATEST;
  config.fb_location = CAMERA_FB_IN_PSRAM;

  esp_err_t err = esp_camera_init(&config);

  if (err != ESP_OK)
  {
    Serial.printf(
        "Camera initialization error: 0x%x\n",
        err);

    return false;
  }

  Serial.println("Camera initialized");

  return true;
}

// =====================================================
// CAMERA IMAGE SETTINGS
// =====================================================

void applyImageSettings()
{
  sensor_t *sensor = esp_camera_sensor_get();

  if (sensor == nullptr)
  {
    Serial.println("Camera sensor unavailable");
    return;
  }

  sensor->set_brightness(
      sensor,
      currentBrightness);

  sensor->set_contrast(
      sensor,
      currentContrast);

  sensor->set_saturation(
      sensor,
      currentSaturation);
}

// =====================================================
// LED CONTROL
// =====================================================

void setLED(bool state)
{
  if (LED_GPIO_NUM < 0)
  {
    Serial.println("LED GPIO not configured");
    ledState = false;
    return;
  }

  int level;

  if (LED_ACTIVE_HIGH)
  {
    level = state ? HIGH : LOW;
  }
  else
  {
    level = state ? LOW : HIGH;
  }

  digitalWrite(LED_GPIO_NUM, level);

  ledState = state;
}

// =====================================================
// TFT JPEG CALLBACK
// =====================================================

bool jpegOutput(
    int16_t x,
    int16_t y,
    uint16_t w,
    uint16_t h,
    uint16_t *bitmap)
{
  // Dừng giải mã khi ra khỏi vùng preview (không đè lên nút)
  if (y >= PREVIEW_Y + PREVIEW_MAX_H)
  {
    return false;
  }

  if (x >= tft.width() || y >= tft.height())
  {
    return false;
  }

  tft.pushImage(
      x,
      y,
      w,
      h,
      bitmap);

  return true;
}

// =====================================================
// TFT UI
// =====================================================

void drawInterface()
{
  tft.fillScreen(TFT_BLACK);

  // Thanh tiêu đề
  tft.fillRect(0, 0, 320, 20, TFT_NAVY);

  tft.setTextColor(TFT_WHITE, TFT_NAVY);
  tft.setTextSize(1);

  tft.setCursor(8, 6);
  tft.print("ESP32-S3 CAMERA");

  tft.setCursor(260, 6);
  tft.print("ONLINE");

  // Khung preview
  tft.drawRect(
      PREVIEW_X - 1,
      PREVIEW_Y - 1,
      PREVIEW_MAX_W + 2,
      PREVIEW_MAX_H + 2,
      TFT_DARKGREY);

  // Nút điều khiển
  tft.fillRoundRect(5, BTN_Y, 150, BTN_H, 5, TFT_GREEN);
  tft.fillRoundRect(165, BTN_Y, 150, BTN_H, 5, TFT_RED);

  tft.setTextColor(TFT_BLACK);
  tft.setTextSize(2);

  tft.setCursor(40, BTN_Y + 11);
  tft.print("LED ON");

  tft.setCursor(190, BTN_Y + 11);
  tft.print("LED OFF");

  // Thông tin
  tft.setTextColor(TFT_WHITE, TFT_BLACK);
  tft.setTextSize(1);

  tft.setCursor(5, 222);
  tft.print(currentFrameSize == FRAMESIZE_SVGA ? "SVGA" : "VGA");
  tft.print("  Bri:");
  tft.print(currentBrightness);
  tft.print("  Con:");
  tft.print(currentContrast);

  tft.setCursor(5, 232);
  tft.print("IP: ");
  tft.print(WiFi.localIP());
}

// =====================================================
// CAMERA PREVIEW ON TFT
// =====================================================

void displayCamera()
{
  if (!cameraReady)
  {
    return;
  }

  // Keep TFT preview at about 2 FPS so it does not compete heavily
  // with browser capture and Wi-Fi transmission.
  static uint32_t lastTftFrame = 0;
  const uint32_t now = millis();
  if (now - lastTftFrame < 500)
  {
    return;
  }
  lastTftFrame = now;

  camera_fb_t *fb = esp_camera_fb_get();

  if (fb == nullptr)
  {
    return;
  }

  // Scale 4 = 1/4 mỗi chiều: VGA -> 160x120, SVGA -> 200x150
  TJpgDec.setJpgScale(4);

  TJpgDec.drawJpg(
      PREVIEW_X,
      PREVIEW_Y,
      fb->buf,
      fb->len);

  esp_camera_fb_return(fb);
}

// =====================================================
// TOUCH HANDLER
// =====================================================

void handleTouch()
{
  static uint32_t lastTouch = 0;

  uint16_t x, y;

  // getTouch() dùng chung bus SPI của TFT_eSPI và đã áp calibration
  if (!tft.getTouch(&x, &y))
  {
    return;
  }

  // Chống lặp (không dùng delay() để khỏi chặn web server/camera)
  if (millis() - lastTouch < 250)
  {
    return;
  }
  lastTouch = millis();

  Serial.printf(
      "Touch x=%d y=%d\n",
      x,
      y);

  if (y >= BTN_Y && y <= BTN_Y + BTN_H)
  {
    if (x < 160)
    {
      setLED(true);
    }
    else
    {
      setLED(false);
    }
  }
}

// =====================================================
// WEB PAGE
// =====================================================

void handleRoot()
{
  String html = R"rawliteral(
<!DOCTYPE html>
<html>
<head>
<meta charset="UTF-8">
<meta name="viewport"
      content="width=device-width, initial-scale=1">

<title>ESP32-S3 Camera</title>

<style>
body {
    background:#111827;
    color:white;
    font-family:Arial;
    text-align:center;
    margin:0;
    padding:15px;
}

.container {
    max-width:800px;
    margin:auto;
}

img {
    width:100%;
    border:2px solid #38bdf8;
    border-radius:10px;
}

button,select {
    padding:12px;
    margin:5px;
    border:0;
    border-radius:8px;
    font-size:16px;
}

button {
    background:#2563eb;
    color:white;
}

.control {
    background:#1f2937;
    padding:15px;
    margin-top:15px;
    border-radius:12px;
}

label {
    display:block;
    margin-top:12px;
}

input {
    width:90%;
}
</style>
</head>

<body>

<div class="container">

<h2>ESP32-S3 Camera</h2>

<p id="status">Camera connecting...</p>

<img id="camera" src="/capture">

<div class="control">

<h3>LED Control</h3>

<button onclick="led('on')">LED ON</button>
<button onclick="led('off')">LED OFF</button>

<h3>Resolution</h3>

<select id="resolution">
<option value="vga">VGA 640x480</option>
<option value="svga">SVGA 800x600</option>
</select>

<button onclick="setResolution()">Apply</button>

<h3>Image Settings</h3>

<label>Brightness</label>
<input type="range" id="brightness"
       min="-2" max="2" value="0">

<label>Contrast</label>
<input type="range" id="contrast"
       min="-2" max="2" value="1">

<label>Saturation</label>
<input type="range" id="saturation"
       min="-2" max="2" value="0">

<button onclick="setImage()">Apply Image</button>

</div>
</div>

<script>

const camera = document.getElementById("camera");
const statusText = document.getElementById("status");

let refreshTimer;

function refreshCamera() {
    camera.src = "/capture?t=" + Date.now();
}

camera.onload = function() {
    statusText.innerText = "Camera active";

    clearTimeout(refreshTimer);

    refreshTimer = setTimeout(refreshCamera, 120);
};

camera.onerror = function() {
    statusText.innerText = "Camera image error";

    clearTimeout(refreshTimer);

    refreshTimer = setTimeout(refreshCamera, 1000);
};

function led(state) {
    fetch("/led?state=" + state)
        .then(response => response.text())
        .then(text => alert(text))
        .catch(() => alert("LED control error"));
}

function setResolution() {
    const value =
        document.getElementById("resolution").value;

    fetch("/resolution?value=" + value)
        .then(response => response.text())
        .then(text => {
            alert(text);
            refreshCamera();
        });
}

function setImage() {
    const brightness =
        document.getElementById("brightness").value;

    const contrast =
        document.getElementById("contrast").value;

    const saturation =
        document.getElementById("saturation").value;

    fetch("/image?brightness=" + brightness +
          "&contrast=" + contrast +
          "&saturation=" + saturation)
        .then(response => response.text())
        .then(text => {
            alert(text);
            refreshCamera();
        });
}

</script>

</body>
</html>
)rawliteral";

  server.send(
      200,
      "text/html",
      html);
}

// =====================================================
// WEB CAMERA CAPTURE
// =====================================================

void handleCapture()
{
  if (!cameraReady)
  {
    server.send(
        503,
        "text/plain",
        "Camera unavailable");

    return;
  }

  camera_fb_t *fb = esp_camera_fb_get();

  if (fb == nullptr)
  {
    server.send(
        500,
        "text/plain",
        "Capture failed");

    return;
  }

  WiFiClient client = server.client();

  server.sendHeader(
      "Cache-Control",
      "no-store");

  server.sendHeader(
      "Connection",
      "close");

  server.setContentLength(fb->len);

  server.send(
      200,
      "image/jpeg",
      "");

  client.write(
      fb->buf,
      fb->len);

  esp_camera_fb_return(fb);
}

// =====================================================
// WEB LED CONTROL
// =====================================================

void handleLED()
{
  String state = server.arg("state");

  if (state == "on")
  {
    setLED(true);
  }
  else if (state == "off")
  {
    setLED(false);
  }
  else
  {
    server.send(
        400,
        "text/plain",
        "Invalid LED state");

    return;
  }

  if (LED_GPIO_NUM < 0)
  {
    server.send(
        503,
        "text/plain",
        "LED GPIO not configured");

    return;
  }

  server.send(
      200,
      "text/plain",
      ledState ? "LED ON" : "LED OFF");
}

// =====================================================
// WEB RESOLUTION CONTROL
// =====================================================

void handleResolution()
{
  String value = server.arg("value");

  framesize_t newSize;

  if (value == "vga")
  {
    newSize = FRAMESIZE_VGA;
  }
  else if (value == "svga")
  {
    newSize = FRAMESIZE_SVGA;
  }
  else
  {
    server.send(
        400,
        "text/plain",
        "Invalid resolution");

    return;
  }

  sensor_t *sensor = esp_camera_sensor_get();

  if (sensor == nullptr)
  {
    server.send(
        500,
        "text/plain",
        "Camera unavailable");

    return;
  }

  esp_err_t err =
      sensor->set_framesize(sensor, newSize);

  if (err != ESP_OK)
  {
    server.send(
        500,
        "text/plain",
        "Resolution change failed");

    return;
  }

  currentFrameSize = newSize;

  server.send(
      200,
      "text/plain",
      "Resolution updated");
}

// =====================================================
// WEB IMAGE SETTINGS
// =====================================================

void handleImage()
{
  if (server.hasArg("brightness"))
  {
    currentBrightness =
        constrain(
            server.arg("brightness").toInt(),
            -2,
            2);
  }

  if (server.hasArg("contrast"))
  {
    currentContrast =
        constrain(
            server.arg("contrast").toInt(),
            -2,
            2);
  }

  if (server.hasArg("saturation"))
  {
    currentSaturation =
        constrain(
            server.arg("saturation").toInt(),
            -2,
            2);
  }

  applyImageSettings();

  server.send(
      200,
      "text/plain",
      "Image settings updated");
}

// =====================================================
// SETUP
// =====================================================

void setup()
{
  Serial.begin(115200);

  delay(1000);

  Serial.println();
  Serial.println("ESP32-S3 CAMERA + TFT");

  // TFT backlight
  pinMode(TFT_LED_PIN, OUTPUT);
  digitalWrite(TFT_LED_PIN, HIGH);

  // TFT
  tft.init();
  tft.setRotation(1);
  tft.setSwapBytes(true);
  tft.fillScreen(TFT_BLACK);

  tft.setTextColor(TFT_WHITE);
  tft.setTextSize(2);

  tft.setCursor(20, 20);
  tft.println("Initializing...");

  // Touch (dùng cảm ứng tích hợp của TFT_eSPI, chung bus SPI)
#if USE_STORED_CAL
  tft.setTouch(calData);
#else
  tft.fillScreen(TFT_BLACK);
  tft.calibrateTouch(calData, TFT_MAGENTA, TFT_BLACK, 15);
  Serial.printf(
      "calData = { %d, %d, %d, %d, %d }\n",
      calData[0], calData[1], calData[2], calData[3], calData[4]);
  tft.setTouch(calData);
  tft.fillScreen(TFT_BLACK);
  tft.setTextColor(TFT_WHITE);
  tft.setTextSize(2);
  tft.setCursor(20, 20);
  tft.println("Initializing...");
#endif

  // JPEG decoder
  TJpgDec.setJpgScale(4);
  TJpgDec.setCallback(jpegOutput);

  // Camera
  cameraReady = initCamera();

  if (!cameraReady)
  {
    tft.fillScreen(TFT_BLACK);

    tft.setCursor(10, 10);
    tft.println("Camera Error");

    while (true)
    {
      delay(1000);
    }
  }

  applyImageSettings();

  // Wi-Fi
  WiFi.mode(WIFI_STA);
  WiFi.begin(ssid, password);

  tft.fillScreen(TFT_BLACK);
  tft.setCursor(10, 10);
  tft.println("Connecting WiFi");

  while (WiFi.status() != WL_CONNECTED)
  {
    delay(500);
    Serial.print(".");
  }

  Serial.println();
  Serial.println("WiFi connected");

  Serial.print("IP: ");
  Serial.println(WiFi.localIP());

  // Web routes
  server.on("/", HTTP_GET, handleRoot);
  server.on("/capture", HTTP_GET, handleCapture);
  server.on("/led", HTTP_GET, handleLED);
  server.on("/resolution", HTTP_GET, handleResolution);
  server.on("/image", HTTP_GET, handleImage);

  server.begin();

  Serial.println("Web server started");

  drawInterface();
}

// =====================================================
// LOOP
// =====================================================

void loop()
{
  server.handleClient();

  displayCamera();

  handleTouch();
}