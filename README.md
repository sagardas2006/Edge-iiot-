# Edge-iiot-predictive maintenance system
smart predictive motor health system
#include <Wire.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>
#include <OneWire.h>
#include <DallasTemperature.h>
#include <MPU6050.h>

// ── Pin Definitions ──────────────────────────────
#define SCREEN_WIDTH 128
#define SCREEN_HEIGHT 64
#define OLED_RESET    -1
#define ONE_WIRE_BUS  4      // DS18B20 data pin → GPIO4
#define SDA_PIN       21     // MPU6050 + OLED SDA
#define SCL_PIN       22     // MPU6050 + OLED SCL

// ── Objects ──────────────────────────────────────
Adafruit_SSD1306 display(SCREEN_WIDTH, SCREEN_HEIGHT, &Wire, OLED_RESET);
OneWire oneWire(ONE_WIRE_BUS);
DallasTemperature sensors(&oneWire);
MPU6050 mpu;

// ── Globals ──────────────────────────────────────
bool mpuOK = false;

// Simple threshold-based anomaly detection
#define ACCEL_THRESHOLD   2.5   // g  — vibration spike
#define TEMP_HIGH         50.0  // °C — overheating
#define TEMP_LOW          5.0   // °C — undercooling

void setup() {
  Serial.begin(115200);
  Wire.begin(SDA_PIN, SCL_PIN);

  // OLED init
  if (!display.begin(SSD1306_SWITCHCAPVCC, 0x3C)) {
    Serial.println("OLED failed");
    while (true);
  }
  display.clearDisplay();
  display.setTextSize(1);
  display.setTextColor(SSD1306_WHITE);
  display.setCursor(0, 0);
  display.println("Initialising...");
  display.display();

  // DS18B20 init
  sensors.begin();

  // MPU6050 init
  mpu.initialize();
  mpuOK = mpu.testConnection();
  Serial.println(mpuOK ? "MPU6050 OK" : "MPU6050 FAIL — check wiring");

  delay(1000);
}

void loop() {
  // ── Read Temperature ─────────────────────────
  sensors.requestTemperatures();
  float tempC = sensors.getTempCByIndex(0);

  // ── Read MPU6050 ─────────────────────────────
  float ax = 0, ay = 0, az = 0;
  float gx = 0, gy = 0, gz = 0;
  float accelMag = 0;

  if (mpuOK) {
    int16_t ax_r, ay_r, az_r, gx_r, gy_r, gz_r;
    mpu.getMotion6(&ax_r, &ay_r, &az_r, &gx_r, &gy_r, &gz_r);

    // Convert raw → g  (±2g range → divide by 16384)
    ax = ax_r / 16384.0;
    ay = ay_r / 16384.0;
    az = az_r / 16384.0;

    // Convert raw → °/s (±250°/s → divide by 131)
    gx = gx_r / 131.0;
    gy = gy_r / 131.0;
    gz = gz_r / 131.0;

    accelMag = sqrt(ax*ax + ay*ay + az*az);
  }

  // ── Predictive Logic ─────────────────────────
  String prediction = "NORMAL";

  if (!mpuOK) {
    prediction = "MPU ERROR";
  } else if (accelMag > ACCEL_THRESHOLD) {
    prediction = "VIBRATION!";
  } else if (tempC > TEMP_HIGH) {
    prediction = "OVERHEAT!";
  } else if (tempC < TEMP_LOW && tempC != -127.0) {
    prediction = "UNDERCOOL!";
  }

  // ── Serial Monitor Output ────────────────────
  Serial.printf("Temp: %.2f C | Accel: %.3f g | Ax:%.2f Ay:%.2f Az:%.2f | State: %s\n",
                tempC, accelMag, ax, ay, az, prediction.c_str());

  // ── OLED Display ─────────────────────────────
  display.clearDisplay();
  display.setTextSize(1);

  // Row 1: Temperature
  display.setCursor(0, 0);
  display.printf("Temp: %.2f C", tempC);

  // Row 2: Accelerometer magnitude
  display.setCursor(0, 12);
  if (mpuOK)
    display.printf("Accel: %.3f g", accelMag);
  else
    display.print("Accel: -- (no MPU)");

  // Row 3: Gyro
  display.setCursor(0, 24);
  if (mpuOK)
    display.printf("Gx:%.1f Gy:%.1f", gx, gy);

  // Row 4: Prediction (large)
  display.setTextSize(1);
  display.setCursor(0, 38);
  display.print("Status:");
  display.setTextSize(2);
  display.setCursor(0, 48);
  display.print(prediction);

  display.display();

  delay(500);
}
