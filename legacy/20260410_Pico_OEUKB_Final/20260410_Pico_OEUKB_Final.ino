/*
 * Hypermach Roket Takımı
 * Kerem Gürevin - 2026/04/10
 * Özgün-UKB SİT/SUT Testi
 */

#include <Wire.h>
#include <I2Cdev.h>
#include <MPU6050.h>
#include <Adafruit_Sensor.h>
#include <Adafruit_BME280.h>
#include <math.h>

// =========================================================
// PIN DEFINITIONS
// =========================================================
#define PYRO_ANA         30    // Main Parachute
#define PYRO_SURUKLENME  31    // Drogue Parachute

// =========================================================
// CONSTANTS & THRESHOLDS
// =========================================================
#define MAX3232Serial         Serial1
#define SEALEVELPRESSURE_HPA  1013.25f
#define GRAVITY               9.80665f
#define UKBTEST_INTERVAL      100UL

// Flight Logic Thresholds
#define LAUNCH_ACCEL_THRESHOLD 2.5f    // G's to detect launch
#define BURNOUT_ACCEL_THRESHOLD 1.2f   // G's to detect burnout
#define APOGEE_THRESHOLD        2.0f   // meters drop to confirm apogee
#define MAIN_ALTI_THRESHOLD     600.0f // meters for main parachute
#define ALT_400_THRESHOLD       400.0f 

// Kalman Parameters
#define BASINC_Q 0.1f
#define BASINC_R 10.0f
#define IRTIFA_Q 0.1f
#define IRTIFA_R 5.0f
#define ACI_Q    0.1f
#define ACI_R    5.0f

// Packet Headers/Footers
const uint8_t HEADER_SUT_IN   = 0xAB;
const uint8_t HEADER_SUT_OUT  = 0xAA;
const uint8_t CMD_SIT_START   = 0x20;
const uint8_t CMD_SUT_START   = 0x22;
const uint8_t CMD_STOP        = 0x24;
const uint8_t FOOTER1         = 0x0D;
const uint8_t FOOTER2         = 0x0A;

// =========================================================
// DATA STRUCTURES
// =========================================================
typedef enum { NORMAL_MOD, SIT_MOD, SUT_MOD } MOD;
MOD roket_mod = NORMAL_MOD;

struct {
  float RAMPA_IRTIFA;
  float AX, AY, AZ;
  float GX, GY, GZ;
  float Aci; 
} RawSensorData;

struct {
  bool launched       = false;
  bool burnout        = false;
  bool altitude_400m  = false;
  bool body_angle_err = false;
  bool apogee_reached = false;
  bool drogue_fired   = false;
  bool altitude_600m  = false;
  bool main_fired     = false;
  float max_altitude  = 0.0f;
} FlightState;

struct KalmanFilter {
  float X, P, Q, R;
  void init(float q, float r, float initial = 0.0f) {
    Q = q; R = r; X = initial; P = 1.0f;
  }
  float update(float z) {
    P += Q;
    float K = P / (P + R);
    X += K * (z - X);
    P *= (1.0f - K);
    return X;
  }
};

KalmanFilter Basinc_Kalman, Irtifa_Kalman, Aci_Kalman;

// =========================================================
// UTILITIES
// =========================================================
typedef union { float f; uint8_t b[4]; } FLOAT_CONV;

void FtoU(float* val, uint8_t* dest) {
  FLOAT_CONV d; d.f = *val;
  for (int i = 0; i < 4; i++) dest[i] = d.b[3 - i]; // Big Endian
}

void UtoF(uint8_t* src, float* val) {
  FLOAT_CONV d;
  for (int i = 0; i < 4; i++) d.b[3 - i] = src[i];
  *val = d.f;
}

// =========================================================
// SENSORS & LOGIC
// =========================================================
MPU6050 mpu;
Adafruit_BME280 bme;

void SensorOku() {
  int16_t ax, ay, az, gx, gy, gz;
  mpu.getMotion6(&ax, &ay, &az, &gx, &gy, &gz);
  RawSensorData.AX = (float)ax / 16384.0f;
  RawSensorData.AY = (float)ay / 16384.0f;
  RawSensorData.AZ = (float)az / 16384.0f;
  RawSensorData.GX = (float)gx / 131.0f;
  RawSensorData.GY = (float)gy / 131.0f;
  RawSensorData.GZ = (float)gz / 131.0f;
  
  float b_hpa = bme.readPressure() / 100.0f;
  Basinc_Kalman.update(b_hpa);
}

void UcusAlgoritma() {
  float current_alt = Irtifa_Kalman.update(RawSensorData.RAMPA_IRTIFA);
  float current_aci = Aci_Kalman.update(RawSensorData.Aci);

  // 1. Launch Detection
  if (!FlightState.launched && RawSensorData.AZ > LAUNCH_ACCEL_THRESHOLD) {
    FlightState.launched = true;
  }

  // 2. Motor Burnout (Accel drops after launch)
  if (FlightState.launched && !FlightState.burnout && RawSensorData.AZ < BURNOUT_ACCEL_THRESHOLD) {
    FlightState.burnout = true;
  }

  // 3. Altitude Thresholds
  if (current_alt > FlightState.max_altitude) FlightState.max_altitude = current_alt;
  if (current_alt > ALT_400_THRESHOLD) FlightState.altitude_400m = true;
  
  // 4. Body Angle Check
  if (current_aci > 30.0f) FlightState.body_angle_err = true;

  // 5. Apogee & Drogue (Bit 4 & 5)
  if (FlightState.launched && (FlightState.max_altitude - current_alt > APOGEE_THRESHOLD)) {
    FlightState.apogee_reached = true;
    if (!FlightState.drogue_fired) {
      digitalWrite(PYRO_SURUKLENME, HIGH);
      FlightState.drogue_fired = true;
    }
  }

  // 6. 600m Threshold & Main (Bit 6 & 7)
  if (FlightState.apogee_reached && current_alt < MAIN_ALTI_THRESHOLD) {
    FlightState.altitude_600m = true;
    if (!FlightState.main_fired) {
      digitalWrite(PYRO_ANA, HIGH);
      FlightState.main_fired = true;
    }
  }
}

// =========================================================
// TELEMETRY PACKETS (EK-7 COMPLIANT)
// =========================================================
void SITAlgoritma() {
  uint8_t pkt[36];
  int i = 0;
  pkt[i++] = HEADER_SUT_IN;

  float rak = 44330.0f * (1.0f - powf(Basinc_Kalman.X / SEALEVELPRESSURE_HPA, 0.1903f));
  float gyroX = RawSensorData.GX;

  FtoU(&rak, &pkt[i]); i+=4;
  FtoU(&Basinc_Kalman.X, &pkt[i]); i+=4;
  FtoU(&RawSensorData.AX, &pkt[i]); i+=4;
  FtoU(&RawSensorData.AY, &pkt[i]); i+=4;
  FtoU(&RawSensorData.AZ, &pkt[i]); i+=4;
  FtoU(&gyroX, &pkt[i]); i+=4;
  FtoU(&RawSensorData.GY, &pkt[i]); i+=4;
  FtoU(&RawSensorData.GZ, &pkt[i]); i+=4;

  uint8_t ck = 0;
  for (int j = 0; j < i; j++) ck += pkt[j];
  pkt[i++] = ck;
  pkt[i++] = FOOTER1;
  pkt[i++] = FOOTER2;

  MAX3232Serial.write(pkt, 36);
}

void SUTAlgoritma() {
  uint8_t pkt[6];
  pkt[0] = HEADER_SUT_OUT;
  

  uint8_t status = 0;
  if (FlightState.launched)       status |= (1 << 0);
  if (FlightState.burnout)        status |= (1 << 1);
  if (FlightState.altitude_400m)  status |= (1 << 2);
  if (FlightState.body_angle_err) status |= (1 << 3);
  if (FlightState.apogee_reached) status |= (1 << 4);
  if (FlightState.drogue_fired)   status |= (1 << 5);
  if (FlightState.altitude_600m)  status |= (1 << 6);
  if (FlightState.main_fired)     status |= (1 << 7);

  pkt[1] = status;
  pkt[2] = 0x00;
  uint8_t ck = 0;
  for (int j = 0; j < 3; j++) ck += pkt[j];
  pkt[3] = ck;
  pkt[4] = FOOTER1;
  pkt[5] = FOOTER2;

  MAX3232Serial.write(pkt, 6);
}

void MAX3232_Dinle() {
  if (!MAX3232Serial.available()) return;

  uint8_t first = MAX3232Serial.read();
  
  // Handle SUT Simulation Data Input (36 bytes)
  if (first == HEADER_SUT_IN && roket_mod == SUT_MOD) {
    uint8_t pkt[35]; // remaining bytes
    MAX3232Serial.readBytes(pkt, 35);
    
    // Checksum verify (optional but recommended)
    UtoF(&pkt[0], &RawSensorData.RAMPA_IRTIFA);
    UtoF(&pkt[8], &RawSensorData.AX);
    UtoF(&pkt[12], &RawSensorData.AY);
    UtoF(&pkt[16], &RawSensorData.AZ);
    // Calculate Aci from simulated AX/AY
    float tx = 0, ty = 0;
    UtoF(&pkt[20], &tx); UtoF(&pkt[24], &ty);
    RawSensorData.Aci = max(abs(tx), abs(ty));
  } 
  // Handle Mode Commands
  else if (first == 0xAA) {
    uint8_t cmd = MAX3232Serial.read();
    if (cmd == CMD_SIT_START) roket_mod = SIT_MOD;
    else if (cmd == CMD_SUT_START) roket_mod = SUT_MOD;
    else if (cmd == CMD_STOP) roket_mod = NORMAL_MOD;
  }
}

// =========================================================
// MAIN
// =========================================================
void setup() {
  MAX3232Serial.begin(115200);
  Wire.begin();
  pinMode(PYRO_ANA, OUTPUT);
  pinMode(PYRO_SURUKLENME, OUTPUT);
  digitalWrite(PYRO_ANA, LOW);
  digitalWrite(PYRO_SURUKLENME, LOW);

  mpu.initialize();
  bme.begin(0x76);

  float p = bme.readPressure() / 100.0f;
  Basinc_Kalman.init(BASINC_Q, BASINC_R, p);
  Irtifa_Kalman.init(IRTIFA_Q, IRTIFA_R, 0.0f);
  Aci_Kalman.init(ACI_Q, ACI_R, 0.0f);
}

void loop() {
  SensorOku();
  MAX3232_Dinle();

  if (roket_mod == SUT_MOD) UcusAlgoritma();

  static unsigned long last_tele = 0;
  if (millis() - last_tele >= UKBTEST_INTERVAL) {
    last_tele = millis();
    if (roket_mod == SIT_MOD) SITAlgoritma();
    else if (roket_mod == SUT_MOD) SUTAlgoritma();
  }
}
