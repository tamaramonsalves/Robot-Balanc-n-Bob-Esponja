#include <Arduino.h>
#include <Wire.h>
// ==============================================================
// Curso: ME4250 - Mecatrónica
// Proyecto: Mini Robot Auto-Balancín - Avance 2
// Lectura y calibración del sensor de inclinación MPU9255 (IMU de 9 ejes)
// Arduino Uno
// ==============================================================
//
// Conexiones MPU9255:  VCC -> 5V (o 3.3V si el módulo no tiene regulador),
//                      GND -> GND, SDA -> A4, SCL -> A5
// Solo se usan el acelerómetro y el giroscopio; el magnetómetro (AK8963)
// no es necesario para medir la inclinación.
//
// Procesamiento de las lecturas:
//   1. Acelerómetro -> ángulo absoluto a partir de la gravedad (atan2).
//      Correcto a largo plazo, pero ruidoso y sensible a vibraciones.
//   2. Giroscopio   -> velocidad angular [°/s]; integrada da el ángulo.
//      Suave a corto plazo, pero el error se acumula (deriva).
//   3. Filtro complementario: combina ambos para obtener un ángulo
//      estable y sin deriva:  θ = α·(θ + ω·dt) + (1-α)·θ_acc
// ==============================================================

// 1. DEFINICIÓN DE PINES (Adaptado a Arduino Uno y L298N) - Avance 1
// Motor A (Ej: Izquierdo)
const int ENA = 11;    // Velocidad (PWM)
const int IN1 = 10;    // Dirección 1
const int IN2 = 9;    // Dirección 2

// Motor B (Ej: Derecho)
const int ENB = 6;   // Velocidad (PWM)
const int IN3 = 8;   // Dirección 1
const int IN4 = 7;   // Dirección 2

const int BASE_SPEED = 250;  // Velocidad PWM (0-255)

// 2. PARÁMETROS DEL MPU9255
const uint8_t MPU_ADDR   = 0x68;    // AD0 a GND
const float   GYRO_SCALE = 131.0;   // LSB/(°/s) para rango ±250 °/s
const int     N_CALIB    = 500;     // Muestras para la calibración

// Orientación del sensor en el robot: el eje de las ruedas debe coincidir con
// el eje de giro del sensor. Ajustar según el montaje:
//   true  -> eje de las ruedas paralelo al eje X del sensor (inclinación = giro en X)
//   false -> eje de las ruedas paralelo al eje Y del sensor (inclinación = giro en Y)
const bool  AXLE_ALONG_X = false;
// Si al inclinar el robot hacia adelante el ángulo da negativo, cambiar a -1
const float ANGLE_SIGN   = -1.0;

// 3. PARÁMETROS DEL PROCESAMIENTO
const float DT            = 0.005;  // Tiempo de muestreo [s] (200 Hz)
const unsigned long DT_US = 5000;   // Tiempo de muestreo [us]
const float ALPHA         = 0.98;   // Filtro complementario (peso del giroscopio)

// 4. VARIABLES
float gyroBias    = 0.0;  // Offset del giroscopio [°/s]
float angleOffset = 0.0;  // Ángulo del acelerómetro con el robot vertical [°]
float accAngle    = 0.0;  // Ángulo según el acelerómetro [°]
float gyroRate    = 0.0;  // Velocidad angular corregida [°/s]
float gyroAngle   = 0.0;  // Ángulo solo integrando el giroscopio [°] (muestra la deriva)
float angle       = 0.0;  // Ángulo filtrado [°] -> salida final del sensor

unsigned long lastMicros = 0;
unsigned long lastPrint  = 0;

// Declaración de funciones
void mpuWrite(uint8_t reg, uint8_t val);
void mpuInit();
void mpuRead(float &acc, float &rate);
void calibrate();
void updateAngle();
void handleSerial();
void printTelemetry();
void moveForward();
void moveBackward();
void turnLeft();
void turnRight();
void stopMotors();

// ==============================================================
void setup() {
  Serial.begin(115200);

  pinMode(ENA, OUTPUT); pinMode(IN1, OUTPUT); pinMode(IN2, OUTPUT);
  pinMode(ENB, OUTPUT); pinMode(IN3, OUTPUT); pinMode(IN4, OUTPUT);
  stopMotors();

  Wire.begin();
  Wire.setClock(400000);  // I2C rápido (400 kHz)

  // Verificar que el sensor responde antes de calibrar. Sin esto, un cable
  // suelto da lecturas basura (~ -135°) sin ningún aviso.
  Wire.beginTransmission(MPU_ADDR);
  if (Wire.endTransmission() != 0) {
    Serial.println(F("ERROR: el MPU9255 no responde. Revisar SDA->A4, SCL->A5, VCC y GND, luego reset."));
    while (true) {}   // Detener: sin sensor no hay lectura valida
  }
  mpuInit();

  calibrate();

  Serial.println(F("Enviar 'c' para recalibrar (robot vertical y quieto)."));
  Serial.println(F("acc\tgyro\tfiltrado\tvel[°/s]"));
  lastMicros = micros();
}

void loop() {
  handleSerial();

  // Lectura a frecuencia fija (DT), necesaria para integrar el giroscopio
  unsigned long now = micros();
  if (now - lastMicros < DT_US) return;
  lastMicros += DT_US;

  updateAngle();
  printTelemetry();
}

// ==============================================================
// 5. LECTURA DEL MPU9255

void mpuWrite(uint8_t reg, uint8_t val) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(reg);
  Wire.write(val);
  Wire.endTransmission();
}

void mpuInit() {
  mpuWrite(0x6B, 0x01);   // PWR_MGMT_1: despertar el sensor
  mpuWrite(0x1A, 0x03);   // CONFIG: filtro pasa-bajo digital del giroscopio ~41 Hz
  mpuWrite(0x1B, 0x00);   // GYRO_CONFIG: ±250 °/s
  mpuWrite(0x1C, 0x00);   // ACCEL_CONFIG: ±2 g
  mpuWrite(0x1D, 0x03);   // ACCEL_CONFIG2: filtro pasa-bajo del acelerómetro ~45 Hz
}

// Lee el ángulo según el acelerómetro [°] y la velocidad angular cruda [°/s]
void mpuRead(float &acc, float &rate) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x3B);                       // Primer registro: ACCEL_XOUT_H
  Wire.endTransmission(false);
  Wire.requestFrom(MPU_ADDR, (uint8_t)14);

  int16_t ax = (Wire.read() << 8) | Wire.read();
  int16_t ay = (Wire.read() << 8) | Wire.read();
  int16_t az = (Wire.read() << 8) | Wire.read();
  Wire.read(); Wire.read();               // Temperatura (no se usa)
  int16_t gx = (Wire.read() << 8) | Wire.read();
  int16_t gy = (Wire.read() << 8) | Wire.read();
  Wire.read(); Wire.read();               // gz (no se usa para la inclinación)

  if (AXLE_ALONG_X) {
    acc  = atan2((float)ay, (float)az) * RAD_TO_DEG;
    rate = gx / GYRO_SCALE;
  } else {
    acc  = atan2(-(float)ax, (float)az) * RAD_TO_DEG;
    rate = gy / GYRO_SCALE;
  }
  acc  *= ANGLE_SIGN;
  rate *= ANGLE_SIGN;
}

// ==============================================================
// 6. CALIBRACIÓN
// Con el robot vertical y quieto se promedian N_CALIB muestras:
//  - gyroBias:    lo que mide el giroscopio en reposo (debería ser 0 °/s)
//  - angleOffset: lo que mide el acelerómetro en vertical (debería ser 0°),
//                 corrige que el sensor no esté montado perfectamente recto
void calibrate() {
  Serial.println(F("Calibrando... mantener el robot vertical y quieto"));
  float sumRate = 0.0, sumAcc = 0.0, acc, rate;
  for (int k = 0; k < N_CALIB; k++) {
    mpuRead(acc, rate);
    sumRate += rate;
    sumAcc  += acc;
    delay(2);
  }
  gyroBias    = sumRate / N_CALIB;
  angleOffset = sumAcc / N_CALIB;

  angle = gyroAngle = 0.0;
  lastMicros = micros();  // Reiniciar el reloj de muestreo (la calibración tarda ~1,5 s)
  Serial.print(F("Bias giroscopio [°/s]: ")); Serial.println(gyroBias, 3);
  Serial.print(F("Offset angulo [°]:     ")); Serial.println(angleOffset, 3);
}

// ==============================================================
// 7. PROCESAMIENTO: FILTRO COMPLEMENTARIO
// El giroscopio actúa como pasa-alta (responde a cambios rápidos) y el
// acelerómetro como pasa-baja (referencia estable a largo plazo).
void updateAngle() {
  float acc, rate;
  mpuRead(acc, rate);
  accAngle  = acc - angleOffset;
  gyroRate  = rate - gyroBias;
  gyroAngle += gyroRate * DT;
  angle = ALPHA * (angle + gyroRate * DT) + (1.0 - ALPHA) * accAngle;
}

// ==============================================================
// 8. MONITOR SERIAL

void handleSerial() {
  while (Serial.available()) {
    if (Serial.read() == 'c') calibrate();
  }
}

// Imprime cada 20 ms en formato "nombre:valor": el Serial Plotter muestra
// cada curva con su nombre para comparar en vivo las tres estimaciones.
void printTelemetry() {
  unsigned long nowMs = millis();
  if (nowMs - lastPrint < 20) return;
  lastPrint = nowMs;

  Serial.print(F("acc:"));      Serial.print(accAngle, 2);  Serial.print('\t');
  Serial.print(F("gyro:"));     Serial.print(gyroAngle, 2); Serial.print('\t');
  Serial.print(F("filtrado:")); Serial.print(angle, 2);     Serial.print('\t');
  Serial.print(F("vel:"));      Serial.println(gyroRate, 1);
}

// ==============================================================
// 9. FUNCIONES DE MOVIMIENTO (Avance 1)
void moveForward() {
  digitalWrite(IN1, HIGH); digitalWrite(IN2, LOW);
  digitalWrite(IN3, HIGH); digitalWrite(IN4, LOW);
  analogWrite(ENA, BASE_SPEED);
  analogWrite(ENB, BASE_SPEED);
}

void moveBackward() {
  digitalWrite(IN1, LOW); digitalWrite(IN2, HIGH);
  digitalWrite(IN3, LOW); digitalWrite(IN4, HIGH);
  analogWrite(ENA, BASE_SPEED);
  analogWrite(ENB, BASE_SPEED);
}

void turnLeft() {
  digitalWrite(IN1, LOW); digitalWrite(IN2, HIGH);
  digitalWrite(IN3, HIGH); digitalWrite(IN4, LOW);
  analogWrite(ENA, BASE_SPEED);
  analogWrite(ENB, BASE_SPEED);
}

void turnRight() {
  digitalWrite(IN1, HIGH); digitalWrite(IN2, LOW);
  digitalWrite(IN3, LOW); digitalWrite(IN4, HIGH);
  analogWrite(ENA, BASE_SPEED);
  analogWrite(ENB, BASE_SPEED);
}

void stopMotors() {
  digitalWrite(IN1, LOW); digitalWrite(IN2, LOW);
  digitalWrite(IN3, LOW); digitalWrite(IN4, LOW);
  analogWrite(ENA, 0);
  analogWrite(ENB, 0);
}
