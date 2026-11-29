#include <Arduino.h>
#include <Wire.h>
#include <avr/wdt.h>
// ==============================================================
// Curso: ME4250 - Mecatrónica
// Proyecto: Mini Robot Auto-Balancín - Avance 3
// Auto-balanceo: SENSOR (MPU9255 + filtro complementario) -> CONTROL (PID)
// -> MOTORES (L298N). Arduino Uno
// ==============================================================
//
// Conexiones MPU9255: VCC -> 5V, GND -> GND, SDA -> A4, SCL -> A5
// Se usan el acelerómetro y el giroscopio (sin magnetómetro).
//
// Procesamiento de las lecturas:
//   1. Acelerómetro -> ángulo absoluto a partir de la gravedad (atan2).
//   2. Giroscopio   -> velocidad angular [°/s].
//   3. Filtro complementario: θ = α·(θ + ω·dt) + (1-α)·θ_acc
// ==============================================================

// 1. PINES (Arduino Uno + L298N)
// Motor A (izquierdo)
const int ENA = 5;     // Velocidad (PWM)
const int IN1 = 10;    // Dirección 1
const int IN2 = 9;     // Dirección 2

// Motor B (derecho)
const int ENB = 6;     // Velocidad (PWM)
const int IN3 = 8;     // Dirección 1
const int IN4 = 7;     // Dirección 2

const int BASE_SPEED = 250;  // PWM por defecto de las funciones de movimiento (0-255)

// 2. PARÁMETROS DEL MPU9255
const uint8_t MPU_ADDR   = 0x68;    // AD0 a GND
const float   GYRO_SCALE = 131.0;   // LSB/(°/s), rango ±250 °/s
const int     N_CALIB    = 500;     // Muestras de calibración

// Montaje del sensor:
//   true  -> eje de las ruedas paralelo al eje X del sensor (inclinación = giro en X)
//   false -> eje de las ruedas paralelo al eje Y del sensor (inclinación = giro en Y)
const bool  AXLE_ALONG_X = false;
const float ANGLE_SIGN   = -1.0;    // Signo del ángulo: inclinación hacia adelante = positivo
const float ANGLE_OFFSET = 3.28;    // Lectura cruda [°] en el punto medio entre los topes (cero del ángulo)

// 3. PARÁMETROS DEL PROCESAMIENTO
const float DT            = 0.005;  // Período de muestreo [s] (200 Hz)
const unsigned long DT_US = 5000;   // Período de muestreo [µs]
const float ALPHA         = 0.99;   // Peso del giroscopio en el filtro complementario
                                    // (constante de tiempo α·DT/(1-α) ≈ 0,5 s)

// 4. VARIABLES DEL SENSOR
float gyroBias    = 0.0;  // Offset del giroscopio [°/s]
float accAngle    = 0.0;  // Ángulo según el acelerómetro [°]
float gyroRate    = 0.0;  // Velocidad angular sin offset [°/s]
float gyroAngle   = 0.0;  // Ángulo integrando solo el giroscopio [°]
float angle       = 0.0;  // Ángulo filtrado [°]

unsigned long lastMicros = 0;  // Inicio del último ciclo de control [µs]
unsigned long lastPrint  = 0;  // Última telemetría [ms]

// 5. CONTROLADOR PID
//   Kp [PWM/°], Ki [PWM/(°·s)], Kd [PWM/(°/s)]
const float KP = 18.0;
const float KI = 0.0;
const float KD = 0.3;
// Filtro pasa-bajo del término D: dRate += D_ALPHA·(ω - dRate)
// Frecuencia de corte fc ≈ -ln(1-D_ALPHA)/(2π·DT): 1.0 = sin filtro, 0.5 ≈ 22 Hz, 0.3 ≈ 11 Hz, 0.15 ≈ 5 Hz
const float D_ALPHA = 0.15;

// Realimentación de velocidad: θ_ref = SETPOINT - KV·v_est, v_est = u promediada
const float KV      = 0.05;    // [°/PWM] (0 = desactivada)
const float V_ALPHA = 0.01;   // Filtro de v_est: vEst += V_ALPHA·(u - vEst), constante de tiempo DT/V_ALPHA = 0,5 s
const float V_MAX   = 3.0;    // [°] Desplazamiento máximo de θ_ref

const float SETPOINT       = 0.3;   // Ángulo de equilibrio [°] (centro de masa sobre el eje)
const int   PWM_MAX        = 255;    // Límite de la salida del PID
const int   MOTOR_DEADBAND = 70;     // PWM mínimo con el que arrancan las ruedas
const float DB_RAMP        = 15.0;   // |u| [PWM] en el que la compensación llega a MOTOR_DEADBAND
const float MOTOR_SIGN     = 1.0;   // Sentido de giro de los motores según el cableado
const float TRIM_A         = 1.0;    // Factor de PWM del motor A (izquierdo)
const float TRIM_B         = 1.0;   // Factor de PWM del motor B (derecho)

// 6. SEGURIDAD
const float REST_ANGLE     = 13.0;   // [°] Umbral de caída (tope mecánico ~±15°)
const float REST_TIME      = 1.5;    // [s] Tiempo continuo más allá de REST_ANGLE para apagar
const unsigned int REST_TICKS = (unsigned int)(REST_TIME / DT);  // = 300 ciclos de control
const float RESTART_ANGLE  = 3.0;    // [°] |ángulo - SETPOINT| para reanudar el equilibrio
const float CUTOFF_ANGLE   = 25.0;   // [°] Corte inmediato de los motores

// LED de estado (LED integrado, pin 13):
//   encendido fijo           -> calibrando
//   N parpadeos + pausa      -> caído / esperando; N = causa del último arranque
//                               (ver DIAGNÓSTICO DE REINICIOS)
//   parpadeo rápido          -> fallo de lectura del sensor
//   apagado                  -> equilibrando
const int LED_PIN = LED_BUILTIN;

// Diagnóstico de reinicios: las variables en ".noinit" no se borran al
// arrancar, por lo que se conservan en un reinicio mientras haya tensión.
const uint16_t RESET_MAGIC = 0xA55A;
const uint8_t  WDT_MAGIC   = 0x5A;
uint8_t  resetCode = 1;     // Causa del último arranque (código del LED)
uint16_t resetMagic         __attribute__((section(".noinit")));  // = RESET_MAGIC si la RAM se conservó
uint8_t  wdtFlag            __attribute__((section(".noinit")));  // = WDT_MAGIC si actuó el watchdog
uint8_t  wdtStage           __attribute__((section(".noinit")));  // Etapa del lazo al actuar el watchdog
volatile uint8_t loopStage  __attribute__((section(".noinit")));  // Etapa actual del lazo

// Registro de datos en RAM (ver REGISTRO DE DATOS). En ".noinit": se conserva
// en un reinicio con tensión (p. ej. al conectar el USB y abrir el monitor serial).
const uint8_t  LOG_EVERY   = 8;     // Una muestra cada 8 ciclos de control (40 ms, 25 Hz)
const uint16_t LOG_SAMPLES = 260;   // Capacidad: 260 muestras = 10,4 s
const uint16_t LOG_MAGIC   = 0xC0DE;
struct LogSample {
  int16_t angle;    // Ángulo [0,01°]
  int8_t  target;   // θ_ref - SETPOINT [0,025°] (±V_MAX cabe en int8)
  int8_t  u;        // Salida del PID [2 PWM]
};
LogSample logBuf[LOG_SAMPLES] __attribute__((section(".noinit")));
uint16_t  logMagic            __attribute__((section(".noinit")));  // = LOG_MAGIC si el registro es válido
uint16_t  logCount            __attribute__((section(".noinit")));  // Muestras guardadas
bool      logActive = false;    // true mientras se puede grabar en esta ejecución
uint8_t   logTick   = 0;        // Ciclos que faltan para la próxima muestra

// 7. VARIABLES DEL CONTROL
float iTerm     = 0.0;    // Término integral acumulado [PWM]
float pidOutput = 0.0;    // Salida del PID [PWM], positivo = adelante
float dRate     = 0.0;    // Velocidad angular filtrada para el término D [°/s]
float vEst      = 0.0;    // Velocidad estimada (salida del PID promediada) [PWM]
float target    = SETPOINT;  // Ángulo de referencia actual θ_ref [°]
bool  balancing = true;   // false mientras el robot está caído
bool  sensorError = false;  // true mientras falla la lectura del MPU9255
unsigned int restCounter = 0;  // Ciclos seguidos más allá de REST_ANGLE

// Declaración de funciones
void mpuWrite(uint8_t reg, uint8_t val);
void mpuInit();
bool mpuRead(float &acc, float &rate);
void calibrate();
bool updateAngle();
void resetPID();
void updatePID();
void driveMotors(float u);
void printParams();
void printTelemetry();
void updateStatusLed();
void reportResetCause();
void watchdogEnable();
void moveForward(int speed = BASE_SPEED);
void moveBackward(int speed = BASE_SPEED);
void turnLeft();
void turnRight();
void stopMotors();
void setSpeed(int speed);
void logBegin();
void logSample();
void logDump();

// ==============================================================
void setup() {
  // Desactivar el watchdog (queda activo tras un reinicio por watchdog)
  MCUSR = 0;
  wdt_disable();

  Serial.begin(115200);

  pinMode(ENA, OUTPUT); pinMode(IN1, OUTPUT); pinMode(IN2, OUTPUT);
  pinMode(ENB, OUTPUT); pinMode(IN3, OUTPUT); pinMode(IN4, OUTPUT);
  pinMode(LED_PIN, OUTPUT);
  stopMotors();

  reportResetCause();
  logBegin();

  Wire.begin();
  Wire.setClock(100000);            // I2C a 100 kHz
  Wire.setWireTimeout(3000, true);  // Timeout de 3 ms, reinicia el bus

  // Detener el programa si el sensor no responde
  Wire.beginTransmission(MPU_ADDR);
  if (Wire.endTransmission() != 0) {
    Serial.println(F("ERROR: el MPU9255 no responde. Revisar SDA->A4, SCL->A5, VCC y GND, luego reset."));
    while (true) {}
  }
  mpuInit();
  delay(100);   // Arranque del giroscopio

  calibrate();

  printParams();
  lastMicros = micros();

  watchdogEnable();   // Watchdog de ~60 ms
}

void loop() {
  wdt_reset();
  loopStage = 0;

  // La interrupción del watchdog actuó pero el lazo se recuperó: avisar y rearmar
  if (wdtFlag == WDT_MAGIC) {
    Serial.print(F("AVISO: lazo bloqueado >60 ms en la etapa "));
    Serial.println(wdtStage);
    wdtFlag = 0;
    watchdogEnable();
  }

  // Ciclo de control cada DT
  unsigned long now = micros();
  if (now - lastMicros < DT_US) return;
  lastMicros += DT_US;

  loopStage = 1;                 // Etapa 1: lectura del sensor (I2C)
  if (updateAngle()) {
    sensorError = false;
    loopStage = 2;               // Etapa 2: PID y motores
    updatePID();
  } else {
    // Lectura fallida: motores apagados, aviso al inicio de cada racha de fallos
    loopStage = 2;
    stopMotors();
    if (!sensorError) {
      sensorError = true;
      Serial.println(F("ERROR: fallo de lectura del MPU9255, motores apagados."));
    }
  }
  logSample();
  loopStage = 3;                 // Etapa 3: telemetría serial
  printTelemetry();
  updateStatusLed();
}

// ==============================================================
// 8. SENSOR: LECTURA DEL MPU9255

// Escribe un registro del sensor
void mpuWrite(uint8_t reg, uint8_t val) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(reg);
  Wire.write(val);
  Wire.endTransmission();
}

void mpuInit() {
  mpuWrite(0x6B, 0x01);   // PWR_MGMT_1: despertar el sensor, reloj PLL
  mpuWrite(0x1A, 0x03);   // CONFIG: filtro pasa-bajo del giroscopio ~41 Hz
  mpuWrite(0x1B, 0x00);   // GYRO_CONFIG: ±250 °/s
  mpuWrite(0x1C, 0x00);   // ACCEL_CONFIG: ±2 g
  mpuWrite(0x1D, 0x03);   // ACCEL_CONFIG2: filtro pasa-bajo del acelerómetro ~45 Hz
}

// Lee el ángulo según el acelerómetro [°] y la velocidad angular cruda [°/s].
// Devuelve false si falla la comunicación I2C (acc y rate no se modifican).
bool mpuRead(float &acc, float &rate) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x3B);                       // Primer registro: ACCEL_XOUT_H
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom(MPU_ADDR, (uint8_t)14) != 14) return false;

  // 14 bytes (int16, byte alto primero): acel. X/Y/Z, temperatura, giro X/Y/Z
  uint8_t buf[14];
  for (uint8_t k = 0; k < 14; k++) buf[k] = Wire.read();

  int16_t ax = (int16_t)(((uint16_t)buf[0]  << 8) | buf[1]);
  int16_t ay = (int16_t)(((uint16_t)buf[2]  << 8) | buf[3]);
  int16_t az = (int16_t)(((uint16_t)buf[4]  << 8) | buf[5]);
  int16_t gx = (int16_t)(((uint16_t)buf[8]  << 8) | buf[9]);
  int16_t gy = (int16_t)(((uint16_t)buf[10] << 8) | buf[11]);

  if (AXLE_ALONG_X) {
    acc  = atan2((float)ay, (float)az) * RAD_TO_DEG;
    rate = gx / GYRO_SCALE;
  } else {
    acc  = atan2(-(float)ax, (float)az) * RAD_TO_DEG;
    rate = gy / GYRO_SCALE;
  }
  acc  *= ANGLE_SIGN;
  rate *= ANGLE_SIGN;
  return true;
}

// ==============================================================
// 9. SENSOR: CALIBRACIÓN
// Con el robot quieto promedia N_CALIB lecturas válidas: bias del giroscopio y
// ángulo inicial. El equilibrio empieza solo si el robot está cerca de SETPOINT.
void calibrate() {
  stopMotors();
  digitalWrite(LED_PIN, HIGH);   // LED fijo: calibrando
  Serial.print(F("Calibrando... mantener el robot quieto (t="));
  Serial.print(millis()); Serial.println(F(" ms)"));
  float sumRate = 0.0, sumAcc = 0.0, acc, rate;
  for (int k = 0; k < N_CALIB; ) {
    wdt_reset();
    if (mpuRead(acc, rate)) {
      sumRate += rate;
      sumAcc  += acc;
      k++;
    }
    delay(2);
  }
  gyroBias = sumRate / N_CALIB;
  float rawAngle = sumAcc / N_CALIB;

  angle = gyroAngle = rawAngle - ANGLE_OFFSET;   // El filtro arranca en el ángulo medido
  resetPID();
  balancing   = (fabs(angle - SETPOINT) < RESTART_ANGLE);
  restCounter = 0;
  lastMicros  = micros();
  digitalWrite(LED_PIN, LOW);
  Serial.print(F("Bias giroscopio [°/s]: ")); Serial.println(gyroBias, 3);
  Serial.print(F("Angulo crudo [°]:      ")); Serial.println(rawAngle, 2);
  Serial.print(F("Angulo inicial [°]:    ")); Serial.println(angle, 2);
}

// ==============================================================
// 10. SENSOR: FILTRO COMPLEMENTARIO
// Devuelve false si falla la lectura del sensor (no se modifica ningún estado).
bool updateAngle() {
  float acc, rate;
  if (!mpuRead(acc, rate)) return false;
  accAngle  = acc - ANGLE_OFFSET;
  gyroRate  = rate - gyroBias;
  gyroAngle += gyroRate * DT;
  angle = ALPHA * (angle + gyroRate * DT) + (1.0 - ALPHA) * accAngle;
  return true;
}

// ==============================================================
// 11. CONTROL: CONTROLADOR PID + SEGURIDAD
//   u = Kp·e + Ki·∫e dt + Kd·ω_f,   e = θ - θ_ref,   ω_f = velocidad angular filtrada
//   θ_ref = SETPOINT - KV·v_est (limitado a ±V_MAX),   v_est = u promediada
// u > 0: robot inclinado hacia adelante -> las ruedas avanzan.

void resetPID() {
  iTerm     = 0.0;
  pidOutput = 0.0;
  vEst      = 0.0;
  target    = SETPOINT;
}

void updatePID() {
  dRate += D_ALPHA * (gyroRate - dRate);   // Filtro del término D (cada ciclo)

  // Detección de caída: corte inmediato más allá de CUTOFF_ANGLE, o tras
  // REST_TICKS ciclos seguidos más allá de REST_ANGLE
  if (balancing) {
    if (fabs(angle) > CUTOFF_ANGLE) {
      balancing = false;
      Serial.println(F("Angulo fuera de rango: corte inmediato de motores."));
    } else if (fabs(angle) > REST_ANGLE) {
      if (++restCounter >= REST_TICKS) {
        balancing = false;
        Serial.println(F("Robot caido: motores apagados. Levantar a vertical para reanudar."));
      }
    } else {
      restCounter = 0;
    }
  }

  // Robot caído: motores apagados hasta volver cerca de SETPOINT
  if (!balancing) {
    if (fabs(angle - SETPOINT) < RESTART_ANGLE) {
      balancing   = true;
      restCounter = 0;
      resetPID();
    } else {
      stopMotors();
      resetPID();
      return;
    }
  }

  // Referencia desplazada en contra de la velocidad estimada
  vEst  += V_ALPHA * (pidOutput - vEst);
  target = SETPOINT - constrain(KV * vEst, -V_MAX, V_MAX);

  float error = angle - target;

  float pTerm = KP * error;

  iTerm += KI * error * DT;                       // Integral en unidades de PWM
  iTerm  = constrain(iTerm, -PWM_MAX, PWM_MAX);   // Anti-windup

  float dTerm = KD * dRate;

  pidOutput = constrain(pTerm + iTerm + dTerm, -PWM_MAX, PWM_MAX);
  driveMotors(MOTOR_SIGN * pidOutput);
}

// Aplica u a los motores: sentido según el signo, PWM = |u| + compensación de
// la zona muerta. La compensación crece de 0 a MOTOR_DEADBAND en los primeros
// DB_RAMP de |u| (DB_RAMP = 0: compensación completa desde |u| = 1).
void driveMotors(float u) {
  float mag = fabs(u);
  if (mag < 1.0) {
    stopMotors();
    return;
  }
  float comp = (DB_RAMP > 0.0) ? MOTOR_DEADBAND * fmin(1.0, mag / DB_RAMP) : MOTOR_DEADBAND;
  int pwm = constrain((int)(mag + comp), 0, PWM_MAX);
  if (u > 0) moveForward(pwm);
  else       moveBackward(pwm);
}

// ==============================================================
// 12. MONITOR SERIAL (solo salida)

// Imprime los parámetros cargados
void printParams() {
  Serial.print(F("Kp=")); Serial.print(KP, 3);
  Serial.print(F(" Ki=")); Serial.print(KI, 3);
  Serial.print(F(" Kd=")); Serial.print(KD, 3);
  Serial.print(F(" Kv=")); Serial.print(KV, 3);
  Serial.print(F(" set=")); Serial.print(SETPOINT, 2);
  Serial.print(F(" deadband=")); Serial.println(MOTOR_DEADBAND);
}

// Telemetría cada 20 ms en formato "nombre:valor" para el Serial Plotter:
// ángulo, referencia θ_ref, velocidad angular y salida del PID
void printTelemetry() {
  unsigned long nowMs = millis();
  if (nowMs - lastPrint < 20) return;
  lastPrint = nowMs;

  Serial.print(F("angulo:")); Serial.print(angle, 2);    Serial.print(',');
  Serial.print(F("set:"));    Serial.print(target, 2);   Serial.print(',');
  Serial.print(F("vel:"));    Serial.print(gyroRate, 1); Serial.print(',');
  Serial.print(F("u:"));      Serial.println(pidOutput, 0);
}

// ==============================================================
// 13. DIAGNÓSTICO DE REINICIOS
// Código del LED (N parpadeos) según la causa del último arranque:
//   1 -> encendido o corte total de la alimentación
//   2 -> watchdog en la lectura del sensor (I2C)
//   3 -> watchdog en el PID / los motores
//   4 -> watchdog en la telemetría serial u otra parte del lazo
//   5 -> reinicio sin watchdog (caída de tensión, ruido en RESET, botón reset
//        o apertura del monitor serial)

// Interrupción del watchdog: apaga los motores y guarda la etapa del lazo
ISR(WDT_vect) {
  digitalWrite(IN1, LOW); digitalWrite(IN2, LOW);
  digitalWrite(IN3, LOW); digitalWrite(IN4, LOW);
  wdtStage = loopStage;
  wdtFlag  = WDT_MAGIC;
}

// Watchdog en modo interrupción + reinicio (~64 ms cada uno)
void watchdogEnable() {
  cli();
  wdt_reset();
  WDTCSR = _BV(WDCE) | _BV(WDE);
  WDTCSR = _BV(WDIE) | _BV(WDE) | _BV(WDP1);
  sei();
}

// Determina la causa del arranque (resetCode) y la imprime
void reportResetCause() {
  bool warm = (resetMagic == RESET_MAGIC);       // RAM conservada
  bool wdt  = warm && (wdtFlag == WDT_MAGIC);
  uint8_t stage = wdtStage;
  resetMagic = RESET_MAGIC;
  wdtFlag    = 0;
  loopStage  = 0;

  if (!warm) {
    resetCode = 1;
  } else if (wdt) {
    resetCode = (stage == 1) ? 2 : (stage == 2) ? 3 : 4;   // Etapa 1, 2, 3/otra
  } else {
    resetCode = 5;
  }
  Serial.print(F("Arranque, codigo ")); Serial.print(resetCode);
  switch (resetCode) {
    case 1:  Serial.println(F(": encendido / corte total de alimentacion")); break;
    case 2:  Serial.println(F(": WATCHDOG en lectura del sensor (I2C)")); break;
    case 3:  Serial.println(F(": WATCHDOG en PID/motores")); break;
    case 4:  Serial.println(F(": WATCHDOG en serial u otra parte")); break;
    default: Serial.println(F(": reinicio sin watchdog (caida de tension, ruido en RESET o boton/monitor serial)")); break;
  }
}

// LED de estado (ver LED_PIN)
void updateStatusLed() {
  unsigned long t = millis();
  bool on;
  if (sensorError)     on = (t / 50) % 2;    // Parpadeo rápido (10 Hz)
  else if (!balancing) {
    // resetCode parpadeos de 200 ms (uno cada 500 ms), luego 1,5 s de pausa
    unsigned long period = resetCode * 500UL + 1500UL;
    unsigned long ph = t % period;
    on = (ph < resetCode * 500UL) && (ph % 500UL < 200UL);
  }
  else                 on = false;           // Equilibrando
  digitalWrite(LED_PIN, on ? HIGH : LOW);
}

// ==============================================================
// 14. MOTORES: FUNCIONES DE MOVIMIENTO
// moveForward/moveBackward: velocidad PWM opcional (por defecto BASE_SPEED)
void moveForward(int speed) {
  digitalWrite(IN1, HIGH); digitalWrite(IN2, LOW);
  digitalWrite(IN3, HIGH); digitalWrite(IN4, LOW);
  setSpeed(speed);
}

void moveBackward(int speed) {
  digitalWrite(IN1, LOW); digitalWrite(IN2, HIGH);
  digitalWrite(IN3, LOW); digitalWrite(IN4, HIGH);
  setSpeed(speed);
}

void turnLeft() {
  digitalWrite(IN1, LOW); digitalWrite(IN2, HIGH);
  digitalWrite(IN3, HIGH); digitalWrite(IN4, LOW);
  setSpeed(BASE_SPEED);
}

void turnRight() {
  digitalWrite(IN1, HIGH); digitalWrite(IN2, LOW);
  digitalWrite(IN3, LOW); digitalWrite(IN4, HIGH);
  setSpeed(BASE_SPEED);
}

// PWM de ambos motores con su factor de ajuste (TRIM_A, TRIM_B)
void setSpeed(int speed) {
  analogWrite(ENA, constrain((int)(speed * TRIM_A + 0.5), 0, PWM_MAX));
  analogWrite(ENB, constrain((int)(speed * TRIM_B + 0.5), 0, PWM_MAX));
}

void stopMotors() {
  digitalWrite(IN1, LOW); digitalWrite(IN2, LOW);
  digitalWrite(IN3, LOW); digitalWrite(IN4, LOW);
  analogWrite(ENA, 0);
  analogWrite(ENB, 0);
}

// ==============================================================
// 15. REGISTRO DE DATOS
// Graba ángulo, θ_ref y u cada 40 ms desde el primer ciclo de equilibrio hasta
// llenar el registro. Solo se graba en un registro vacío: los datos guardados
// no se borran ni se sobrescriben al reiniciar ni al llenarse.
// Se vacía al cortar por completo la alimentación (baterías apagadas y USB
// desconectado). Al arrancar con datos guardados, se envían por el puerto serial
// y el programa espera un carácter del monitor serial antes de continuar.

// Valida el registro al arrancar; si hay datos, los envía y espera un carácter
void logBegin() {
  if (logMagic != LOG_MAGIC || logCount > LOG_SAMPLES) {   // Encendido: RAM sin datos válidos
    logMagic = LOG_MAGIC;
    logCount = 0;
  }
  logTick   = 0;
  logActive = (logCount == 0);
  if (logActive) Serial.println(F("Registro vacio: se graba al empezar a equilibrar."));
  else {
    logDump();
    digitalWrite(LED_PIN, HIGH);   // LED fijo: esperando
    Serial.println(F("Enviar cualquier caracter para continuar."));
    while (!Serial.available()) {}
    while (Serial.available()) Serial.read();
    digitalWrite(LED_PIN, LOW);
  }
}

// Guarda una muestra cada LOG_EVERY ciclos de control
void logSample() {
  if (!logActive) return;
  if (logCount == 0 && !balancing) return;   // Empieza con el primer ciclo de equilibrio
  if (logTick > 0) { logTick--; return; }
  logTick = LOG_EVERY - 1;

  if (logCount == 0) Serial.println(F("Registro iniciado."));
  LogSample &s = logBuf[logCount];
  s.angle  = (int16_t)constrain(lround(angle * 100.0), -32000L, 32000L);
  s.target = (int8_t)constrain(lround((target - SETPOINT) / 0.025), -127L, 127L);
  s.u      = (int8_t)constrain(lround(pidOutput / 2.0), -127L, 127L);
  logCount++;

  if (logCount >= LOG_SAMPLES) {             // Lleno: se detiene, los datos se conservan
    logActive = false;
    Serial.println(F("Registro lleno: grabacion detenida."));
  }
}

// Envía el registro en formato CSV: t [ms], ángulo [°], θ_ref [°], u [PWM]
void logDump() {
  Serial.print(F("=== REGISTRO: ")); Serial.print(logCount);
  Serial.print(F(" muestras cada ")); Serial.print(LOG_EVERY * (DT_US / 1000));
  Serial.println(F(" ms ==="));
  Serial.println(F("t_ms,angulo,set,u"));
  for (uint16_t k = 0; k < logCount; k++) {
    Serial.print((uint32_t)k * LOG_EVERY * (DT_US / 1000)); Serial.print(',');
    Serial.print(logBuf[k].angle * 0.01, 2);   Serial.print(',');
    Serial.print(SETPOINT + logBuf[k].target * 0.025, 2);  Serial.print(',');
    Serial.println(logBuf[k].u * 2);
  }
  Serial.println(F("=== FIN DEL REGISTRO ==="));
}
