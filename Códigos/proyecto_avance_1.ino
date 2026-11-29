#include <Arduino.h>
// ==============================================================
// Curso: ME4250 - Mecatrónica
// Proyecto: Mini Robot Auto-Balancín - Avance 1
// Adaptado para Arduino Uno con driver L298N
// ==============================================================

// 1. DEFINICIÓN DE PINES (Adaptado a Arduino Uno y L298N)
// Motor A (Ej: Izquierdo)
const int ENA = 6;    // Velocidad (PWM)
const int IN1 = 7;    // Dirección 1
const int IN2 = 8;    // Dirección 2

// Motor B (Ej: Derecho)
const int ENB = 11;   // Velocidad (PWM)
const int IN3 = 10;   // Dirección 1
const int IN4 = 9;   // Dirección 2

const int BASE_SPEED = 250;  // Velocidad PWM (0-255)

void setup() {
  Serial.begin(9600);
  
  // Configuración de pines como salida
  pinMode(ENA, OUTPUT); pinMode(IN1, OUTPUT); pinMode(IN2, OUTPUT);
  pinMode(ENB, OUTPUT); pinMode(IN3, OUTPUT); pinMode(IN4, OUTPUT);
  
  stopMotors();
}

void loop() {
  // 2. SECUENCIA DE PRUEBA DE MOTORES PARA AVANCE 1
  
  Serial.println("Estado: Avanzando...");
  moveForward();
  delay(2000);
  
  Serial.println("Estado: Detenido.");
  stopMotors();
  delay(1000);
  
  Serial.println("Estado: Retrocediendo...");
  moveBackward();
  delay(2000);
  
  Serial.println("Estado: Detenido.");
  stopMotors();
  delay(1000);
  
  Serial.println("Estado: Girando a la izquierda...");
  turnLeft();
  delay(1000);
  
  Serial.println("Estado: Detenido.");
  stopMotors();
  delay(1000);
  
  Serial.println("Estado: Girando a la derecha...");
  turnRight();
  delay(1000);
  
  Serial.println("Estado: Secuencia completada. Reiniciando en 5 segundos...");
  stopMotors();
  delay(5000);

  // Lógica de seguimiento de línea y balanceo del robot se implementará en los próximos avances del proyecto.
}

// 3. FUNCIONES DE MOVIMIENTO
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