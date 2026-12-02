/*
  Test de control de motores - ESP32
  Basado en "Documentación Electrónica - Semana 7 Día 3"

  2 drivers TB6612FNG:
    Driver 1 -> Motor 1 (Delantero Izq, canal B) + Motor 2 (Delantero Der, canal A)
    Driver 2 -> Motor 3 (Trasero Izq, canal A)    + Motor 4 (Trasero Der, canal B)

  NOTA: los pines de Motor 1 y Motor 2 se intercambiaron en el cableado físico
  respecto al documento original (M1 ahora usa el canal B del driver 1, M2 el A).

  STBY de ambos drivers está cableado directo a 3.3V (siempre habilitado),
  así que no se controla por software.

  Los motores del lado derecho (Motor 2 y Motor 4) están montados en espejo
  respecto a los del lado izquierdo, así que se invierte su polaridad en
  software para que ambos lados empujen hacia adelante al mismo tiempo.

  Secuencia de prueba: ADELANTE -> PARA -> ATRAS -> PARA (loop)
*/

// ---------- Pines Driver 1 (Motor 1 = del. izq. -> canal B, Motor 2 = del. der. -> canal A) ----------
const int M1_IN1 = 18;   // antes era BIN1 de Motor 2
const int M1_IN2 = 19;   // antes era BIN2 de Motor 2
const int M1_PWM = 27;   // antes era PWMB de Motor 2

const int M2_IN1 = 12;   // antes era AIN1 de Motor 1
const int M2_IN2 = 13;   // antes era AIN2 de Motor 1
const int M2_PWM = 14;   // antes era PWMA de Motor 1

// ---------- Pines Driver 2 (Motor 3 = tra. izq., Motor 4 = tra. der.) ----------
const int M3_IN1 = 5;
const int M3_IN2 = 17;
const int M3_PWM = 23;

const int M4_IN1 = 4;
const int M4_IN2 = 2;
const int M4_PWM = 16;

// ---------- Config PWM (ESP32 core 3.x) ----------
const int PWM_FREQ = 5000;
const int PWM_RES  = 8;      // 0-255
const int VELOCIDAD = 90;    // duty calibrado para M1, M3, M4

// Motor 2 es más débil que los demás; queda al máximo para emparejar velocidad
const int VELOCIDAD_M2 = 250;

// Duración de cada fase (ms)
const int T_MOVER = 1500;
const int T_PARO  = 1000;

void setup() {
  Serial.begin(115200);

  int dirPins[] = {M1_IN1, M1_IN2, M2_IN1, M2_IN2,
                    M3_IN1, M3_IN2, M4_IN1, M4_IN2};
  for (int p : dirPins) {
    pinMode(p, OUTPUT);
  }

  // Pines PWM (API nueva del core 3.x: ledcAttach en vez de ledcSetup/ledcAttachPin)
  ledcAttach(M1_PWM, PWM_FREQ, PWM_RES);
  ledcAttach(M2_PWM, PWM_FREQ, PWM_RES);
  ledcAttach(M3_PWM, PWM_FREQ, PWM_RES);
  ledcAttach(M4_PWM, PWM_FREQ, PWM_RES);

  detenerMotores();
}

void loop() {
  Serial.println("Adelante");
  avanzar(VELOCIDAD);
  delay(T_MOVER);

  Serial.println("Para");
  detenerMotores();
  delay(T_PARO);

  Serial.println("Atras");
  retroceder(VELOCIDAD);
  delay(T_MOVER);

  Serial.println("Para");
  detenerMotores();
  delay(T_PARO);
}

// ---------- Funciones de movimiento ----------
// "adelante" ya viene corregido por lado: M2 y M4 invierten su polaridad
// internamente para que las 4 ruedas empujen hacia el mismo lado físico.

void avanzar(int vel) {
  setMotor(M1_IN1, M1_IN2, M1_PWM, true,  vel);
  setMotor(M2_IN1, M2_IN2, M2_PWM, false, VELOCIDAD_M2); // invertido (lado derecho)
  setMotor(M3_IN1, M3_IN2, M3_PWM, true,  vel);
  setMotor(M4_IN1, M4_IN2, M4_PWM, false, vel);          // invertido (lado derecho)
}

void retroceder(int vel) {
  setMotor(M1_IN1, M1_IN2, M1_PWM, false, vel);
  setMotor(M2_IN1, M2_IN2, M2_PWM, true,  VELOCIDAD_M2); // invertido (lado derecho)
  setMotor(M3_IN1, M3_IN2, M3_PWM, false, vel);
  setMotor(M4_IN1, M4_IN2, M4_PWM, true,  vel);          // invertido (lado derecho)
}

void detenerMotores() {
  digitalWrite(M1_IN1, LOW); digitalWrite(M1_IN2, LOW);
  digitalWrite(M2_IN1, LOW); digitalWrite(M2_IN2, LOW);
  digitalWrite(M3_IN1, LOW); digitalWrite(M3_IN2, LOW);
  digitalWrite(M4_IN1, LOW); digitalWrite(M4_IN2, LOW);

  ledcWrite(M1_PWM, 0);
  ledcWrite(M2_PWM, 0);
  ledcWrite(M3_PWM, 0);
  ledcWrite(M4_PWM, 0);
}

// in1/in2: pines de dirección del canal; pwmPin: pin PWM del canal
// adelante = true -> in1=HIGH, in2=LOW ; false -> invertido
void setMotor(int in1, int in2, int pwmPin, bool adelante, int vel) {
  digitalWrite(in1, adelante ? HIGH : LOW);
  digitalWrite(in2, adelante ? LOW  : HIGH);
  ledcWrite(pwmPin, vel);
}
