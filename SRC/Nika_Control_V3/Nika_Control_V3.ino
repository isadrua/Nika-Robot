/*
  Nika_Control_V3 - ESP32

  Cambios de esta version (sobre la V2):
    - CONTROL DE VELOCIDAD POR RUEDA (lazo cerrado PI): cada rueda mide su
      velocidad con su encoder y corrige su PWM para llegar a la velocidad
      pedida, aunque un motor sea mas debil o tenga mas friccion (los
      traseros, por ejemplo). Se mide una sola vez con el comando "velcal".
    - ENCODERS CON SIGNO: suman al ir hacia adelante y restan al ir hacia
      atras (el sentido sale del que se le ordena al motor, porque el
      encoder tiene un solo canal).
    - Sigue igual: rampa de arranque, hombre muerto y freno simultaneo.

  Ruedas mecanum emparejadas por lado (M1 y M3 izquierda, M2 y M4 derecha):
    avance  = las 4 ruedas hacia adelante
    lateral = lado izquierdo en un sentido y lado derecho en el contrario
    giro    = diagonal: M1+M4 contra M2+M3
  Si "lateral derecha" te lleva a la izquierda, cambia SENTIDO_LATERAL a -1.
  Si "giro derecha" gira a la izquierda, cambia SENTIDO_GIRO a -1.

  --- Por el Monitor Serie (115200) ---
    m1..m4 / fin          -> calibrar un motor
    pwm1..pwm4 <valor>    -> PWM fijo de cada motor (0-255);  pwm = mostrar
    <numero>              -> avanza esa cantidad de cm (ej: 30)
    paso <av> <lat> <giro>-> movimiento combinado en cm de recorrido de rueda
    lat <cm> / giro <cm>  -> atajos de paso
    reset                 -> pone en 0 los contadores de encoder
    leer                  -> monitor de encoders y velocidades en vivo
    velcal                -> mide cuanto da cada motor (UNA vez; el robot avanza ~40 cm)
    vel                   -> muestra velocidades de calibracion y ganancias
    kp <valor> / ki <valor> -> ajusta el control PI (se guarda)
    lazo 1 / lazo 0       -> enciende / apaga el control de velocidad por rueda
    stop / freno          -> frena los 4 motores a la vez

  --- Por I2C (desde la Raspberry), esclavo 0x08, SDA=21, SCL=22 ---
    La Raspberry escribe: [comando, datos...]
      0 STOP       (freno)
      1 AVANZAR    [cm]                                  int16
      2 PASO       [avance_mm, lateral_mm, giro_mm]      int16 x3
      3 MOVER      [avance, lateral, giro]               int8 x3, -100..100
      4 RESET_ENC  (pone los contadores en 0)
    La Raspberry lee 25 bytes:
      byte 0        estado (0 libre, 1 moviendo, 2 listo, 3 tiempo, 4 error)
      bytes 1-16    pulsos de M1..M4 (int32 cada uno, little endian)
      bytes 17-24   pulsos por cm x100 de M1..M4 (uint16 cada uno; 0 = sin calibrar)
    Los encoders cuentan con signo: adelante suma, atras resta (sentido ordenado).
*/

#include <Preferences.h>
#include <Wire.h>
#include <soc/gpio_struct.h>
Preferences prefs;

// ---------- I2C (esclavo) ----------
const uint8_t I2C_ADDR = 0x08;
const int I2C_SDA = 21;
const int I2C_SCL = 22;

#define CMD_STOP      0
#define CMD_AVANZAR   1
#define CMD_PASO      2
#define CMD_MOVER     3
#define CMD_RESET_ENC 4

#define ST_LIBRE    0
#define ST_MOVIENDO 1
#define ST_LISTO    2
#define ST_TIEMPO   3
#define ST_ERROR    4

volatile uint8_t estadoI2C = ST_LIBRE;
volatile uint8_t cmdI2C = 255;           // 255 = ningun comando pendiente
volatile uint8_t rx[6] = {0, 0, 0, 0, 0, 0};
volatile uint16_t ppcm100[4] = {0, 0, 0, 0};   // pulsos/cm x100, para mandar por I2C

const unsigned long TIEMPO_MAX_MS = 5000;     // tiempo maximo de un paso
const float MAX_PASO_I2C_CM = 30.0;           // maximo recorrido de una rueda en un paso por I2C
const unsigned long WATCHDOG_MANUAL_MS = 500; // sin ordenes continuas este tiempo = frena
const float ESCALA_MIN = 0.6;                 // fraccion minima del PWM en control continuo (evita que se atasquen)
unsigned long tInicioAvance = 0;
unsigned long tUltimoMover = 0;

// ---------- Rampa de arranque (control continuo) ----------
const int RAMPA_PWM = 6;                      // cambio maximo de PWM cada RAMPA_MS (255 = sin rampa)
const unsigned long RAMPA_MS = 10;
unsigned long tRampa = 0;
int pwmObj[4] = {0, 0, 0, 0};                 // PWM que se quiere
int pwmAct[4] = {0, 0, 0, 0};                 // PWM que lleva ahora
bool dirObj[4] = {true, true, true, true};
bool dirAct[4] = {true, true, true, true};

// ---------- Control de velocidad por rueda (lazo cerrado PI) ----------
// Cada rueda compara su velocidad medida con la pedida y corrige su PWM.
// Antes de usarlo hay que correr "velcal" una vez (mide cuanto da cada motor).
const unsigned long CTRL_MS = 20;          // el lazo corre a 50 Hz
const int PWM_MIN = 30;                    // PWM minimo para que un motor arranque
const float I_MAX = 60.0;                  // tope del aporte del integral (en PWM)
float KP = 3.0;                            // PWM por cada cm/s de error
float KI = 10.0;                           // PWM por cada cm de error acumulado
bool lazoCerrado = true;
float velFijo[4] = {0, 0, 0, 0};           // cm/s de cada rueda a su PWM fijo (lo mide velcal)
float velRef = 0;                          // velocidad al 100% (cm/s) = 90% de la rueda mas lenta
float velObj[4] = {0, 0, 0, 0};            // velocidad pedida (cm/s, + adelante)
float velMed[4] = {0, 0, 0, 0};            // velocidad medida (cm/s, + adelante)
float integral[4] = {0, 0, 0, 0};
long pHist[4][3];                          // pulsos de hace 3 ciclos (para medir la velocidad)
unsigned long tHist[3] = {0, 0, 0};
int hIdx = 0;
unsigned long tCtrl = 0;
bool dirCtrl[4] = {true, true, true, true};

// ---------- Cinematica ----------
const int8_t SENTIDO_LATERAL = 1;             // cambia a -1 si lateral derecha va a la izquierda
const int8_t SENTIDO_GIRO = 1;                // cambia a -1 si giro derecha gira a la izquierda
//                                     M1  M2  M3  M4
const int8_t LAT_BASE[4]  = {            1, -1,  1, -1};   // izquierda +, derecha -
const int8_t GIRO_BASE[4] = {            1, -1, -1,  1};   // diagonal M1+M4 contra M2+M3

// ---------- Pines de potencia (M1, M2, M3, M4) ----------
const int IN1[4]     = {12, 18, 5,  4};
const int IN2[4]     = {13, 19, 17, 2};
const int PWM_PIN[4] = {14, 27, 23, 16};

// ---------- Pines de encoder (1 canal confiable por motor) ----------
const int ENC_PIN[4] = {34, 36, 32, 25};

// ---------- Montaje: M2 y M4 van en espejo (lado derecho) ----------
const bool INVERTIDO[4] = {false, true, false, true};

// ---------- Geometria ----------
const float DIAM_RUEDA_CM = 6.0;
const float CIRC_RUEDA_CM = PI * DIAM_RUEDA_CM;  // ~18.85 cm

// ---------- Config PWM ----------
const int PWM_FREQ = 5000;
const int PWM_RES  = 8;
const int VEL_CALIBRACION = 60;

// ---------- Estado ----------
volatile long pulsos[4] = {0, 0, 0, 0};
float pulsosPorCm[4] = {0, 0, 0, 0};
bool calibrado[4] = {false, false, false, false};
int pwmFijo[4] = {150, 150, 150, 150};

enum Estado { IDLE, CALIBRANDO, ESPERANDO_VUELTAS, AVANZANDO, MANUAL };
Estado estado = IDLE;
int motorSel = -1;
long pulsosAlFin = 0;

long pulsosInicioAvance[4];
bool motorActivo[4] = {false, false, false, false};
float objetivoCm[4] = {0, 0, 0, 0};     // meta de cada motor (siempre positiva)
unsigned long tUltimoControl = 0;
const unsigned long INTERVALO_MS = 20;

bool monitorActivo = false;
unsigned long tUltimoMonitor = 0;
const unsigned long MONITOR_INTERVALO_MS = 200;

uint32_t MASCARA_FRENO = 0;   // todos los pines IN1 e IN2 en una sola mascara

// Sentido en que se esta mandando cada motor (+1 adelante, -1 atras). El encoder
// tiene un solo canal, asi que el signo de cada pulso sale de aqui.
volatile int8_t sentidoMotor[4] = {1, 1, 1, 1};

void IRAM_ATTR isr0() { pulsos[0] += sentidoMotor[0]; }
void IRAM_ATTR isr1() { pulsos[1] += sentidoMotor[1]; }
void IRAM_ATTR isr2() { pulsos[2] += sentidoMotor[2]; }
void IRAM_ATTR isr3() { pulsos[3] += sentidoMotor[3]; }

// ---------- Callbacks de I2C ----------
// Solo enteros y copias: nada de Serial ni de decimales aqui dentro.
void alRecibirI2C(int cuantos) {
  if (cuantos < 1) return;
  uint8_t cmd = Wire.read();
  uint8_t d[6] = {0, 0, 0, 0, 0, 0};
  int n = 0;
  while (Wire.available()) {
    uint8_t b = Wire.read();
    if (n < 6) d[n++] = b;
  }
  for (int i = 0; i < 6; i++) rx[i] = d[i];
  // Se marca "moviendo" de inmediato para que la Raspberry no lea un
  // "listo" viejo de un paso anterior
  if (cmd == CMD_AVANZAR || cmd == CMD_PASO) estadoI2C = ST_MOVIENDO;
  cmdI2C = cmd;
}

// La Raspberry lee 25 bytes: estado + pulsos de los 4 encoders + pulsos/cm
void alPedirI2C() {
  uint8_t buf[25];
  buf[0] = estadoI2C;
  for (int i = 0; i < 4; i++) {
    int32_t p = (int32_t)pulsos[i];
    buf[1 + i * 4] = p & 0xFF;
    buf[2 + i * 4] = (p >> 8) & 0xFF;
    buf[3 + i * 4] = (p >> 16) & 0xFF;
    buf[4 + i * 4] = (p >> 24) & 0xFF;
    uint16_t k = ppcm100[i];
    buf[17 + i * 2] = k & 0xFF;
    buf[18 + i * 2] = (k >> 8) & 0xFF;
  }
  Wire.write(buf, 25);
}

// Deja listos (como enteros) los pulsos/cm que se mandan por I2C
void refrescarPpcm() {
  for (int i = 0; i < 4; i++) {
    float v = calibrado[i] ? pulsosPorCm[i] * 100.0f : 0.0f;
    if (v > 65535.0f) v = 65535.0f;
    ppcm100[i] = (uint16_t)v;
  }
}

void setup() {
  Serial.begin(115200);
  delay(300);

  for (int i = 0; i < 4; i++) {
    pinMode(IN1[i], OUTPUT);
    pinMode(IN2[i], OUTPUT);
    ledcAttach(PWM_PIN[i], PWM_FREQ, PWM_RES);
    pinMode(ENC_PIN[i], INPUT);
    MASCARA_FRENO |= (1UL << IN1[i]) | (1UL << IN2[i]);
  }
  attachInterrupt(digitalPinToInterrupt(ENC_PIN[0]), isr0, RISING);
  attachInterrupt(digitalPinToInterrupt(ENC_PIN[1]), isr1, RISING);
  attachInterrupt(digitalPinToInterrupt(ENC_PIN[2]), isr2, RISING);
  attachInterrupt(digitalPinToInterrupt(ENC_PIN[3]), isr3, RISING);

  frenarTodo();

  prefs.begin("robot_calib", false);
  Serial.println("Calibraciones guardadas:");
  for (int i = 0; i < 4; i++) {
    char key[8];
    sprintf(key, "ppcm%d", i);
    float valor = prefs.getFloat(key, 0.0);
    if (valor > 0) {
      pulsosPorCm[i] = valor;
      calibrado[i] = true;
      Serial.print("  M"); Serial.print(i + 1);
      Serial.print(": "); Serial.print(valor); Serial.println(" pulsos/cm");
    } else {
      Serial.print("  M"); Serial.print(i + 1); Serial.println(": sin calibrar");
    }

    char keyPwm[8];
    sprintf(keyPwm, "pwmf%d", i);
    pwmFijo[i] = prefs.getInt(keyPwm, 150);
  }
  refrescarPpcm();
  Serial.print("PWM fijos: ");
  mostrarPwmFijo();

  for (int i = 0; i < 4; i++) {
    char keyV[8];
    sprintf(keyV, "vfij%d", i);
    velFijo[i] = prefs.getFloat(keyV, 0.0);
  }
  KP = prefs.getFloat("kp", 3.0);
  KI = prefs.getFloat("ki", 10.0);
  lazoCerrado = prefs.getBool("lazo", true);
  recalcularVelRef();
  if (lazoActivo()) {
    Serial.print("Control de velocidad por rueda: ACTIVO (100% = "); Serial.print(velRef); Serial.println(" cm/s)");
  } else {
    Serial.println("Control de velocidad por rueda: sin calibrar -> escribe velcal (mientras tanto va en lazo abierto)");
  }
  resincronizarVel();

  // I2C como esclavo (los callbacks se registran antes del begin)
  Wire.onReceive(alRecibirI2C);
  Wire.onRequest(alPedirI2C);
  Wire.begin(I2C_ADDR, I2C_SDA, I2C_SCL, 100000);
  Serial.println("I2C listo: esclavo 0x08 (SDA=21, SCL=22)");

  Serial.println("\nComandos: m1-m4 / fin / pwm1-pwm4 <valor> / pwm / <cm> / paso <av> <lat> <giro> / lat <cm> / giro <cm> / velcal / vel / kp / ki / lazo / reset / leer / stop");
}

void loop() {
  // 1) Ordenes que llegan por I2C desde la Raspberry
  if (cmdI2C != 255) {
    uint8_t c = cmdI2C;
    uint8_t d[6];
    for (int i = 0; i < 6; i++) d[i] = rx[i];
    cmdI2C = 255;

    if (c == CMD_STOP) {
      frenarTodo();
      estado = IDLE;
      estadoI2C = ST_LIBRE;
      Serial.println("I2C: freno");
    } else if (c == CMD_AVANZAR) {
      float cm = (int16_t)(d[0] | (d[1] << 8));
      Serial.print("I2C: avanzar "); Serial.print(cm); Serial.println(" cm");
      if (cm <= 0 || !iniciarPaso(cm, 0, 0, true)) estadoI2C = ST_ERROR;
    } else if (c == CMD_PASO) {
      float av  = (int16_t)(d[0] | (d[1] << 8)) / 10.0;   // mm -> cm
      float lat = (int16_t)(d[2] | (d[3] << 8)) / 10.0;
      float gir = (int16_t)(d[4] | (d[5] << 8)) / 10.0;
      Serial.print("I2C: paso av="); Serial.print(av);
      Serial.print(" lat="); Serial.print(lat);
      Serial.print(" giro="); Serial.println(gir);
      if (!iniciarPaso(av, lat, gir, true)) estadoI2C = ST_ERROR;
    } else if (c == CMD_MOVER) {
      // Control continuo: solo si no hay un paso o calibracion en curso
      if (estado == IDLE || estado == MANUAL) {
        aplicarManual((int8_t)d[0], (int8_t)d[1], (int8_t)d[2]);
      }
    } else if (c == CMD_RESET_ENC) {
      if (estado == IDLE || estado == MANUAL) {
        for (int i = 0; i < 4; i++) pulsos[i] = 0;
        resincronizarVel();
        Serial.println("I2C: contadores de encoder en 0");
      }
    }
  }

  // 2) Comandos por el Monitor Serie
  if (Serial.available()) {
    String cmd = Serial.readStringUntil('\n');
    cmd.trim();
    procesarComando(cmd);
  }

  // 3) Control del paso en curso
  if (estado == AVANZANDO) {
    unsigned long ahora = millis();
    if (ahora - tUltimoControl >= INTERVALO_MS) {
      tUltimoControl = ahora;
      revisarAvance();
    }
    // Seguridad: si tarda demasiado, frena todo
    if (estado == AVANZANDO && ahora - tInicioAvance > TIEMPO_MAX_MS) {
      frenarTodo();
      estado = IDLE;
      estadoI2C = ST_TIEMPO;
      Serial.println("Paso cancelado: se paso del tiempo maximo.");
    }
  }

  // 4) Control continuo: rampa de PWM y hombre muerto
  if (estado == MANUAL) {
    unsigned long ahora = millis();
    if (lazoActivo() && ahora - tCtrl >= CTRL_MS) {
      controlarVelocidad(ahora);
    }
    if (ahora - tRampa >= RAMPA_MS) {
      tRampa = ahora;
      actualizarRampa();
    }
    if (ahora - tUltimoMover > WATCHDOG_MANUAL_MS) {
      frenarTodo();
      estado = IDLE;
      Serial.println("Continuo: sin ordenes, freno.");
    }
  }

  if (monitorActivo) {
    unsigned long ahora = millis();
    if (ahora - tUltimoMonitor >= MONITOR_INTERVALO_MS) {
      tUltimoMonitor = ahora;
      imprimirMonitor();
    }
  }
}

// Control continuo. av, lat, giro van de -100 a 100.
// Con el lazo cerrado activo se convierte en una VELOCIDAD pedida para cada
// rueda (100% = velRef cm/s) y controlarVelocidad() se encarga del PWM.
// Sin calibrar (velcal), cada motor usa su PWM fijo escalado, como antes.
void aplicarManual(int av, int lat, int giro) {
  float v[4];
  float maxAbs = 1.0;
  for (int i = 0; i < 4; i++) {
    v[i] = av / 100.0
         + SENTIDO_LATERAL * LAT_BASE[i]  * lat  / 100.0
         + SENTIDO_GIRO    * GIRO_BASE[i] * giro / 100.0;
    if (fabs(v[i]) > maxAbs) maxAbs = fabs(v[i]);
  }

  bool cerrado = lazoActivo();
  if (estado != MANUAL) resincronizarVel();      // arranca desde reposo

  bool alguno = false;
  for (int i = 0; i < 4; i++) {
    v[i] /= maxAbs;
    if (fabs(v[i]) < 0.05) {
      pwmObj[i] = 0;
      velObj[i] = 0;
    } else {
      alguno = true;
      if (cerrado) {
        velObj[i] = v[i] * velRef;
      } else {
        float esc = ESCALA_MIN + (1.0 - ESCALA_MIN) * fabs(v[i]);
        pwmObj[i] = (int)(pwmFijo[i] * esc);
        dirObj[i] = (v[i] > 0);
      }
    }
  }

  if (!alguno) {
    frenarTodo();
    estado = IDLE;
  } else {
    estado = MANUAL;
    tUltimoMover = millis();
  }
}

// ---------- Lazo cerrado de velocidad ----------
bool lazoActivo() {
  return lazoCerrado && velRef > 0;
}

// La velocidad al 100% es el 90% de lo que da la rueda mas lenta, asi las 4 pueden alcanzarla.
void recalcularVelRef() {
  float minimo = 1e9;
  for (int i = 0; i < 4; i++) {
    if (velFijo[i] <= 0 || !calibrado[i]) { velRef = 0; return; }
    if (velFijo[i] < minimo) minimo = velFijo[i];
  }
  velRef = 0.9 * minimo;
}

// Empieza a medir desde cero (al arrancar un movimiento o al poner los encoders en 0)
void resincronizarVel() {
  unsigned long ahora = millis();
  for (int i = 0; i < 4; i++) {
    for (int h = 0; h < 3; h++) pHist[i][h] = pulsos[i];
    velMed[i] = 0;
    integral[i] = 0;
  }
  for (int h = 0; h < 3; h++) tHist[h] = ahora;
  hIdx = 0;
  tCtrl = ahora;
}

// Un ciclo del control: mide la velocidad de cada rueda (ultimos ~60 ms) y
// ajusta su PWM = alimentacion directa + P + I. La rampa se encarga de que el
// PWM no suba de golpe.
void controlarVelocidad(unsigned long ahora) {
  float ventana = (ahora - tHist[hIdx]) / 1000.0;     // segundos desde hace 3 ciclos
  float dt = (ahora - tCtrl) / 1000.0;                // segundos desde el ciclo anterior
  tCtrl = ahora;
  if (dt > 0.1) dt = 0.1;
  if (ventana < 0.01) ventana = 0.01;

  for (int i = 0; i < 4; i++) {
    long p = pulsos[i];
    float v = (p - pHist[i][hIdx]) / pulsosPorCm[i] / ventana;   // cm/s con signo
    pHist[i][hIdx] = p;
    velMed[i] = 0.5 * velMed[i] + 0.5 * v;

    float obj = velObj[i];
    if (fabs(obj) < 0.5) {                            // casi 0: esa rueda frena
      pwmObj[i] = 0;
      integral[i] = 0;
      continue;
    }
    bool adelante = (obj > 0);
    if (adelante != dirCtrl[i]) {                     // cambio de sentido: se borra el integral
      integral[i] = 0;
      dirCtrl[i] = adelante;
    }
    dirObj[i] = adelante;

    float medDir = adelante ? velMed[i] : -velMed[i]; // velocidad en el sentido pedido
    float err = fabs(obj) - medDir;
    float ff = pwmFijo[i] * fabs(obj) / velFijo[i];   // PWM que "deberia" dar esa velocidad
    float pwm = ff + KP * err + KI * integral[i];

    // Anti-windup: no se acumula integral si la rampa o el tope aun no dejan llegar
    bool enRampa = (dirAct[i] != dirObj[i]) || (pwmAct[i] < pwmObj[i] - 2 * RAMPA_PWM);
    bool saturado = (pwm > 255 && err > 0) || (pwm < PWM_MIN && err < 0);
    if (!enRampa && !saturado) {
      integral[i] += err * dt;
      float lim = I_MAX / KI;
      if (integral[i] > lim) integral[i] = lim;
      if (integral[i] < -lim) integral[i] = -lim;
      pwm = ff + KP * err + KI * integral[i];
    }
    if (pwm > 255) pwm = 255;
    if (pwm < PWM_MIN) pwm = PWM_MIN;
    pwmObj[i] = (int)pwm;
  }
  hIdx = (hIdx + 1) % 3;
  tHist[(hIdx + 2) % 3] = ahora;                      // guarda el instante de este ciclo
}

// Mide cuanto da cada motor a su PWM fijo (las 4 ruedas a la vez, hacia adelante)
void calibrarVelocidad() {
  if (estado != IDLE) {
    Serial.println("velcal: espera a que termine lo que esta haciendo (o escribe stop).");
    return;
  }
  for (int i = 0; i < 4; i++) {
    if (!calibrado[i]) {
      Serial.print("velcal: falta calibrar M"); Serial.print(i + 1); Serial.println(" (pulsos/cm).");
      return;
    }
  }
  Serial.println("velcal: las 4 ruedas giran 2 s hacia adelante a su PWM fijo.");
  Serial.println("        Necesita ~60 cm libres delante (o pon el robot en el aire).");
  frenarTodo();
  for (int i = 0; i < 4; i++) moverMotor(i, pwmFijo[i], true);
  delay(800);                                          // que se estabilice
  long p0[4];
  for (int i = 0; i < 4; i++) p0[i] = pulsos[i];
  unsigned long t0 = millis();
  delay(1200);
  float seg = (millis() - t0) / 1000.0;
  long p1[4];
  for (int i = 0; i < 4; i++) p1[i] = pulsos[i];
  frenarTodo();

  float nuevo[4];
  float vMax = 0, vMin = 1e9;
  int lenta = 0;
  for (int i = 0; i < 4; i++) {
    nuevo[i] = (p1[i] - p0[i]) / pulsosPorCm[i] / seg;
    if (nuevo[i] < 1.0) {
      Serial.print("velcal: M"); Serial.print(i + 1);
      Serial.println(" casi no giro o su encoder no dio pulsos. No se guarda nada.");
      return;
    }
    if (nuevo[i] > vMax) vMax = nuevo[i];
    if (nuevo[i] < vMin) { vMin = nuevo[i]; lenta = i; }
  }

  Serial.println("Resultado (a su PWM fijo):");
  for (int i = 0; i < 4; i++) {
    velFijo[i] = nuevo[i];
    char keyV[8];
    sprintf(keyV, "vfij%d", i);
    prefs.putFloat(keyV, nuevo[i]);
    Serial.print("  M"); Serial.print(i + 1);
    Serial.print(": "); Serial.print(nuevo[i], 1);
    Serial.print(" cm/s  (PWM "); Serial.print(pwmFijo[i]);
    Serial.print(", "); Serial.print(100.0 * nuevo[i] / vMax, 0); Serial.println("% de la mas rapida)");
  }
  recalcularVelRef();
  Serial.print("Velocidad al 100% = "); Serial.print(velRef, 1);
  Serial.println(" cm/s (90% de la rueda mas lenta).");
  if (vMin < 0.9 * vMax) {
    Serial.print("Ojo: M"); Serial.print(lenta + 1);
    Serial.println(" es la mas lenta y limita la velocidad maxima. El control igualara las 4 ruedas a esa velocidad.");
    if (pwmFijo[lenta] >= 250) {
      Serial.print("     M"); Serial.print(lenta + 1);
      Serial.println(" ya esta al maximo de PWM: revisa su friccion, su cableado o su alimentacion.");
    }
  }
  Serial.println(lazoCerrado ? "Control de velocidad por rueda: ACTIVO." : "Control apagado (escribe lazo 1 para encenderlo).");
}

void mostrarLazo() {
  Serial.print("Lazo cerrado: "); Serial.println(lazoActivo() ? "ACTIVO" : (lazoCerrado ? "sin calibrar (velcal)" : "apagado"));
  Serial.print("KP="); Serial.print(KP); Serial.print("  KI="); Serial.print(KI);
  Serial.print("  velRef="); Serial.print(velRef, 1); Serial.println(" cm/s");
  for (int i = 0; i < 4; i++) {
    Serial.print("  M"); Serial.print(i + 1);
    Serial.print(": "); Serial.print(velFijo[i], 1); Serial.print(" cm/s a PWM "); Serial.println(pwmFijo[i]);
  }
}

// Acerca el PWM real de cada motor a su meta, un poco cada RAMPA_MS.
// Si hay que invertir el giro, primero baja hasta 0 y despues sube al reves.
void actualizarRampa() {
  for (int i = 0; i < 4; i++) {
    if (pwmObj[i] == 0) {
      if (pwmAct[i] != 0) {
        frenarMotor(i);
        pwmAct[i] = 0;
      }
      continue;
    }
    if (pwmAct[i] > 0 && dirAct[i] != dirObj[i]) {
      pwmAct[i] = max(0, pwmAct[i] - 2 * RAMPA_PWM);
    } else {
      if (pwmAct[i] == 0) dirAct[i] = dirObj[i];
      if (pwmAct[i] < pwmObj[i]) pwmAct[i] = min(pwmObj[i], pwmAct[i] + RAMPA_PWM);
      else if (pwmAct[i] > pwmObj[i]) pwmAct[i] = max(pwmObj[i], pwmAct[i] - RAMPA_PWM);
    }
    moverMotor(i, pwmAct[i], dirAct[i]);
  }
}

// Avance recto de 'cm' centimetros (comando numerico del Serial)
bool iniciarAvance(float cm) {
  if (cm <= 0) {
    Serial.println("Distancia invalida.");
    return false;
  }
  return iniciarPaso(cm, 0, 0, false);
}

// Movimiento combinado en cm de recorrido de rueda:
//   av = adelante (+) / atras (-), lat = derecha (+) / izquierda (-),
//   giro = horario (+) / antihorario (-).
// Cada motor se detiene cuando su encoder llega a su propia meta.
bool iniciarPaso(float av, float lat, float giro, bool limitar) {
  if (estado != IDLE) {
    Serial.println("Termina lo que estas haciendo antes de moverte.");
    return false;
  }
  for (int i = 0; i < 4; i++) {
    if (!calibrado[i]) {
      Serial.print("Falta calibrar M"); Serial.print(i + 1);
      Serial.println(" antes de moverte.");
      return false;
    }
  }

  float rueda[4];
  for (int i = 0; i < 4; i++) {
    rueda[i] = av
             + SENTIDO_LATERAL * LAT_BASE[i]  * lat
             + SENTIDO_GIRO    * GIRO_BASE[i] * giro;
    if (limitar && fabs(rueda[i]) > MAX_PASO_I2C_CM) {
      Serial.println("Paso demasiado largo.");
      return false;
    }
  }

  bool hayMovimiento = false;
  for (int i = 0; i < 4; i++) {
    objetivoCm[i] = fabs(rueda[i]);
    pulsosInicioAvance[i] = pulsos[i];
    if (objetivoCm[i] >= 0.2) {
      motorActivo[i] = true;
      moverMotor(i, pwmFijo[i], rueda[i] >= 0);
      hayMovimiento = true;
    } else {
      motorActivo[i] = false;
      frenarMotor(i);
    }
  }

  if (!hayMovimiento) {
    Serial.println("Paso vacio (menos de 0.2 cm).");
    return false;
  }

  estado = AVANZANDO;
  tInicioAvance = millis();
  tUltimoControl = millis();
  estadoI2C = ST_MOVIENDO;
  Serial.print("-> Paso: av "); Serial.print(av);
  Serial.print(" lat "); Serial.print(lat);
  Serial.print(" giro "); Serial.print(giro);
  Serial.print(" | PWM fijo: "); mostrarPwmFijo();
  return true;
}

void procesarComando(String cmd) {

  if (cmd.startsWith("setm4 ")) {
    float valor = cmd.substring(6).toFloat();

    if (valor <= 0) {
      Serial.println("Valor invalido.");
      return;
    }

    pulsosPorCm[3] = valor;
    calibrado[3] = true;
    refrescarPpcm();

    char key[8];
    sprintf(key, "ppcm%d", 3);
    prefs.putFloat(key, valor);

    Serial.print("M4 actualizado = ");
    Serial.print(valor, 4);
    Serial.println(" pulsos/cm");

    float ppr = valor * CIRC_RUEDA_CM;
    Serial.print("PPR equivalente = ");
    Serial.println(ppr, 2);

    return;
  }

  if (cmd == "m4valor") {
    Serial.print("M4 guardado = ");
    Serial.print(pulsosPorCm[3], 4);
    Serial.println(" pulsos/cm");

    float ppr = pulsosPorCm[3] * CIRC_RUEDA_CM;

    Serial.print("PPR equivalente = ");
    Serial.println(ppr, 2);

    return;
  }

  if (cmd == "stop" || cmd == "freno") {
    frenarTodo();
    estado = IDLE;
    estadoI2C = ST_LIBRE;
    Serial.println("Freno: los 4 motores detenidos.");
    return;
  }

  if (cmd == "reset") {
    if (estado == AVANZANDO || estado == CALIBRANDO || estado == ESPERANDO_VUELTAS) {
      Serial.println("No se pueden poner en 0 mientras hay un paso o una calibracion.");
      return;
    }
    for (int i = 0; i < 4; i++) pulsos[i] = 0;
    resincronizarVel();
    Serial.println("Contadores de encoder en 0.");
    return;
  }

  if (cmd == "velcal") {
    calibrarVelocidad();
    return;
  }

  if (cmd == "vel") {
    mostrarLazo();
    return;
  }

  if (cmd.startsWith("kp ")) {
    KP = cmd.substring(3).toFloat();
    prefs.putFloat("kp", KP);
    Serial.print("KP = "); Serial.println(KP);
    return;
  }

  if (cmd.startsWith("ki ")) {
    KI = cmd.substring(3).toFloat();
    if (KI < 0.1) KI = 0.1;
    prefs.putFloat("ki", KI);
    Serial.print("KI = "); Serial.println(KI);
    return;
  }

  if (cmd.startsWith("lazo ")) {
    lazoCerrado = (cmd.substring(5).toInt() != 0);
    prefs.putBool("lazo", lazoCerrado);
    Serial.println(lazoActivo() ? "Lazo cerrado ACTIVO." : (lazoCerrado ? "Lazo cerrado encendido, pero falta velcal." : "Lazo cerrado apagado (PWM fijo)."));
    return;
  }

  if (cmd == "leer") {
    monitorActivo = !monitorActivo;
    Serial.println(monitorActivo ? "Monitor de encoders ENCENDIDO" : "Monitor de encoders apagado");
    return;
  }

  if (cmd == "pwm") {
    mostrarPwmFijo();
    return;
  }

  if (cmd.startsWith("pwm") && cmd.length() > 5) {
    char motorChar = cmd.charAt(3);
    if (motorChar >= '1' && motorChar <= '4' && cmd.charAt(4) == ' ') {
      int idx = motorChar - '1';
      String valorStr = cmd.substring(5);
      valorStr.trim();
      int valor = constrain(valorStr.toInt(), 0, 255);
      pwmFijo[idx] = valor;

      char keyPwm[8];
      sprintf(keyPwm, "pwmf%d", idx);
      prefs.putInt(keyPwm, valor);

      Serial.print("PWM fijo M"); Serial.print(idx + 1);
      Serial.print(" = "); Serial.println(valor);
      return;
    }
  }

  // paso <avance> <lateral> <giro>   (cm de recorrido de rueda)
  if (cmd.startsWith("paso ")) {
    float v[3] = {0, 0, 0};
    String resto = cmd.substring(5);
    resto.trim();
    for (int k = 0; k < 3 && resto.length() > 0; k++) {
      int sp = resto.indexOf(' ');
      String tok = (sp < 0) ? resto : resto.substring(0, sp);
      v[k] = tok.toFloat();
      resto = (sp < 0) ? String("") : resto.substring(sp + 1);
      resto.trim();
    }
    iniciarPaso(v[0], v[1], v[2], false);
    return;
  }

  if (cmd.startsWith("lat ")) {
    iniciarPaso(0, cmd.substring(4).toFloat(), 0, false);
    return;
  }

  if (cmd.startsWith("giro ")) {
    iniciarPaso(0, 0, cmd.substring(5).toFloat(), false);
    return;
  }

  if (estado == ESPERANDO_VUELTAS) {
    float vueltas = cmd.toFloat();
    if (vueltas <= 0) {
      Serial.println("Numero invalido, escribe cuantas vueltas diste (ej: 10).");
      return;
    }
    float ppr = pulsosAlFin / vueltas;
    pulsosPorCm[motorSel] = ppr / CIRC_RUEDA_CM;
    calibrado[motorSel] = true;
    refrescarPpcm();

    char key[8];
    sprintf(key, "ppcm%d", motorSel);
    prefs.putFloat(key, pulsosPorCm[motorSel]);

    Serial.print("M"); Serial.print(motorSel + 1);
    Serial.print(" calibrado: "); Serial.print(pulsosPorCm[motorSel]);
    Serial.println(" pulsos/cm (guardado)");

    estado = IDLE;
    return;
  }

  if (cmd == "m1" || cmd == "m2" || cmd == "m3" || cmd == "m4") {
    if (estado == CALIBRANDO) {
      Serial.println("Ya hay un motor girando, escribe 'fin' primero.");
      return;
    }
    motorSel = cmd.charAt(1) - '1';
    pulsos[motorSel] = 0;
    avanzarMotor(motorSel, VEL_CALIBRACION);
    estado = CALIBRANDO;
    Serial.print("Girando M"); Serial.print(motorSel + 1);
    Serial.println("... cuenta tus vueltas y escribe 'fin' cuando termines.");
    return;
  }

  if (cmd == "fin") {
    if (estado != CALIBRANDO) {
      Serial.println("No hay ningun motor girando.");
      return;
    }
    frenarMotor(motorSel);
    pulsosAlFin = labs(pulsos[motorSel]);
    Serial.print("Pulsos contados: "); Serial.println(pulsosAlFin);
    Serial.println("Escribe cuantas vueltas completas diste (ej: 10):");
    estado = ESPERANDO_VUELTAS;
    return;
  }

  if (esNumero(cmd)) {
    iniciarAvance(cmd.toFloat());
    return;
  }

  Serial.println("Comando no reconocido.");
}

// Cada motor se detiene por su cuenta en cuanto SU encoder marca SU meta
void revisarAvance() {
  bool algunoActivo = false;

  for (int i = 0; i < 4; i++) {
    if (!motorActivo[i]) continue;

    float distancia = fabs((float)(pulsos[i] - pulsosInicioAvance[i])) / pulsosPorCm[i];
    if (distancia >= objetivoCm[i]) {
      frenarMotor(i);
      motorActivo[i] = false;
    } else {
      algunoActivo = true;
    }
  }

  if (!algunoActivo) {
    estado = IDLE;
    estadoI2C = ST_LISTO;
    Serial.println("Listo, paso terminado.");
  }
}

void imprimirMonitor() {
  Serial.print("cm -> M1: "); Serial.print(pulsos[0] / pulsosPorCm[0], 2);
  Serial.print("  M2: "); Serial.print(pulsos[1] / pulsosPorCm[1], 2);
  Serial.print("  M3: "); Serial.print(pulsos[2] / pulsosPorCm[2], 2);
  Serial.print("  M4: "); Serial.print(pulsos[3] / pulsosPorCm[3], 2);
  Serial.print("   | cm/s -> ");
  Serial.print(velMed[0], 1); Serial.print(" ");
  Serial.print(velMed[1], 1); Serial.print(" ");
  Serial.print(velMed[2], 1); Serial.print(" ");
  Serial.print(velMed[3], 1);
  Serial.print("   | PWM fijo -> ");
  mostrarPwmFijo();
}

void mostrarPwmFijo() {
  Serial.print("M1:"); Serial.print(pwmFijo[0]);
  Serial.print(" M2:"); Serial.print(pwmFijo[1]);
  Serial.print(" M3:"); Serial.print(pwmFijo[2]);
  Serial.print(" M4:"); Serial.println(pwmFijo[3]);
}

// ---------- Utilidades ----------
bool esNumero(String s) {
  if (s.length() == 0) return false;
  bool huboDigito = false;
  for (unsigned int i = 0; i < s.length(); i++) {
    char c = s.charAt(i);
    if (isDigit(c)) huboDigito = true;
    else if (c != '.') return false;
  }
  return huboDigito;
}

// adelante = true: gira "hacia adelante" del robot; false: reversa
void moverMotor(int i, int vel, bool adelante) {
  sentidoMotor[i] = adelante ? 1 : -1;
  bool fisicoAdelante = adelante ^ INVERTIDO[i];
  digitalWrite(IN1[i], fisicoAdelante ? HIGH : LOW);
  digitalWrite(IN2[i], fisicoAdelante ? LOW  : HIGH);
  ledcWrite(PWM_PIN[i], vel);
}

void avanzarMotor(int i, int vel) {
  moverMotor(i, vel, true);
}

// Freno de un solo motor (IN1 = IN2 = HIGH: freno en corto del TB6612)
void frenarMotor(int i) {
  digitalWrite(IN1[i], HIGH);
  digitalWrite(IN2[i], HIGH);
  ledcWrite(PWM_PIN[i], 0);
}

// FRENO: los 8 pines IN1/IN2 de los 4 motores pasan a HIGH en UNA sola
// escritura al registro del GPIO, asi los cuatro frenan en el mismo instante.
// (Todos esos pines son menores a GPIO32, por eso entran en una mascara.)
void frenarTodo() {
  GPIO.out_w1ts = MASCARA_FRENO;
  for (int i = 0; i < 4; i++) {
    ledcWrite(PWM_PIN[i], 0);
    pwmAct[i] = 0;
    pwmObj[i] = 0;
    velObj[i] = 0;
    integral[i] = 0;
  }
}
