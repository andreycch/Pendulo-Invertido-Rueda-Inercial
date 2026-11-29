/*
  PENDULO INVERTIDO CON RUEDA DE REACCION
  Laboratorio de Control Automatico EL-5409, TEC

  Funcionamiento:
    1. Swing-up: levanta el brazo desde un tope con un impulso de la rueda.
    2. Balance: lo mantiene vertical con realimentacion de estados (LQR).
    3. Si se cae, frena la rueda y vuelve a intentarlo solo.

  Comandos por el monitor serie (115200):
    s          arrancar (el brazo debe estar en un tope)
    x / espacio  apagar el motor

  Estados:
    th  = angulo del brazo respecto al equilibrio (rad)
    thd = velocidad del brazo (rad/s)
    wd  = velocidad de la rueda (rad/s)

  Datos que imprime cada 50 ms:
    angulo real | vel. brazo | vel. rueda | voltaje | modo | equilibrio
*/

#include <Wire.h>
#include <EEPROM.h>
#include <math.h>

// ======================= 1. PARAMETROS =======================

// Pines
const int IN3 = 7, IN4 = 8, ENB = 9;     // driver L298N (canal B)
const int ENC_A = 2, ENC_B = 3;          // encoder del motor
const int AS5600 = 0x36;                 // sensor de angulo (I2C)

// Motor y fuente
const float VS    = 24.0;    // voltaje de la fuente (V)
const float KE    = 0.358;   // constante contraelectromotriz (V*s/rad)
const float RA    = 18.46;   // resistencia de armadura (ohm)
const float I_MAX = 1.3;     // corriente maxima (A)

const float TS = 0.005;      // periodo de control: 5 ms
const float RAD_CUENTA = 2 * PI / 422.4;   // rad de rueda por cuenta del encoder

// Calibracion del AS5600: angulo = C0 + C1*x + C2*x^2 + C3*x^3, x = (raw - 2000)/500
const float C0 = -1.757093, C1 = -32.015861, C2 = 0.336251, C3 = -6.744520;

// Ganancias LQR del modelo, multiplicadas por 1.4 (ajuste experimental)
const float K1 = -175.4 * 1.4;
const float K2 = -12.12 * 1.4;
const float K3 = -0.8962 * 1.4;

// Valores que se aprenden solos y se guardan en la EEPROM.
// Uno por tope: [0] izquierdo, [1] derecho.
float wAcum[2] = {40.0, 40.0};   // velocidad de rueda a acumular en el swing-up (rad/s)
float eqLado[2] = {1.6, 1.6};    // equilibrio de cada lado (grados); los cables lo cambian un poco
const int DIR_W = 40, DIR_EQ = 50;   // direcciones en la EEPROM (+4 para el lado derecho)

// ======================= 2. VARIABLES =======================

const int APAGADO = 0, REPOSO = 1, ACUMULAR = 2, FRENAR = 3, LIBRE = 4, BALANCE = 5;
const char* NOMBRE[] = {"APAGADO", "REPOSO", "ACUMULAR", "FRENAR", "LIBRE", "BALANCE"};
int modo = APAGADO;
unsigned long tModo = 0;         // momento en que empezo el modo actual (ms)

float th = 0, thd = 0, wd = 0;   // estados
float angEq = 1.6;               // equilibrio en uso (grados)
int lado = 0;                    // tope de donde sube: +1 derecho, -1 izquierdo
int iLado = 0;                   // indice del lado: 0 izquierdo, 1 derecho
int quieto = 0;                  // ciclos seguidos con el brazo quieto en el tope
int fallasSensor = 0;
bool wGuardado = false, eqGuardado = false;

float thHist[4];                 // ultimos 4 angulos (velocidad del brazo y promedio)
long  encHist[10];               // ultimas 10 cuentas (velocidad de la rueda)
int iTh = 0, iEnc = 0;
unsigned long tSig;              // momento del siguiente ciclo (us)
int ciclo = 0;                   // contador para imprimir cada 10 ciclos

// ======================= 3. SENSORES =======================

// Encoder en cuadratura x4: cada cambio en A o B suma o resta una cuenta.
volatile long cuentas = 0;
volatile byte estadoAnt = 0;
const int TABLA[16] = {0, -1, 1, 0, 1, 0, 0, -1, -1, 0, 0, 1, 0, 1, -1, 0};

void isrEncoder() {
  byte actual = (PIND >> 2) & 0x03;            // lee D2 y D3 a la vez
  cuentas += TABLA[(estadoAnt << 2) | actual];
  estadoAnt = actual;
}

long leerCuentas() {
  noInterrupts(); long c = cuentas; interrupts();
  return c;
}

// Lectura del AS5600: devuelve 0..4095, o -1 si falla
int leerRaw() {
  Wire.beginTransmission(AS5600);
  Wire.write(0x0C);
  if (Wire.endTransmission(false) != 0) return -1;
  if (Wire.requestFrom(AS5600, 2) != 2) return -1;
  int hi = Wire.read(), lo = Wire.read();
  return ((hi & 0x0F) << 8) | lo;
}

float anguloGrados(int raw) {
  float x = (raw - 2000.0) / 500.0;
  return C0 + C1 * x + C2 * x * x + C3 * x * x * x;
}

// ======================= 4. MOTOR =======================

// Limita la corriente segun la velocidad de la rueda, y el voltaje a +-24 V
float limitar(float v) {
  float vfem = KE * wd;
  v = constrain(v, vfem - RA * I_MAX, vfem + RA * I_MAX);
  return constrain(v, -VS, VS);
}

// Aplica un voltaje al motor. El PWM se compensa para que la respuesta sea lineal.
void motor(float v) {
  if (fabs(v) < 0.05) {                        // motor suelto
    digitalWrite(IN3, LOW); digitalWrite(IN4, LOW); analogWrite(ENB, 0);
    return;
  }
  int duty = 255 * 0.5 * (1 + fabs(v) / VS) + 0.5;
  digitalWrite(IN3, v > 0 ? HIGH : LOW);
  digitalWrite(IN4, v > 0 ? LOW : HIGH);
  analogWrite(ENB, min(duty, 255));
}

// ======================= 5. FUNCIONES DE APOYO =======================

void cambiar(int m) {
  modo = m;
  tModo = millis();
  quieto = 0;
  if (m == BALANCE) {
    wGuardado = eqGuardado = false;
    // Si al enganchar el brazo ya cruzo la vertical mas de 2 grados, sobro fuerza
    if (th * RAD_TO_DEG * lado < -2) wAcum[iLado] = max(wAcum[iLado] - 1, 30.0);
  }
}

// Carga de la EEPROM un valor si es valido (si no, deja el que tenia)
void cargar(int dir, float &valor, float minimo, float maximo) {
  float v;
  EEPROM.get(dir, v);
  if (!isnan(v) && v >= minimo && v <= maximo) valor = v;
}

void imprimirPar(const __FlashStringHelper* texto, float a, float b, int dec) {
  Serial.print(texto); Serial.print(a, dec);
  Serial.print('/');   Serial.println(b, dec);
}

// ======================= 6. SETUP =======================

void setup() {
  pinMode(IN3, OUTPUT); pinMode(IN4, OUTPUT); pinMode(ENB, OUTPUT);
  TCCR1B = (TCCR1B & 0b11111000) | 0x02;       // PWM a 3.9 kHz en D9
  motor(0);

  pinMode(ENC_A, INPUT_PULLUP); pinMode(ENC_B, INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(ENC_A), isrEncoder, CHANGE);
  attachInterrupt(digitalPinToInterrupt(ENC_B), isrEncoder, CHANGE);

  Serial.begin(115200);
  Wire.begin();
  Wire.setWireTimeout(3000, true);
  while (leerRaw() < 0) delay(200);            // esperar al sensor (fuente encendida)

  // Recuperar lo aprendido en usos anteriores
  for (int k = 0; k < 2; k++) {
    cargar(DIR_EQ + 4 * k, eqLado[k], -5.999, 5.999);
    cargar(DIR_W  + 4 * k, wAcum[k], 30, 55);
  }
  angEq = eqLado[0];
  imprimirPar(F("Equilibrio izq/der: "), eqLado[0], eqLado[1], 2);
  imprimirPar(F("Impulso izq/der: "), wAcum[0], wAcum[1], 0);

  // Llenar los historiales con el valor actual
  float th0 = (anguloGrados(leerRaw()) - angEq) * DEG_TO_RAD;
  for (int k = 0; k < 4; k++) thHist[k] = th0;
  for (int k = 0; k < 10; k++) encHist[k] = leerCuentas();

  Serial.println(F("Listo. s = arrancar, x = apagar"));
  Serial.println(F("angulo\tvel_brazo\tvel_rueda\tvoltaje\tmodo\tequilibrio"));
  tSig = micros();
}

// ======================= 7. LAZO DE CONTROL (cada 5 ms) =======================

void loop() {
  // --- Comandos ---
  if (Serial.available()) {
    char c = Serial.read();
    if (c == 's') cambiar(REPOSO);
    else if (c == 'x' || c == ' ') cambiar(APAGADO);
  }

  // --- Esperar al siguiente periodo ---
  if ((long)(micros() - tSig) < 0) return;
  tSig += 5000;

  // --- Medir ---
  int raw = leerRaw();
  if (raw < 0) {                               // 3 fallas seguidas del sensor: apagar
    if (++fallasSensor >= 3) { cambiar(APAGADO); motor(0); }
    return;
  }
  fallasSensor = 0;

  float angAbs = anguloGrados(raw);            // angulo real medido (grados)
  th = (angAbs - angEq) * DEG_TO_RAD;          // angulo respecto al equilibrio

  // Velocidad del brazo: diferencia en 20 ms + filtro pasa bajos.
  // Filtro 0.5 en el enganche (primer segundo del balance) y 0.3 despues: brinca menos.
  float kf = (modo == BALANCE && millis() - tModo > 1000) ? 0.3 : 0.5;
  thd += kf * ((th - thHist[iTh]) / (4 * TS) - thd);
  thHist[iTh] = th;  iTh = (iTh + 1) % 4;

  // Velocidad de la rueda: cuentas en 50 ms
  long c = leerCuentas();
  wd = (c - encHist[iEnc]) * RAD_CUENTA / (10 * TS);
  encHist[iEnc] = c;  iEnc = (iEnc + 1) % 10;

  float ang = th * RAD_TO_DEG;                 // grados respecto al equilibrio
  unsigned long t = millis() - tModo;          // tiempo en el modo actual (ms)
  float u = 0;                                 // voltaje a aplicar

  // --- Maquina de estados ---
  switch (modo) {

    case REPOSO:   // frenar la rueda y esperar 200 ms con el brazo quieto en un tope
      if (fabs(wd) > 8) u = -0.4 * wd;
      quieto = (fabs(wd) < 4 && fabs(ang) > 30 && fabs(thd) < 1) ? quieto + 1 : 0;
      if (quieto >= 40) {
        lado = (ang > 0) ? 1 : -1;
        iLado = (lado > 0) ? 1 : 0;
        // Pasar al equilibrio de este lado (el historial se corrige para no crear
        // un salto falso en la velocidad del brazo)
        for (int k = 0; k < 4; k++) thHist[k] -= (eqLado[iLado] - angEq) * DEG_TO_RAD;
        angEq = eqLado[iLado];
        Serial.print(F(">> swing-up, W = ")); Serial.print(wAcum[iLado], 0);
        Serial.print(F("  equilibrio = "));   Serial.println(angEq, 2);
        cambiar(ACUMULAR);
      }
      break;

    case ACUMULAR: // acelerar la rueda empujando el brazo contra el tope
      u = -lado * VS;
      if (fabs(wd) >= wAcum[iLado]) cambiar(FRENAR);
      break;

    case FRENAR:   // voltaje al reves: el impulso de la rueda levanta el brazo
      u = lado * VS;
      if (fabs(ang) < 12 || (wd * lado > 0 && fabs(wd) > wAcum[iLado] / 2)) cambiar(LIBRE);
      break;

    case LIBRE:    // motor apagado: el brazo sube solo
      if (fabs(ang) < 6 && fabs(thd) < 2.5) cambiar(BALANCE);
      else if (ang * lado < -8) {                          // se paso: menos impulso
        wAcum[iLado] = max(wAcum[iLado] - 2, 30.0);
        cambiar(REPOSO);
      }
      else if (fabs(ang) > 30 && t > 200) {                // no llego: mas impulso
        wAcum[iLado] = min(wAcum[iLado] + 2, 55.0);
        cambiar(REPOSO);
      }
      break;

    case BALANCE:  // control LQR
      if (fabs(ang) > 25 || fabs(wd) > 60) { cambiar(REPOSO); break; }   // se cayo
      {
        // Tras el enganche se usa el promedio de los ultimos 4 angulos (menos ruido)
        float thCtrl = (t > 1000) ? (thHist[0] + thHist[1] + thHist[2] + thHist[3]) / 4 : th;
        u = -(K1 * thCtrl + K2 * thd + K3 * wd);
      }
      // Auto-ajuste del equilibrio: si la rueda gira siempre hacia un lado, el
      // equilibrio esta corrido. Rapido los primeros 8 s y luego lento.
      angEq = constrain(angEq - (t < 8000 ? 0.06 : 0.02) * wd * TS, -6, 6);
      eqLado[iLado] = angEq;
      // Guardar lo aprendido: el impulso a los 3 s y el equilibrio a los 15 s
      if (t > 3000 && !wGuardado)   { EEPROM.put(DIR_W  + 4 * iLado, wAcum[iLado]); wGuardado = true; }
      if (t > 15000 && !eqGuardado) { EEPROM.put(DIR_EQ + 4 * iLado, angEq);        eqGuardado = true; }
      break;
  }

  // Seguridad: si el swing-up dura mas de 1.5 s, volver a REPOSO
  if ((modo == ACUMULAR || modo == FRENAR || modo == LIBRE) && t > 1500) cambiar(REPOSO);

  // --- Aplicar el voltaje ---
  if (modo == APAGADO) u = 0;
  if (u != 0) u = limitar(u);                  // con u = 0 el motor queda suelto
  motor(u);

  // --- Datos cada 50 ms ---
  if (++ciclo >= 10) {
    ciclo = 0;
    Serial.print(angAbs, 2); Serial.print('\t');
    Serial.print(thd, 2);    Serial.print('\t');
    Serial.print(wd, 1);     Serial.print('\t');
    Serial.print(u, 1);      Serial.print('\t');
    Serial.print(NOMBRE[modo]); Serial.print('\t');
    Serial.println(angEq, 2);
  }
}