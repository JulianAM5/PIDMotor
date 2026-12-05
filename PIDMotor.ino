/*
 * ============================================================================
 *  Control PID de velocidad (RPM) para motor DC 12V / 800 RPM
 * ============================================================================
 *
 *  CONEXIONES
 *  ----------
 *   L298N ENB  -> D9  (PWM)        (quitar el jumper de ENB)
 *   L298N IN3  -> D8
 *   L298N IN4  -> D7
 *   Encoder A  -> D2  (INT0)
 *   Encoder B  -> D3  (INT1)
 *   Encoder VCC-> 5V, GND -> GND  (GND comun con la fuente de 12V del L298N)
 *
 *  PROTOCOLO SERIAL (115200 baud, terminador '\n', no distingue mayusculas)
 *  ----------------
 *   SET RPM <v>     Setpoint en RPM (negativo = giro inverso)
 *   SET KP  <v>     Ganancia proporcional
 *   SET KI  <v>     Ganancia integral   (por segundo)
 *   SET KD  <v>     Ganancia derivativa (en segundos)
 *   SET TS  <ms>    Periodo de muestreo del PID (10..1000 ms)
 *   SET CPR <v>     Cuentas del encoder por vuelta del EJE DE SALIDA
 *   SET ALPHA <v>   Filtro pasa-bajas de la medicion de RPM (0 < a <= 1)
 *   SET STREAM <0|1> Activa/desactiva el envio continuo de datos
 *
 *   READ RPM        RPM medidas
 *   READ SP         Setpoint
 *   READ KP | KI | KD | TS | CPR | ALPHA | PWM | ERR | INT
 *   READ ALL        Todos los parametros en una linea
 *
 *   STOP            Setpoint = 0, motor apagado y se reinicia el integrador
 *   RESET           Reinicia integrador y estado del PID
 *   HELP            Lista de comandos
 *
 *  RESPUESTAS (pensadas para parsear facil desde pyserial)
 *   SET  -> "OK <PARAM> <valor>"
 *   READ -> "<PARAM> <valor>"
 *   Error-> "ERR <mensaje>"
 *   Stream (cada TS ms) -> "DATA,<t_ms>,<setpoint>,<rpm>,<pwm>,<error>"
 */

#include <Arduino.h>

// ----------------------------- Pines ----------------------------------------
const uint8_t PIN_ENB   = 9;
const uint8_t PIN_IN3   = 8;
const uint8_t PIN_IN4   = 7;
const uint8_t PIN_ENC_A = 2;
const uint8_t PIN_ENC_B = 3;

// ----------------------------- Limites --------------------------------------
const float OUT_MAX     = 255.0f;   // PWM maximo
const float OUT_MIN     = -255.0f;  // PWM minimo (giro inverso)
const float RPM_LIMIT   = 800.0f;   // Velocidad nominal del motor

// ------------------------- Parametros ajustables ----------------------------
// Encoder: 106 pulsos por vuelta del eje de salida, por canal.
// Con decodificacion x4 (flancos de A y B) -> 106 * 4 = 424 cuentas/vuelta.
float countsPerRev = 424.0f;   // 106 pulsos/vuelta * 4 (cuadratura x4)

float Kp = 0.30f;
float Ki = 0.8f;
float Kd = 0.04f;

unsigned long Ts_ms = 50;     // Periodo de muestreo
float rpmAlpha      = 0.35f;  // Filtro EMA de la medicion (1 = sin filtro)

// ----------------------------- Estado ---------------------------------------
volatile long encoderCount = 0;
volatile uint8_t encPrevState = 0;

float setpoint     = 0.0f;
float rpmMeasured  = 0.0f;
float pidError     = 0.0f;
float integralTerm = 0.0f;
float prevRpm      = 0.0f;
float pwmOutput    = 0.0f;

bool  streamOn     = true;

long lastCount = 0;
unsigned long lastSample_us = 0;

// --------------------------- Buffer serial ----------------------------------
const uint8_t CMD_BUF_SIZE = 48;
char cmdBuf[CMD_BUF_SIZE];
uint8_t cmdLen = 0;

// ============================================================================
//  Encoder en cuadratura x4 (ambos flancos de A y B)
// ============================================================================
// Tabla de transicion: indice = (estadoAnterior << 2) | estadoActual
const int8_t QUAD_TABLE[16] = {
   0, -1,  1,  0,
   1,  0,  0, -1,
  -1,  0,  0,  1,
   0,  1, -1,  0
};

void encoderISR() {
  // Lectura directa del puerto D (pines 2 y 3) para mayor velocidad
  uint8_t state = (PIND >> 2) & 0x03;   // bit0 = A (D2), bit1 = B (D3)
  encoderCount += QUAD_TABLE[(encPrevState << 2) | state];
  encPrevState = state;
}

void setMotor(float u) {
  int pwm = (int)constrain(fabs(u), 0.0f, OUT_MAX);

  if (u > 0.5f) {
    digitalWrite(PIN_IN3, HIGH);
    digitalWrite(PIN_IN4, LOW);
  } else if (u < -0.5f) {
    digitalWrite(PIN_IN3, LOW);
    digitalWrite(PIN_IN4, HIGH);
  } else {
    // Motor libre
    digitalWrite(PIN_IN3, LOW);
    digitalWrite(PIN_IN4, LOW);
    pwm = 0;
  }
  analogWrite(PIN_ENB, pwm);
}

void resetPID() {
  integralTerm = 0.0f;
  prevRpm      = rpmMeasured;
  pidError     = 0.0f;
}

void computePID(float dt) {
  pidError = setpoint - rpmMeasured;

  // Termino proporcional
  float P = Kp * pidError;

  // Termino derivativo (sobre la medicion)
  float D = -Kd * (rpmMeasured - prevRpm) / dt;
  prevRpm = rpmMeasured;

  // Candidato del integral
  float Icandidate = integralTerm + Ki * pidError * dt;
  Icandidate = constrain(Icandidate, OUT_MIN, OUT_MAX);

  float uUnsat = P + Icandidate + D;

  // Anti-windup por clamping
  bool saturatedHigh = (uUnsat > OUT_MAX) && (pidError > 0);
  bool saturatedLow  = (uUnsat < OUT_MIN) && (pidError < 0);
  if (!saturatedHigh && !saturatedLow) {
    integralTerm = Icandidate;          // Integrar solo si no hay windup
  }

  float u = P + integralTerm + D;
  pwmOutput = constrain(u, OUT_MIN, OUT_MAX);

  // Con setpoint 0 apagamos el motor y vaciamos el integrador
  if (setpoint == 0.0f) {
    pwmOutput = 0.0f;
    integralTerm = 0.0f;
  }

  setMotor(pwmOutput);
}

//  Medicion de velocidad
void measureRPM(float dt) {
  noInterrupts();
  long count = encoderCount;
  interrupts();

  long delta = count - lastCount;
  lastCount = count;

  float rpmRaw = ((float)delta / countsPerRev) * (60.0f / dt);
  rpmMeasured = rpmAlpha * rpmRaw + (1.0f - rpmAlpha) * rpmMeasured;
}

//  Comandos seriales
void printHelp() {
  Serial.println(F("CMDS: SET RPM|KP|KI|KD|TS|CPR|ALPHA|STREAM <v>"));
  Serial.println(F("      READ RPM|SP|KP|KI|KD|TS|CPR|ALPHA|PWM|ERR|INT|ALL"));
  Serial.println(F("      STOP | RESET | HELP"));
}

void printAll() {
  Serial.print(F("ALL SP="));    Serial.print(setpoint, 2);
  Serial.print(F(" RPM="));      Serial.print(rpmMeasured, 2);
  Serial.print(F(" KP="));       Serial.print(Kp, 4);
  Serial.print(F(" KI="));       Serial.print(Ki, 4);
  Serial.print(F(" KD="));       Serial.print(Kd, 4);
  Serial.print(F(" TS="));       Serial.print(Ts_ms);
  Serial.print(F(" CPR="));      Serial.print(countsPerRev, 1);
  Serial.print(F(" ALPHA="));    Serial.print(rpmAlpha, 3);
  Serial.print(F(" PWM="));      Serial.print(pwmOutput, 1);
  Serial.print(F(" STREAM="));   Serial.println(streamOn ? 1 : 0);
}

void reply(const char* name, float value, uint8_t decimals, bool isSet) {
  if (isSet) Serial.print(F("OK "));
  Serial.print(name);
  Serial.print(' ');
  Serial.println(value, decimals);
}

void handleSet(const char* param, const char* valStr) {
  if (valStr == NULL) { Serial.println(F("ERR falta valor")); return; }
  float v = atof(valStr);

  if (!strcasecmp(param, "RPM") || !strcasecmp(param, "SP")) {
    setpoint = constrain(v, -RPM_LIMIT, RPM_LIMIT);
    reply("RPM", setpoint, 2, true);
  }
  else if (!strcasecmp(param, "KP")) {
    if (v < 0) { Serial.println(F("ERR KP debe ser >= 0")); return; }
    Kp = v; reply("KP", Kp, 4, true);
  }
  else if (!strcasecmp(param, "KI")) {
    if (v < 0) { Serial.println(F("ERR KI debe ser >= 0")); return; }
    Ki = v;
    if (Ki == 0.0f) integralTerm = 0.0f;
    reply("KI", Ki, 4, true);
  }
  else if (!strcasecmp(param, "KD")) {
    if (v < 0) { Serial.println(F("ERR KD debe ser >= 0")); return; }
    Kd = v; reply("KD", Kd, 4, true);
  }
  else if (!strcasecmp(param, "TS")) {
    if (v < 10 || v > 1000) { Serial.println(F("ERR TS fuera de rango (10-1000)")); return; }
    Ts_ms = (unsigned long)v; reply("TS", Ts_ms, 0, true);
  }
  else if (!strcasecmp(param, "CPR")) {
    if (v <= 0) { Serial.println(F("ERR CPR debe ser > 0")); return; }
    countsPerRev = v; reply("CPR", countsPerRev, 1, true);
  }
  else if (!strcasecmp(param, "ALPHA")) {
    if (v <= 0 || v > 1) { Serial.println(F("ERR ALPHA en (0,1]")); return; }
    rpmAlpha = v; reply("ALPHA", rpmAlpha, 3, true);
  }
  else if (!strcasecmp(param, "STREAM")) {
    streamOn = (v != 0); reply("STREAM", streamOn ? 1 : 0, 0, true);
  }
  else {
    Serial.println(F("ERR parametro desconocido"));
  }
}

void handleRead(const char* param) {
  if      (!strcasecmp(param, "RPM"))   reply("RPM",   rpmMeasured, 2, false);
  else if (!strcasecmp(param, "SP"))    reply("SP",    setpoint, 2, false);
  else if (!strcasecmp(param, "KP"))    reply("KP",    Kp, 4, false);
  else if (!strcasecmp(param, "KI"))    reply("KI",    Ki, 4, false);
  else if (!strcasecmp(param, "KD"))    reply("KD",    Kd, 4, false);
  else if (!strcasecmp(param, "TS"))    reply("TS",    Ts_ms, 0, false);
  else if (!strcasecmp(param, "CPR"))   reply("CPR",   countsPerRev, 1, false);
  else if (!strcasecmp(param, "ALPHA")) reply("ALPHA", rpmAlpha, 3, false);
  else if (!strcasecmp(param, "PWM"))   reply("PWM",   pwmOutput, 1, false);
  else if (!strcasecmp(param, "ERR"))   reply("ERR",   pidError, 2, false);
  else if (!strcasecmp(param, "INT"))   reply("INT",   integralTerm, 2, false);
  else if (!strcasecmp(param, "ALL"))   printAll();
  else Serial.println(F("ERR parametro desconocido"));
}

void processCommand(char* line) {
  char* cmd   = strtok(line, " \t");
  if (cmd == NULL) return;
  char* param = strtok(NULL, " \t");
  char* value = strtok(NULL, " \t");

  if (!strcasecmp(cmd, "SET")) {
    if (param == NULL) { Serial.println(F("ERR falta parametro")); return; }
    handleSet(param, value);
  }
  else if (!strcasecmp(cmd, "READ")) {
    if (param == NULL) { Serial.println(F("ERR falta parametro")); return; }
    handleRead(param);
  }
  else if (!strcasecmp(cmd, "STOP")) {
    setpoint = 0.0f;
    pwmOutput = 0.0f;
    setMotor(0);
    resetPID();
    Serial.println(F("OK STOP"));
  }
  else if (!strcasecmp(cmd, "RESET")) {
    resetPID();
    Serial.println(F("OK RESET"));
  }
  else if (!strcasecmp(cmd, "HELP")) {
    printHelp();
  }
  else {
    Serial.println(F("ERR comando desconocido"));
  }
}

// Lectura no bloqueante: acumula caracteres hasta '\n'
void readSerial() {
  while (Serial.available()) {
    char c = Serial.read();
    if (c == '\r') continue;
    if (c == '\n') {
      cmdBuf[cmdLen] = '\0';
      if (cmdLen > 0) processCommand(cmdBuf);
      cmdLen = 0;
    } else if (cmdLen < CMD_BUF_SIZE - 1) {
      cmdBuf[cmdLen++] = c;
    } else {
      cmdLen = 0;   // Desbordamiento: descartar linea
      Serial.println(F("ERR comando demasiado largo"));
    }
  }
}

void sendStream() {
  // La marca de tiempo para la GUI
  Serial.print(F("DATA,"));
  Serial.print(millis());       Serial.print(',');
  Serial.print(setpoint, 2);    Serial.print(',');
  Serial.print(rpmMeasured, 2); Serial.print(',');
  Serial.print(pwmOutput, 1);   Serial.print(',');
  Serial.println(pidError, 2);
}

// Inicializacion
void setup() {
  Serial.begin(115200);

  pinMode(PIN_ENB, OUTPUT);
  pinMode(PIN_IN3, OUTPUT);
  pinMode(PIN_IN4, OUTPUT);
  setMotor(0);

  pinMode(PIN_ENC_A, INPUT_PULLUP);
  pinMode(PIN_ENC_B, INPUT_PULLUP);
  encPrevState = (PIND >> 2) & 0x03;
  attachInterrupt(digitalPinToInterrupt(PIN_ENC_A), encoderISR, CHANGE);
  attachInterrupt(digitalPinToInterrupt(PIN_ENC_B), encoderISR, CHANGE);

  lastSample_us = micros();
  Serial.println(F("READY"));
}

void loop() {
  readSerial();

  // micros() se desborda cada ~71 min; la resta sin signo lo maneja bien.
  unsigned long now_us = micros();
  unsigned long elapsed_us = now_us - lastSample_us;
  if (elapsed_us >= Ts_ms * 1000UL) {
    float dt = elapsed_us * 1.0e-6f;   // dt real en segundos
    lastSample_us = now_us;

    measureRPM(dt);
    computePID(dt);

    if (streamOn) sendStream();
  }
}
