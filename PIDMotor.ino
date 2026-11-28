/*
  Control PID de velocidad (RPM) para motor DC 12V
  Arduino Uno + driver L298N (CANAL B) + encoder

  Conexiones:
    L298N ENB  -> Pin 9  (PWM)   (quitar el jumper de ENB)
    L298N IN3  -> Pin 7
    L298N IN4  -> Pin 8
    Motor      -> OUT3 / OUT4 del L298N
    Encoder A  -> Pin 2  (interrupcion externa INT0)
    Encoder VCC-> 5V, Encoder GND -> GND
    GND del Arduino, del L298N y de la fuente de 12V deben estar unidos.

  Comandos por Monitor Serie (115200 baudios, fin de linea "Nueva linea"):
    SET <parametro> <valor>
    READ <parametro>

  Parametros:
    KP, KI, KD   ganancias del PID                  (SET/READ)
    SP           set point en RPM (alias: SET RPM)  (SET/READ)
    RPM          velocidad medida (READ). SET RPM cambia el set point
    ERROR, P, I, D, PID, PWM                        (READ)
    TS           periodo de muestreo en ms (10-1000)(SET/READ)
    PPR          pulsos por vuelta del eje de salida (SET/READ)
    ALPHA        filtro de la medicion 0-1 (1 = sin filtro) (SET/READ)
    LOG          1 = imprime SP,RPM,PWM cada muestreo (Serial Plotter), 0 = apagado
    ALL          (READ) muestra todo
*/

// ---------------- Pines ----------------
const uint8_t PIN_ENC_A = 2;
const uint8_t PIN_ENB   = 9;
const uint8_t PIN_IN3   = 7;
const uint8_t PIN_IN4   = 8;

// ---------------- Parametros ----------------
float Kp = 0.5;
float Ki = 0.05;
float Kd = 0.0;
float set_point = 0.0;      // RPM deseadas
float ppr = 106.0;           // pulsos por vuelta (ajustar a tu encoder * relacion de engranes)
unsigned long Ts = 5;     // periodo de muestreo en ms
float alpha = 0.7;          // filtro paso-bajo de la medicion
bool logOn = false;

float read_value = 0.0; 
float error = 0.0;
float a_error = 0.0;
float dt_error = 0.0;
float last_error = 0.0;
float P = 0.0, I = 0.0, D = 0.0, PID = 0.0;
int pwm_out = 0;

// ---------------- Encoder ----------------
volatile unsigned long pulsos = 0;
void isrEncoder() { pulsos++; }

// ---------------- Serial ----------------
char buf[40];
uint8_t idx = 0;

unsigned long t_prev = 0;

void setup() {
  Serial.begin(115200);

  pinMode(PIN_ENB, OUTPUT);
  pinMode(PIN_IN3, OUTPUT);
  pinMode(PIN_IN4, OUTPUT);
  pinMode(PIN_ENC_A, INPUT_PULLUP);

  // Sentido de giro fijo (canal B)
  digitalWrite(PIN_IN3, HIGH);
  digitalWrite(PIN_IN4, LOW);
  analogWrite(PIN_ENB, 0);

  attachInterrupt(digitalPinToInterrupt(PIN_ENC_A), isrEncoder, RISING);

  Serial.println(F("PID RPM listo (L298N canal B). Ej: SET SP 1500 | READ RPM | READ ALL"));
  t_prev = millis();
}

void loop() {
  leerSerial();

  if (millis() - t_prev >= Ts) {
    t_prev = millis();
    muestreo();
  }
}

void muestreo() {
  // Medir RPM
  noInterrupts();
  unsigned long n = pulsos;
  pulsos = 0;
  interrupts();

  float rpm_raw = (n * 60000.0) / (ppr * Ts);
  read_value = alpha * rpm_raw + (1.0 - alpha) * read_value;

  // --- Motor detenido si SP = 0 ---
  if (set_point <= 0) {
    a_error = 0; last_error = 0;
    P = I = D = PID = 0;
    pwm_out = 0;
    analogWrite(PIN_ENB, 0);
    imprimirLog();
    return;
  }

  // --- PID (formulas del profe) ---
  error = set_point - read_value;
  P = error * Kp;

  a_error = a_error + error;
  // Anti-windup: limita el acumulado para que I no pase de 0..255
  if (Ki > 0) {
    float lim = 255.0 / Ki;
    a_error = constrain(a_error, -lim, lim);
  }
  I = a_error * Ki;

  dt_error = (error - last_error);
  D = dt_error * Kd;
  last_error = error;

  PID = P + I + D;

  // --- Salida al L298N (ENB) ---
  pwm_out = (int)constrain(PID, 0.0, 255.0);
  analogWrite(PIN_ENB, pwm_out);

  imprimirLog();
}

void imprimirLog() {
  if (!logOn) return;
  Serial.print(F("SP:"));   Serial.print(set_point);
  Serial.print(F(",RPM:")); Serial.print(read_value);
  Serial.print(F(",PWM:")); Serial.println(pwm_out);
}

void leerSerial() {
  while (Serial.available()) {
    char c = Serial.read();
    if (c == '\n' || c == '\r') {
      if (idx > 0) {
        buf[idx] = '\0';
        procesarComando(buf);
        idx = 0;
      }
    } else if (idx < sizeof(buf) - 1) {
      buf[idx++] = toupper(c);
    }
  }
}

void responder(const __FlashStringHelper* nombre, float valor, uint8_t dec = 4) {
  Serial.print(nombre); Serial.print('='); Serial.println(valor, dec);
}

void procesarComando(char* linea) {
  char* cmd   = strtok(linea, " ");
  char* param = strtok(NULL, " ");
  char* val   = strtok(NULL, " ");

  if (!cmd || !param) { Serial.println(F("ERR: formato -> SET <param> <valor> | READ <param>")); return; }

  // SET comando
  if (strcmp(cmd, "SET") == 0) {
    if (!val) { Serial.println(F("ERR: falta valor")); return; }
    float v = atof(val);

    if      (strcmp(param, "KP") == 0) Kp = v;
    else if (strcmp(param, "KI") == 0) {
      // Cambio "sin salto": conserva el termino I actual
      if (v > 0 && Ki > 0) a_error = a_error * Ki / v;
      else if (v <= 0) a_error = 0;
      Ki = v;
    }
    else if (strcmp(param, "KD") == 0) Kd = v;
    else if (strcmp(param, "SP") == 0 || strcmp(param, "RPM") == 0) set_point = max(v, 0.0f);
    else if (strcmp(param, "TS") == 0) {
      if (v < 10 || v > 1000) { Serial.println(F("ERR: TS 10-1000 ms")); return; }
      Ts = (unsigned long)v;
    }
    else if (strcmp(param, "PPR") == 0) {
      if (v <= 0) { Serial.println(F("ERR: PPR > 0")); return; }
      ppr = v;
    }
    else if (strcmp(param, "ALPHA") == 0) {
      if (v <= 0 || v > 1) { Serial.println(F("ERR: ALPHA 0-1")); return; }
      alpha = v;
    }
    else if (strcmp(param, "LOG") == 0) logOn = (v != 0);
    else { Serial.println(F("ERR: parametro desconocido")); return; }

    Serial.print(F("OK ")); Serial.print(param); Serial.print('='); Serial.println(v, 4);
  }

  // READ Comando
  else if (strcmp(cmd, "READ") == 0) {
    if      (strcmp(param, "KP") == 0)    responder(F("KP"), Kp);
    else if (strcmp(param, "KI") == 0)    responder(F("KI"), Ki);
    else if (strcmp(param, "KD") == 0)    responder(F("KD"), Kd);
    else if (strcmp(param, "SP") == 0)    responder(F("SP"), set_point, 1);
    else if (strcmp(param, "RPM") == 0)   responder(F("RPM"), read_value, 1);
    else if (strcmp(param, "ERROR") == 0) responder(F("ERROR"), error, 2);
    else if (strcmp(param, "P") == 0)     responder(F("P"), P, 2);
    else if (strcmp(param, "I") == 0)     responder(F("I"), I, 2);
    else if (strcmp(param, "D") == 0)     responder(F("D"), D, 2);
    else if (strcmp(param, "PID") == 0)   responder(F("PID"), PID, 2);
    else if (strcmp(param, "PWM") == 0)   responder(F("PWM"), pwm_out, 0);
    else if (strcmp(param, "TS") == 0)    responder(F("TS"), Ts, 0);
    else if (strcmp(param, "PPR") == 0)   responder(F("PPR"), ppr, 1);
    else if (strcmp(param, "ALPHA") == 0) responder(F("ALPHA"), alpha, 2);
    else if (strcmp(param, "LOG") == 0)   responder(F("LOG"), logOn, 0);
    else if (strcmp(param, "ALL") == 0) {
      responder(F("KP"), Kp);   responder(F("KI"), Ki);   responder(F("KD"), Kd);
      responder(F("SP"), set_point, 1); responder(F("RPM"), read_value, 1);
      responder(F("ERROR"), error, 2);  responder(F("PWM"), pwm_out, 0);
      responder(F("TS"), Ts, 0); responder(F("PPR"), ppr, 1); responder(F("ALPHA"), alpha, 2);
    }
    else Serial.println(F("ERR: parametro desconocido"));
  }
  else Serial.println(F("ERR: comando desconocido (usa SET o READ)"));
}
