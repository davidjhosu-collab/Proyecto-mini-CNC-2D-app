/* =========================================================================
 * PROYECTO: Mini Fresadora / Grabadora CNC 2D (Ejes X e Y + Husillo L298N)
 * MICROCONTROLADOR: Arduino Nano (ATmega328P)
 * MOTORES EJES: 28BYJ-48 con drivers ULN2003 (Alimentados a 6V externos)
 * CALIBRACIÓN REAL: 20,480 pasos = 13.5 mm -> 1517.0 pasos/mm (paso 1.35 mm/vuelta)
 * HUSILLO (SPINDLE): Micromotor DC con driver L298N (PWM)
 * VELOCIDAD SERIAL: 115200 Baudios
 * SOPORTE: Solo 2 ejes (X, Y), G90/G91 con clamping estricto, delta=0 exacto
 *          en ejes no solicitados, telemetría POS:x,y cada 150ms, M114/?,
 *          CAL:SCALE, CAL:LIMITS,<X>,<Y>, CAL:ZERO, CAL:SPEED (1150-8000 us),
 *          Pausa inmediata ('@') / Reanudación ('~') con spin-up 2.5s L298N
 *          y E-STOP prioritario ('!' / 0x18)
 * ========================================================================= */

#include <Arduino.h>

// ==========================================
// 1. ASIGNACIÓN DE PINES
// ==========================================
// Driver L298N (Husillo / Broca)
#define PIN_SPINDLE_PWM   11  // ENA del L298N (¡Quitar jumper negro!)
#define PIN_SPINDLE_IN1   12  // IN1 del L298N (Giro horario CW)
#define PIN_SPINDLE_IN2   13  // IN2 del L298N (Nivel LOW)

// Driver ULN2003 - Eje X (28BYJ-48)
#define X_IN1  2
#define X_IN2  3
#define X_IN3  4
#define X_IN4  5

// Driver ULN2003 - Eje Y (28BYJ-48)
#define Y_IN1  6
#define Y_IN2  7
#define Y_IN3  8
#define Y_IN4  9

// ==========================================
// 2. CINEMÁTICA Y CALIBRACIÓN EMPÍRICA (XY)
// ==========================================
const float STEPS_PER_DEGREE = 2048.0f / 360.0f; // ~5.688889 pasos/grado

// Relación lineal calibrada con regla (20,480 pasos = 13.5 mm -> 1517.0 pasos/mm)
float steps_per_mm_x = 1517.0f;
float steps_per_mm_y = 1517.0f;

// Secuencia de paso completo con doble bobina (máximo torque)
const uint8_t PASO_FASE[4][4] = {
  {HIGH, HIGH, LOW,  LOW },
  {LOW,  HIGH, HIGH, LOW },
  {LOW,  LOW,  HIGH, HIGH},
  {HIGH, LOW,  LOW,  HIGH}
};

int faseX = 0, faseY = 0;

// Contadores de posición en 32 bits (long)
long posX_actual = 0;
long posY_actual = 0;

// Límites máximos calibrados para mesa de 50 mm (X) x 60 mm (Y)
long max_steps_x = 75852L; // 50 mm * ~1517.04 pasos/mm
long max_steps_y = 91022L; // 60 mm * ~1517.04 pasos/mm

// Retardo entre pasos ajustable desde la app (1150 us = rápido, 8000 us = muy lento/preciso)
unsigned int step_delay_us = 3824;
int feed_rate_actual = 100;
bool alarma_estop = false;

// Estado de husillo L298N y Pausa en Tiempo Real ('@' / '~')
int spindle_pwm_actual = 0;
int spindle_pwm_pausa = 0;
bool en_pausa = false;

// Modo de coordenadas: false = G90 (Absoluto), true = G91 (Relativo)
bool modo_relativo = false;

// Intervalo de telemetría POS en vivo durante movimiento (ms)
const unsigned long POS_REPORT_INTERVAL_MS = 150UL;

// Cola circular de recepción serial (evita overflow del buffer UART de 64B)
const uint16_t RX_QUEUE_SIZE = 256;
char rxQueue[RX_QUEUE_SIZE];
uint16_t rxHead = 0;
uint16_t rxTail = 0;

// ==========================================
// 3. TELEMETRÍA DE POSICIÓN REAL EN VIVO (XY)
// ==========================================
void reportarPosicion() {
  Serial.print("POS:");
  Serial.print((float)posX_actual / steps_per_mm_x, 2);
  Serial.print(",");
  Serial.println((float)posY_actual / steps_per_mm_y, 2);
}

// ==========================================
// 4. CONTROL DE FASES DE MOTORES PASO A PASO (XY)
// ==========================================
void ejecutarPasoX(int direccion) {
  faseX = (faseX + direccion + 4) % 4;
  digitalWrite(X_IN1, PASO_FASE[faseX][0]);
  digitalWrite(X_IN2, PASO_FASE[faseX][1]);
  digitalWrite(X_IN3, PASO_FASE[faseX][2]);
  digitalWrite(X_IN4, PASO_FASE[faseX][3]);
}

void ejecutarPasoY(int direccion) {
  faseY = (faseY + direccion + 4) % 4;
  digitalWrite(Y_IN1, PASO_FASE[faseY][0]);
  digitalWrite(Y_IN2, PASO_FASE[faseY][1]);
  digitalWrite(Y_IN3, PASO_FASE[faseY][2]);
  digitalWrite(Y_IN4, PASO_FASE[faseY][3]);
}

void desenergizarMotores() {
  digitalWrite(X_IN1, LOW); digitalWrite(X_IN2, LOW);
  digitalWrite(X_IN3, LOW); digitalWrite(X_IN4, LOW);
  digitalWrite(Y_IN1, LOW); digitalWrite(Y_IN2, LOW);
  digitalWrite(Y_IN3, LOW); digitalWrite(Y_IN4, LOW);
}

// ==========================================
// 5. CONTROL DEL HUSILLO (DRIVER L298N)
// ==========================================
void fijarHusillo(int pwm) {
  pwm = constrain(pwm, 0, 255);
  if (pwm > 0 && !alarma_estop) {
    digitalWrite(PIN_SPINDLE_IN1, HIGH);
    digitalWrite(PIN_SPINDLE_IN2, LOW);
    analogWrite(PIN_SPINDLE_PWM, pwm);
    spindle_pwm_actual = pwm;
  } else {
    analogWrite(PIN_SPINDLE_PWM, 0);
    digitalWrite(PIN_SPINDLE_IN1, LOW);
    digitalWrite(PIN_SPINDLE_IN2, LOW);
    spindle_pwm_actual = 0;
  }
}

void apagarHusillo() {
  analogWrite(PIN_SPINDLE_PWM, 0);
  digitalWrite(PIN_SPINDLE_IN1, LOW);
  digitalWrite(PIN_SPINDLE_IN2, LOW);
  spindle_pwm_actual = 0;
}

// ==========================================
// 6. PARO DE EMERGENCIA (E-STOP), PAUSA REAL ('@'/'~') Y SERIAL
// ==========================================
void dispararEstop() {
  alarma_estop = true;
  en_pausa = false;
  spindle_pwm_pausa = 0;
  modo_relativo = false;
  rxHead = 0;
  rxTail = 0;
  apagarHusillo();
  desenergizarMotores();
  reportarPosicion();
  Serial.println("ALARM: E-STOP TRIGGERED");
}

void reiniciarAlarma() {
  alarma_estop = false;
  en_pausa = false;
  spindle_pwm_pausa = 0;
  modo_relativo = false;
  apagarHusillo();
  Serial.println("OK: ALARM CLEARED");
}

void activarPausaInmediata() {
  if (alarma_estop || en_pausa) return;
  spindle_pwm_pausa = spindle_pwm_actual;
  apagarHusillo();
  en_pausa = true;
  Serial.println("PAUSED");
  reportarPosicion();
}

bool drenarSerialConEstop() {
  while (Serial.available() > 0) {
    char c = (char)Serial.read();
    if (c == '!' || c == 0x18) {
      while (Serial.available() > 0) { Serial.read(); }
      dispararEstop();
      return true;
    }
    if (c == '@') {
      activarPausaInmediata();
      continue;
    }
    if (c == '~') {
      // Si no estaba en pausa, ignorar '~' suelto; si estaba en pausa, lo maneja el bucle de espera
      continue;
    }
    uint16_t nextHead = (rxHead + 1) % RX_QUEUE_SIZE;
    if (nextHead != rxTail) {
      rxQueue[rxHead] = c;
      rxHead = nextHead;
    }
  }
  return alarma_estop;
}

bool leerLineaDesdeCola(String &outLinea) {
  drenarSerialConEstop();
  uint16_t scan = rxTail;
  bool foundNewline = false;
  while (scan != rxHead) {
    if (rxQueue[scan] == '\n') {
      foundNewline = true;
      break;
    }
    scan = (scan + 1) % RX_QUEUE_SIZE;
  }
  if (!foundNewline) return false;

  outLinea = "";
  while (rxTail != rxHead) {
    char c = rxQueue[rxTail];
    rxTail = (rxTail + 1) % RX_QUEUE_SIZE;
    if (c == '\n') break;
    if (c != '\r') outLinea += c;
  }
  return true;
}

bool esperarReanudacionPausa(bool &se_reanudo) {
  se_reanudo = false;
  while (en_pausa) {
    while (Serial.available() > 0) {
      char c = (char)Serial.read();
      if (c == '!' || c == 0x18) {
        while (Serial.available() > 0) { Serial.read(); }
        dispararEstop();
        return true;
      }
      if (c == '@') {
        continue;
      }
      if (c == '~') {
        en_pausa = false;
        Serial.println("RESUMING_SPINDLE");
        if (spindle_pwm_pausa > 0) {
          fijarHusillo(spindle_pwm_pausa);
          unsigned long t_inicio = millis();
          while (millis() - t_inicio < 2500UL) {
            while (Serial.available() > 0) {
              char c2 = (char)Serial.read();
              if (c2 == '!' || c2 == 0x18) {
                while (Serial.available() > 0) { Serial.read(); }
                dispararEstop();
                return true;
              }
              if (c2 == '@') {
                activarPausaInmediata();
                break;
              }
            }
            if (en_pausa || alarma_estop) break;
            delay(10);
          }
        }
        if (!en_pausa && !alarma_estop) {
          Serial.println("RESUMED");
          se_reanudo = true;
          return false;
        }
        break;
      }
      uint16_t nextHead = (rxHead + 1) % RX_QUEUE_SIZE;
      if (nextHead != rxTail) {
        rxQueue[rxHead] = c;
        rxHead = nextHead;
      }
    }

    // Permitir actualizar CAL:SPEED,<us> mientras está en pausa sin perder posición
    if (en_pausa) {
      uint16_t scan = rxTail;
      bool hasLine = false;
      while (scan != rxHead) {
        if (rxQueue[scan] == '\n') {
          hasLine = true;
          break;
        }
        scan = (scan + 1) % RX_QUEUE_SIZE;
      }
      if (hasLine) {
        String tmp;
        while (rxTail != rxHead) {
          char ch = rxQueue[rxTail];
          rxTail = (rxTail + 1) % RX_QUEUE_SIZE;
          if (ch == '\n') break;
          if (ch != '\r') tmp += ch;
        }
        tmp.trim();
        tmp.toUpperCase();
        if (tmp.startsWith("CAL:SPEED,")) {
          long nuevo_retardo = tmp.substring(10).toInt();
          step_delay_us = (unsigned int)constrain(nuevo_retardo, 1150L, 8000L);
          Serial.println("ok");
        }
      }
      delay(5);
    }
  }
  return alarma_estop;
}

// ==========================================
// 7. MOVIMIENTO ANGULAR LIBRE (CALIBRACIÓN XY)
// ==========================================
void moverCalibracionAngular(char eje, float grados) {
  if (alarma_estop) return;

  long pasos = lround(grados * STEPS_PER_DEGREE);
  if (pasos == 0) {
    reportarPosicion();
    return;
  }

  int dir = (pasos > 0) ? 1 : -1;
  long total_pasos = labs(pasos);
  unsigned long lastReportMs = millis();

  for (long i = 0; i < total_pasos; i++) {
    if (drenarSerialConEstop()) return;

    if (eje == 'X') {
      ejecutarPasoX(dir);
      posX_actual += dir;
    } else if (eje == 'Y') {
      ejecutarPasoY(dir);
      posY_actual += dir;
    }

    unsigned long nowMs = millis();
    if (nowMs - lastReportMs >= POS_REPORT_INTERVAL_MS) {
      lastReportMs = nowMs;
      reportarPosicion();
    }

    unsigned int pausa = step_delay_us;
    if (step_delay_us < 1900 && i < 80) {
      pausa = (unsigned int)map(i, 0, 80, 2400, step_delay_us);
    }
    delayMicroseconds(pausa);
  }

  reportarPosicion();
}

// ==========================================
// 8. MOVIMIENTO LINEAL XY CON CLAMPING ESTRICTO Y PAUSA EN TIEMPO REAL
// ==========================================
void moverPasosLineal(long target_steps_x, long target_steps_y) {
  if (alarma_estop) return;

  // Clamping estricto de seguridad operacional en X e Y
  target_steps_x = constrain(target_steps_x, 0L, max_steps_x);
  target_steps_y = constrain(target_steps_y, 0L, max_steps_y);

  long diff_x = target_steps_x - posX_actual;
  long diff_y = target_steps_y - posY_actual;

  long delta_x = labs(diff_x);
  long delta_y = labs(diff_y);

  int dir_x = (diff_x >= 0) ? 1 : -1;
  int dir_y = (diff_y >= 0) ? 1 : -1;

  long max_steps = max(delta_x, delta_y);
  if (max_steps == 0) {
    reportarPosicion();
    return;
  }

  long contador_x = 0, contador_y = 0;
  unsigned long lastReportMs = millis();
  long ramp_step = 0;
  long ramp_len = 80;

  for (long i = 0; i < max_steps; i++) {
    if (drenarSerialConEstop()) return;

    if (en_pausa) {
      bool se_reanudo = false;
      if (esperarReanudacionPausa(se_reanudo)) return;
      if (se_reanudo) {
        // Rampa corta de 40 pasos al reanudar desde el punto exacto i
        ramp_step = 0;
        ramp_len = 40;
        lastReportMs = millis();
      }
    }

    if (delta_x > 0) {
      contador_x += delta_x;
      if (contador_x >= max_steps) {
        contador_x -= max_steps;
        ejecutarPasoX(dir_x);
        posX_actual += dir_x;
      }
    }

    if (delta_y > 0) {
      contador_y += delta_y;
      if (contador_y >= max_steps) {
        contador_y -= max_steps;
        ejecutarPasoY(dir_y);
        posY_actual += dir_y;
      }
    }

    unsigned long nowMs = millis();
    if (nowMs - lastReportMs >= POS_REPORT_INTERVAL_MS) {
      lastReportMs = nowMs;
      reportarPosicion();
    }

    unsigned int pausa = step_delay_us;
    if (step_delay_us < 1900 && ramp_step < ramp_len) {
      pausa = (unsigned int)map(ramp_step, 0, ramp_len, 2400, step_delay_us);
    }
    ramp_step++;
    delayMicroseconds(pausa);
  }

  reportarPosicion();
}

void moverEjes(float targetX_mm, float targetY_mm, int feedRate) {
  (void)feedRate;
  long target_steps_x = constrain(lround(targetX_mm * steps_per_mm_x), 0L, max_steps_x);
  long target_steps_y = constrain(lround(targetY_mm * steps_per_mm_y), 0L, max_steps_y);
  moverPasosLineal(target_steps_x, target_steps_y);
}

// ==========================================
// 9. INTÉRPRETE DE COMANDOS SERIALES Y G-CODE (2D XY)
// ==========================================
void procesarGcode(String linea) {
  linea.trim();
  linea.toUpperCase();
  if (linea.length() == 0) return;

  // Paro de emergencia
  if (linea == "!" || linea == "M112" || linea == "ESTOP") {
    dispararEstop();
    return;
  }

  // Pausa inmediata entre líneas ('@') y reanudación ('~')
  if (linea == "@") {
    activarPausaInmediata();
    bool se_reanudo = false;
    esperarReanudacionPausa(se_reanudo);
    return;
  }
  if (linea == "~") {
    if (en_pausa) {
      en_pausa = false;
      Serial.println("RESUMING_SPINDLE");
      if (spindle_pwm_pausa > 0) {
        fijarHusillo(spindle_pwm_pausa);
        unsigned long t_inicio = millis();
        while (millis() - t_inicio < 2500UL) {
          if (drenarSerialConEstop()) return;
          if (en_pausa) return;
          delay(10);
        }
      }
      Serial.println("RESUMED");
    }
    return;
  }

  // Despejar alarma
  if (linea == "$X" || linea == "RESET" || linea == "M999") {
    reiniciarAlarma();
    reportarPosicion();
    Serial.println("ok");
    return;
  }

  // Consulta inmediata de posición real: M114 o ?
  if (linea == "M114" || linea == "?") {
    reportarPosicion();
    Serial.println("ok");
    return;
  }

  if (alarma_estop) {
    Serial.println("error: ALARM LOCK ACTIVE");
    return;
  }

  // Modo Absoluto (G90) y Modo Relativo (G91)
  if (linea == "G90" || linea.startsWith("G90 ")) {
    modo_relativo = false;
    Serial.println("ok");
    return;
  }

  if (linea == "G91" || linea.startsWith("G91 ")) {
    modo_relativo = true;
    Serial.println("ok");
    return;
  }

  // Fijar coordenadas / puesta a cero estándar G-Code (G92 X0 Y0)
  if (linea == "G92" || linea.startsWith("G92 ")) {
    bool tieneEje = false;
    int idxX = linea.indexOf('X');
    int idxY = linea.indexOf('Y');
    if (idxX != -1) {
      posX_actual = lround(linea.substring(idxX + 1).toFloat() * steps_per_mm_x);
      tieneEje = true;
    }
    if (idxY != -1) {
      posY_actual = lround(linea.substring(idxY + 1).toFloat() * steps_per_mm_y);
      tieneEje = true;
    }
    if (!tieneEje) {
      posX_actual = 0; posY_actual = 0;
    }
    reportarPosicion();
    Serial.println("ok");
    return;
  }

  // Ajustar velocidad desde barra de la app: CAL:SPEED,<microsegundos> (1150..8000 us)
  if (linea.startsWith("CAL:SPEED,")) {
    long nuevo_retardo = linea.substring(10).toInt();
    step_delay_us = (unsigned int)constrain(nuevo_retardo, 1150L, 8000L);
    Serial.println("ok");
    return;
  }

  // Sincronización de escala pasos/mm: CAL:SCALE,<valor> o CAL:STEPS_MM,<valor>
  if (linea.startsWith("CAL:SCALE,") || linea.startsWith("CAL:STEPS_MM,")) {
    int commaIdx = linea.indexOf(',');
    float nuevo_spm = (commaIdx != -1) ? linea.substring(commaIdx + 1).toFloat() : 0.0f;
    if (nuevo_spm > 1.0f) {
      steps_per_mm_x = nuevo_spm;
      steps_per_mm_y = nuevo_spm;
    }
    Serial.println("ok");
    return;
  }

  // Calibración Angular Libre: CAL:DEG,<EJE>,<GRADOS>
  if (linea.startsWith("CAL:DEG,")) {
    int c1 = linea.indexOf(',');
    int c2 = linea.indexOf(',', c1 + 1);
    if (c1 != -1 && c2 != -1) {
      char eje = linea.charAt(c1 + 1);
      float grados = linea.substring(c2 + 1).toFloat();
      moverCalibracionAngular(eje, grados);
    }
    Serial.println("ok");
    return;
  }

  // Fijar Origen Físico (0° / 0 mm): CAL:ZERO o CAL:ZERO,<EJE>
  if (linea.startsWith("CAL:ZERO")) {
    int c1 = linea.indexOf(',');
    if (c1 == -1) {
      posX_actual = 0; posY_actual = 0;
    } else {
      char eje = linea.charAt(c1 + 1);
      if (eje == 'X') posX_actual = 0;
      else if (eje == 'Y') posY_actual = 0;
    }
    reportarPosicion();
    Serial.println("ok");
    return;
  }

  // Actualizar Límites: CAL:LIMITS,<MAX_X_STEPS>,<MAX_Y_STEPS>
  if (linea.startsWith("CAL:LIMITS,")) {
    int c1 = linea.indexOf(',');
    int c2 = linea.indexOf(',', c1 + 1);
    if (c1 != -1 && c2 != -1) {
      long limX = linea.substring(c1 + 1, c2).toInt();
      int c3 = linea.indexOf(',', c2 + 1);
      long limY = (c3 != -1) ? linea.substring(c2 + 1, c3).toInt()
                             : linea.substring(c2 + 1).toInt();
      if (limX > 0) max_steps_x = limX;
      if (limY > 0) max_steps_y = limY;
    }
    Serial.println("ok");
    return;
  }

  // Encender Husillo (PWM): M3 S<pwm> / M03 S<pwm>
  if (linea.startsWith("M3") || linea.startsWith("M03")) {
    int pwm = 255;
    int idxS = linea.indexOf('S');
    if (idxS != -1) pwm = linea.substring(idxS + 1).toInt();
    fijarHusillo(pwm);
    Serial.println("ok");
    return;
  }

  // Apagar Husillo: M5 / M05
  if (linea == "M5" || linea == "M05") {
    apagarHusillo();
    Serial.println("ok");
    return;
  }

  // Liberar motores: M18 / M84
  if (linea == "M18" || linea == "M84") {
    desenergizarMotores();
    Serial.println("ok");
    return;
  }

  // Pausa de estabilización: G04 P<segundos>
  if (linea == "G4" || linea.startsWith("G4 ") || linea.startsWith("G04")) {
    float segundos = 1.0f;
    int idxP = linea.indexOf('P');
    if (idxP != -1) segundos = linea.substring(idxP + 1).toFloat();
    unsigned long t_espera = (unsigned long)(segundos * 1000.0f);
    unsigned long t_inicio = millis();
    while (millis() - t_inicio < t_espera) {
      if (drenarSerialConEstop()) return;
      if (en_pausa) {
        bool se_reanudo = false;
        if (esperarReanudacionPausa(se_reanudo)) return;
        t_inicio = millis();
      }
      delay(10);
    }
    Serial.println("ok");
    return;
  }

  // Movimientos G00 / G01 (2D XY): solo recalcula el eje presente en la línea
  bool esG0 = (linea == "G0" || linea.startsWith("G0 ") || linea.startsWith("G00"));
  bool esG1 = (linea == "G1" || linea.startsWith("G1 ") || linea.startsWith("G01"));
  if (esG0 || esG1) {
    int idxX = linea.indexOf('X');
    int idxY = linea.indexOf('Y');
    int idxF = linea.indexOf('F');

    if (idxF != -1) feed_rate_actual = linea.substring(idxF + 1).toInt();

    // Inicializar directamente en pasos enteros -> delta=0 exacto en el eje no solicitado
    long target_steps_x = posX_actual;
    long target_steps_y = posY_actual;

    if (idxX != -1) {
      float valX = linea.substring(idxX + 1).toFloat();
      target_steps_x = modo_relativo
        ? (posX_actual + lround(valX * steps_per_mm_x))
        : lround(valX * steps_per_mm_x);
    }
    if (idxY != -1) {
      float valY = linea.substring(idxY + 1).toFloat();
      target_steps_y = modo_relativo
        ? (posY_actual + lround(valY * steps_per_mm_y))
        : lround(valY * steps_per_mm_y);
    }

    moverPasosLineal(target_steps_x, target_steps_y);
    Serial.println("ok");
    return;
  }

  Serial.println("ok");
}

// ==========================================
// 10. SETUP Y BUCLE PRINCIPAL
// ==========================================
void setup() {
  Serial.begin(115200);

  pinMode(PIN_SPINDLE_PWM, OUTPUT);
  pinMode(PIN_SPINDLE_IN1, OUTPUT);
  pinMode(PIN_SPINDLE_IN2, OUTPUT);
  apagarHusillo();

  pinMode(X_IN1, OUTPUT); pinMode(X_IN2, OUTPUT);
  pinMode(X_IN3, OUTPUT); pinMode(X_IN4, OUTPUT);
  pinMode(Y_IN1, OUTPUT); pinMode(Y_IN2, OUTPUT);
  pinMode(Y_IN3, OUTPUT); pinMode(Y_IN4, OUTPUT);

  desenergizarMotores();

  Serial.println("Grbl 1.1h ['$' for help]");
  reportarPosicion();
  Serial.println("ok");
}

void loop() {
  drenarSerialConEstop();
  if (en_pausa) {
    bool se_reanudo = false;
    esperarReanudacionPausa(se_reanudo);
  }
  String comando;
  if (leerLineaDesdeCola(comando)) {
    procesarGcode(comando);
  }
}
