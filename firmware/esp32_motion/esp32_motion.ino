/*
 * Bucla interioara: PID de viteza pe fiecare din cele 4 roti + citirea
 * Pinpoint-ului, raportate pe serial catre Jetson.
 *
 * DRIVERE: goBILDA 3105-0101-0015 "1x15A Motor Controller".
 *
 * Atentie, acestea NU sunt drivere de tip PWM + DIR. Au interfata de ESC de
 * radiocomanda: un singur fir de semnal pe care trimiti un PULS de servo.
 *
 *      1050 us = plin inapoi
 *      1500 us = neutru (motorul se opreste)
 *      1950 us = plin inainte
 *
 * Doua consecinte care schimba structura firmware-ului:
 *
 * 1. Cadrul RC standard e de 50 Hz, deci o comanda noua o data la 20 ms. Nu are
 *    rost sa rulezi PID-ul mai repede decat poate accepta actuatorul - de aceea
 *    PID_HZ e 50 si nu 200. Unele ESC-uri accepta 200-400 Hz; goBILDA nu
 *    documenteaza asta, deci trateaza-l ca pe un experiment (vezi README).
 *
 * 2. Aproape toate ESC-urile de RC au o zona moarta in jurul neutrului. Pana nu
 *    o depasesti, motorul nu se misca deloc. E exact problema "prag" din codul
 *    original, dar acum e in actuator. Se compenseaza in feedforward, nu prin
 *    integrator - lasarea ei pe seama termenului I inseamna intarziere si
 *    depasire la fiecare plecare din repaus.
 *
 * Biblioteci necesare:
 *   - ESP32Encoder     (periferia PCNT, nu intreruperi)
 *   - goBILDA Pinpoint (biblioteca oficiala Arduino)
 *
 * DE COMPLETAT inainte de flash: pinii, zona moarta masurata pe fiecare
 * controller, castigurile PID, configuratia podurilor Pinpoint.
 */

#include <Arduino.h>
#include <ESP32Encoder.h>
#include <Wire.h>

// ===========================================================================
// Configuratie
// ===========================================================================
#define SERIAL_BAUD    921600
#define PID_HZ         50         // legat de rata de cadru a ESC-urilor
#define TELEMETRY_HZ   50
#define WATCHDOG_MS    200

/*
 * goBILDA specifica 537.7 "counts per revolution at the output shaft" pentru
 * 5203-2402-0019. Acea cifra INCLUDE deja decodarea in cuadratura 4x
 * (encoder de baza 28 CPR pe axul motorului x 19.2 raport). attachFullQuad()
 * numara si el toate cele 4 fronturi, deci foloseste 537.7 direct - NU inmulti
 * inca o data cu 4.
 *
 * Verificare de 30 de secunde: pune roata pe un semn, roteste-o exact o tura
 * cu mana, citeste contorul. Trebuie sa dea ~538, nu ~134 si nu ~2151.
 */
#define ENCODER_TICKS_PER_REV  537.7f

#define WHEEL_COUNT 4
enum { FL = 0, FR = 1, RL = 2, RR = 3 };

// --- Semnal catre controllere (DE COMPLETAT) ------------------------------
const int PIN_SIGNAL[WHEEL_COUNT] = { 25, 26, 27, 14 };

#define SERVO_NEUTRAL_US  1500
#define SERVO_SPAN_US      450     // 1500 +/- 450 -> 1050..1950
#define SERVO_FRAME_HZ     50
#define SERVO_RES_BITS     16      // la 50 Hz da ~0.3 us pe pas, mai mult decat suficient

/*
 * Zona moarta, in microsecunde de o parte si de alta a neutrului.
 * DE MASURAT PENTRU FIECARE CONTROLLER: cu roata in aer, creste pulsul cate
 * 5 us de la 1500 si noteaza unde porneste efectiv motorul. Valorile difera
 * de la placa la placa; daca pui aceeasi valoare peste tot, o roata va porni
 * inaintea celorlalte si robotul va devia la fiecare plecare din repaus.
 */
const int DEADBAND_US[WHEEL_COUNT] = { 40, 40, 40, 40 };

// Unele controllere au si neutrul usor decalat. Masoara si trimmeaza aici.
const int NEUTRAL_TRIM_US[WHEEL_COUNT] = { 0, 0, 0, 0 };

// Inversare per roata, daca motorul e montat oglindit sau firele sunt invers.
const bool MOTOR_REVERSED[WHEEL_COUNT] = { false, true, false, true };

// --- Encodere (DE COMPLETAT) ----------------------------------------------
const int PIN_ENC_A[WHEEL_COUNT] = { 34, 36, 16, 18 };
const int PIN_ENC_B[WHEEL_COUNT] = { 35, 39, 17, 19 };
const bool ENCODER_REVERSED[WHEEL_COUNT] = { false, true, false, true };

#define PIN_I2C_SDA 21
#define PIN_I2C_SCL 22

// --- PID (DE ACORDAT) -----------------------------------------------------
struct PidGains { float kp, ki, kd, kff; };
PidGains gains = { 6.0f, 25.0f, 0.0f, 0.0f };
/*
 * kff se calculeaza, nu se ghiceste. Dupa scaderea zonei moarte, intervalul
 * util e SERVO_SPAN_US - DEADBAND_US ~ 410 us pentru o viteza maxima de
 * ~32.6 rad/s, deci:
 *
 *      kff ~ 410 / 32.6 ~ 12.6 us per rad/s
 *
 * Intr-un servo de viteza feedforward-ul face aproape tot lucrul, iar PID-ul
 * doar corecteaza restul. Porneste cu kff calculat, ki mic, kp mic, si creste
 * pana cand raspunsul la treapta e curat.
 */
#define KFF_US_PER_RADS  12.6f

#define WHEEL_SPEED_MAX  32.6f

// ===========================================================================
// Protocol (identic cu robot_core/protocol.py)
// ===========================================================================
#define MSG_CMD        0x01
#define MSG_TELEMETRY  0x02

#define FLAG_ENABLE      (1 << 0)
#define FLAG_RESET_ODOM  (1 << 1)

#define STATUS_ARMED                 (1 << 0)
#define STATUS_WATCHDOG_TRIP         (1 << 1)
#define STATUS_PINPOINT_OK           (1 << 2)
#define STATUS_PINPOINT_CALIBRATING  (1 << 3)
#define STATUS_POD_X_MISSING         (1 << 4)
#define STATUS_POD_Y_MISSING         (1 << 5)
#define STATUS_MOTOR_FAULT           (1 << 6)
#define STATUS_PID_SATURATED         (1 << 7)

#pragma pack(push, 1)
struct CmdPacket {          // 21 octeti
  uint8_t  msg_type;
  uint16_t seq;
  uint8_t  flags;
  float    wheel_sp[WHEEL_COUNT];
  uint8_t  reserved;
};
struct TelemetryPacket {    // 51 octeti
  uint8_t  msg_type;
  uint16_t seq;
  uint16_t status;
  uint32_t t_us;
  float    pose[3];
  float    twist[3];
  float    wheel_meas[WHEEL_COUNT];
  uint16_t pinpoint_loop_us;
};
#pragma pack(pop)

static uint16_t crc16(const uint8_t *data, size_t len) {
  uint16_t crc = 0xFFFF;
  for (size_t i = 0; i < len; i++) {
    crc ^= (uint16_t)data[i] << 8;
    for (int b = 0; b < 8; b++)
      crc = (crc & 0x8000) ? ((crc << 1) ^ 0x1021) : (crc << 1);
  }
  return crc;
}

static size_t cobsEncode(const uint8_t *in, size_t len, uint8_t *out) {
  size_t rd = 0, wr = 1, code_idx = 0;
  uint8_t code = 1;
  while (rd < len) {
    if (in[rd] == 0) {
      out[code_idx] = code; code_idx = wr++; code = 1;
    } else {
      out[wr++] = in[rd];
      if (++code == 0xFF) { out[code_idx] = code; code_idx = wr++; code = 1; }
    }
    rd++;
  }
  out[code_idx] = code;
  return wr;
}

static size_t cobsDecode(const uint8_t *in, size_t len, uint8_t *out) {
  size_t rd = 0, wr = 0;
  while (rd < len) {
    uint8_t code = in[rd];
    if (code == 0) return 0;
    rd++;
    for (uint8_t i = 1; i < code && rd < len; i++) out[wr++] = in[rd++];
    if (code != 0xFF && rd < len) out[wr++] = 0;
  }
  return wr;
}

// ===========================================================================
// Stare
// ===========================================================================
ESP32Encoder encoders[WHEEL_COUNT];
int64_t last_count[WHEEL_COUNT] = { 0 };
float   wheel_meas[WHEEL_COUNT] = { 0 };
float   wheel_sp[WHEEL_COUNT]   = { 0 };
float   integ[WHEEL_COUNT]      = { 0 };
float   prev_err[WHEEL_COUNT]   = { 0 };

volatile uint16_t last_seq = 0;
volatile uint32_t last_cmd_ms = 0;
volatile bool armed = false;
uint16_t status_bits = 0;

float pinpoint_pose[3]  = { 0, 0, 0 };
float pinpoint_twist[3] = { 0, 0, 0 };
uint16_t pinpoint_loop_us = 0;

uint8_t rx_buf[128];
size_t  rx_len = 0;

// ===========================================================================
// Iesire catre controllere
// ===========================================================================
static const uint32_t SERVO_PERIOD_US = 1000000UL / SERVO_FRAME_HZ;
static const uint32_t SERVO_MAX_DUTY  = (1UL << SERVO_RES_BITS) - 1;

void writePulseUs(int i, int us) {
  if (us < SERVO_NEUTRAL_US - SERVO_SPAN_US) us = SERVO_NEUTRAL_US - SERVO_SPAN_US;
  if (us > SERVO_NEUTRAL_US + SERVO_SPAN_US) us = SERVO_NEUTRAL_US + SERVO_SPAN_US;
  uint32_t duty = (uint32_t)((uint64_t)us * SERVO_MAX_DUTY / SERVO_PERIOD_US);
  ledcWrite(PIN_SIGNAL[i], duty);
}

void setupMotors() {
  for (int i = 0; i < WHEEL_COUNT; i++) {
    ledcAttach(PIN_SIGNAL[i], SERVO_FRAME_HZ, SERVO_RES_BITS);
    writePulseUs(i, SERVO_NEUTRAL_US + NEUTRAL_TRIM_US[i]);
  }
}

void stopAllMotors() {
  for (int i = 0; i < WHEEL_COUNT; i++) {
    writePulseUs(i, SERVO_NEUTRAL_US + NEUTRAL_TRIM_US[i]);
    integ[i] = 0.0f;
    wheel_sp[i] = 0.0f;
  }
  // De retinut: neutru pe un ESC de RC inseamna de obicei ca motorul e lasat
  // liber, nu franat. Robotul se opreste prin frecare, deci va aluneca putin.
  // Daca ai nevoie de oprire ferma, e nevoie de o franare activa separata.
}

/* Comanda in us, sarind peste zona moarta.
   Iesirea e 0 exact la comanda nula, apoi porneste direct de la marginea zonei
   moarte si creste liniar pana la capatul intervalului. */
int commandToPulse(int i, float command_us) {
  int neutral = SERVO_NEUTRAL_US + NEUTRAL_TRIM_US[i];
  if (fabsf(command_us) < 1.0f) return neutral;

  int db = DEADBAND_US[i];
  int span = SERVO_SPAN_US - db;
  float mag = fabsf(command_us);
  if (mag > span) mag = span;

  int offset = db + (int)mag;
  return (command_us > 0) ? neutral + offset : neutral - offset;
}

void setupEncoders() {
  ESP32Encoder::useInternalWeakPullResistors = puType::up;
  for (int i = 0; i < WHEEL_COUNT; i++) {
    encoders[i].attachFullQuad(PIN_ENC_A[i], PIN_ENC_B[i]);
    encoders[i].clearCount();
  }
}

// ---------------------------------------------------------------------------
void pidStep(float dt) {
  bool saturated = false;

  for (int i = 0; i < WHEEL_COUNT; i++) {
    int64_t count = encoders[i].getCount();
    if (ENCODER_REVERSED[i]) count = -count;
    int64_t delta = count - last_count[i];
    last_count[i] = count;

    float meas = ((float)delta / ENCODER_TICKS_PER_REV) * 2.0f * PI / dt;

    /* Filtru trece-jos. La 50 Hz fereastra e de doar ~56 ticks la viteza
       maxima si ~6 ticks la 10% din viteza, deci cuantizarea ajunge la ~18%
       la viteze mici. Fara filtru zgomotul asta intra direct in termenul
       derivativ si in ce raportezi MPC-ului. */
    const float alpha = 0.4f;
    wheel_meas[i] = alpha * meas + (1.0f - alpha) * wheel_meas[i];

    if (!armed) {
      writePulseUs(i, SERVO_NEUTRAL_US + NEUTRAL_TRIM_US[i]);
      integ[i] = 0.0f;
      continue;
    }

    float sp = wheel_sp[i];
    if (MOTOR_REVERSED[i]) sp = -sp;
    float fb = MOTOR_REVERSED[i] ? -wheel_meas[i] : wheel_meas[i];

    float err = sp - fb;
    float deriv = (err - prev_err[i]) / dt;
    prev_err[i] = err;

    float ff = KFF_US_PER_RADS * sp;
    float unsat = ff + gains.kp * err + gains.ki * integ[i] + gains.kd * deriv;

    int span = SERVO_SPAN_US - DEADBAND_US[i];
    bool clamped = fabsf(unsat) > (float)span;

    /* Anti-windup prin clamping conditionat: integreaza doar daca iesirea nu e
       saturata sau daca eroarea impinge inapoi in zona liniara. Fara asta,
       orice moment in care o roata se blocheaza incarca integratorul, iar
       motorul porneste violent cand se elibereaza. */
    if (!clamped || (err * unsat < 0)) integ[i] += err * dt;
    if (clamped) saturated = true;

    writePulseUs(i, commandToPulse(i, unsat));
  }

  if (saturated) status_bits |= STATUS_PID_SATURATED;
  else           status_bits &= ~STATUS_PID_SATURATED;
}

// ---------------------------------------------------------------------------
void handleCmd(const CmdPacket *cmd) {
  last_seq = cmd->seq;
  last_cmd_ms = millis();

  bool want_armed = (cmd->flags & FLAG_ENABLE) != 0;
  if (want_armed && !armed) for (int i = 0; i < WHEEL_COUNT; i++) integ[i] = 0.0f;
  armed = want_armed;

  if (!armed) { stopAllMotors(); return; }

  for (int i = 0; i < WHEEL_COUNT; i++) {
    float v = cmd->wheel_sp[i];
    if (v >  WHEEL_SPEED_MAX) v =  WHEEL_SPEED_MAX;
    if (v < -WHEEL_SPEED_MAX) v = -WHEEL_SPEED_MAX;
    wheel_sp[i] = v;
  }

  // if (cmd->flags & FLAG_RESET_ODOM) pinpoint.resetPosAndIMU();
}

void pollSerial() {
  while (Serial.available()) {
    uint8_t b = Serial.read();
    if (b == 0) {
      if (rx_len > 0) {
        uint8_t decoded[128];
        size_t n = cobsDecode(rx_buf, rx_len, decoded);
        if (n >= 3) {
          uint16_t rx_crc = decoded[n - 2] | (decoded[n - 1] << 8);
          if (crc16(decoded, n - 2) == rx_crc &&
              n - 2 == sizeof(CmdPacket) && decoded[0] == MSG_CMD) {
            handleCmd((const CmdPacket *)decoded);
          }
        }
      }
      rx_len = 0;
    } else if (rx_len < sizeof(rx_buf)) {
      rx_buf[rx_len++] = b;
    } else {
      rx_len = 0;   // cadru supradimensionat: arunca si resincronizeaza
    }
  }
}

void sendTelemetry() {
  TelemetryPacket t;
  t.msg_type = MSG_TELEMETRY;
  t.seq = last_seq;
  t.status = status_bits | (armed ? STATUS_ARMED : 0);
  t.t_us = micros();
  memcpy(t.pose, pinpoint_pose, sizeof(t.pose));
  memcpy(t.twist, pinpoint_twist, sizeof(t.twist));
  for (int i = 0; i < WHEEL_COUNT; i++) t.wheel_meas[i] = wheel_meas[i];
  t.pinpoint_loop_us = pinpoint_loop_us;

  uint8_t body[sizeof(TelemetryPacket) + 2];
  memcpy(body, &t, sizeof(t));
  uint16_t c = crc16(body, sizeof(t));
  body[sizeof(t)]     = c & 0xFF;
  body[sizeof(t) + 1] = c >> 8;

  uint8_t frame[sizeof(body) + 4];
  size_t n = cobsEncode(body, sizeof(body), frame);
  frame[n++] = 0;
  Serial.write(frame, n);
}

// ---------------------------------------------------------------------------
void updatePinpoint() {
  //   pinpoint.update();
  //   pinpoint_pose[0]  = pinpoint.getPosX() / 1000.0f;   // mm -> m
  //   pinpoint_pose[1]  = pinpoint.getPosY() / 1000.0f;
  //   pinpoint_pose[2]  = wrapPi(pinpoint.getHeading());
  //   pinpoint_twist[0] = pinpoint.getVelX() / 1000.0f;
  //   pinpoint_twist[1] = pinpoint.getVelY() / 1000.0f;
  //   pinpoint_twist[2] = pinpoint.getVelH();
  //   pinpoint_loop_us  = pinpoint.getLoopTime();
  //
  // Heading-ul e NENORMALIZAT (numara continuu; 10 rotatii = 3600 grade).
  // Conversia in quaternion din punte se asteapta la ceva marginit, deci
  // normalizeaza aici.
  //
  // Configuratia Pinpoint-ului se pierde la fiecare ciclu de alimentare si
  // trebuie retrimisa in setup().
}

static inline float wrapPi(float a) {
  while (a >  PI) a -= 2.0f * PI;
  while (a < -PI) a += 2.0f * PI;
  return a;
}

// ===========================================================================
void setup() {
  Serial.begin(SERIAL_BAUD);

  // Neutru INAINTE de orice altceva. La alimentare, controllerele trebuie sa
  // vada neutru un timp ca sa se armeze; daca prind un puls de throttle intai,
  // fie refuza sa se armeze, fie pornesc motorul imediat.
  setupMotors();
  delay(1000);

  setupEncoders();

  Wire.begin(PIN_I2C_SDA, PIN_I2C_SCL);
  Wire.setClock(100000);   // Pinpoint e testat pana la 100 kHz, nu mai sus

  //   pinpoint.begin(&Wire);
  //   pinpoint.setEncoderResolution(POD_TICKS_PER_MM);
  //   pinpoint.setOffsets(X_POD_OFFSET_MM, Y_POD_OFFSET_MM);
  //   pinpoint.setEncoderDirections(FORWARD, FORWARD);
  //   pinpoint.resetPosAndIMU();   // robotul TREBUIE sa fie nemiscat, ~0.25 s

  last_cmd_ms = millis();
}

void loop() {
  static uint32_t last_pid_us = 0, last_tele_us = 0;
  const uint32_t PID_PERIOD_US  = 1000000UL / PID_HZ;
  const uint32_t TELE_PERIOD_US = 1000000UL / TELEMETRY_HZ;

  pollSerial();

  uint32_t now = micros();

  if (now - last_pid_us >= PID_PERIOD_US) {
    float dt = (now - last_pid_us) * 1e-6f;
    last_pid_us = now;

    // Ultima plasa de siguranta: daca Jetson-ul se blocheaza, daca se scoate
    // cablul USB sau daca moare procesul MPC, robotul se opreste singur in loc
    // sa continue cu ultima comanda.
    if (millis() - last_cmd_ms > WATCHDOG_MS) {
      if (armed) { armed = false; stopAllMotors(); }
      status_bits |= STATUS_WATCHDOG_TRIP;
    } else {
      status_bits &= ~STATUS_WATCHDOG_TRIP;
    }

    updatePinpoint();
    pidStep(dt);
  }

  if (now - last_tele_us >= TELE_PERIOD_US) {
    last_tele_us = now;
    sendTelemetry();
  }
}
