/* ============================================================================
 *  TUMBLLER - EQUILIBRAGE PUR AVEC BOUTON (FICHIER 100% AUTONOME)
 * ============================================================================
 *  Aucun fichier externe ni bibliotheque tierce requis : n'utilise que
 *  <Arduino.h> et <Wire.h> (registres Timer2 et PCINT configures directement
 *  pour ATmega328P / Arduino Nano).
 *
 *  SCENARIO :
 *   1. Mise sous tension : le robot reste immobile au sol (moteurs coupes).
 *   2. 1er appui sur le bouton (D10) : le robot se releve et s'equilibre.
 *   3. 2eme appui sur le bouton (D10) : coupure des moteurs, le robot tombe.
 * ============================================================================ */

#include <Arduino.h>
#include <Wire.h>

// ============================================================================
// 1. BROCHES MATERIELLES (ELEGOO TUMBLLER / ATMEGA328P)
// ============================================================================
#define AIN1                  7     // Direction moteur gauche
#define PWMA_LEFT             5     // PWM moteur gauche
#define BIN1                  12    // Direction moteur droit
#define PWMB_RIGHT            6     // PWM moteur droit
#define STBY_PIN              8     // Activation pont en H (HIGH = actif)

#define ENCODER_LEFT_A_PIN    2     // Encodeur gauche (INT0 -> broche D2)
#define ENCODER_RIGHT_A_PIN   4     // Encodeur droit (PCINT20 -> broche D4 / PD4)
#define KEY_MODE              10    // Bouton poussoir (PCINT2 -> broche D10 / PB2, actif BAS)

// ============================================================================
// 2. CONSTANTES D'ASSERVISSEMENT, KALMAN ET SCENARIO
// ============================================================================
#define MPU6050_ADDR           0x68
#define MPU6050_REG_PWR_MGMT_1 0x6B
#define MPU6050_REG_GYRO_CFG   0x1B
#define MPU6050_REG_ACCEL_CFG  0x1C
#define MPU6050_REG_ACCEL_XOUT 0x3B

#define UART_BAUDRATE            115200
#define LOOP_PERIOD_MS           5        // Cycle d'asservissement : 5 ms (200 Hz)
#define LOOP_PERIOD_S            0.005f
#define SPEED_CONTROL_DIVIDER    8        // Boucle vitesse toutes les 8 * 5 ms = 40 ms

#define BALANCE_ANGLE_MIN       -22.0f    // Fenetre d'equilibre basse (degres)
#define BALANCE_ANGLE_MAX        22.0f    // Fenetre d'equilibre haute (degres)
#define PWM_MIN                 -255
#define PWM_MAX                  255
#define SPEED_INTEGRAL_LIMIT     3000.0
#define SPEED_FILTER_OLD_WEIGHT  0.7
#define SPEED_FILTER_NEW_WEIGHT  0.3

#define KEY_DEBOUNCE_MS          500      // Anti-rebond bouton (500 ms)
#define RISE_TIMEOUT_MS          1500     // Delai max de relevage (1,5 s)
#define REBOUND_PWM_SPEED        130      // Puissance impulsion relevage (0-255)
#define REBOUND_DURATION_MS      120      // Duree impulsion relevage (ms)
#define REBOUND_REF_ANGLE_DEG    30.0f    // Seuil d'inclinaison pour impulsion

const double KP_BALANCE = 55.0;
const double KD_BALANCE = 0.75;
const double KP_SPEED   = 10.0;
const double KI_SPEED   = 0.26;
const double KD_TURN    = 0.5;

const double ANGLE_ZERO            = 0.0;
const double ANGULAR_VELOCITY_ZERO = 0.0;

const float Q_ANGLE = 0.001f;
const float Q_GYRO  = 0.005f;
const float R_ANGLE = 0.5f;
const float C_0     = 1.0f;

// ============================================================================
// 3. MACHINE A ETATS
// ============================================================================
enum RobotState {
  STATE_STOP,     // Moteurs coupes : immobile / couche
  STATE_RISING,   // Phase de relevage : securite chute suspendue temporairement
  STATE_BALANCE   // Equilibrage actif sur place
};

volatile RobotState current_state = STATE_STOP;

// ============================================================================
// 4. ACCES DIRECT I2C AU CAPTEUR MPU6050
// ============================================================================
static void mpuWriteByte(uint8_t reg, uint8_t data) {
  Wire.beginTransmission(MPU6050_ADDR);
  Wire.write(reg);
  Wire.write(data);
  Wire.endTransmission(true);
}

static void mpuInitDirect() {
  // Horloge sur PLL axe X (0x01) et sortie du mode veille (sleep = 0)
  mpuWriteByte(MPU6050_REG_PWR_MGMT_1, 0x01);
  // Gyroscope +/- 250 deg/s (FS_SEL = 0 -> 131 LSB/(deg/s))
  mpuWriteByte(MPU6050_REG_GYRO_CFG, 0x00);
  // Accelerometre +/- 2 g (AFS_SEL = 0 -> 16384 LSB/g)
  mpuWriteByte(MPU6050_REG_ACCEL_CFG, 0x00);
}

static void mpuReadMotion6(int16_t *ax, int16_t *ay, int16_t *az,
                         int16_t *gx, int16_t *gy, int16_t *gz) {
  Wire.beginTransmission(MPU6050_ADDR);
  Wire.write(MPU6050_REG_ACCEL_XOUT);
  Wire.endTransmission(false);
  Wire.requestFrom((uint8_t)MPU6050_ADDR, (uint8_t)14, (uint8_t)true);

  if (Wire.available() >= 14) {
    *ax = (int16_t)((Wire.read() << 8) | Wire.read());
    *ay = (int16_t)((Wire.read() << 8) | Wire.read());
    *az = (int16_t)((Wire.read() << 8) | Wire.read());
    (void)Wire.read(); (void)Wire.read(); // Temperature non utilisee
    *gx = (int16_t)((Wire.read() << 8) | Wire.read());
    *gy = (int16_t)((Wire.read() << 8) | Wire.read());
    *gz = (int16_t)((Wire.read() << 8) | Wire.read());
  }
}

// ============================================================================
// 5. FILTRE DE KALMAN 1D
// ============================================================================
class KalmanFilter1D {
public:
  float Gyro_x = 0.0f;
  float Gyro_z = 0.0f;
  float angle  = 0.0f;

  void update(int16_t ax, int16_t ay, int16_t az, int16_t gx, int16_t gy, int16_t gz, float dt) {
    (void)ax; (void)gy;
    float angle_m = atan2((float)ay, (float)az) * 57.29578f;
    Gyro_x = (gx - 128.1f) / 131.0f;
    Gyro_z = -gz / 131.0f;

    angle += (Gyro_x - q_bias) * dt;
    float angle_err = angle_m - angle;

    float Pdot0 = Q_ANGLE - P[0][1] - P[1][0];
    float Pdot1 = -P[1][1];
    float Pdot2 = -P[1][1];
    float Pdot3 = Q_GYRO;

    P[0][0] += Pdot0 * dt;
    P[0][1] += Pdot1 * dt;
    P[1][0] += Pdot2 * dt;
    P[1][1] += Pdot3 * dt;

    float PCt_0 = C_0 * P[0][0];
    float PCt_1 = C_0 * P[1][0];
    float E     = R_ANGLE + C_0 * PCt_0;
    float K_0   = PCt_0 / E;
    float K_1   = PCt_1 / E;

    float t_0 = PCt_0;
    float t_1 = C_0 * P[0][1];

    P[0][0] -= K_0 * t_0;
    P[0][1] -= K_0 * t_1;
    P[1][0] -= K_1 * t_0;
    P[1][1] -= K_1 * t_1;

    angle  += K_0 * angle_err;
    q_bias += K_1 * angle_err;
  }

private:
  float q_bias  = 0.0f;
  float P[2][2] = {{1.0f, 0.0f}, {0.0f, 1.0f}};
};

// ============================================================================
// 6. VARIABLES GLOBALES
// ============================================================================
KalmanFilter1D kalman;

volatile unsigned long encoder_count_left_a  = 0;
volatile unsigned long encoder_count_right_a = 0;
volatile unsigned char key_press_count       = 0;
volatile unsigned long last_key_time         = 0;
volatile float current_angle                 = 0.0f;
volatile uint8_t timer2_ms_tick              = 0;
volatile uint8_t prev_d4_state               = 0;
volatile uint8_t prev_d10_state              = 1;

static int16_t ax, ay, az, gx, gy, gz;
static int encoder_left_pulse_num_speed  = 0;
static int encoder_right_pulse_num_speed = 0;
static double speed_control_output       = 0.0;
static double rotation_control_output    = 0.0;
static double speed_filter               = 0.0;
static double speed_filter_old           = 0.0;
static double car_speed_integral         = 0.0;
static int speed_control_period_count    = 0;
static double pwm_left                   = 0.0;
static double pwm_right                  = 0.0;

static unsigned char prev_key_press_count = 0;
static unsigned long rise_start_time      = 0;

// ============================================================================
// 7. PILOTAGE MOTEURS
// ============================================================================
void carStop() {
  digitalWrite(AIN1, HIGH);
  digitalWrite(BIN1, LOW);
  digitalWrite(STBY_PIN, HIGH);
  analogWrite(PWMA_LEFT, 0);
  analogWrite(PWMB_RIGHT, 0);
}

void carForward(unsigned char speed) {
  digitalWrite(STBY_PIN, HIGH);
  digitalWrite(AIN1, LOW);
  digitalWrite(BIN1, LOW);
  analogWrite(PWMA_LEFT, speed);
  analogWrite(PWMB_RIGHT, speed);
}

void carBack(unsigned char speed) {
  digitalWrite(STBY_PIN, HIGH);
  digitalWrite(AIN1, HIGH);
  digitalWrite(BIN1, HIGH);
  analogWrite(PWMA_LEFT, speed);
  analogWrite(PWMB_RIGHT, speed);
}

// ============================================================================
// 8. INTERRUPTIONS MATERIELLES AVR (TIMER2 1 MS, ENCODEURS D2/D4, BOUTON D10)
// ============================================================================
void encoderLeftISR() {
  encoder_count_left_a++;
}

#ifndef STANDALONE_SIM
// Debordement Timer2 configure a ~1 ms sur ATmega328P (16 MHz, prescaler 64 -> 250 ticks)
ISR(TIMER2_OVF_vect) {
  TCNT2 = 6;
  timer2_ms_tick++;
}

// Port D : broche D4 (PD4 / PCINT20) pour l'encodeur droit
ISR(PCINT2_vect) {
  uint8_t cur = (PIND & (1 << PD4)) ? 1 : 0;
  if (cur != prev_d4_state) {
    prev_d4_state = cur;
    encoder_count_right_a++;
  }
}

// Port B : broche D10 (PB2 / PCINT2) pour le bouton poussoir (front descendant)
ISR(PCINT0_vect) {
  uint8_t cur = (PINB & (1 << PB2)) ? 1 : 0;
  if (prev_d10_state == 1 && cur == 0) {
    unsigned long now = millis();
    if (now - last_key_time > KEY_DEBOUNCE_MS) {
      last_key_time = now;
      key_press_count++;
    }
  }
  prev_d10_state = cur;
}

static void startTimer2_1ms() {
  TIMSK2 &= ~(1 << TOIE2);
  TCCR2A = 0;
  TCCR2B = (1 << CS22); // Prescaler = 64
  TCNT2  = 6;
  TIMSK2 |= (1 << TOIE2);
}

static void enablePinChangeInterrupts() {
  prev_d4_state  = (PIND & (1 << PD4)) ? 1 : 0;
  prev_d10_state = (PINB & (1 << PB2)) ? 1 : 0;
  PCMSK2 |= (1 << PCINT20); // Active D4
  PCMSK0 |= (1 << PCINT2);  // Active D10
  PCICR  |= (1 << PCIE2) | (1 << PCIE0);
}
#endif

// ============================================================================
// 9. BOUCLE D'ASSERVISSEMENT (EXECUTEE TOUTES LES 5 MS)
// ============================================================================
void balanceCarStep() {
  sei();

  encoder_left_pulse_num_speed  += (pwm_left < 0)  ? -(int)encoder_count_left_a  : (int)encoder_count_left_a;
  encoder_right_pulse_num_speed += (pwm_right < 0) ? -(int)encoder_count_right_a : (int)encoder_count_right_a;
  encoder_count_left_a  = 0;
  encoder_count_right_a = 0;

  mpuReadMotion6(&ax, &ay, &az, &gx, &gy, &gz);
  kalman.update(ax, ay, az, gx, gy, gz, LOOP_PERIOD_S);
  current_angle = kalman.angle;

  double balance_control_output = KP_BALANCE * (current_angle - ANGLE_ZERO)
                                + KD_BALANCE * (kalman.Gyro_x - ANGULAR_VELOCITY_ZERO);

  speed_control_period_count++;
  if (speed_control_period_count >= SPEED_CONTROL_DIVIDER) {
    speed_control_period_count = 0;

    double car_speed = (encoder_left_pulse_num_speed + encoder_right_pulse_num_speed) * 0.5;
    encoder_left_pulse_num_speed  = 0;
    encoder_right_pulse_num_speed = 0;

    speed_filter     = speed_filter_old * SPEED_FILTER_OLD_WEIGHT + car_speed * SPEED_FILTER_NEW_WEIGHT;
    speed_filter_old = speed_filter;

    car_speed_integral += speed_filter;
    car_speed_integral  = constrain(car_speed_integral, -SPEED_INTEGRAL_LIMIT, SPEED_INTEGRAL_LIMIT);

    speed_control_output    = -KP_SPEED * speed_filter - KI_SPEED * car_speed_integral;
    rotation_control_output = KD_TURN * kalman.Gyro_z;
  }

  pwm_left  = constrain(balance_control_output - speed_control_output - rotation_control_output, PWM_MIN, PWM_MAX);
  pwm_right = constrain(balance_control_output - speed_control_output + rotation_control_output, PWM_MIN, PWM_MAX);

  if (current_state == STATE_BALANCE &&
      (current_angle < BALANCE_ANGLE_MIN || current_angle > BALANCE_ANGLE_MAX)) {
    current_state = STATE_STOP;
  }

  if (current_state == STATE_STOP) {
    car_speed_integral = 0.0;
    pwm_left           = 0.0;
    pwm_right          = 0.0;
    carStop();
  } else {
    if (pwm_left < 0) {
      digitalWrite(AIN1, HIGH);
      analogWrite(PWMA_LEFT, (int)(-pwm_left));
    } else {
      digitalWrite(AIN1, LOW);
      analogWrite(PWMA_LEFT, (int)pwm_left);
    }

    if (pwm_right < 0) {
      digitalWrite(BIN1, HIGH);
      analogWrite(PWMB_RIGHT, (int)(-pwm_right));
    } else {
      digitalWrite(BIN1, LOW);
      analogWrite(PWMB_RIGHT, (int)pwm_right);
    }
  }
}

// ============================================================================
// 10. SETUP & LOOP
// ============================================================================
void setup() {
  Serial.begin(UART_BAUDRATE);

  pinMode(AIN1, OUTPUT);
  pinMode(BIN1, OUTPUT);
  pinMode(PWMA_LEFT, OUTPUT);
  pinMode(PWMB_RIGHT, OUTPUT);
  pinMode(STBY_PIN, OUTPUT);
  current_state = STATE_STOP;
  carStop();

  Wire.begin();
  mpuInitDirect();

  pinMode(ENCODER_LEFT_A_PIN, INPUT_PULLUP);
  pinMode(ENCODER_RIGHT_A_PIN, INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(ENCODER_LEFT_A_PIN), encoderLeftISR, CHANGE);

  pinMode(KEY_MODE, INPUT_PULLUP);

#ifndef STANDALONE_SIM
  enablePinChangeInterrupts();
  startTimer2_1ms();
#endif

  Serial.println("Tumbller autonome pret : attente appui bouton (D10)...");
}

void loop() {
#ifndef STANDALONE_SIM
  if (timer2_ms_tick >= LOOP_PERIOD_MS) {
    timer2_ms_tick -= LOOP_PERIOD_MS;
    balanceCarStep();
  }
#endif

  if (prev_key_press_count != key_press_count) {
    prev_key_press_count = key_press_count;

    if (current_state == STATE_STOP) {
      Serial.println("Bouton : relevage et equilibrage !");
      car_speed_integral = 0.0;
      rise_start_time    = millis();

      float angle_snapshot = current_angle;
      if (angle_snapshot > REBOUND_REF_ANGLE_DEG) {
        carBack(REBOUND_PWM_SPEED);
        delay(REBOUND_DURATION_MS);
        carStop();
      } else if (angle_snapshot < -REBOUND_REF_ANGLE_DEG) {
        carForward(REBOUND_PWM_SPEED);
        delay(REBOUND_DURATION_MS);
        carStop();
      }

      current_state = STATE_RISING;
    } else {
      Serial.println("Bouton : coupure moteurs (chute).");
      current_state = STATE_STOP;
      carStop();
    }
  }

  if (current_state == STATE_RISING) {
    float angle_snapshot = current_angle;

    if (angle_snapshot >= BALANCE_ANGLE_MIN && angle_snapshot <= BALANCE_ANGLE_MAX) {
      car_speed_integral = 0.0;
      current_state = STATE_BALANCE;
      Serial.println("Equilibre actif !");
    } else if (millis() - rise_start_time > RISE_TIMEOUT_MS) {
      current_state = STATE_STOP;
      carStop();
      Serial.println("Timeout relevage : retour arret.");
    }
  }
}
