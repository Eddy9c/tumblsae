/* ============================================================================
 *  TUMBLLER v3.0.0 - EQUILIBRE + DETECTION D'OBSTACLES (FICHIER 100% AUTONOME)
 *  Jalon 3 : robot maitre, deplacement autonome avec capteur a ultrasons
 * ============================================================================
 *  Aucun fichier externe ni bibliotheque tierce requis : n'utilise que
 *  <Arduino.h> et <Wire.h> (registres Timer2 et PCINT configures directement
 *  pour ATmega328P / Arduino Nano).
 *
 *  SCENARIO :
 *   1. Mise sous tension : moteurs coupes, attente d'un appui sur le bouton (D10).
 *   2. 1er appui : delai de 2 s, relevage, equilibre, puis le robot avance.
 *   3. Obstacle a moins de 50 cm : le robot ralentit progressivement.
 *      A moins de 20 cm : arret sur place, le robot reste en equilibre.
 *      Il repart tout droit quand l'obstacle est retire (au-dela de 30 cm).
 *   4. Capteur a ultrasons sans reponse : arret sur place (equilibre conserve).
 *   5. Inclinaison hors +/-22 deg : arret d'urgence. 2eme appui : arret.
 *
 *  Les ordres de mouvement passent tous par motion_cmd (AVANCER, RECULER,
 *  TOURNER, ARRET) : c'est cette valeur que le maitre enverra au suiveur.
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

#define TRIG_PIN              11    // Ultrasons : declenchement
#define ECHO_PIN              A3    // Ultrasons : echo (PCINT11 -> broche A3 / PC3)

// ============================================================================
// 2. CALIBRATION MOTEURS
// ============================================================================
#define MOTOR_L_START_FWD   20
#define MOTOR_L_START_BWD   15
#define MOTOR_R_START_FWD   5
#define MOTOR_R_START_BWD   10
#define MOTOR_R_GAIN        1.0f

// ============================================================================
// 3. DEPLACEMENT ET DETECTION D'OBSTACLES
// ============================================================================
#define FORWARD_SIGN         1      // Mettre -1 si le robot avance du cote oppose au capteur
#define CRUISE_SPEED         30     // Vitesse en marche avant (impulsions / 40 ms)
#define BACK_SPEED           20     // Vitesse en marche arriere
#define TURN_SPEED           50     // Vitesse de rotation (sur place)

#define SLOW_DISTANCE_CM     50     // Obstacle plus proche : le robot ralentit
#define STOP_DISTANCE_CM     20     // Obstacle plus proche : arret sur place
#define CRAWL_SPEED          8      // Vitesse minimale a l'approche (juste avant l'arret)
#define RESUME_DISTANCE_CM   30     // Obstacle retire au-dela : le robot repart
#define RESUME_WHEN_CLEAR    1      // 1 = repart quand l'obstacle est retire, 0 = reste arrete

#define MOVE_START_DELAY_MS  2000   // Stabilisation avant de rouler

// Freinage : a l'arret, le retard accumule pendant la marche est efface
// progressivement, pour que le robot ne cherche pas a le rattraper
#define BRAKE_RATE           0.2    // Part du retard effacee toutes les 40 ms (0 = pas de freinage)
#define BRAKE_END_SPEED      2.0    // Vitesse sous laquelle le freinage s'arrete
#define BRAKE_MAX_MS         1000   // Duree max du freinage

#define US_PERIOD_MS         60     // Une mesure toutes les 60 ms
#define US_MAX_FAILS         5      // Mesures sans echo avant arret (300 ms)
#define US_MIN_CM            2      // En dessous : mesure ignoree
#define US_MAX_CM            400    // Au-dela : rien devant

// ============================================================================
// 4. CONSTANTES D'ASSERVISSEMENT, FILTRE ET SCENARIO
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
#define HEADING_OUTPUT_LIMIT     40.0     // Correction de cap max (PWM)

#define KEY_DEBOUNCE_MS          500      // Anti-rebond bouton (500 ms)
#define START_DELAY_MS           2000     // Delai entre l'appui et le relevage (2 s)
#define RISE_TIMEOUT_MS          1500     // Delai max de relevage (1,5 s)
#define REBOUND_PWM_SPEED        130      // Puissance impulsion relevage (0-255)
#define REBOUND_DURATION_MS      120      // Duree impulsion relevage (ms)
#define REBOUND_REF_ANGLE_DEG    30.0f    // Seuil d'inclinaison pour impulsion

const double KP_BALANCE = 48.0;
const double KD_BALANCE = 0.85;
const double KP_SPEED   = 7.5;
const double KI_SPEED   = 0.15;
const double KD_TURN    = 0.5;    // Amortissement de la rotation (gyro Z)
const double KP_HEADING = 0.5;    // Maintien de cap : ecart d'impulsions gauche - droite

const double ANGLE_ZERO            = 0.0;
const double ANGULAR_VELOCITY_ZERO = 0.0;

// Filtre complementaire
#define COMP_TAU_S        0.5f      // Constante de temps (s) : confiance accordee au gyro
#define GYRO_X_OFFSET     128.1f    // Offset brut du gyroscope X (LSB)
#define GYRO_SENSITIVITY  131.0f    // LSB/(deg/s) pour +/- 250 deg/s
#define RAD_TO_DEG_F      57.29578f
#define BIAS_ADAPT_GAIN   0.0005f   // Vitesse d'estimation du biais gyro (0 = desactive)

// ============================================================================
// 5. MACHINES A ETATS
// ============================================================================
enum RobotState {
  STATE_STOP,     // Moteurs coupes : immobile / couche
  STATE_WAIT,     // Delai de 2 s apres l'appui, moteurs coupes
  STATE_RISING,   // Phase de relevage : securite chute suspendue temporairement
  STATE_BALANCE   // Equilibre actif (sur place ou en deplacement)
};

// Ordres de mouvement : ce que le maitre transmettra au suiveur
enum MotionCmd {
  CMD_ARRET,      // Equilibre sur place
  CMD_AVANCER,
  CMD_RECULER,
  CMD_TOURNER     // Rotation sur place vers la droite
};

// Etapes de la conduite autonome (pendant STATE_BALANCE)
enum DriveStep {
  DRIVE_SETTLE,   // Stabilisation apres le relevage
  DRIVE_FORWARD,  // Avance, voie libre
  DRIVE_BLOCKED,  // Arret sur place devant un obstacle
  DRIVE_FAULT     // Capteur a ultrasons sans reponse
};

volatile RobotState current_state = STATE_STOP;
volatile bool emergency_stop      = false;   // leve par la boucle d'asservissement

static MotionCmd motion_cmd   = CMD_ARRET;
static DriveStep drive_step   = DRIVE_SETTLE;
static unsigned long step_time = 0;

// ============================================================================
// 6. ACCES DIRECT I2C AU CAPTEUR MPU6050
// ============================================================================
static void mpuWriteByte(uint8_t reg, uint8_t data) {
  Wire.beginTransmission(MPU6050_ADDR);
  Wire.write(reg);
  Wire.write(data);
  Wire.endTransmission(true);
}

static void mpuInitDirect() {
  mpuWriteByte(MPU6050_REG_PWR_MGMT_1, 0x01);  // Horloge PLL axe X, sortie de veille
  mpuWriteByte(MPU6050_REG_GYRO_CFG, 0x00);    // Gyro +/- 250 deg/s
  mpuWriteByte(MPU6050_REG_ACCEL_CFG, 0x00);   // Accel +/- 2 g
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
// 7. FILTRE COMPLEMENTAIRE 1D (AVEC ESTIMATION DU BIAIS GYRO)
// ============================================================================
class ComplementaryFilter1D {
public:
  float Gyro_x = 0.0f;   // Vitesse angulaire de tangage (deg/s)
  float Gyro_z = 0.0f;   // Vitesse angulaire de lacet (deg/s)
  float angle  = 0.0f;   // Angle d'inclinaison estime (deg)

  void update(int16_t ax, int16_t ay, int16_t az, int16_t gx, int16_t gy, int16_t gz,
              float dt, float gz_offset) {
    (void)ax; (void)gy;

    float angle_m = atan2((float)ay, (float)az) * RAD_TO_DEG_F;

    Gyro_x = (gx - GYRO_X_OFFSET) / GYRO_SENSITIVITY;
    Gyro_z = -(gz - gz_offset) / GYRO_SENSITIVITY;

    if (!initialized) {
      angle = angle_m;
      initialized = true;
      return;
    }

    float alpha = COMP_TAU_S / (COMP_TAU_S + dt);
    float angle_pred = angle + (Gyro_x - bias) * dt;
    angle = alpha * angle_pred + (1.0f - alpha) * angle_m;
    bias -= BIAS_ADAPT_GAIN * (angle_m - angle_pred);
  }

private:
  float bias       = 0.0f;
  bool initialized = false;
};

// ============================================================================
// 8. VARIABLES GLOBALES
// ============================================================================
ComplementaryFilter1D angle_filter;

volatile unsigned int  encoder_count_left_a  = 0;
volatile unsigned int  encoder_count_right_a = 0;
volatile unsigned char key_press_count       = 0;
volatile unsigned long last_key_time         = 0;
volatile float current_angle                 = 0.0f;
volatile uint8_t timer2_ms_tick              = 0;
volatile uint8_t prev_d4_state               = 0;
volatile uint8_t prev_d10_state              = 1;

volatile uint8_t prev_echo_state             = 0;
volatile unsigned long echo_start_us         = 0;
volatile unsigned long echo_duration_us      = 0;
volatile bool echo_ready                     = false;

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
static long heading_error                = 0;   // impulsions gauche - droite (signees)

static int setting_car_speed  = 0;   // consigne de vitesse (impulsions / 40 ms)
static int setting_turn_speed = 0;   // consigne de rotation (PWM)
static bool braking               = false;
static unsigned long brake_start  = 0;

static unsigned char prev_key_press_count = 0;
static unsigned long rise_start_time      = 0;
static unsigned long press_time           = 0;
static float gyro_z_runtime_offset        = 0.0f;

static int distance_cm                    = US_MAX_CM;  // derniere distance mesuree
static bool distance_valid                = false;      // vrai apres une mesure reussie
static uint8_t us_fail_count              = 0;
static unsigned long us_last_trigger      = 0;

// ============================================================================
// 9. PILOTAGE MOTEURS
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

// Convertit une commande (-255..255) en PWM reel : ajoute le seuil de demarrage
// du moteur et applique son gain, pour que les deux roues reagissent pareil.
static int compensateMotor(double cmd, int start_fwd, int start_bwd, float gain) {
  if (cmd > 0.5)  return  constrain((int)(start_fwd + cmd * gain), 0, 255);
  if (cmd < -0.5) return -constrain((int)(start_bwd - cmd * gain), 0, 255);
  return 0;
}

static void driveMotor(int out, uint8_t dir_pin, uint8_t pwm_pin) {
  if (out < 0) {
    digitalWrite(dir_pin, HIGH);
    analogWrite(pwm_pin, -out);
  } else {
    digitalWrite(dir_pin, LOW);
    analogWrite(pwm_pin, out);
  }
}

// Applique un ordre de mouvement : consignes de vitesse et de rotation
static void applyMotionCmd(MotionCmd cmd) {
  bool was_moving = (setting_car_speed != 0);
  motion_cmd = cmd;
  braking    = false;
  switch (cmd) {
    case CMD_AVANCER: setting_car_speed =  FORWARD_SIGN * CRUISE_SPEED; setting_turn_speed = 0;          break;
    case CMD_RECULER: setting_car_speed = -FORWARD_SIGN * BACK_SPEED;   setting_turn_speed = 0;          break;
    case CMD_TOURNER: setting_car_speed = 0;                            setting_turn_speed = -TURN_SPEED; break;
    default:          setting_car_speed = 0;                            setting_turn_speed = 0;          break;
  }
  // Nouveau cap de reference a chaque changement d'ordre
  heading_error = 0;

  if (cmd == CMD_ARRET && was_moving) {
    braking     = true;
    brake_start = millis();
  }
}

// ============================================================================
// 10. INTERRUPTIONS MATERIELLES AVR (TIMER2, ENCODEURS, BOUTON, ULTRASONS)
// ============================================================================
void encoderLeftISR() {
  encoder_count_left_a++;
}

#ifndef STANDALONE_SIM
ISR(TIMER2_OVF_vect) {
  TCNT2 = 6;
  timer2_ms_tick++;
}

ISR(PCINT2_vect) {
  uint8_t cur = (PIND & (1 << PD4)) ? 1 : 0;
  if (cur != prev_d4_state) {
    prev_d4_state = cur;
    encoder_count_right_a++;
  }
}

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

// Port C : broche A3 (PC3 / PCINT11), echo du capteur a ultrasons.
// Mesure la duree de l'impulsion sans bloquer la boucle d'equilibre.
ISR(PCINT1_vect) {
  uint8_t cur = (PINC & (1 << PC3)) ? 1 : 0;
  if (cur == prev_echo_state) return;
  prev_echo_state = cur;
  if (cur) {
    echo_start_us = micros();
  } else {
    echo_duration_us = micros() - echo_start_us;
    echo_ready = true;
  }
}

static void startTimer2_1ms() {
  TIMSK2 &= ~(1 << TOIE2);
  TCCR2A = 0;
  TCCR2B = (1 << CS22); // Prescaler = 64
  TCNT2  = 6;
  TIMSK2 |= (1 << TOIE2);
}

static void enablePinChangeInterrupts() {
  prev_d4_state   = (PIND & (1 << PD4)) ? 1 : 0;
  prev_d10_state  = (PINB & (1 << PB2)) ? 1 : 0;
  prev_echo_state = (PINC & (1 << PC3)) ? 1 : 0;
  PCMSK2 |= (1 << PCINT20); // Active D4
  PCMSK0 |= (1 << PCINT2);  // Active D10
  PCMSK1 |= (1 << PCINT11); // Active A3
  PCICR  |= (1 << PCIE2) | (1 << PCIE0) | (1 << PCIE1);
}
#endif

// ============================================================================
// 11. CAPTEUR A ULTRASONS (MESURE NON BLOQUANTE TOUTES LES 60 MS)
// ============================================================================
static void updateUltrasonic() {
  if (millis() - us_last_trigger < US_PERIOD_MS) return;
  us_last_trigger = millis();

  // Lecture du resultat de la mesure precedente
  noInterrupts();
  bool ready = echo_ready;
  unsigned long duration = echo_duration_us;
  echo_ready = false;
  interrupts();

  if (ready) {
    long cm = (long)(duration * 0.017f);  // 340 m/s, aller-retour
    if (cm >= US_MIN_CM) {
      distance_cm    = (cm > US_MAX_CM) ? US_MAX_CM : (int)cm;
      distance_valid = true;
    }
    us_fail_count = 0;
  } else if (us_fail_count < 255) {
    us_fail_count++;
  }

  // Nouvelle mesure
  digitalWrite(TRIG_PIN, LOW);
  delayMicroseconds(2);
  digitalWrite(TRIG_PIN, HIGH);
  delayMicroseconds(10);
  digitalWrite(TRIG_PIN, LOW);
}

static bool sensorFault() {
  return us_fail_count >= US_MAX_FAILS;
}

// ============================================================================
// 12. BOUCLE D'ASSERVISSEMENT (EXECUTEE TOUTES LES 5 MS)
// ============================================================================
void balanceCarStep() {
  // Lecture + remise a zero atomiques : sinon une impulsion arrivant entre
  // les deux operations est perdue
  noInterrupts();
  int left_ticks  = (int)encoder_count_left_a;
  int right_ticks = (int)encoder_count_right_a;
  encoder_count_left_a  = 0;
  encoder_count_right_a = 0;
  interrupts();

  int left_signed  = (pwm_left  < 0) ? -left_ticks  : left_ticks;
  int right_signed = (pwm_right < 0) ? -right_ticks : right_ticks;
  encoder_left_pulse_num_speed  += left_signed;
  encoder_right_pulse_num_speed += right_signed;

  bool motors_off = (current_state == STATE_STOP || current_state == STATE_WAIT);
  // Pendant une rotation volontaire, le maintien de cap est suspendu
  if (!motors_off && setting_turn_speed == 0) {
    heading_error += left_signed - right_signed;
  } else {
    heading_error = 0;
  }

  mpuReadMotion6(&ax, &ay, &az, &gx, &gy, &gz);
  angle_filter.update(ax, ay, az, gx, gy, gz, LOOP_PERIOD_S, gyro_z_runtime_offset);
  current_angle = angle_filter.angle;

  double balance_control_output = KP_BALANCE * (current_angle - ANGLE_ZERO)
                                + KD_BALANCE * (angle_filter.Gyro_x - ANGULAR_VELOCITY_ZERO);

  speed_control_period_count++;
  if (speed_control_period_count >= SPEED_CONTROL_DIVIDER) {
    speed_control_period_count = 0;

    double car_speed = (encoder_left_pulse_num_speed + encoder_right_pulse_num_speed) * 0.5;
    encoder_left_pulse_num_speed  = 0;
    encoder_right_pulse_num_speed = 0;

    speed_filter     = speed_filter_old * SPEED_FILTER_OLD_WEIGHT + car_speed * SPEED_FILTER_NEW_WEIGHT;
    speed_filter_old = speed_filter;

    // La consigne de vitesse decale l'integrale : le robot se penche et roule
    car_speed_integral += speed_filter - setting_car_speed;
    car_speed_integral  = constrain(car_speed_integral, -SPEED_INTEGRAL_LIMIT, SPEED_INTEGRAL_LIMIT);

    // L'integrale memorise la position a tenir. Apres une marche avant, elle
    // contient un retard que le robot chercherait a rattraper en continuant
    // d'avancer : on l'efface progressivement (sans a-coup) pour s'arreter ici.
    if (braking) {
      car_speed_integral *= (1.0 - BRAKE_RATE);
      if (fabs(speed_filter) < BRAKE_END_SPEED || millis() - brake_start > BRAKE_MAX_MS) {
        braking = false;
      }
    }

    speed_control_output = -KP_SPEED * speed_filter - KI_SPEED * car_speed_integral;

    double heading_output = constrain(KP_HEADING * heading_error,
                                      -HEADING_OUTPUT_LIMIT, HEADING_OUTPUT_LIMIT);
    rotation_control_output = setting_turn_speed + heading_output + KD_TURN * angle_filter.Gyro_z;
  }

  pwm_left  = constrain(balance_control_output - speed_control_output - rotation_control_output, PWM_MIN, PWM_MAX);
  pwm_right = constrain(balance_control_output - speed_control_output + rotation_control_output, PWM_MIN, PWM_MAX);

  if (current_state == STATE_BALANCE &&
      (current_angle < BALANCE_ANGLE_MIN || current_angle > BALANCE_ANGLE_MAX)) {
    current_state  = STATE_STOP;
    emergency_stop = true;
    motors_off     = true;
  }

  if (motors_off) {
    car_speed_integral      = 0.0;
    heading_error           = 0;
    rotation_control_output = 0.0;
    pwm_left                = 0.0;
    pwm_right               = 0.0;
    carStop();
  } else {
    driveMotor(compensateMotor(pwm_left,  MOTOR_L_START_FWD, MOTOR_L_START_BWD, 1.0f),
               AIN1, PWMA_LEFT);
    driveMotor(compensateMotor(pwm_right, MOTOR_R_START_FWD, MOTOR_R_START_BWD, MOTOR_R_GAIN),
               BIN1, PWMB_RIGHT);
  }
}

// ============================================================================
// 13. CONDUITE AUTONOME (PENDANT L'EQUILIBRE)
// ============================================================================
static void goToStep(DriveStep step, MotionCmd cmd) {
  drive_step = step;
  step_time  = millis();
  applyMotionCmd(cmd);
}

static void printDistance() {
  Serial.print(distance_cm);
  Serial.println(F(" cm)."));
}

// Vitesse d'approche : pleine vitesse au-dela de 50 cm, puis baisse
// lineairement jusqu'a CRAWL_SPEED a 20 cm. Moins de vitesse a l'arrivee,
// c'est moins de distance pour freiner.
static int approachSpeed(int distance) {
  if (distance >= SLOW_DISTANCE_CM) return CRUISE_SPEED;
  long span = SLOW_DISTANCE_CM - STOP_DISTANCE_CM;
  long pos  = distance - STOP_DISTANCE_CM;
  return CRAWL_SPEED + (int)((CRUISE_SPEED - CRAWL_SPEED) * pos / span);
}

static void updateDriving() {
  static bool approaching = false;
  unsigned long elapsed = millis() - step_time;
  if (drive_step != DRIVE_FORWARD) approaching = false;

  // Securite : sans mesure de distance, le robot ne roule pas
  if (drive_step != DRIVE_SETTLE && drive_step != DRIVE_FAULT && sensorFault()) {
    goToStep(DRIVE_FAULT, CMD_ARRET);
    Serial.println(F("Capteur a ultrasons sans reponse : arret sur place."));
    return;
  }

  switch (drive_step) {
    case DRIVE_SETTLE:
      if (elapsed >= MOVE_START_DELAY_MS && distance_valid && !sensorFault()) {
        if (distance_cm >= RESUME_DISTANCE_CM) {
          goToStep(DRIVE_FORWARD, CMD_AVANCER);
          Serial.print(F("Depart : avance ("));
        } else {
          goToStep(DRIVE_BLOCKED, CMD_ARRET);
          Serial.print(F("Obstacle devant : reste sur place ("));
        }
        printDistance();
      }
      break;

    case DRIVE_FORWARD:
      if (distance_cm < STOP_DISTANCE_CM) {
        goToStep(DRIVE_BLOCKED, CMD_ARRET);
        approaching = false;
        Serial.print(F("Arret devant l'obstacle ("));
        printDistance();
      } else {
        setting_car_speed = FORWARD_SIGN * approachSpeed(distance_cm);
        if (!approaching && distance_cm < SLOW_DISTANCE_CM) {
          approaching = true;
          Serial.print(F("Obstacle detecte : ralentissement ("));
          printDistance();
        } else if (approaching && distance_cm >= SLOW_DISTANCE_CM) {
          approaching = false;
        }
      }
      break;

    case DRIVE_BLOCKED:
      // L'ecart entre 20 et 30 cm evite que le robot alterne arret / depart
      if (RESUME_WHEN_CLEAR && distance_cm >= RESUME_DISTANCE_CM) {
        goToStep(DRIVE_FORWARD, CMD_AVANCER);
        Serial.print(F("Voie libre : avance ("));
        printDistance();
      }
      break;

    case DRIVE_FAULT:
      if (!sensorFault()) {
        goToStep(DRIVE_BLOCKED, CMD_ARRET);
        Serial.println(F("Capteur a ultrasons retabli."));
      }
      break;
  }
}

// ============================================================================
// 14. SETUP & LOOP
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
  pinMode(TRIG_PIN, OUTPUT);
  digitalWrite(TRIG_PIN, LOW);
  pinMode(ECHO_PIN, INPUT);

  // Calibration du gyroscope Z (robot immobile au sol)
  {
    long gz_sum = 0;
    const int cal_samples = 200;
    int16_t cax, cay, caz, cgx, cgy, cgz;
    for (int i = 0; i < cal_samples; i++) {
      mpuReadMotion6(&cax, &cay, &caz, &cgx, &cgy, &cgz);
      gz_sum += cgz;
      delay(5);
    }
    gyro_z_runtime_offset = (float)gz_sum / (float)cal_samples;
  }

#ifndef STANDALONE_SIM
  enablePinChangeInterrupts();
  startTimer2_1ms();
#endif

  Serial.println(F("Tumbller v3.0 pret."));
  Serial.println(F("En attente d'appui sur le bouton..."));
}

static void stopAndWait(const __FlashStringHelper *reason) {
  current_state = STATE_STOP;
  applyMotionCmd(CMD_ARRET);
  carStop();
  Serial.println(reason);
  Serial.println(F("En attente d'appui sur le bouton..."));
}

static void startRising() {
  Serial.println(F("Relevage..."));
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
}

void loop() {
#ifndef STANDALONE_SIM
  if (timer2_ms_tick >= LOOP_PERIOD_MS) {
    timer2_ms_tick -= LOOP_PERIOD_MS;
    balanceCarStep();
  }
#endif

  updateUltrasonic();

  if (emergency_stop) {
    emergency_stop = false;
    stopAndWait(F("ARRET D'URGENCE : inclinaison hors +/-22 deg."));
  }

  if (prev_key_press_count != key_press_count) {
    prev_key_press_count = key_press_count;

    if (current_state == STATE_STOP) {
      press_time    = millis();
      current_state = STATE_WAIT;
      Serial.println(F("Bouton : relevage dans 2 s, ecartez-vous du robot."));
    } else if (current_state == STATE_WAIT) {
      stopAndWait(F("Bouton : relevage annule."));
    } else {
      stopAndWait(F("Bouton : arret."));
    }
  }

  if (current_state == STATE_WAIT && millis() - press_time >= START_DELAY_MS) {
    startRising();
  }

  if (current_state == STATE_RISING) {
    float angle_snapshot = current_angle;

    if (angle_snapshot >= BALANCE_ANGLE_MIN && angle_snapshot <= BALANCE_ANGLE_MAX) {
      car_speed_integral = 0.0;
      current_state = STATE_BALANCE;
      goToStep(DRIVE_SETTLE, CMD_ARRET);
      Serial.println(F("Equilibre actif, depart dans 2 s."));
    } else if (millis() - rise_start_time > RISE_TIMEOUT_MS) {
      stopAndWait(F("Echec du relevage (delai depasse)."));
    }
  }

  if (current_state == STATE_BALANCE) {
    updateDriving();
  }
}
