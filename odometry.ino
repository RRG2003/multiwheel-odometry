
/* Multi-Wheel Odometry with Kalman Filtering (Integer arithmetic, ESP32)
   Author: Rishabh / student
   Platform: ESP32 (Arduino)
   Fixed point: Q16 (16 fractional bits)
   Output: UART 115200, 50 Hz -> "ODOM, x, y, theta_deg, v, omega"
*/

/* ========== USER CONFIG ========== */
const int PIN_WHEEL[4] = { 25, 26, 27, 14 }; // hall input pins for wheels W0..W3
const bool WHEEL_INVERT[4] = { false, false, false, false }; // invert counting if needed

const uint32_t PPR = 360;             // pulses per revolution (encoder/hall)
const float WHEEL_DIAMETER_M = 0.065; // wheel diameter in meters (65 mm)
const float WHEEL_BASE_M = 0.22;      // distance between left and right wheels (m)
const uint32_t DEBOUNCE_US = 800;     // debounce threshold for hall sensor pulses

const uint32_t ODOM_HZ = 50;          // output frequency (Hz)
const uint32_t ODOM_DT_US = 1000000UL / ODOM_HZ; // dt in microseconds

/* Kalman noise tuning (Q and R) -- tune for your robot */
const int32_t Q_V = (int32_t)(0.01 * (1 << 16));    // process noise for v (Q11 in Q16)
const int32_t Q_W = (int32_t)(0.02 * (1 << 16));    // process noise for omega
const int32_t R_V = (int32_t)(0.05 * (1 << 16));    // measurement noise v
const int32_t R_W = (int32_t)(0.05 * (1 << 16));    // measurement noise omega

/* ========== END USER CONFIG ========== */

#include <Arduino.h>
#include <esp_attr.h>

typedef int64_t q64;
typedef int32_t q32;
static portMUX_TYPE mux = portMUX_INITIALIZER_UNLOCKED;

/* Q16 helpers */
#define Q16_SHIFT 16
inline int32_t toQ16_from_double(double v){ return (int32_t) (v * (1 << Q16_SHIFT) + (v>=0?0.5:-0.5)); }
inline int32_t q16_mul(int32_t a, int32_t b){ return (int32_t) (((int64_t)a * b) >> Q16_SHIFT); }
inline int32_t q16_div(int32_t a, int32_t b){ return (int32_t) (((int64_t)a << Q16_SHIFT) / b); }
inline int32_t q16_from_int(int32_t a){ return (a << Q16_SHIFT); }
inline int32_t q16_to_int_round(int32_t a){ return (a + (1 << (Q16_SHIFT-1))) >> Q16_SHIFT; }

/* Encoder tick counters and debounce timestamps */
volatile uint32_t ticks[4] = {0,0,0,0};
volatile uint32_t last_irq_time[4] = {0,0,0,0};

/* ISR functions - one per wheel */
void IRAM_ATTR wheel_isr_generic(int idx){
  uint32_t now = micros();
  // simple debounce (per-wheel)
  if ((now - last_irq_time[idx]) < DEBOUNCE_US) return;
  last_irq_time[idx] = now;
  portENTER_CRITICAL_ISR(&mux);
  ticks[idx]++;
  portEXIT_CRITICAL_ISR(&mux);
}

/* Attach functions wrappers */
void IRAM_ATTR isr0(){ wheel_isr_generic(0); }
void IRAM_ATTR isr1(){ wheel_isr_generic(1); }
void IRAM_ATTR isr2(){ wheel_isr_generic(2); }
void IRAM_ATTR isr3(){ wheel_isr_generic(3); }

/* precompute constants in Q16 */
const int32_t WHEEL_DIAM_Q16 = (int32_t)((WHEEL_DIAMETER_M * 3.14159265358979323846) * (1 << Q16_SHIFT)); // circumference in Q16
const int32_t PPR_Q16 = (1 << Q16_SHIFT) / (int32_t)PPR; // not directly used but show intent
const int32_t WHEEL_BASE_Q16 = toQ16_from_double(WHEEL_BASE_M);

/* Pose in Q16: x,y in meters Q16, theta in radians Q16 */
volatile int32_t pose_x_q16 = 0;
volatile int32_t pose_y_q16 = 0;
volatile int32_t pose_theta_q16 = 0;

/* Kalman 2x2 matrices in Q16
   State X = [v; w] (Q16)
   Covariance P (2x2) stored as int32 (Q16)
*/
int32_t Xv_q16 = 0; // v estimate
int32_t Xw_q16 = 0; // w estimate

// P matrix elements (stored in Q16 units for covariance)
int32_t P00_q16 = toQ16_from_double(0.1);
int32_t P01_q16 = 0;
int32_t P10_q16 = 0;
int32_t P11_q16 = toQ16_from_double(0.1);

/* Q and R matrices (diagonal) in Q16 */
int32_t Q00_q16 = Q_V; // as set above
int32_t Q11_q16 = Q_W;
int32_t R00_q16 = R_V;
int32_t R11_q16 = R_W;

/* Sin/cos lookup table (1024 samples) Q16 */
const int SINLUT_N = 1024;
int32_t sinlut[SINLUT_N];
int32_t coslut[SINLUT_N];
void build_sincos_lut(){
  for (int i=0;i<SINLUT_N;i++){
    double angle = (2.0 * 3.14159265358979323846 * i) / SINLUT_N;
    sinlut[i] = toQ16_from_double(sin(angle));
    coslut[i] = toQ16_from_double(cos(angle));
  }
}
inline int lut_index_from_theta_q16(int32_t theta_q16){
  // map theta (Q16 radians) -> index 0..SINLUT_N-1
  // theta mod 2pi
  const int32_t TWO_PI_Q16 = toQ16_from_double(2.0 * 3.14159265358979323846);
  // reduce to positive
  int32_t t = theta_q16 % TWO_PI_Q16;
  if (t < 0) t += TWO_PI_Q16;
  // index = (t / TWO_PI) * N
  // i = (t * N) / TWO_PI
  int32_t i = (int32_t) ( ((int64_t)t * SINLUT_N) / TWO_PI_Q16 );
  if (i < 0) i = 0;
  if (i >= SINLUT_N) i = SINLUT_N-1;
  return i;
}

/* Convert ticks -> distance (Q16 meters) during dt_us
   distance = (ticks / PPR) * wheel_circumference
   implemented as: distance_q16 = ticks * (circumference_q16) / PPR
   circumference_q16 stored in WHEEL_DIAM_Q16 (circumference = pi*D)
*/
int32_t ticks_to_distance_q16(uint32_t t){
  // t * circumference_q16 / PPR
  int64_t tmp = (int64_t)t * (int64_t)WHEEL_DIAM_Q16;
  tmp /= (int64_t)PPR;
  return (int32_t) tmp;
}

/* integer printing helpers: print Q16 as decimal with 3 fractional digits */
String q16_to_string_3dec(int32_t q){
  bool neg = q < 0;
  if (neg) q = -q;
  int32_t whole = q >> Q16_SHIFT;
  int32_t frac = (int32_t)((((int64_t)(q & ((1<<Q16_SHIFT)-1)) * 1000) + (1 << (Q16_SHIFT-1))) >> Q16_SHIFT);
  String s = (neg?"-":"") + String(whole) + "." + String((int)frac);
  return s;
}

/* Kalman filter for 2-state (v, w) in Q16 */
void kalman_predict(){
  // X = X (constant vel model)
  // P = P + Q
  P00_q16 += Q00_q16;
  P11_q16 += Q11_q16;
}
void kalman_update(int32_t z_v_q16, int32_t z_w_q16){
  // Compute S = P + R (2x2 diagonal-ish)
  // S00 = P00 + R00
  // S11 = P11 + R11
  int64_t S00 = (int64_t)P00_q16 + R00_q16;
  int64_t S11 = (int64_t)P11_q16 + R11_q16;
  // For diagonal-dominant 2x2 we compute K = P * inv(S) elementwise approx
  // Compute inverse of S (assuming off diag small) using 2x2 exact inversion:
  // For general 2x2: inv(S) = 1/det * [ S11 -S01; -S10 S00 ] ; det = S00*S11 - S01*S10
  int64_t S01 = P01_q16; // off-diag P
  int64_t S10 = P10_q16;
  int64_t det = S00 * S11 - S01 * S10; // scale Q16*Q16 -> Q32. We'll keep consistent scaling.
  if (det == 0) det = 1;
  // K = P * inv(S) => 2x2 multiplication; compute K00,K01,K10,K11 (all Q16)
  // We carefully handle shifts: values currently Q16 * Q16 -> Q32; we'll shift back to Q16 after division by det and multiply by appropriate scaling
  // Because we're mixing Q16*Q16 etc, do full int64 math and normalize.
  // For simplicity and robustness, compute K via solving linear equations per column:
  // K * S = P  => K = P * inv(S). But here we can compute K columns by solving S * k_col = p_col
  // Solve S * k_col = p_col  (2x2) for k_col
  // We'll implement solving with doubles replaced by integer math:
  // Use Cramer's rule: k0 = (p0*S11 - p1*S01)/det ; k1 = (-p0*S10 + p1*S00)/det
  // p_col are P column entries (P00,P10) etc.
  // Compute K00,K10 = column0
  int64_t p0 = P00_q16;
  int64_t p1 = P10_q16;
  int64_t k00 = (p0 * S11 - p1 * S01);
  int64_t k10 = (-p0 * S10 + p1 * S00);
  int64_t k01, k11;
  // column1
  p0 = P01_q16;
  p1 = P11_q16;
  k01 = (p0 * S11 - p1 * S01);
  k11 = (-p0 * S10 + p1 * S00);
  // Now divide by det. Note: everything's in Q16*Q16 scale so after div by det we get Q16.
  // Cast to int32_t K elements
  int32_t K00 = (int32_t)(k00 / det); // Q16
  int32_t K10 = (int32_t)(k10 / det);
  int32_t K01 = (int32_t)(k01 / det);
  int32_t K11 = (int32_t)(k11 / det);

  // Innovation y = z - Hx (H = I) -> yv = z_v - Xv, yw = z_w - Xw
  int32_t yv = z_v_q16 - Xv_q16;
  int32_t yw = z_w_q16 - Xw_q16;

  // Update X = X + K * y
  // Xv += K00 * yv + K01 * yw
  // Note Kxy in Q16, y in Q16 -> product Q16
  int64_t delta_v = ((int64_t)K00 * yv + (int64_t)K01 * yw) >> Q16_SHIFT;
  int64_t delta_w = ((int64_t)K10 * yv + (int64_t)K11 * yw) >> Q16_SHIFT;
  Xv_q16 += (int32_t)delta_v;
  Xw_q16 += (int32_t)delta_w;

  // Update P = (I - K) * P
  // compute (I-K) then multiply by P; we do P = P - K*P
  // Compute K*P (2x2)
  int64_t KP00 = ((int64_t)K00 * P00_q16 + (int64_t)K01 * P10_q16) >> Q16_SHIFT;
  int64_t KP01 = ((int64_t)K00 * P01_q16 + (int64_t)K01 * P11_q16) >> Q16_SHIFT;
  int64_t KP10 = ((int64_t)K10 * P00_q16 + (int64_t)K11 * P10_q16) >> Q16_SHIFT;
  int64_t KP11 = ((int64_t)K10 * P01_q16 + (int64_t)K11 * P11_q16) >> Q16_SHIFT;

  P00_q16 = (int32_t)((int64_t)P00_q16 - KP00);
  P01_q16 = (int32_t)((int64_t)P01_q16 - KP01);
  P10_q16 = (int32_t)((int64_t)P10_q16 - KP10);
  P11_q16 = (int32_t)((int64_t)P11_q16 - KP11);
}

/* Main setup */
void setup(){
  Serial.begin(115200);
  delay(100);
  Serial.println("Odometry Q16 Kalman - starting");
  build_sincos_lut();

  pinMode(PIN_WHEEL[0], INPUT_PULLUP);
  pinMode(PIN_WHEEL[1], INPUT_PULLUP);
  pinMode(PIN_WHEEL[2], INPUT_PULLUP);
  pinMode(PIN_WHEEL[3], INPUT_PULLUP);

  // attach interrupts
  attachInterrupt(digitalPinToInterrupt(PIN_WHEEL[0]), isr0, CHANGE);
  attachInterrupt(digitalPinToInterrupt(PIN_WHEEL[1]), isr1, CHANGE);
  attachInterrupt(digitalPinToInterrupt(PIN_WHEEL[2]), isr2, CHANGE);
  attachInterrupt(digitalPinToInterrupt(PIN_WHEEL[3]), isr3, CHANGE);
  // initialize KF state to zero
  Xv_q16 = 0;
  Xw_q16 = 0;
}

/* Main loop runs odometry at ODOM_HZ */
void loop(){
  static uint32_t last_us = micros();
  uint32_t now = micros();
  uint32_t elapsed = now - last_us;
  if (elapsed < ODOM_DT_US) {
    // busy-wait small sleep to avoid jitter
    delayMicroseconds( (ODOM_DT_US - elapsed) > 1000 ? 1000 : (ODOM_DT_US - elapsed) );
    return;
  }
  last_us = now;
  uint32_t dt_us = elapsed;
  int32_t dt_q16 = (int32_t)( ((int64_t)dt_us << Q16_SHIFT) / 1000000LL ); // seconds in Q16

  // atomically copy and reset ticks
  uint32_t local_ticks[4];
  portENTER_CRITICAL(&mux);
  for (int i=0;i<4;i++){
    local_ticks[i] = ticks[i];
    ticks[i] = 0;
  }
  portEXIT_CRITICAL(&mux);

  // compute distance moved by each wheel during dt (Q16 meters)
  int32_t dist_q16[4];
  for (int i=0;i<4;i++){
    dist_q16[i] = ticks_to_distance_q16(local_ticks[i]);
    if (WHEEL_INVERT[i]) dist_q16[i] = -dist_q16[i];
  }
  // left average and right average
  int32_t left_dist_q16 = (dist_q16[0] + dist_q16[1]) / 2;
  int32_t right_dist_q16 = (dist_q16[2] + dist_q16[3]) / 2;

  // compute measured linear and angular velocities (Q16)
  // v_meas = (left + right)/2 / dt
  // w_meas = (right - left) / wheel_base / dt
  int32_t v_meas_q16 = 0;
  int32_t w_meas_q16 = 0;
  if (dt_us > 0){
    // v = (left+right)/2 / dt_s
    int64_t tmpv = (int64_t)(left_dist_q16 + right_dist_q16) >> 1; // Q16 meters
    // divide by dt seconds: tmpv / dt_s => multiply by (1/dt_s)
    // tmpv * (1/dt_s) => tmpv * (1e6 / dt_us)
    // compute: v_q16 = (tmpv * 1000000) / dt_us ; but tmpv is Q16 so keep Q16 scaling
    int64_t vnum = tmpv * 1000000LL;
    int64_t vq16 = (vnum << Q16_SHIFT) / (int64_t)dt_us; // Q16 units
    v_meas_q16 = (int32_t)vq16;

    int64_t diff = (int64_t)right_dist_q16 - (int64_t)left_dist_q16; // Q16 meters
    // omega = (diff / wheel_base) / dt
    int64_t wnum = (diff << Q16_SHIFT) / (int64_t)WHEEL_BASE_Q16; // Q16 (because diff Q16 * Q16 / Q16)
    int64_t wq16 = (wnum * 1000000LL) / (int64_t)dt_us; // still Q16
    w_meas_q16 = (int32_t)wq16;
  }

  // Kalman predict & update
  kalman_predict();
  kalman_update(v_meas_q16, w_meas_q16);

  // Integrate pose: x += v * cos(theta) * dt ; all in Q16
  int idx = lut_index_from_theta_q16(pose_theta_q16);
  int32_t cos_q16 = coslut[idx];
  int32_t sin_q16 = sinlut[idx];

  // vx = v * cos ; both Q16 -> (Q16*Q16)>>Q16 => Q16
  int32_t vx_q16 = q16_mul(Xv_q16, cos_q16);
  int32_t vy_q16 = q16_mul(Xv_q16, sin_q16);
  // dx = vx * dt ; Q16 * Q16 >> Q16
  int64_t dx = ((int64_t)vx_q16 * dt_q16) >> Q16_SHIFT; // Q16 meters
  int64_t dy = ((int64_t)vy_q16 * dt_q16) >> Q16_SHIFT;
  pose_x_q16 += (int32_t)dx;
  pose_y_q16 += (int32_t)dy;
  // theta += w * dt
  int64_t dtheta = ((int64_t)Xw_q16 * dt_q16) >> Q16_SHIFT;
  pose_theta_q16 += (int32_t)dtheta;

  // Normalize theta to [-pi, pi] optional
  const int32_t PI_Q16 = toQ16_from_double(3.14159265358979323846);
  const int32_t TWO_PI_Q16 = toQ16_from_double(2.0 * 3.14159265358979323846);
  if (pose_theta_q16 > PI_Q16) pose_theta_q16 -= TWO_PI_Q16;
  if (pose_theta_q16 < -PI_Q16) pose_theta_q16 += TWO_PI_Q16;

  // Print ODOM line: ODOM, x, y, theta_deg, v, w
  // Convert theta to degrees for readability: theta_deg = theta_rad * 180/pi
  // We'll compute theta_deg_q16 = theta_q16 * 180/pi
  int32_t theta_deg_q16 = q16_mul(pose_theta_q16, toQ16_from_double(180.0 / 3.14159265358979323846));

  String out = "ODOM,";
  out += q16_to_string_3dec(pose_x_q16); out += ",";
  out += q16_to_string_3dec(pose_y_q16); out += ",";
  out += q16_to_string_3dec(theta_deg_q16); out += ",";
  out += q16_to_string_3dec(Xv_q16); out += ",";
  out += q16_to_string_3dec(Xw_q16);
  Serial.println(out);

  // small housekeeping
  // (optionally flush or yield)
}

