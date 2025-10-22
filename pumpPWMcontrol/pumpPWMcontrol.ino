/*  Pierburg CWA400 PWM control @ 150 Hz on Arduino Mega 2560
    - Uses Timer5 hardware PWM on OC5A (digital pin 46) — no interrupts.
    - Assumes an inverting low-side driver (NPN/MOSFET) that sinks the pump’s 12 V PWM line:
        Arduino HIGH -> driver ON -> pump input LOW
        Arduino LOW  -> driver OFF -> pump input pulled HIGH (via 12 V pull-up)
    - If your hardware is non-inverting, set PUMP_INVERTED false.
*/

#include <Arduino.h>

// ===================== User config =====================
static const uint8_t  PUMP_PWM_PIN = 46;   // OC5A on Mega2560
static const bool     PUMP_INVERTED = true; // true if using low-side sink that inverts logic

// Datasheet control band (percent of pump input HIGH)
static const float DUTY_MIN_CTL = 13.0f;   // 13–85% normal control
static const float DUTY_MAX_CTL = 85.0f;
// Optional: constants for special modes
static const float DUTY_STOP    = 0.0f;    // 0–1% = stop
static const float DUTY_MAXSPD  = 86.0f;   // 86–97% → max speed (choose value in that band)
static const uint16_t WAKE_MS   = 4;       // ≥3 ms wake pulse (pump input HIGH), use 4 ms margin

// ================= Timer5 @ ~150 Hz ====================
// F_CPU = 16 MHz, prescaler = 64 → TOP ≈ 1666 (exact 149.96 Hz)
static const uint16_t T5_TOP = 1666; // ICR5

// ----------------- Helpers -----------------
static inline float clampf(float x, float lo, float hi) {
  if (x < lo) return lo;
  if (x > hi) return hi;
  return x;
}

// Convert desired PUMP input HIGH duty% -> OCR ticks for OC5A output,
// accounting for hardware inversion and non-inverting compare mode.
static uint16_t dutyToOCR(float duty_percent) {
  duty_percent = clampf(duty_percent, 0.0f, 100.0f);
  float pumpHigh = duty_percent / 100.0f;

  // Pin HIGH fraction (OC5A) after hardware inversion consideration
  float pinHigh = PUMP_INVERTED ? (1.0f - pumpHigh) : pumpHigh;

  // Fast PWM, TOP = ICR5, non-inverting mode: duty ≈ (OCR5A + 1)/(ICR5 + 1)
  uint32_t ticks = (uint32_t)roundf(pinHigh * (float)(T5_TOP + 1));

  // Map 0..(TOP+1) → OCR 0..TOP (avoid -1 underflow)
  if (ticks == 0) return 0;
  if (ticks > (uint32_t)(T5_TOP + 1)) ticks = (uint32_t)(T5_TOP + 1);
  return (uint16_t)(ticks - 1);
}

// ----------------- Low-level control -----------------
static void pump_attachPWM() {
  // Non-inverting on OC5A (COM5A1:0 = 2)
  TCCR5A = (TCCR5A & ~((1 << COM5A1) | (1 << COM5A0))) | (1 << COM5A1);
}

static void pump_detachPWM() {
  // Disconnect OC5A from timer control; pin becomes regular GPIO
  TCCR5A &= ~((1 << COM5A1) | (1 << COM5A0));
}

// ----------------- Public API -----------------
void pump_begin() {
  // Configure OC5A pin and Timer5 for Fast PWM (mode 14, ICR5 as TOP), prescaler 64
  pinMode(PUMP_PWM_PIN, OUTPUT);

  // Stop Timer5 while configuring
  TCCR5A = 0;
  TCCR5B = 0;

  // Fast PWM, mode 14: WGM53:WGM50 = 1110 (WGM53=1,WGM52=1,WGM51=1,WGM50=0)
  TCCR5A |= (1 << WGM51);
  TCCR5B |= (1 << WGM53) | (1 << WGM52);

  ICR5 = T5_TOP;        // Set TOP for ~150 Hz
  OCR5A = dutyToOCR(0); // start with "stop"

  // Prescaler = 64 (CS52:CS50 = 011)
  TCCR5B |= (1 << CS51) | (1 << CS50);

  // Wake pulse: hold pump input HIGH ≥3 ms before starting PWM.
  // With inverting hardware, that means keeping the pin LOW as plain GPIO.
  pump_detachPWM();
  digitalWrite(PUMP_PWM_PIN, LOW); // driver OFF → pump input HIGH (via 12 V pull-up)
  delay(WAKE_MS);

  // Now attach PWM output (still at 0% command until user sets speed)
  pump_attachPWM();
}

void pump_shutdown() {
  // Command "stop" (0–1%) and detach PWM so line stays steadily HIGH at pump (driver OFF).
  OCR5A = dutyToOCR(DUTY_STOP);
  pump_detachPWM();
  digitalWrite(PUMP_PWM_PIN, LOW); // ensure pump input HIGH via pull-up
}

// Set raw duty in % of PUMP input HIGH (0–100). Use with care; clamps to [0,100].
void pump_set_raw_duty(float duty_percent) {
  pump_attachPWM();               // ensure PWM is driving
  OCR5A = dutyToOCR(duty_percent);
}

// Map 0–100% "speed command" into the safe 13–85% control window.
// speed_percent = 0 → stop; 100 → duty = DUTY_MAX_CTL.
void pump_set_speed_percent(float speed_percent) {
  if (speed_percent <= 0.0f) {
    pump_set_raw_duty(DUTY_STOP);
    return;
  }
  speed_percent = clampf(speed_percent, 0.0f, 100.0f);
  float duty = DUTY_MIN_CTL + (DUTY_MAX_CTL - DUTY_MIN_CTL) * (speed_percent / 100.0f);
  pump_set_raw_duty(duty);
}

// Optional convenience: jump to max-speed band (e.g., 90%)
void pump_set_max_speed() {
  pump_set_raw_duty(DUTY_MAXSPD);
}

// ===================== Demo =====================
void setup() {
  // No Serial needed; uncomment for debug
  // Serial.begin(115200);

  pump_begin();
  // Example: ramp to 50% commanded speed over 2s
  for (int i = 0; i <= 50; ++i) {
    pump_set_speed_percent((float)i);
    delay(40);
  }
}

void loop() {
  // Your app here. Example: hold, then slow down and stop.
  // delay(5000);
  // pump_set_speed_percent(20);
  // delay(2000);
  // pump_shutdown();
}
