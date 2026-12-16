#include <Arduino.h>

// Bench diagnostic sketch for 6 Cytron PWM+DIR drivers + 6 quadrature encoders.
// Pins match rocker_bogie_hardware/config/esp32_hardware_params.yaml:
//   Index: [0=FL, 1=ML, 2=RL, 3=FR, 4=MR, 5=RR]
static const char* kNames[6] = {"FL", "ML", "RL", "FR", "MR", "RR"};
static const uint8_t kPwmPins[6] = {4, 5, 6, 7, 15, 16};
static const uint8_t kDirPins[6] = {17, 18, 8, 9, 10, 11};
static const uint8_t kEncAPins[6] = {1, 41, 39, 38, 13, 21};
static const uint8_t kEncBPins[6] = {2, 42, 40, 12, 14, 47};

static const uint8_t kTestDuty = 64;          // ~25% of 255 (safe bench speed)
static const uint32_t kRunDurationMs = 2000;  // auto-stop after 2s

volatile int32_t g_ticks[6] = {0};
volatile uint8_t g_prev_ab[6] = {0};

static const int8_t kQuadTable[16] = {
    0, -1, 1, 0,
    1,  0, 0, -1,
   -1,  0, 0, 1,
    0,  1, -1, 0
};

template <int IDX>
void IRAM_ATTR on_enc_isr() {
  uint8_t a = (uint8_t)digitalRead(kEncAPins[IDX]);
  uint8_t b = (uint8_t)digitalRead(kEncBPins[IDX]);
  uint8_t curr = (a << 1) | b;
  uint8_t key = (g_prev_ab[IDX] << 2) | curr;
  g_ticks[IDX] += kQuadTable[key];
  g_prev_ab[IDX] = curr;
}

typedef void (*IsrFn)();
static const IsrFn kIsrTable[6] = {
    on_enc_isr<0>, on_enc_isr<1>, on_enc_isr<2>,
    on_enc_isr<3>, on_enc_isr<4>, on_enc_isr<5>
};

static uint32_t g_stop_at_ms = 0;
static bool g_running = false;

static void stop_all() {
  for (int i = 0; i < 6; ++i) {
    ledcWrite(i, 0);
  }
  g_running = false;
}

static void run_motor(int idx, bool forward) {
  digitalWrite(kDirPins[idx], forward ? HIGH : LOW);
  ledcWrite(idx, kTestDuty);
  g_running = true;
  g_stop_at_ms = millis() + kRunDurationMs;
}

static void print_help() {
  Serial.println("\n=== ESP32-S3 6-Wheel Bench Diagnostic ===");
  Serial.println("Commands (auto-stops after 2s):");
  Serial.println("  a    : AUTO-TEST all 6 motors & encoders (fwd + rev) and print report");
  Serial.println("  0..5 : spin single motor forward (0=FL,1=ML,2=RL,3=FR,4=MR,5=RR)");
  Serial.println("  f    : spin ALL 6 motors forward (DIR=HIGH, 25% PWM)");
  Serial.println("  b    : spin ALL 6 motors reverse (DIR=LOW, 25% PWM)");
  Serial.println("  z    : zero encoder counts");
  Serial.println("  s    : STOP all motors immediately");
  Serial.println("  h    : print this help\n");
}

static void run_auto_diag() {
  stop_all();
  Serial.println("\n=== RUNNING AUTOMATED 6-MOTOR ENCODER DIAGNOSTIC ===");
  for (int i = 0; i < 6; ++i) {
    int32_t deltas[2] = {0, 0};
    uint8_t a_seen[2] = {0, 0};
    uint8_t b_seen[2] = {0, 0};
    for (int dir = 0; dir < 2; ++dir) {
      noInterrupts();
      int32_t t_start = g_ticks[i];
      interrupts();
      digitalWrite(kDirPins[i], dir == 0 ? HIGH : LOW);
      ledcWrite(i, kTestDuty);
      uint32_t t0 = millis();
      while (millis() - t0 < 1200) {
        a_seen[dir] |= (1 << digitalRead(kEncAPins[i]));
        b_seen[dir] |= (1 << digitalRead(kEncBPins[i]));
        delay(2);
      }
      ledcWrite(i, 0);
      delay(250);
      noInterrupts();
      deltas[dir] = g_ticks[i] - t_start;
      interrupts();
    }
    const char* a_stat = (a_seen[0] == 3) ? "OK" : (a_seen[0] == 2 ? "STUCK_1" : "STUCK_0");
    const char* b_stat = (b_seen[0] == 3) ? "OK" : (b_seen[0] == 2 ? "STUCK_1" : "STUCK_0");
    const char* verdict = "OK";
    if (a_seen[0] != 3 || b_seen[0] != 3) {
      verdict = "CHECK_ENC_WIRING_OR_POWER";
    } else if (deltas[0] == 0 && deltas[1] == 0) {
      verdict = "NO_COUNTS";
    } else if ((deltas[0] > 0 && deltas[1] > 0) || (deltas[0] < 0 && deltas[1] < 0)) {
      verdict = "SAME_SIGN_BOTH_DIRS (check DIR or A/B)";
    } else if (abs(deltas[0]) < 100 || abs(deltas[1]) < 100) {
      verdict = "LOW_OR_ERRATIC_COUNTS";
    }
    Serial.printf("  %s (A=GPIO%d:%s, B=GPIO%d:%s) | fwd=%+6ld  rev=%+6ld  -> %s\n",
                  kNames[i], kEncAPins[i], a_stat, kEncBPins[i], b_stat,
                  (long)deltas[0], (long)deltas[1], verdict);
  }
  Serial.println("=== AUTO-DIAGNOSTIC COMPLETE ===\n");
}

void setup() {
  Serial.begin(115200);
  delay(800);

  for (int i = 0; i < 6; ++i) {
    pinMode(kDirPins[i], OUTPUT);
    digitalWrite(kDirPins[i], HIGH);
    ledcSetup(i, 20000, 8);
    ledcAttachPin(kPwmPins[i], i);
    ledcWrite(i, 0);

    pinMode(kEncAPins[i], INPUT_PULLUP);
    pinMode(kEncBPins[i], INPUT_PULLUP);
    g_prev_ab[i] = ((uint8_t)digitalRead(kEncAPins[i]) << 1) | (uint8_t)digitalRead(kEncBPins[i]);
    attachInterrupt(digitalPinToInterrupt(kEncAPins[i]), kIsrTable[i], CHANGE);
    attachInterrupt(digitalPinToInterrupt(kEncBPins[i]), kIsrTable[i], CHANGE);
  }

  print_help();
}

void loop() {
  while (Serial.available() > 0) {
    char c = (char)Serial.read();
    if (c == '\n' || c == '\r' || c == ' ') continue;

    if (c >= '0' && c <= '5') {
      stop_all();
      int idx = c - '0';
      Serial.printf(">> Testing motor %d (%s) forward 25%% for 2s...\n", idx, kNames[idx]);
      run_motor(idx, true);
    } else if (c == 'f' || c == 'F') {
      stop_all();
      Serial.println(">> Testing ALL 6 motors forward 25% for 2s...");
      for (int i = 0; i < 6; ++i) run_motor(i, true);
    } else if (c == 'b' || c == 'B') {
      stop_all();
      Serial.println(">> Testing ALL 6 motors reverse 25% for 2s...");
      for (int i = 0; i < 6; ++i) run_motor(i, false);
    } else if (c == 'z' || c == 'Z') {
      noInterrupts();
      for (int i = 0; i < 6; ++i) g_ticks[i] = 0;
      interrupts();
      Serial.println(">> Encoders zeroed.");
    } else if (c == 'a' || c == 'A') {
      run_auto_diag();
    } else if (c == 'h' || c == 'H') {
      print_help();
    } else {
      stop_all();
      Serial.println(">> STOPPED.");
    }
  }

  if (g_running && (int32_t)(millis() - g_stop_at_ms) >= 0) {
    stop_all();
    Serial.println(">> Auto-stopped (2s done).");
  }

  static uint32_t last_print = 0;
  if (millis() - last_print >= 200) {
    last_print = millis();
    int32_t snap[6];
    noInterrupts();
    for (int i = 0; i < 6; ++i) snap[i] = g_ticks[i];
    interrupts();
    Serial.printf("ENC | FL:%6ld[%d%d] ML:%6ld[%d%d] RL:%6ld[%d%d] FR:%6ld[%d%d] MR:%6ld[%d%d] RR:%6ld[%d%d]\n",
                  (long)snap[0], digitalRead(kEncAPins[0]), digitalRead(kEncBPins[0]),
                  (long)snap[1], digitalRead(kEncAPins[1]), digitalRead(kEncBPins[1]),
                  (long)snap[2], digitalRead(kEncAPins[2]), digitalRead(kEncBPins[2]),
                  (long)snap[3], digitalRead(kEncAPins[3]), digitalRead(kEncBPins[3]),
                  (long)snap[4], digitalRead(kEncAPins[4]), digitalRead(kEncBPins[4]),
                  (long)snap[5], digitalRead(kEncAPins[5]), digitalRead(kEncBPins[5]));
  }
}
