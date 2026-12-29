// ============================================================
//  MOCHI - interactive robot pet (ESP32)
//  Moves, looks around, hears claps and voices, makes sounds.
//
//  Library needed: ESP32Servo (Arduino Library Manager)
//
//  Say "Mochi" = it comes to you
//  Say "Stay"  = it stays in its place until you say "Mochi"
//  Clap 1 or 2 times = funny dance
//  Clap 3 times      = stay, the same as saying "Stay"
//  Ask "What's your name?" = it says "Mochi!"
//  Ask "How are you?" = it says "Happy!" or "Sad...", from its real mood
//
//  A tiny beep after it finishes something means "I'm listening now".
//
//  Say anything else = "hmm?" and it looks around
//  Shout             = it gets scared (3 scares make it mad)
//  Come close        = it says hello, gets excited, or gets scared
//  Pick it up        = it panics and cries until you put it down
//  Ignore it         = it gets lonely, then falls asleep and snores
//  By itself         = it explores, avoids walls, plays, and dances when happy
//
//  TEACH IT FIRST: hold the BOOT button until it plays a tune.
//    1 beep  -> say "Mochi"               (4 times)
//    2 beeps -> say "Stay"                (4 times)
//    3 beeps -> say "What's your name"    (4 times)
//    4 beeps -> say "How are you"         (4 times)
//    5 beeps -> clap once                 (4 times)
//  It only asks for what it doesn't know yet. If it knows
//  everything, holding BOOT starts the whole lesson again.
//  It remembers after power off.
//
//  Use it on the FLOOR. It cannot see table edges or behind it.
// ============================================================

#include <ESP32Servo.h>
#include <Preferences.h>
#include <Wire.h>

// ---------- Settings you may want to change ----------
const bool MOTORS_ON = true;     // false = test sounds, head and mic only

const int SPEED_SLOW   = 150;    // 0 to 255 (too low = motors only hum)
const int SPEED_NORMAL = 180;
const int SPEED_FAST   = 220;
const int TURN_MS      = 450;    // time for about a quarter turn

const int SOUND_THRESHOLD = 300;   // smallest sound it notices
const int SHOUT_LEVEL     = 2300;  // a voice above this scares it

// It says "hmm?" to unknown words at most this often (ms)
const unsigned long HMM_EVERY = 15000;

// How easily it accepts a word.
// Reacts to other words? Lower it (1.2).  Ignores you? Raise it (1.7).
const float WORD_TOLERANCE = 1.45;

// How easily it feels that someone is carrying it (degrees per second).
// Cries for no reason? Raise it (15).  Doesn't notice? Lower it (6).
const float CARRY_SENSITIVITY = 9;

// true = tries to speak the word, false = two robot whistles
const bool REAL_VOICE = true;

const int STOP_DISTANCE = 25;      // cm, never drive closer than this

const unsigned long LONELY_AFTER = 60000;   // ms without attention
const unsigned long SLEEP_AFTER  = 120000;

// ---------- Pins ----------
const int ENA = 25, IN1 = 26, IN2 = 27;   // left motors
const int ENB = 4,  IN3 = 32, IN4 = 33;   // right motors

const int SERVO_PIN = 13;
const int TRIG_PIN  = 14;
const int ECHO_PIN  = 34;   // through the 1k / 2k resistors
const int MIC_PIN   = 35;

const int SDA_PIN = 21;     // MPU6050
const int SCL_PIN = 22;

const int BOOT_BUTTON = 0;    // already on the ESP32 board

const int BLUE_BUZZER  = 19;   // passive: plays melodies
const int PINK_BUZZER  = 18;   // active: on / off
const int BLACK_BUZZER = 23;   // active: on / off

// ---------- Head positions ----------
const int HEAD_LEFT = 30, HEAD_FRONT = 90, HEAD_RIGHT = 150;

// ---------- Things it can hear ----------
enum Heard { NOTHING, NAME, STAY, ASK_NAME, ASK_MOOD, CLAP, THREE_CLAPS, VOICE, SHOUT };

// ---------- Sound recording and name recognition ----------
const int SAMPLE_US = 125;          // 8000 samples per second
const int WINDOW = 80;              // 10 ms
const int PRE_WINDOWS = 8;          // keep 80 ms from before the sound
const int MAX_AUDIO = 9600;         // 1.2 seconds

const int FFT_SIZE = 256;
const int HOP = 128;
const int MAX_FRAMES = MAX_AUDIO / HOP;
const int BANDS = 20;
const int COEFS = 12;
const int EXAMPLES = 4;
const int WORDS = 4;                // Mochi, Stay, What's your name, How are you

struct VoicePicture {
  int16_t frames;
  int8_t data[MAX_FRAMES][COEFS];
};

// ---------- Personality, each from 0 to 100 ----------
int happiness = 70;
int curiosity = 80;
int fear      = 10;
int energy    = 90;
int boredom   = 20;

// The recorded voices are at the end of this file
extern const char VOICE_NAME[];
extern const char VOICE_HAPPY[];
extern const char VOICE_SAD[];

// ---------- Internal state ----------
Servo mochiHead;
ESP32PWM leftPwm;    // from ESP32Servo, so motors and servo don't share a timer
ESP32PWM rightPwm;

bool asleep  = false;
bool staying = false;
bool wasLonely = false;
bool justMadeNoise = true;

bool imuWorks = false;
bool carried  = false;         // someone is holding it
bool crying   = false;
bool teaching = false;

float noiseFloor = 100;
int lastDistance  = -1;
int sleepDistance = -1;
int sameThingCount = 0;
int scareCount = 0;

unsigned long lastAttention  = 0;
unsigned long lastMoodUpdate = 0;
unsigned long lastScare      = 0;
unsigned long nextIdleAction = 0;
unsigned long nextSnore      = 0;

// ============================================================
//  Feeling movement (MPU6050)
// ============================================================
int imuAddress = 0x68;
float restX = 0, restY = 0, restZ = 1;      // where "down" is on the floor
float nowX = 0, nowY = 0, nowZ = 1;         // the same, right now (smoothed)
float biasX = 0, biasY = 0, biasZ = 0;
float spinSpeed = 0;                        // degrees per second
float jolt = 0;                             // extra push, in g
int movingCount = 0;
int tiltedCount = 0;

void imuWrite(int reg, int value) {
  Wire.beginTransmission(imuAddress);
  Wire.write(reg);
  Wire.write(value);
  Wire.endTransmission();
}

void wakeImu() {
  imuWrite(0x6B, 0x01);     // wake up
  imuWrite(0x1A, 0x03);     // smooth out fast vibration
  imuWrite(0x1B, 0x08);     // turning: up to 500 degrees per second
  imuWrite(0x1C, 0x08);     // push: up to 4 g
}

bool readImu(float &ax, float &ay, float &az, float &gx, float &gy, float &gz) {
  Wire.beginTransmission(imuAddress);
  Wire.write(0x3B);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom(imuAddress, 14) != 14) return false;

  int16_t v[7];
  for (int i = 0; i < 7; i++) {
    int high = Wire.read();
    int low = Wire.read();
    v[i] = (int16_t)((high << 8) | low);
  }
  if (v[0] == 0 && v[1] == 0 && v[2] == 0) {   // it restarted and fell asleep
    wakeImu();
    return false;
  }
  ax = v[0] / 8192.0f; ay = v[1] / 8192.0f; az = v[2] / 8192.0f;
  gx = v[4] / 65.5f;   gy = v[5] / 65.5f;   gz = v[6] / 65.5f;
  return true;
}

// Reads the sensor and updates spinSpeed, jolt and the smoothed "down"
bool feelMovement() {
  float ax, ay, az, gx, gy, gz;
  if (!imuWorks || !readImu(ax, ay, az, gx, gy, gz)) return false;
  gx -= biasX; gy -= biasY; gz -= biasZ;
  spinSpeed = sqrtf(gx * gx + gy * gy + gz * gz);
  jolt = fabsf(sqrtf(ax * ax + ay * ay + az * az) - 1.0f);
  nowX += (ax - nowX) * 0.3f;
  nowY += (ay - nowY) * 0.3f;
  nowZ += (az - nowZ) * 0.3f;

  if (spinSpeed < 3) {       // clearly still: follow slow sensor drift
    biasX += gx * 0.01f; biasY += gy * 0.01f; biasZ += gz * 0.01f;
  }
  return true;
}

// How many degrees it leans compared with standing on the floor
float leanAngle() {
  float a = sqrtf(nowX * nowX + nowY * nowY + nowZ * nowZ);
  float b = sqrtf(restX * restX + restY * restY + restZ * restZ);
  if (a < 0.1f || b < 0.1f) return 0;
  float c = (nowX * restX + nowY * restY + nowZ * restZ) / (a * b);
  return acosf(constrain(c, -1.0f, 1.0f)) * 57.3f;
}

void startImu() {
  Wire.begin(SDA_PIN, SCL_PIN);
  Wire.setClock(400000);
  for (int address = 0x68; address <= 0x69 && !imuWorks; address++) {
    Wire.beginTransmission(address);
    if (Wire.endTransmission() == 0) { imuAddress = address; imuWorks = true; }
  }
  if (!imuWorks) {
    Serial.println("WARNING: MPU6050 not found. Check VCC 3V3, GND, SDA 21, SCL 22");
    return;
  }
  wakeImu();
  delay(100);

  // Learn what "standing still on the floor" feels like
  for (int attempt = 0; attempt < 5; attempt++) {
    float sum[6] = {0}, lowest = 1e9, highest = -1e9;
    int good = 0;
    for (int i = 0; i < 100; i++) {
      float v[6];
      if (readImu(v[0], v[1], v[2], v[3], v[4], v[5])) {
        for (int k = 0; k < 6; k++) sum[k] += v[k];
        float turn = v[3] + v[4] + v[5];
        lowest = min(lowest, turn);
        highest = max(highest, turn);
        good++;
      }
      delay(5);
    }
    if (good < 80) continue;
    restX = nowX = sum[0] / good; restY = nowY = sum[1] / good; restZ = nowZ = sum[2] / good;
    biasX = sum[3] / good; biasY = sum[4] / good; biasZ = sum[5] / good;
    if (highest - lowest < 8) {
      Serial.println("MPU6050 is ready");
      return;
    }
    Serial.println("Please leave me still on the floor...");
  }
  Serial.println("WARNING: MPU6050 is not steady, carrying is switched off");
  imuWorks = false;
}

// Asks: is someone carrying me?
// quietNow = it stands still, so even small movements must come from a person.
// Otherwise its own wheels and head shake it, so only a big lean counts.
bool checkCarried(bool quietNow) {
  static unsigned long lastCheck = 0;
  if (carried || teaching || !imuWorks) return carried;
  if (millis() - lastCheck < 20) return false;
  lastCheck = millis();
  if (!feelMovement()) return false;

  if (leanAngle() > 35) tiltedCount++;
  else tiltedCount = 0;

  if (!quietNow) movingCount = 0;
  else if (spinSpeed > CARRY_SENSITIVITY || jolt > 0.10f) movingCount = min(movingCount + 1, 12);
  else movingCount = max(movingCount - 1, 0);

  if (tiltedCount >= 8 || movingCount >= 12) {
    carried = true;
    Serial.printf("Someone is carrying me! (lean %.0f, spin %.0f)\n", leanAngle(), spinSpeed);
  }
  return carried;
}

// While it's being lifted, the rest of what it was doing is skipped
bool mustSkip() { return carried && !crying; }

// ============================================================
//  Motors
// ============================================================
void drive(int left, int right) {
  if (!MOTORS_ON || carried) { left = 0; right = 0; }

  digitalWrite(IN1, left > 0 ? HIGH : LOW);
  digitalWrite(IN2, left < 0 ? HIGH : LOW);
  digitalWrite(IN3, right > 0 ? HIGH : LOW);
  digitalWrite(IN4, right < 0 ? HIGH : LOW);

  leftPwm.write(abs(left));
  rightPwm.write(abs(right));
}

void stopMotors() { drive(0, 0); }

// Like delay(), but it notices being lifted and stops the wheels
void waitAndFeel(int ms) {
  unsigned long start = millis();
  while (millis() - start < (unsigned long)ms) {
    if (mustSkip()) { stopMotors(); return; }
    checkCarried(false);
    delay(5);
  }
}

// Run for a short time, then stop
void moveFor(int left, int right, int ms) {
  if (mustSkip()) return;
  drive(left, right);
  waitAndFeel(ms);
  stopMotors();
  waitAndFeel(120);
}

void turnLeft(int ms)  { moveFor(-SPEED_NORMAL, SPEED_NORMAL, ms); }
void turnRight(int ms) { moveFor(SPEED_NORMAL, -SPEED_NORMAL, ms); }

// It cannot see behind itself, so backward moves stay short
void backUp(int speed, int ms) { moveFor(-speed, -speed, min(ms, 400)); }

void wiggle(int times) {
  for (int i = 0; i < times; i++) {
    moveFor(-SPEED_NORMAL, SPEED_NORMAL, 130);
    moveFor(SPEED_NORMAL, -SPEED_NORMAL, 130);
  }
}

// ============================================================
//  Head and distance
// ============================================================
void look(int angle, int holdMs) {
  if (mustSkip()) return;
  mochiHead.write(angle);
  waitAndFeel(holdMs);
}

// Distance in cm, or -1 if there was no answer
int readDistance() {
  digitalWrite(TRIG_PIN, LOW);
  delayMicroseconds(3);
  digitalWrite(TRIG_PIN, HIGH);
  delayMicroseconds(10);
  digitalWrite(TRIG_PIN, LOW);

  unsigned long us = pulseIn(ECHO_PIN, HIGH, 40000);
  if (us == 0) return -1;
  return us / 58;
}

// Middle of three readings, ignores single wrong values
int steadyDistance() {
  int a = readDistance(); delay(30);
  int b = readDistance(); delay(30);
  int c = readDistance();
  return max(min(a, b), min(max(a, b), c));
}

// Left, forward, right, forward
void lookAround(int holdMs) {
  look(HEAD_LEFT, holdMs);
  look(HEAD_FRONT, holdMs);
  look(HEAD_RIGHT, holdMs);
  look(HEAD_FRONT, holdMs);
}

// Drive forward while watching the road. False if it had to stop early.
bool goForward(int speed, int ms) {
  if (mustSkip()) return false;
  int d = steadyDistance();
  if (d < STOP_DISTANCE) return false;   // blocked, or sensor not answering

  int missed = 0;
  unsigned long start = millis();
  drive(speed, speed);

  while (millis() - start < (unsigned long)ms) {
    d = readDistance();
    if (d == -1) missed++;
    else missed = 0;

    if (checkCarried(false) || missed >= 3 || (d != -1 && d < STOP_DISTANCE)) {
      stopMotors();
      return false;
    }
    delay(30);
  }
  stopMotors();
  return true;
}

// ============================================================
//  Sounds
// ============================================================
// Makes the tone by hand, so it can't disturb the servo or motor PWM
void note(int freq, int ms) {
  if (mustSkip()) return;
  if (!crying && checkCarried(false)) { stopMotors(); return; }
  unsigned long half = 500000UL / freq;
  unsigned long start = millis();
  while (millis() - start < (unsigned long)ms) {
    digitalWrite(BLUE_BUZZER, HIGH);
    delayMicroseconds(half);
    digitalWrite(BLUE_BUZZER, LOW);
    delayMicroseconds(half);
  }
}

void slide(int from, int to, int ms) {
  const int steps = 30;
  for (int i = 0; i <= steps; i++) {
    note(from + (long)(to - from) * i / steps, max(ms / steps, 3));
  }
}

void beep(int buzzer, int ms) {
  if (mustSkip()) return;
  digitalWrite(buzzer, HIGH);
  delay(ms);
  digitalWrite(buzzer, LOW);
}

// Plays the recorded voice (8000 samples a second) on the blue buzzer.
// A buzzer is only on or off, so it switches very fast to imitate a speaker.
void playVoice(const char *voice) {
  if (mustSkip()) return;
  int error = 0;
  unsigned long next = micros();
  for (const char *p = voice; *p; p++) {
    int level;                        // 0 to 61
    if (*p <= '9')      level = *p - '0';
    else if (*p <= 'Z') level = *p - 'A' + 10;
    else                level = *p - 'a' + 36;

    next += 125;
    while ((long)(micros() - next) < 0) {
      error += level;
      if (error >= 61) { digitalWrite(BLUE_BUZZER, HIGH); error -= 61; }
      else             { digitalWrite(BLUE_BUZZER, LOW); }
      delayMicroseconds(1);
    }
  }
  digitalWrite(BLUE_BUZZER, LOW);
}

// "Moooo-chi!"
void whistleName() {
  slide(500, 800, 180);               // Moooo
  slide(800, 620, 260);
  delay(70);
  slide(1500, 2100, 110);             // chi!
  slide(2100, 1800, 200);
}

void helloSound()   { note(800, 100);  note(1200, 100); note(1600, 160); beep(PINK_BUZZER, 40); }
void happySound()   { note(1000, 100); note(1500, 100); note(2000, 180); beep(PINK_BUZZER, 60); }
void excitedSound() { note(1200, 70);  note(1800, 70);  note(2400, 70);  note(3000, 140); beep(PINK_BUZZER, 40); }
void curiousSound() { slide(700, 1100, 150); delay(60); slide(900, 1700, 200); }
void confusedSound(){ slide(1100, 700, 160); delay(80); slide(700, 1500, 260); }
void scaredSound()  { beep(BLACK_BUZZER, 60); slide(2500, 900, 300); }
void sadSound()     { note(1000, 220); note(700, 260); slide(600, 400, 400); }
void sleepySound()  { note(500, 260);  note(400, 300); note(300, 420); }
void shySound()     { note(900, 60); }
void angrySound()   { note(250, 120); delay(50); note(250, 120); beep(BLACK_BUZZER, 120); }
void playfulSound() { note(1300, 80); note(1000, 80); note(1300, 80); note(1700, 150); }
void snoreSound()   { slide(220, 340, 500); delay(200); slide(340, 180, 600); }
void finishSound()  { note(1000, 100); note(1300, 100); note(1600, 100); delay(60); note(2000, 260); beep(PINK_BUZZER, 80); }

// ============================================================
//  Hearing (only used while the robot is still and quiet)
// ============================================================
int16_t recentAudio[PRE_WINDOWS][WINDOW];
int recentIndex = 0;
int16_t audio[MAX_AUDIO];
int audioCount = 0;
int soundPeak = 0;
unsigned long soundLength = 0;
bool soundIsSharp = false;          // loudest right at the start, like a clap

// Records 10 ms and returns how strong it was
int readSound() {
  static unsigned long nextSample = 0;
  if ((long)(micros() - nextSample) > 1000) nextSample = micros();

  recentIndex = (recentIndex + 1) % PRE_WINDOWS;
  int low = 4095, high = 0;
  for (int i = 0; i < WINDOW; i++) {
    while ((long)(micros() - nextSample) < 0) {}
    nextSample += SAMPLE_US;
    int v = analogRead(MIC_PIN);
    recentAudio[recentIndex][i] = v;
    if (v < low)  low = v;
    if (v > high) high = v;
  }
  return high - low;
}

void keepWindow(int index) {
  if (audioCount + WINDOW > MAX_AUDIO) return;
  memcpy(audio + audioCount, recentAudio[index], sizeof(recentAudio[index]));
  audioCount += WINDOW;
}

// Waits for one sound and records it. False if it stayed quiet.
bool captureSound(unsigned long waitMs) {
  unsigned long start = millis();
  int level, trigger;

  movingCount = 0;
  while (true) {
    if (checkCarried(true)) return false;
    level = readSound();
    trigger = max(SOUND_THRESHOLD, (int)(noiseFloor * 2.5));
    if (level > trigger) break;
    noiseFloor = noiseFloor * 0.98 + level * 0.02;
    if (millis() - start > waitMs) return false;
  }

  audioCount = 0;
  for (int i = 1; i <= PRE_WINDOWS; i++) keepWindow((recentIndex + i) % PRE_WINDOWS);

  unsigned long soundStart = millis();
  unsigned long lastLoud = soundStart;
  int loudEnd = audioCount;
  soundPeak = level;
  int startPeak = level;

  // Real quiet for 170 ms ends the sound. Soft letters like the "s" in
  // "What's your name" are not quiet, so a sentence stays in one piece.
  int quiet = max(trigger * 0.4f, noiseFloor * 1.4f);
  unsigned long lastSoft = soundStart;
  while (millis() - lastSoft < 170 && audioCount + WINDOW <= MAX_AUDIO) {
    level = readSound();
    keepWindow(recentIndex);
    if (level > quiet)   lastSoft = millis();
    if (level > trigger) { lastLoud = millis(); loudEnd = audioCount; }
    if (level > soundPeak) soundPeak = level;
    if (millis() - soundStart <= 30) startPeak = soundPeak;
  }
  soundLength = lastLoud - soundStart;
  soundIsSharp = startPeak >= soundPeak * 0.6;
  audioCount = min(loudEnd + 3 * WINDOW, audioCount);
  noiseFloor = min(noiseFloor * 1.05f + 2.0f, 600.0f);   // get used to steady noise
  return true;
}

// ============================================================
//  Knowing its words
//  Turns a sound into a small "voice picture" (MFCC) and compares it
//  with the ones you taught it, allowing faster or slower speech (DTW).
// ============================================================
VoicePicture taught[WORDS][EXAMPLES];
VoicePicture heardWord;
float wordLimit[WORDS] = {0, 0, 0, 0};  // 0 = not taught yet
const char *wordName[WORDS] = {"Mochi", "Stay", "What's your name", "How are you"};
bool knowsClap = false;

int clapLongest = 180;               // learned from your own claps
int clapWeakest = 900;
Preferences storage;

void fft(float *re, float *im) {
  for (int i = 1, j = 0; i < FFT_SIZE; i++) {
    int bit = FFT_SIZE >> 1;
    for (; j & bit; bit >>= 1) j ^= bit;
    j ^= bit;
    if (i < j) {
      float t = re[i]; re[i] = re[j]; re[j] = t;
      t = im[i]; im[i] = im[j]; im[j] = t;
    }
  }
  for (int len = 2; len <= FFT_SIZE; len <<= 1) {
    float angle = -2.0f * (float)PI / len;
    float stepRe = cosf(angle), stepIm = sinf(angle);
    for (int i = 0; i < FFT_SIZE; i += len) {
      float wRe = 1, wIm = 0;
      for (int k = 0; k < len / 2; k++) {
        int a = i + k, b = a + len / 2;
        float xRe = re[b] * wRe - im[b] * wIm;
        float xIm = re[b] * wIm + im[b] * wRe;
        re[b] = re[a] - xRe; im[b] = im[a] - xIm;
        re[a] += xRe;        im[a] += xIm;
        float next = wRe * stepRe - wIm * stepIm;
        wIm = wRe * stepIm + wIm * stepRe;
        wRe = next;
      }
    }
  }
}

float toMel(float hz)  { return 1127.0f * logf(1.0f + hz / 700.0f); }
float toHz(float mel)  { return 700.0f * (expf(mel / 1127.0f) - 1.0f); }

void makePicture(VoicePicture &out) {
  static float re[FFT_SIZE], im[FFT_SIZE];
  static float bands[MAX_FRAMES][BANDS];
  static float coefs[MAX_FRAMES][COEFS];

  int frames = constrain((audioCount - FFT_SIZE) / HOP + 1, 0, MAX_FRAMES);
  out.frames = frames;
  if (frames == 0) return;

  float edge[BANDS + 2];
  float lowMel = toMel(150), highMel = toMel(3800);
  for (int b = 0; b < BANDS + 2; b++)
    edge[b] = toHz(lowMel + (highMel - lowMel) * b / (BANDS + 1)) * FFT_SIZE / 8000.0f;

  float strongest = 1;
  for (int f = 0; f < frames; f++) {
    int16_t *x = audio + f * HOP;
    for (int i = 0; i < FFT_SIZE; i++) {
      float previous = i ? x[i - 1] : x[0];
      float window = 0.54f - 0.46f * cosf(2.0f * (float)PI * i / (FFT_SIZE - 1));
      re[i] = (x[i] - 0.95f * previous - 0.05f * x[0]) * window;
      im[i] = 0;
    }
    fft(re, im);
    for (int b = 0; b < BANDS; b++) {
      float sum = 0;
      for (int k = (int)edge[b]; k <= (int)edge[b + 2] + 1 && k < FFT_SIZE / 2; k++) {
        float up = (k - edge[b]) / (edge[b + 1] - edge[b]);
        float down = (edge[b + 2] - k) / (edge[b + 2] - edge[b + 1]);
        float w = min(up, down);
        if (w > 0) sum += w * (re[k] * re[k] + im[k] * im[k]);
      }
      bands[f][b] = sum;
      if (sum > strongest) strongest = sum;
    }
  }

  float average[COEFS] = {0};
  for (int f = 0; f < frames; f++) {
    for (int c = 0; c < COEFS; c++) {
      float sum = 0;
      for (int b = 0; b < BANDS; b++)
        sum += logf(bands[f][b] + strongest * 0.0005f) * cosf((float)PI * (c + 1) * (b + 0.5f) / BANDS);
      coefs[f][c] = sum * 0.316f;
      average[c] += coefs[f][c] / frames;
    }
  }
  for (int f = 0; f < frames; f++)
    for (int c = 0; c < COEFS; c++)
      out.data[f][c] = (int8_t)constrain((coefs[f][c] - average[c]) * 8.0f, -127.0f, 127.0f);
}

// 0 = identical, bigger = more different
float difference(const VoicePicture &a, const VoicePicture &b) {
  const float NEVER = 1e9;
  if (a.frames < 8 || b.frames < 8) return NEVER;
  if (a.frames > b.frames * 2 || b.frames > a.frames * 2) return NEVER;

  static float row[2][MAX_FRAMES + 1];
  for (int j = 0; j <= b.frames; j++) row[0][j] = NEVER;
  row[0][0] = 0;

  for (int i = 1; i <= a.frames; i++) {
    float *now = row[i & 1], *before = row[(i - 1) & 1];
    now[0] = NEVER;
    for (int j = 1; j <= b.frames; j++) {
      int sum = 0;
      for (int c = 0; c < COEFS; c++) {
        int d = a.data[i - 1][c] - b.data[j - 1][c];
        sum += d * d;
      }
      float cost = sqrtf(sum);
      now[j] = min(before[j - 1] + 2 * cost, min(before[j], now[j - 1]) + cost);
    }
  }
  return row[a.frames & 1][b.frames] / (a.frames + b.frames);
}

// Average of the two closest examples
float differenceFrom(int word, const VoicePicture &sound, int skip) {
  float best = 1e9, second = 1e9;
  for (int i = 0; i < EXAMPLES; i++) {
    if (i == skip) continue;
    float d = difference(sound, taught[word][i]);
    if (d < best) { second = best; best = d; }
    else if (d < second) second = d;
  }
  return (best + second) / 2;
}

// Which taught word is it? -1 = none of them
int whichWord() {
  makePicture(heardWord);
  int winner = -1;
  float winnerScore = WORD_TOLERANCE;
  for (int w = 0; w < WORDS; w++) {
    if (wordLimit[w] <= 0) continue;
    float score = min(differenceFrom(w, heardWord, -1) / wordLimit[w], 99.0f);
    Serial.printf("   %s: %.2f", wordName[w], score);
    if (score < winnerScore) { winner = w; winnerScore = score; }
  }
  Serial.printf("   (must be under %.2f)\n", WORD_TOLERANCE);
  return winner;
}

// Every example is saved separately, only as long as it needs to be
String exampleKey(int w, int i) { return String("w") + w + "e" + i; }
String limitKey(int w)          { return String("w") + w + "limit"; }
int savedSize(const VoicePicture &v) { return sizeof(v.frames) + v.frames * COEFS; }

bool saveWord(int w) {
  bool ok = true;
  for (int i = 0; i < EXAMPLES; i++) {
    int size = savedSize(taught[w][i]);
    ok &= (int)storage.putBytes(exampleKey(w, i).c_str(), &taught[w][i], size) == size;
  }
  storage.putFloat(limitKey(w).c_str(), wordLimit[w]);
  return ok;
}

void loadLessons() {
  static bool opened = false;
  if (!opened) opened = storage.begin("mochi", false);
  if (storage.isKey("voice")) storage.remove("voice");   // from the first version

  for (int w = 0; w < WORDS; w++) {
    wordLimit[w] = 0;

    // A lesson from the previous version: keep it, in the new smaller form
    String oldVoice = String("voice") + w, oldLimit = String("limit") + w;
    if (storage.isKey(oldVoice.c_str())) {
      bool good = storage.getBytesLength(oldVoice.c_str()) == sizeof(taught[w]);
      if (good) {
        storage.getBytes(oldVoice.c_str(), taught[w], sizeof(taught[w]));
        wordLimit[w] = storage.getFloat(oldLimit.c_str(), 0);
      }
      storage.remove(oldVoice.c_str());
      storage.remove(oldLimit.c_str());
      if (good) saveWord(w);
      continue;
    }

    bool complete = storage.isKey(limitKey(w).c_str());
    for (int i = 0; i < EXAMPLES && complete; i++) {
      String key = exampleKey(w, i);
      int size = storage.isKey(key.c_str()) ? storage.getBytesLength(key.c_str()) : 0;
      if (size < 2 || size > (int)sizeof(VoicePicture)) { complete = false; break; }
      storage.getBytes(key.c_str(), &taught[w][i], size);
      if (savedSize(taught[w][i]) != size) complete = false;
    }
    if (complete) wordLimit[w] = storage.getFloat(limitKey(w).c_str(), 0);
  }

  knowsClap = storage.isKey("clapLong");
  clapLongest = knowsClap ? storage.getInt("clapLong", 180) : 180;
  clapWeakest = knowsClap ? storage.getInt("clapWeak", 900) : 900;
}

// 1 beep = Mochi, 2 beeps = Stay, 3 beeps = What's your name,
// 4 beeps = How are you, 5 beeps = clap
void askFor(int beeps) {
  delay(500);
  for (int i = 0; i < beeps; i++) {
    note(1500, 90);
    delay(90);
  }
  delay(300);
}

// Records good examples of one sound. The last lesson is the clap
bool collectExamples(int lesson) {
  int misses = 0;
  for (int i = 0; i < EXAMPLES; ) {
    if (misses >= 8) return false;

    if (lesson < WORDS) Serial.printf("Say \"%s\" (%d of %d)\n", wordName[lesson], i + 1, EXAMPLES);
    else                Serial.printf("CLAP once (%d of %d)\n", i + 1, EXAMPLES);
    askFor(lesson + 1);

    bool heard = captureSound(6000);
    bool good = heard && (lesson < WORDS ? soundLength >= 180 && soundLength <= 1050
                                         : soundLength <= 250 && soundIsSharp);
    if (!good) {
      if (heard) Serial.printf("That sounded wrong (length %lu ms), try again\n", soundLength);
      else       Serial.println("I heard nothing, try again closer");
      note(400, 200);
      misses++;
      continue;
    }

    if (lesson < WORDS) {
      makePicture(taught[lesson][i]);
    } else {
      clapLongest = i ? max(clapLongest, (int)soundLength) : (int)soundLength;
      clapWeakest = i ? min(clapWeakest, soundPeak) : soundPeak;
    }
    beep(PINK_BUZZER, 40);            // got it
    i++;
  }
  return true;
}

bool teachWord(int w) {
  for (int attempt = 0; attempt < 3; attempt++) {
    if (!collectExamples(w)) return false;

    // How much do your own examples differ from each other?
    float total = 0, worst = 0;
    for (int i = 0; i < EXAMPLES; i++) {
      float d = differenceFrom(w, taught[w][i], i);
      total += d;
      worst = max(worst, d);
    }
    float average = total / EXAMPLES;
    if (worst <= average * 1.5) {
      wordLimit[w] = average;
      return true;
    }
    Serial.printf("One \"%s\" was very different from the others. Again, please!\n", wordName[w]);
    sadSound();
  }
  return false;
}

void teachEverything() {
  teaching = true;
  runLesson();
  teaching = false;
}

void runLesson() {
  Serial.println("\n=== LESSON TIME ===");
  stopMotors();
  note(1000, 100); note(1500, 100); note(2000, 150);
  while (digitalRead(BOOT_BUTTON) == LOW) delay(10);
  delay(500);

  bool all = knowsClap;               // knows everything? then teach it all again
  for (int w = 0; w < WORDS; w++) all &= wordLimit[w] > 0;

  bool ok = true, saved = true;
  for (int w = 0; w < WORDS && ok; w++) {
    if (!all && wordLimit[w] > 0) continue;
    ok = teachWord(w);
    if (ok) saved &= saveWord(w);
  }
  if (ok && (all || !knowsClap)) {
    ok = collectExamples(WORDS);
    if (ok) {
      storage.putInt("clapWeak", max(clapWeakest / 2, SOUND_THRESHOLD));
      storage.putInt("clapLong", constrain(clapLongest * 14 / 10, 100, 260));
    }
  }

  if (!saved) {
    Serial.println("I learned it, but could not save it for next time.");
    finishSound();
    return;
  }
  loadLessons();
  if (ok) {
    Serial.println("I learned everything!");
    finishSound();
  } else {
    Serial.println("Lesson stopped. Hold BOOT to continue it.");
    sadSound();
  }
}

// ============================================================
//  Understanding a sound: a taught word, claps, a voice or a shout
// ============================================================
bool soundIsClap() {
  return soundIsSharp && soundLength <= (unsigned long)clapLongest && soundPeak >= clapWeakest;
}

Heard listenFor(unsigned long ms) {
  if (!captureSound(ms)) return NOTHING;

  Serial.printf("Sound: peak %d, length %lu ms, %s\n",
                soundPeak, soundLength, soundIsSharp ? "sharp" : "soft");

  if (soundLength >= 150) {
    int word = whichWord();
    if (word == 0) { Serial.println("=> MOCHI"); return NAME; }
    if (word == 1) { Serial.println("=> STAY");  return STAY; }
    if (word == 2) { Serial.println("=> WHAT'S YOUR NAME"); return ASK_NAME; }
    if (word == 3) { Serial.println("=> HOW ARE YOU"); return ASK_MOOD; }
  }
  if (soundIsClap()) {
    int claps = 1;
    while (claps < 3 && captureSound(650) && soundIsClap()) claps++;
    Serial.printf("=> %d CLAP%s\n", claps, claps > 1 ? "S" : "");
    return claps == 3 ? THREE_CLAPS : CLAP;
  }
  if (soundLength >= 250) {
    if (soundPeak >= SHOUT_LEVEL) { Serial.println("=> SHOUT"); return SHOUT; }
    Serial.println("=> a voice, but no word I know");
    return VOICE;
  }
  Serial.println("=> not for me");
  return NOTHING;
}

// ============================================================
//  Personality
// ============================================================
void feel(int &value, int change) { value = constrain(value + change, 0, 100); }

void gotAttention() {
  lastAttention = millis();
  wasLonely = false;
  feel(boredom, -20);
}

void updateMood() {
  if (millis() - lastMoodUpdate < 10000) return;
  lastMoodUpdate = millis();

  feel(fear, -10);
  if (asleep) {
    feel(energy, 5);
  } else {
    feel(energy, -1);
    feel(boredom, 3);
    feel(curiosity, 2);
    if (millis() - lastAttention > 30000) feel(happiness, -3);   // ignored
  }
  Serial.printf("Mood: happy %d, curious %d, fear %d, energy %d, bored %d\n",
                happiness, curiosity, fear, energy, boredom);
}

// ============================================================
//  Emotions
// ============================================================
void beHappy()   { Serial.println("MOCHI: happy");   happySound();   wiggle(2); }

void beExcited() {
  Serial.println("MOCHI: excited!");
  excitedSound();
  moveFor(SPEED_FAST, -SPEED_FAST, 700);
  excitedSound();
}

void beCurious() {
  Serial.println("MOCHI: hmm?");
  curiousSound();
  lookAround(500);
}

void beShy() {
  Serial.println("MOCHI: shy");
  shySound();
  backUp(SPEED_SLOW, 300);
  look(HEAD_RIGHT, 700);
  shySound();
  look(HEAD_FRONT, 500);
}

void beAngry() {
  Serial.println("MOCHI: grrr!");
  for (int i = 0; i < 2; i++) {
    angrySound();
    goForward(SPEED_NORMAL, 150);
    backUp(SPEED_NORMAL, 150);
  }
}

void beConfused() {
  Serial.println("MOCHI: confused");
  confusedSound();
  look(HEAD_LEFT, 350);
  look(HEAD_RIGHT, 500);
  look(HEAD_FRONT, 350);
}

void beScared() {
  if (millis() - lastScare > 30000) scareCount = 0;
  lastScare = millis();
  scareCount++;

  if (scareCount >= 3) {      // scared too many times: it loses patience
    scareCount = 0;
    beAngry();
    return;
  }
  Serial.println("MOCHI: AHHH!");
  backUp(SPEED_FAST, 350);
  scaredSound();
  feel(fear, 40);
  feel(happiness, -10);
  delay(500);
  look(HEAD_LEFT, 400);       // peeks to see if it's safe
  look(HEAD_FRONT, 400);
}

void beLonely() {
  Serial.println("MOCHI: lonely...");
  sadSound();
  lookAround(700);
  goForward(SPEED_SLOW, 700);
  feel(happiness, -10);
  feel(boredom, 30);
  feel(energy, -10);
}

void bePlayful() {
  Serial.println("MOCHI: play with me!");
  playfulSound();
  if (goForward(SPEED_NORMAL, 250)) backUp(SPEED_NORMAL, 250);
  playfulSound();
  wiggle(1);
}

// One dance step: head, wheels and sound at the same time
void danceStep(int head, int left, int right, int freq, int ms) {
  mochiHead.write(head);
  drive(left, right);
  note(freq, ms);
  stopMotors();
  delay(50);
}

// Head goes one way, body goes the other
void chickenDance() {
  for (int i = 0; i < 4; i++) {
    danceStep(HEAD_LEFT,  SPEED_FAST, -SPEED_FAST, 1400, 140);
    danceStep(HEAD_RIGHT, -SPEED_FAST, SPEED_FAST, 900, 140);
    if (i % 2) {
      beep(PINK_BUZZER, 40); delay(50);
      beep(PINK_BUZZER, 40); delay(50);
    }
  }
}

// Spins, gets dizzy, wobbles, hiccups
void dizzyDance() {
  drive(SPEED_FAST, -SPEED_FAST);
  slide(600, 2600, 1100);
  stopMotors();
  slide(2600, 300, 500);
  for (int i = 0; i < 3; i++) {
    danceStep(HEAD_LEFT + 20 * i,  SPEED_SLOW, 0, 500 - 60 * i, 200);
    danceStep(HEAD_RIGHT - 20 * i, 0, SPEED_SLOW, 420 - 60 * i, 200);
  }
  look(HEAD_FRONT, 400);
  slide(500, 1500, 70);               // hic!
  wiggle(1);
}

// Stiff robot, then it goes crazy
void robotDance() {
  const int heads[] = {HEAD_LEFT, HEAD_FRONT, HEAD_RIGHT, HEAD_FRONT};
  for (int i = 0; i < 4; i++) {
    danceStep(heads[i], i % 2 ? SPEED_NORMAL : -SPEED_NORMAL,
              i % 2 ? -SPEED_NORMAL : SPEED_NORMAL, 300 + 60 * i, 110);
    beep(BLACK_BUZZER, 30);
    delay(280);
  }
  delay(500);                         // ...suspense...
  for (int i = 0; i < 8; i++) {
    bool side = i % 2;
    danceStep(side ? HEAD_LEFT : HEAD_RIGHT, side ? SPEED_FAST : -SPEED_FAST,
              side ? -SPEED_FAST : SPEED_FAST, 1200 + 220 * i, 90);
  }
}

// The first dance it ever learned: wiggle, spin both ways, step and bow
void classicDance() {
  wiggle(3);
  look(HEAD_LEFT, 250);
  turnRight(TURN_MS * 2);
  playfulSound();
  look(HEAD_RIGHT, 250);
  turnLeft(TURN_MS * 2);
  look(HEAD_FRONT, 300);
  if (goForward(SPEED_NORMAL, 300)) backUp(SPEED_NORMAL, 300);
}

// A different dance every time
void dance() {
  static int last = -1;
  int pick = random(4);
  if (pick == last) pick = (pick + 1) % 4;
  last = pick;

  Serial.println("MOCHI: dance time!");
  excitedSound();
  if (pick == 0)      chickenDance();
  else if (pick == 1) dizzyDance();
  else if (pick == 2) robotDance();
  else                classicDance();
  look(HEAD_FRONT, 250);
  finishSound();
  feel(happiness, 20);
  feel(energy, -5);
}

void fallAsleep() {
  Serial.println("MOCHI: zzz...");
  asleep = true;
  look(HEAD_FRONT, 300);
  sleepySound();
  delay(300);
  sleepDistance = steadyDistance();
  nextSnore = millis() + 6000;
}

void wakeUp() {
  Serial.println("MOCHI: good morning!");
  asleep = false;
  curiousSound();
  lookAround(400);
  helloSound();
  gotAttention();
}

// ============================================================
//  Being carried: panic!
// ============================================================
// Plays a note while the head shakes as fast as it can
void panicNote(int freq, int ms) {
  static unsigned long lastFlip = 0;
  static bool side = false;
  if (millis() - lastFlip > 110) {
    lastFlip = millis();
    side = !side;
    mochiHead.write(side ? 50 : 130);
  }
  note(freq, ms);
}

void panicSlide(int from, int to, int ms) {
  int steps = max(ms / 12, 1);
  for (int i = 0; i <= steps; i++) panicNote(from + (long)(to - from) * i / steps, 12);
}

// RING RING RING!
void ringAlarm() {
  for (int i = 0; i < 12; i++) {
    digitalWrite(BLACK_BUZZER, i % 2);
    panicNote(2600, 35);
    panicNote(2000, 35);
  }
  digitalWrite(BLACK_BUZZER, LOW);
}

// Waaaah... aah-aah-aah
void cryLoudly() {
  panicSlide(600, 1500, 200);
  for (int i = 0; i < 10; i++) {            // shaky voice, slowly falling
    panicNote(1500 - i * 70, 28);
    panicNote(1350 - i * 70, 28);
  }
  for (int i = 0; i < 3; i++) {             // sobbing
    delay(70);
    panicSlide(900 - i * 100, 650 - i * 100, 110);
  }
}

void crazySound() {
  for (int i = 0; i < 28; i++) {
    if (random(6) == 0) digitalWrite(PINK_BUZZER, HIGH);
    panicNote(random(300, 3200), random(15, 50));
    digitalWrite(PINK_BUZZER, LOW);
  }
}

void siren() {
  for (int i = 0; i < 3; i++) {
    panicSlide(700, 2400, 180);
    panicSlide(2400, 700, 180);
  }
}

// Holds its head still for a moment and feels: am I back on the floor?
bool isOnFloor() {
  mochiHead.write(HEAD_FRONT);
  delay(350);
  int moved = 0;
  for (int i = 0; i < 40; i++) {
    if (!feelMovement() || spinSpeed > 4 || jolt > 0.06f) moved++;
    if (moved > 3) return false;
    delay(20);
  }
  return leanAngle() < 20;
}

void cryUntilPutDown() {
  Serial.println("MOCHI: AAAH! PUT ME DOWN!");
  crying = true;
  stopMotors();
  asleep = false;
  unsigned long start = millis();

  ringAlarm();
  while (true) {
    if (millis() - start < 25000) {
      cryLoudly();
      int r = random(3);
      if (r == 0)      crazySound();
      else if (r == 1) siren();
      else             ringAlarm();
    } else {                                // tired of screaming: quiet sobs
      slide(700, 450, 200);
      delay(1200);
    }
    if (isOnFloor()) break;
  }

  Serial.println("MOCHI: phew... I'm on the floor");
  carried = false;
  crying = false;
  movingCount = 0;
  tiltedCount = 0;
  slide(900, 400, 500);                     // big sigh
  look(HEAD_LEFT, 350);
  look(HEAD_RIGHT, 450);
  look(HEAD_FRONT, 350);
  shySound();

  feel(happiness, -20);
  feel(fear, 30);
  gotAttention();
  lastDistance = -1;
  sameThingCount = 0;
}

// ============================================================
//  Exploring
// ============================================================
void avoidObstacle() {
  backUp(SPEED_SLOW, 250);

  look(HEAD_LEFT, 500);
  int left = steadyDistance();
  look(HEAD_RIGHT, 700);
  int right = steadyDistance();
  look(HEAD_FRONT, 500);

  if (left < STOP_DISTANCE && right < STOP_DISTANCE) {
    beConfused();
    turnRight(TURN_MS * 2);
  } else if (left > right) {
    turnLeft(TURN_MS);
  } else {
    turnRight(TURN_MS);
  }
}

void explore() {
  Serial.println("MOCHI: exploring");
  int ms = random(500, 500 + energy * 12);
  if (!goForward(SPEED_NORMAL, ms)) avoidObstacle();
  else if (random(100) < 40) {
    if (random(2)) turnLeft(random(150, TURN_MS));
    else           turnRight(random(150, TURN_MS));
  }
}

// One mic can't tell where you are, so it goes to the closest thing it finds
void comeToMe() {
  Serial.println("MOCHI: coming!");
  excitedSound();

  for (int attempt = 0; attempt < 2; attempt++) {
    look(HEAD_LEFT, 500);
    int left = steadyDistance();
    look(HEAD_FRONT, 500);
    int front = steadyDistance();
    look(HEAD_RIGHT, 500);
    int right = steadyDistance();
    look(HEAD_FRONT, 400);
    if (left == -1)  left = 999;
    if (front == -1) front = 999;
    if (right == -1) right = 999;

    int closest = min(front, min(left, right));
    if (closest > 200) {              // nobody on this side: turn around
      turnRight(TURN_MS * 2);
      continue;
    }
    if (closest == front) {}
    else if (closest == left) turnLeft(TURN_MS * 6 / 10);
    else                      turnRight(TURN_MS * 6 / 10);

    goForward(SPEED_NORMAL, 3000);    // stops by itself in front of you
    helloSound();
    if (happiness > 90) beExcited();  // so happy to see you
    else                beHappy();
    feel(happiness, 15);
    lastDistance = -1;
    return;
  }
  Serial.println("MOCHI: where are you?");
  beConfused();
  lastDistance = -1;
}

// Something it does by itself when nobody is asking for anything
void idleAction() {
  int r = random(100);
  if (r < 40)                          explore();
  else if (r < 65)                     lookAround(1000);
  else if (r < 75 && happiness > 60)   bePlayful();
  else if (r < 85)                     curiousSound();
  else if (r < 92 && happiness > 80)   dance();
  // otherwise it just rests

  // The view changed, so the old distance means nothing now
  lastDistance = -1;
  sameThingCount = 0;
}

// ============================================================
//  Reactions
// ============================================================
void sayMyName() {
  Serial.println("MOCHI: Mochi!");
  look(HEAD_LEFT, 300);               // thinks about it...
  curiousSound();
  look(HEAD_FRONT, 450);              // ...and proudly answers
  if (REAL_VOICE) playVoice(VOICE_NAME);
  else            whistleName();
  delay(150);
  if (!staying) wiggle(1);
  beep(PINK_BUZZER, 50);
}

// Ignoring or scaring it makes it sad. Dancing and calling it cheer it up.
void sayMyMood(bool happy) {
  if (happy) {
    Serial.printf("MOCHI: Happy! (happiness %d)\n", happiness);
    happySound();
    delay(100);
    if (REAL_VOICE) playVoice(VOICE_HAPPY);
    else            excitedSound();
    delay(100);
    if (!staying) wiggle(2);
  } else {
    Serial.printf("MOCHI: Sad... (happiness %d)\n", happiness);
    look(HEAD_RIGHT, 600);            // looks away
    if (REAL_VOICE) playVoice(VOICE_SAD);
    delay(150);
    sadSound();
    look(HEAD_FRONT, 500);
  }
}

bool isHappy() { return happiness > 50; }

void reactToSound(Heard heard) {
  static unsigned long lastHmm = 0;
  gotAttention();

  if (asleep) {
    wakeUp();
    if (heard == VOICE || heard == SHOUT) return;   // the noise just woke it up
  }

  if (heard == NAME) {
    staying = false;
    feel(happiness, 10);
    feel(fear, -20);
    comeToMe();
  } else if (heard == STAY || heard == THREE_CLAPS) {
    Serial.println("MOCHI: staying here");
    stopMotors();
    staying = true;
    look(HEAD_FRONT, 200);
    note(1000, 80);
    note(700, 120);
  } else if (heard == ASK_NAME) {
    sayMyName();
  } else if (heard == ASK_MOOD) {
    sayMyMood(isHappy());
  } else if (heard == CLAP) {
    dance();                          // if it was told to stay, it stays after
  } else if (staying) {
    // told to stay: ignores talking and shouting
  } else if (heard == SHOUT) {
    beScared();
  } else if (heard == VOICE && (lastHmm == 0 || millis() - lastHmm > HMM_EVERY)) {
    lastHmm = millis();
    feel(curiosity, 10);
    beCurious();
  }
}

// True if it reacted to something in front of it
bool reactToDistance() {
  int before = lastDistance;
  int d = steadyDistance();
  lastDistance = d;
  if (d == -1 || d > 100) { sameThingCount = 0; return false; }

  // Something that never moves is probably a wall or furniture
  if (before != -1 && abs(d - before) < 6) sameThingCount++;
  else sameThingCount = 0;

  if (sameThingCount == 3) {
    Serial.println("MOCHI: boring wall");
    avoidObstacle();
    lastDistance = -1;
    sameThingCount = 0;
    return true;
  }
  if (sameThingCount > 0) return false;   // already reacted to it

  // It was standing still, so whatever changed the distance was someone else
  if (before != -1) gotAttention();

  bool cameFast = d < 20 && before != -1 && before - d > 40;

  if (d < 15 || cameFast) {
    beScared();
  } else if (d < 25) {
    excitedSound();
    wiggle(2);
    feel(happiness, 5);
  } else if (d < 50) {
    helloSound();
    if (fear > 60) beShy();
  } else if (curiosity > 40) {
    curiousSound();
    look(HEAD_LEFT, 350);
    look(HEAD_RIGHT, 500);
    look(HEAD_FRONT, 400);
    feel(curiosity, -10);
  } else {
    return false;
  }

  // Moving changes the distance, so measure again from here
  delay(150);
  lastDistance = steadyDistance();
  return true;
}

// ============================================================
//  Setup and main loop
// ============================================================
void setup() {
  Serial.begin(115200);

  pinMode(IN1, OUTPUT); pinMode(IN2, OUTPUT);
  pinMode(IN3, OUTPUT); pinMode(IN4, OUTPUT);
  pinMode(TRIG_PIN, OUTPUT);
  pinMode(ECHO_PIN, INPUT);
  pinMode(BOOT_BUTTON, INPUT_PULLUP);
  pinMode(BLUE_BUZZER, OUTPUT);
  pinMode(PINK_BUZZER, OUTPUT);
  pinMode(BLACK_BUZZER, OUTPUT);

  mochiHead.setPeriodHertz(50);
  mochiHead.attach(SERVO_PIN, 1000, 2000);
  leftPwm.attachPin(ENA, 1000, 8);     // 1 kHz, values 0 to 255
  rightPwm.attachPin(ENB, 1000, 8);
  stopMotors();

  analogReadResolution(12);
  analogSetPinAttenuation(MIC_PIN, ADC_11db);

  randomSeed(esp_random());

  Serial.println("Put MOCHI on the floor and stay quiet for a moment...");
  look(HEAD_FRONT, 2500);

  // Learn how noisy the room is
  startImu();
  long total = 0;
  for (int i = 0; i < 100; i++) total += readSound();
  noiseFloor = total / 100.0;
  Serial.printf("Room noise: %d\n", (int)noiseFloor);

  if (steadyDistance() == -1)
    Serial.println("WARNING: no answer from the ultrasonic, MOCHI won't drive forward");

  loadLessons();
  Serial.println("What I know:");
  bool missing = !knowsClap;
  for (int w = 0; w < WORDS; w++) {
    Serial.printf("  %s: %s\n", wordName[w], wordLimit[w] > 0 ? "yes" : "NOT YET");
    if (wordLimit[w] <= 0) missing = true;
  }
  Serial.printf("  your clap: %s\n", knowsClap ? "yes" : "NOT YET");
  if (missing) Serial.println("Hold the BOOT button until the tune to teach me the rest.");

  Serial.println("To hear my voice, type n (name), h (happy), s (sad) or c (crying) and press Enter.");
  Serial.println("MOCHI is awake!");
  helloSound();
  lookAround(600);
  beHappy();

  lastAttention = millis();
  nextIdleAction = millis() + 8000;
}

void loop() {
  if (carried) {
    cryUntilPutDown();
    justMadeNoise = true;
    nextIdleAction = millis() + 8000;
    return;
  }

  updateMood();

  while (Serial.available()) {
    char key = Serial.read();
    if (key == 'n') sayMyName();
    if (key == 'h') sayMyMood(true);
    if (key == 's') sayMyMood(false);
    if (key == 'c') { ringAlarm(); cryLoudly(); crazySound(); siren(); look(HEAD_FRONT, 300); }
    justMadeNoise = true;
  }

  if (digitalRead(BOOT_BUTTON) == LOW) {
    teachEverything();
    gotAttention();
    asleep = false;
    justMadeNoise = true;
    return;
  }

  // After moving or making sounds, wait for the servo and motors to go quiet
  // The tiny beep means "I'm listening now"
  if (justMadeNoise) {
    delay(200);
    if (!asleep) beep(PINK_BUZZER, 20);
    delay(300);
  }
  justMadeNoise = false;

  Heard heard = listenFor(2000);
  if (carried) return;
  if (heard != NOTHING) {
    reactToSound(heard);
    nextIdleAction = millis() + 8000;
    justMadeNoise = true;
    return;
  }

  if (asleep) {
    int d = steadyDistance();
    if (d != -1 && sleepDistance != -1 && d < 60 && sleepDistance - d > 15) {
      justMadeNoise = true;
      wakeUp();                       // someone came close
    } else if (millis() > nextSnore) {
      snoreSound();
      justMadeNoise = true;
      nextSnore = millis() + 8000;
    }
    return;
  }

  if (staying) return;

  if (reactToDistance()) {
    justMadeNoise = true;
    nextIdleAction = millis() + 6000;
    return;
  }

  unsigned long alone = millis() - lastAttention;
  if (alone > SLEEP_AFTER) {
    justMadeNoise = true;
    fallAsleep();
  } else if (alone > LONELY_AFTER && !wasLonely) {
    wasLonely = true;
    justMadeNoise = true;
    beLonely();
  } else if (millis() > nextIdleAction) {
    justMadeNoise = true;
    idleAction();
    nextIdleAction = millis() + random(8000, 15000);
  }
}

// ============================================================
//  The recorded voices: one letter is one moment of sound
// ============================================================
const char VOICE_NAME[] =
  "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"
  "UUUUUUUUUUUUUUUUUUUUUUUUUUUUUUUUUUUUUUUUUUUUUUUUUUUUUUUUUUUUUUUUUUUUUUUUUUUUUUUUUUUUUUUUUUUUUUUUUUUUUUUUUUUUUU"
  "UUUUUUUUUUUVUVUVUVUVUVUUVUcUVSXTUSXOaOXUTVUXMfLXaIhPVeKaYKeRSUYQXQUbOVYRZTUYUTYSVXQaRXVSXWRVXPaTNlChNUYRYWPfRZ"
  "TRhGcVKhHaMaPXeLhRWZXRWSTVMXTObRUbRVbSWWWVQVVTQbSLiMVUZTPhLXZSSaNbTRXVRVXOcWOdLfQRbQXTQdLcNfNVaPYQWVXMbXNeQXXK"
  "hQLhNSZQUYXQbVMdQaPYXRVRcQOaYPVZSVVRcLaSZTPcSOeQOmIQlDcaOUbUMgNRhLUbQRdRPeXFfaKTdTOcVNcVRWRXbFiTLabIbWXNWjERlN"
  "LjSLkOMlLUReOPiLSbVMgQPkFTiMOeTSQdSRWdOWWOeNReSOeSMfPTXUWSUcRRZWYNWXVLgNPfTHgbKZaRMgSPUZXMVXUPUiJUlHShPMfVNTeM"
  "TVbOXXUZPYaKRnBUkMOgVIcXWNRfUHVmNJkQSWZXJiWEeZHZdKUdMYYMbYQUeRLiPMiRKgXFcaJYXURVZSRaXRQfTPYSYQVYQXWQYXSTXWRWUZ"
  "MYaLZWPWWUUUYRVVWTTYVSUVVQZUPaWTSWaPSdTTXWQVUUTUYVTVYSSVVQTWUYYVTWUMWRMURRVSaYZbkbRyWHwY5gf1Ip57rFAkVFejMboRai"
  "VZWXURSSQNTSLUUOWWUWZXWYYWVXVSTWORYMQYQRYXSZdUfWeeLkbDae8Gn96rECjUHdjNclSebZcQZWORWNLXPLXRQWVVXYXYXYXWWVSUULWT"
  "IZVKYbRTnRYlTiTaiFTgG5kO0qO5hXJXkSYjWgVbgLaaMPYOJYONVQUTVXXWZaVYYVUWTRUPVPOaNQcWOeiIleRfVeQObRAPk0Sl0WdOPfbTfZ"
  "hVWnMVdQNWSJUPQSPXRUYWWYaVYZWTWWMXROTOWORaVPdmCojJiaZOVZMEQi0af0bZQPfbWbbnLelJaZROVQOQPVKTYOXXWXYYXYXWTWUMZPMX"
  "QRRYUVUgbHxTOnWTQcONEdO0vFEeTSSfaZTpZKsSSYVSOTSPLYPMZRUWWXXXYYWWWTXOUXIWUORXVSZYiImjFmbSPbSMITb0lT6eUTQebZUkhI"
  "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";

const char VOICE_HAPPY[] =
  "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";

const char VOICE_SAD[] =
  "UUUUUUUUUUUUUUUUUUUUUUUUUUUUUUUUUUUUUUUUUUUUUUUUUUUUUUUUUUUUUUUUUVUVUVUVUVUVUWSaYRTYVUVTRVVSXWVRPYUYXSPaLZWRYR"
  "TZPRcQXZNaQYWRYYTXTUVOYUPbTaVQXXRWXWSPTWSUWXWPZVSZPWYVRUTYUXSTVQVVZXSSWaVOcSUVPYVTVSZPYXSUYSRTWWZSSUWRWTZaPTLb"
  "VSeOXSQeVXTPPeWPaSTSUXTYSTWUUSXVSUWTZWTTTUWUaRTUUTVVbXTTPUUVYTUWUSUVZUUWPXZUVUVTVUVSZNUZRYSWbRUVQUUXURXWUSVUaT"
  "SaRSVSYaROUVWTaUTYWSSVWWRTMZVVWRWXaRUWaRPQXVTZXVQVVbTPZRWXNbTVZQZSURUTWUVUQcTaSQVUZRTVXRTVZWRaTRTRYVUYTWWRXTUR"
  "bTWPXVXWTTVWSUURZUTTYUUVUZSSYTVWTTTTVUZUUVTVZTUVSVVXQVXSWWUTSVXRXWTWRZSUUVSYUUXTUUXWSXVTWRUTSZTYQTVWWScTTSUWUU"
  "WSRXVUXTWUSWSXUVUVTVVUUUSZUUWSXWTVUXSUZVTTUTWTYTTUVTVUYYUUSRWTXWTVWTTVVYTVVRWYUVUUUUVUTWUPbSWVTYYRWTRUVWTSXWVS"
  "VUYWRaTRVUTbVPRVVUVaTUYVSSWVXQUNWYSYRUWZWQWWZORPZTUZXVQVVaWNYVRbOTbQaUSYSURUUVVUWPaVVYMWSZUTTXUSUVZVSZVPWPZUWU"
  "YPcPXUVRUaSWPXVWXTTUWTSVRVYSTUYTVVVZRSYUUXTUTTUUXXTVUSXYTUVRWUYRUYSVWVTTSYUTYUVVRaQVTWRYUTXUTUVYTVXTVVRVRUYTZQ"
  "UVVXSbVSUSXUVWWPVWVUYSXSTVSXUVTVTVVVTVRXXRXTTZUUUVWUUXUTVUTWSYUVSXPbPZUUQTUVXSWVWXTSXRYUWTTRXYSWTWTUXTXQWYRXWR"
  "UXRXSVTWUYRbPZVPYUQZUQZQYTUVaQUWTUWRXXQYRWXTTXUUUUVWXUSWUUUTUVUWXTSWaQWVPbQXTTXVTWVVXTTWUPaQaQWUTYUQUYXUUSWTUb"
  "SSXRSYWXTSUSUTVUXXUVVVTWXSUXOMRYWUfXcfQAGhcNdlprS30VQ09UnkmhXihLGPbUVaTWWSMQWSSXWUUWVVYVVVUTTUUWXUVVUTWXRVXOOT"
  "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"
  "VWWWVUTSSTVUWYWWUTQTWPUYaccWIWZOLGQbwdHcnlWB19mO4ASimlTWukXNONRXLNXaYXXSTWRRTVUWXVVVUTUUVVWVVVUTTTUVVVWWVVUTTV"
  "UUXWVVUTPXURWXZcdRFZXPLHQeydHcnmY804iR39PilmYTspZQNRPXNJUZXVWWSXURTUUUWWUVVUUUVVWVVVVUTTTUVVVVWVVVUUUVUUWVUVUT"
  "QXVTWVVYbVIRZRUMQVqrPPeggN70JiG7EWikiVYumYRRTQVNJSXVUVXTWWSTUVUVWUVWUUUVUUVVVVVUUUUUUUVVWVVVVVUUUVVUWWTVUURUYS"
  "WWUVaaNGXVWWOSbymLReedH40OiD7FYijiVYwoZTSWRVOIQWUSTXUVYTTUVUUWVUVVUUUVUVVVVVVUUUUUUUUVVVVVVUVUUUUVUVWUUVUUSXVU"
  "XUSVZWLNYUaWRUfvcLTaaYE62UdCAIahhfVZunZUUZSUQJPVTRRVVTXUUVVVUVVUVVUUVVUUVUVVVVUUVUVUUUVVVUVUUVUUUVVUVVTVVVSTXT"
  "VWSRWaVKSZWfWTUlwXJSWaVA32YaAAKdhgeVcvmZVXbUUQKPUSPPUUSWUTUWVUVWVVVUUVVUUVVVVVVVVVUUVUVUVVVVUUVUUUVVUVWUUVVUUU"
  "UUVVVVVVVVVVWWVVVVWVTSTSRQPQSSRRUVXXXYaaZYYXXWVUUUUTTTUTTTUUUUUUVVVVVVVUUUUVVVVVVVUUUUUUVVVVVVVUUUUUUUVVVVVVUU"
  "UUUUUVVVVVVVVVVWWVVVWWUSSSRQPPRSQQTVWXXYaaZYYYXWVUUUUTTTTTTTUUUUUUVVVVVVVUUUUVVVVVVVUUUUUUVVVVVVVUUUUUUVVVVVVV"
  "UUUUUUVVVVVVVVVVWWVVVWVTSSSRQOPSSQRUWXXXZaaZYYYXWVUUUUTTTTTTUUUUUUVVVVVVVUUUVVVUVVVVVTTTUVXWWUJaZUUUVUUVUTUVVX"
  "XUUJVfXRTVUTbTNeWRUYUTTUVRSTVURQUUWVVXYTPbZVZXRUTXUWWU";
