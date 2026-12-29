// ============================================================
//  MOCHI - interactive robot pet (ESP32)
//  Moves, looks around, hears claps and voices, makes sounds.
//
//  Library needed: ESP32Servo (Arduino Library Manager)
//
//  Say "Mochi"  = it comes to you   (teach it your voice first!)
//  1 or 2 claps = dance
//  3 claps      = stay still (clap or say its name to continue)
//
//  TEACH THE NAME: hold the BOOT button until it beeps, then say
//  "Mochi" once after each beep, 5 times. It remembers after power off.
//
//  Use it on the FLOOR. It cannot see table edges or behind it.
// ============================================================

#include <ESP32Servo.h>
#include <Preferences.h>

// ---------- Settings you may want to change ----------
const bool MOTORS_ON = true;     // false = test sounds, head and mic only

const int SPEED_SLOW   = 150;    // 0 to 255 (too low = motors only hum)
const int SPEED_NORMAL = 180;
const int SPEED_FAST   = 220;
const int TURN_MS      = 450;    // time for about a quarter turn

const int SOUND_THRESHOLD = 300;   // smallest sound it notices
const int CLAP_THRESHOLD  = 900;   // a clap must reach this
const int LOUD_THRESHOLD  = 1800;  // a long sound above this is a shout

// How easily it accepts a word as its name.
// Answers to other words? Lower it (1.1).  Ignores you? Raise it (1.6).
const float NAME_TOLERANCE = 1.35;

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

const int BOOT_BUTTON = 0;    // already on the ESP32 board

const int BLUE_BUZZER  = 19;   // passive: plays melodies
const int PINK_BUZZER  = 18;   // active: on / off
const int BLACK_BUZZER = 23;   // active: on / off

// ---------- Head positions ----------
const int HEAD_LEFT = 30, HEAD_FRONT = 90, HEAD_RIGHT = 150;

// ---------- Things it can hear ----------
enum Heard { NOTHING, ONE_CLAP, TWO_CLAPS, THREE_CLAPS, NAME, VOICE, SHOUT };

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
const int EXAMPLES = 5;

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

// ---------- Internal state ----------
Servo mochiHead;
ESP32PWM leftPwm;    // from ESP32Servo, so motors and servo don't share a timer
ESP32PWM rightPwm;

bool asleep  = false;
bool staying = false;
bool wasLonely = false;
bool justMadeNoise = true;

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
//  Motors
// ============================================================
void drive(int left, int right) {
  if (!MOTORS_ON) { left = 0; right = 0; }

  digitalWrite(IN1, left > 0 ? HIGH : LOW);
  digitalWrite(IN2, left < 0 ? HIGH : LOW);
  digitalWrite(IN3, right > 0 ? HIGH : LOW);
  digitalWrite(IN4, right < 0 ? HIGH : LOW);

  leftPwm.write(abs(left));
  rightPwm.write(abs(right));
}

void stopMotors() { drive(0, 0); }

// Run for a short time, then stop
void moveFor(int left, int right, int ms) {
  drive(left, right);
  delay(ms);
  stopMotors();
  delay(120);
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
  mochiHead.write(angle);
  delay(holdMs);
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
  int d = steadyDistance();
  if (d < STOP_DISTANCE) return false;   // blocked, or sensor not answering

  int missed = 0;
  unsigned long start = millis();
  drive(speed, speed);

  while (millis() - start < (unsigned long)ms) {
    d = readDistance();
    if (d == -1) missed++;
    else missed = 0;

    if (missed >= 3 || (d != -1 && d < STOP_DISTANCE)) {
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
  digitalWrite(buzzer, HIGH);
  delay(ms);
  digitalWrite(buzzer, LOW);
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

  while (true) {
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

  // 150 ms of quiet ends the sound ("Mo-chi" has a tiny gap inside)
  while (millis() - lastLoud < 150 && audioCount + WINDOW <= MAX_AUDIO) {
    level = readSound();
    keepWindow(recentIndex);
    if (level > trigger) { lastLoud = millis(); loudEnd = audioCount; }
    if (level > soundPeak) soundPeak = level;
  }
  soundLength = lastLoud - soundStart;
  audioCount = min(loudEnd + 3 * WINDOW, audioCount);
  noiseFloor = min(noiseFloor * 1.05f + 2.0f, 600.0f);   // get used to steady noise
  return true;
}

// ============================================================
//  Knowing its name
//  Turns a sound into a small "voice picture" (MFCC) and compares it
//  with the ones you taught it, allowing faster or slower speech (DTW).
// ============================================================
VoicePicture taught[EXAMPLES];
VoicePicture heardWord;
float nameLimit = 0;          // 0 = name not taught yet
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
float differenceFromName(const VoicePicture &word, int skip) {
  float best = 1e9, second = 1e9;
  for (int i = 0; i < EXAMPLES; i++) {
    if (i == skip) continue;
    float d = difference(word, taught[i]);
    if (d < best) { second = best; best = d; }
    else if (d < second) second = d;
  }
  return (best + second) / 2;
}

bool isMyName() {
  if (nameLimit <= 0) return false;
  makePicture(heardWord);
  float d = differenceFromName(heardWord, -1);
  Serial.printf("Name check: %.1f (must be under %.1f)\n", d, nameLimit * NAME_TOLERANCE);
  return d < nameLimit * NAME_TOLERANCE;
}

void loadName() {
  storage.begin("mochi", false);
  if (storage.getBytesLength("voice") == sizeof(taught)) {
    storage.getBytes("voice", taught, sizeof(taught));
    nameLimit = storage.getFloat("limit", 0);
  }
}

void teachName() {
  Serial.println("TEACHING: say \"Mochi\" once after each beep");
  stopMotors();
  nameLimit = 0;
  note(1000, 100); note(1500, 100); note(2000, 150);
  while (digitalRead(BOOT_BUTTON) == LOW) delay(10);
  delay(800);

  for (int i = 0; i < EXAMPLES; ) {
    beep(PINK_BUZZER, 60);
    note(1500, 80);
    delay(350);
    if (!captureSound(6000) || soundLength < 200 || soundLength > 1000) {
      Serial.println("I didn't hear one clear word, try again");
      note(400, 200);
      delay(600);
      continue;
    }
    makePicture(taught[i]);
    i++;
    Serial.printf("Got example %d of %d\n", i, EXAMPLES);
    delay(500);
  }

  // How much do your own examples differ from each other?
  float total = 0, worst = 0;
  for (int i = 0; i < EXAMPLES; i++) {
    float d = differenceFromName(taught[i], i);
    total += d;
    worst = max(worst, d);
  }
  float average = total / EXAMPLES;
  Serial.printf("Difference between examples: average %.1f, worst %.1f\n", average, worst);

  if (worst > average * 1.6 || worst > 60) {
    Serial.println("One example was very different. Hold BOOT and teach me again.");
    loadName();               // go back to the old name, if there was one
    sadSound();
    return;
  }
  nameLimit = average;
  storage.putBytes("voice", taught, sizeof(taught));
  storage.putFloat("limit", nameLimit);
  Serial.println("I know my name now!");
  finishSound();
}

// ============================================================
//  Understanding a sound
//  Short and sharp = clap.  Long = its name, a voice or a shout.
// ============================================================
Heard listenFor(unsigned long ms) {
  int claps = 0;
  unsigned long lastClap = 0;

  while (claps < 3) {
    unsigned long wait = ms;
    if (claps > 0) {
      unsigned long passed = millis() - lastClap;
      if (passed > 650) break;
      wait = 650 - passed;
    }
    if (!captureSound(wait)) break;

    Serial.printf("Sound: peak %d, length %lu ms\n", soundPeak, soundLength);

    if (soundLength < 180) {
      if (soundPeak >= CLAP_THRESHOLD) {
        claps++;
        lastClap = millis();
      } else if (claps == 0) {
        return NOTHING;
      }
    } else if (claps == 0) {
      if (isMyName()) return NAME;
      return soundPeak >= LOUD_THRESHOLD ? SHOUT : VOICE;
    }
  }

  if (claps == 0) return NOTHING;
  if (claps == 1) return ONE_CLAP;
  if (claps == 2) return TWO_CLAPS;
  return THREE_CLAPS;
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
  feel(happiness, -5);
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

void dance() {
  Serial.println("MOCHI: dance time!");
  excitedSound();
  wiggle(3);
  look(HEAD_LEFT, 250);
  turnRight(TURN_MS * 2);
  playfulSound();
  look(HEAD_RIGHT, 250);
  turnLeft(TURN_MS * 2);
  look(HEAD_FRONT, 300);
  if (goForward(SPEED_NORMAL, 300)) backUp(SPEED_NORMAL, 300);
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
    beHappy();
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
  else if (r < 90 && happiness > 80)   dance();
  // otherwise it just rests

  // The view changed, so the old distance means nothing now
  lastDistance = -1;
  sameThingCount = 0;
}

// ============================================================
//  Reactions
// ============================================================
void reactToSound(Heard heard) {
  gotAttention();

  if (asleep) {
    wakeUp();
    if (heard != NAME) return;
  }

  if (staying) {                      // claps or its name end "stay"
    if (heard == ONE_CLAP || heard == TWO_CLAPS || heard == NAME) staying = false;
    else return;
  }

  switch (heard) {
    case NAME:
      feel(happiness, 10);
      feel(fear, -20);
      comeToMe();
      break;
    case ONE_CLAP:
    case TWO_CLAPS:
      dance();
      break;
    case THREE_CLAPS:
      Serial.println("MOCHI: staying here");
      stopMotors();
      note(1000, 80);
      note(700, 120);
      staying = true;
      break;
    case SHOUT:
      beScared();
      break;
    case VOICE:
      feel(curiosity, 10);
      beCurious();
      break;
    default:
      break;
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
  long total = 0;
  for (int i = 0; i < 100; i++) total += readSound();
  noiseFloor = total / 100.0;
  Serial.printf("Room noise: %d\n", (int)noiseFloor);

  if (steadyDistance() == -1)
    Serial.println("WARNING: no answer from the ultrasonic, MOCHI won't drive forward");

  loadName();
  if (nameLimit <= 0)
    Serial.println("I don't know my name yet. Hold the BOOT button to teach me.");

  Serial.println("MOCHI is awake!");
  helloSound();
  lookAround(600);
  beHappy();

  lastAttention = millis();
  nextIdleAction = millis() + 4000;
}

void loop() {
  updateMood();

  if (digitalRead(BOOT_BUTTON) == LOW) {
    teachName();
    gotAttention();
    asleep = false;
    justMadeNoise = true;
    return;
  }

  // After moving or making sounds, wait for the servo and motors to go quiet
  if (justMadeNoise) delay(300);
  justMadeNoise = false;

  Heard heard = listenFor(1500);
  if (heard != NOTHING) {
    reactToSound(heard);
    nextIdleAction = millis() + 4000;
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
    nextIdleAction = millis() + 3000;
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
    nextIdleAction = millis() + random(3000, 7000);
  }
}
