#include <Arduino.h>
// Obstacle avoidance + PWM + median filter + confirmation counter

// --- Motors ---
#define EN1 25
#define IN1 26
#define IN2 27
#define EN2 32
#define IN3 33
#define IN4 13

// --- PWM ---
#define PWM_FREQ 1000
#define PWM_RES 8
#define PWM_CH1 0
#define PWM_CH2 1
#define SPEED 180

// --- HC-SR04 ---
#define TRIG 5
#define ECHO 18

// --- Tuning ---
#define STOP_DIST_CM 20
#define REVERSE_MS 800
#define TURN_MS 600
#define FORWARD_MS 100
#define CONFIRM_COUNT 2  // consecutive obstacle reads required to act
#define MEDIAN_SAMPLES 3 // odd numbers only (3 or 5)

// Forward declarations
float readDistanceCm();
float readDistanceMedian();
void motorsStop();
void driveForward();
void driveReverse();
void spinTurnLeft();
void setSpeed(int duty);

int obstacleCount = 0; // how many times in a row obstacle was detected

void setup()
{
    Serial.begin(115200);
    delay(300);

    pinMode(IN1, OUTPUT);
    pinMode(IN2, OUTPUT);
    pinMode(IN3, OUTPUT);
    pinMode(IN4, OUTPUT);

    ledcSetup(PWM_CH1, PWM_FREQ, PWM_RES);
    ledcSetup(PWM_CH2, PWM_FREQ, PWM_RES);
    ledcAttachPin(EN1, PWM_CH1);
    ledcAttachPin(EN2, PWM_CH2);
    setSpeed(SPEED);
    motorsStop();

    pinMode(TRIG, OUTPUT);
    pinMode(ECHO, INPUT);
    digitalWrite(TRIG, LOW);

    Serial.printf("start — speed=%d/%d dist_thresh=%dcm confirm=%d\n",
                  SPEED, 255, STOP_DIST_CM, CONFIRM_COUNT);
    delay(500);
}

void setSpeed(int duty)
{
    ledcWrite(PWM_CH1, duty);
    ledcWrite(PWM_CH2, duty);
}

float readDistanceCm()
{
    digitalWrite(TRIG, LOW);
    delayMicroseconds(2);
    digitalWrite(TRIG, HIGH);
    delayMicroseconds(10);
    digitalWrite(TRIG, LOW);
    long us = pulseIn(ECHO, HIGH, 30000);
    if (us == 0)
        return -1;
    return us * 0.0343f / 2.0f;
}

float readDistanceMedian()
{
    float vals[MEDIAN_SAMPLES];
    int n = 0;
    for (int i = 0; i < MEDIAN_SAMPLES; i++)
    {
        float d = readDistanceCm();
        if (d > 0)
            vals[n++] = d; // ignore -1 (no echo)
        delay(10);         // small gap between samples
    }
    if (n == 0)
        return -1; // all samples failed -> treat as obstacle
    // insertion sort (n is 1..3)
    for (int i = 0; i < n - 1; i++)
        for (int j = i + 1; j < n; j++)
            if (vals[j] < vals[i])
            {
                float t = vals[i];
                vals[i] = vals[j];
                vals[j] = t;
            }
    return vals[n / 2]; // middle = median
}

void motorsStop()
{
    digitalWrite(IN1, LOW);
    digitalWrite(IN2, LOW);
    digitalWrite(IN3, LOW);
    digitalWrite(IN4, LOW);
}

void driveForward()
{
    digitalWrite(IN1, HIGH);
    digitalWrite(IN2, LOW);
    digitalWrite(IN3, HIGH);
    digitalWrite(IN4, LOW);
}

void driveReverse()
{
    digitalWrite(IN1, LOW);
    digitalWrite(IN2, HIGH);
    digitalWrite(IN3, LOW);
    digitalWrite(IN4, HIGH);
}

void spinTurnLeft()
{
    digitalWrite(IN1, LOW);
    digitalWrite(IN2, HIGH);
    digitalWrite(IN3, HIGH);
    digitalWrite(IN4, LOW);
}

void loop()
{
    float d = readDistanceMedian();
    bool obstacle = (d < 0 || d < STOP_DIST_CM);

    if (obstacle)
        obstacleCount++;
    else
        obstacleCount = 0;

    Serial.printf("dist=%.1f  obstacle=%d  count=%d\n", d, obstacle, obstacleCount);

    if (obstacleCount >= CONFIRM_COUNT)
    {
        Serial.println("  -> act: stop/reverse/turn");
        obstacleCount = 0;

        motorsStop();
        delay(150);
        driveReverse();
        delay(REVERSE_MS);
        motorsStop();
        delay(100);
        spinTurnLeft();
        delay(TURN_MS);
        motorsStop();
    }
    else
    {
        driveForward();
        delay(FORWARD_MS);
    }
}