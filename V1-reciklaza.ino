#include <Wire.h>
#include <LiquidCrystal_I2C.h>
#include <AccelStepper.h>
#include <thermistor.h>

// === LCD ===
LiquidCrystal_I2C lcd(0x27, 16, 2);

// === THERMISTOR ===
thermistor therm1(A0, 0); // TEMP_SENSOR_0

// === PIN ASSIGNMENTS ===
const int pinHeater       = 5;
const int pinStepperStep  = 3;
const int pinStepperDir   = 4;
const int pinStepperEn    = 2;
const int pinButtonUp     = 7;
const int pinButtonDown   = 10;
const int pinButtonSelect = 11;

// === STEPPER SETUP ===
AccelStepper stepper(AccelStepper::DRIVER, pinStepperStep, pinStepperDir);

// === CONSTANTS ===
const unsigned long holdDelay = 1000;
const unsigned long repeatRate = 200;
const int microsteps = 16;
const int stepsPerRevolution = 200;
const int maxPWM = 255;
const float TEMP_DISCONNECTED = -20;
const float TEMP_MAX = 280.0;
const float TEMP_MIN = 10.0;
const unsigned long MAX_HEATER_ON_TIME = 9000000;
const float PID_SWITCH_THRESHOLD = 10.0;

// === MENU ===
enum MenuItem
{
    MENU_SPEED,
    MENU_TEMP,
    MENU_COUNT
};

// === VARIABLES ===
bool editing = false;
MenuItem currentMenu = MENU_SPEED;

float setTemp = 200;
float targetRPM = 2.0f;
const float minRPM = 0.2f;
const float maxRPM = 4.0f;

unsigned long buttonHoldStartUp = 0;
unsigned long buttonHoldStartDown = 0;
bool isHoldingUp = false;
bool isHoldingDown = false;
unsigned long lastRepeatUp = 0;
unsigned long lastRepeatDown = 0;

// PID variables
float PID_error = 0;
float previous_error = 0;
float PID_value = 0;
float elapsedTime, Time, timePrev;
int kp = 100, ki = 2, kd = 50;

float PID_p = 0, PID_i = 0, PID_d = 0;

// Safety state
bool heaterEnabled = true;
unsigned long heaterFullOnStart = 0;

// Stepper control
int maxSpeed = 1000;
int rotatingSpeed = 0;
bool stepperEnabled = true;

void setup()
{
    Serial.begin(9600);
    pinMode(pinHeater, OUTPUT);
    pinMode(pinStepperEn, OUTPUT);
    digitalWrite(pinStepperEn, LOW);

    pinMode(pinButtonUp, INPUT_PULLUP);
    pinMode(pinButtonDown, INPUT_PULLUP);
    pinMode(pinButtonSelect, INPUT_PULLUP);

    stepper.setMaxSpeed(maxSpeed);
    stepper.setAcceleration(1000);

    // Set PWM frequency for pin 5
    TCCR0B = TCCR0B & B11111000 | B00000010;

    // Timer1 setup
    TCCR1A = 0;
    TCCR1B = 0;
    TCCR1A |= B00000010;
    OCR1A = 2000;
    TIMSK1 |= (1 << OCIE1A);
    TCNT1 = 0;
    TCCR1B |= (1 << WGM12);
    TCCR1B |= (1 << CS11);

    lcd.init();
    lcd.backlight();
    lcd.clear();
    lcd.setCursor(0, 0);
    lcd.print("Filament Ready");
    delay(2000);
    lcd.clear();

    Time = millis();
}

void loop()
{
    static bool lastBT1 = HIGH, lastBT2 = HIGH, lastBT3 = HIGH;
    static unsigned long lastDisplayUpdate = 0;

    bool curBT1 = digitalRead(pinButtonUp);
    bool curBT2 = digitalRead(pinButtonDown);
    bool curBT3 = digitalRead(pinButtonSelect);

    if (lastBT3 == HIGH && curBT3 == LOW)
    {
        editing = !editing;
    }

    // Button handling
    if (curBT1 == LOW)
    {
        if (!isHoldingUp)
        {
            if (lastBT1 == HIGH && editing && currentMenu == MENU_SPEED)
            {
                targetRPM = min(targetRPM + 0.2f, maxRPM);
            }
            buttonHoldStartUp = millis();
            isHoldingUp = true;
        }
        else if (millis() - buttonHoldStartUp >= holdDelay && millis() - lastRepeatUp >= repeatRate)
        {
            lastRepeatUp = millis();
            if (editing && currentMenu == MENU_SPEED)
            {
                targetRPM = min(targetRPM + 0.2f, maxRPM);
            }
        }
    }
    else
    {
        isHoldingUp = false;
    }

    if (curBT2 == LOW)
    {
        if (!isHoldingDown)
        {
            if (lastBT2 == HIGH && editing && currentMenu == MENU_SPEED)
            {
                targetRPM = max(targetRPM - 0.2f, minRPM);
            }
            buttonHoldStartDown = millis();
            isHoldingDown = true;
        }
        else if (millis() - buttonHoldStartDown >= holdDelay && millis() - lastRepeatDown >= repeatRate)
        {
            lastRepeatDown = millis();
            if (editing && currentMenu == MENU_SPEED)
            {
                targetRPM = max(targetRPM - 0.2f, minRPM);
            }
        }
    }
    else
    {
        isHoldingDown = false;
    }

    if (!editing)
    {
        if (lastBT1 == HIGH && curBT1 == LOW)
        {
            currentMenu = (MenuItem)((currentMenu - 1 + MENU_COUNT) % MENU_COUNT);
        }
        if (lastBT2 == HIGH && curBT2 == LOW)
        {
            currentMenu = (MenuItem)((currentMenu + 1) % MENU_COUNT);
        }
    }

    if (editing && currentMenu == MENU_TEMP)
    {
        if (lastBT1 == HIGH && curBT1 == LOW && setTemp < TEMP_MAX)
        {
            setTemp += 2;
        }
        if (lastBT2 == HIGH && curBT2 == LOW && setTemp > 0)
        {
            setTemp -= 2;
        }
    }

    lastBT1 = curBT1;
    lastBT2 = curBT2;
    lastBT3 = curBT3;

    // === READ TEMPERATURE ===
    float currentTemp = therm1.analog2temp();

    // === SAFETY: CHECK FOR THERMISTOR FAILURE ===
    if (currentTemp < TEMP_DISCONNECTED || currentTemp > TEMP_MAX)
    {
        analogWrite(pinHeater, 0);
        heaterEnabled = false;
        lcd.clear();
        lcd.setCursor(0, 0);
        lcd.print("THERMISTOR FAIL");
        lcd.setCursor(0, 1);
        lcd.print("SHUTTING DOWN");
        while (true);
    }

    // === IMPROVED HEATER CONTROL ===
    if (heaterEnabled && setTemp > 0)
    {
        elapsedTime = (millis() - timePrev) / 1000.0;
        timePrev = millis();

        PID_error = setTemp - currentTemp;

        if (PID_error > PID_SWITCH_THRESHOLD)
        {
            PID_value = maxPWM;
            PID_i = 0;
        }
        else
        {
            PID_p = kp * PID_error;
            PID_i += ki * PID_error * elapsedTime;
            PID_d = kd * (PID_error - previous_error) / elapsedTime;
            PID_i = constrain(PID_i, -maxPWM, maxPWM);
            PID_value = PID_p + PID_i + PID_d;
            PID_value = constrain(PID_value, 0, maxPWM);
        }

        analogWrite(pinHeater, (int)PID_value);
        previous_error = PID_error;
    }
    else
    {
        analogWrite(pinHeater, 0);
    }

    // === STEP SPEED ===
    if (targetRPM > 0)
    {
        rotatingSpeed = (targetRPM * stepsPerRevolution * microsteps) / 60.0;
        rotatingSpeed = constrain(rotatingSpeed, 1, maxSpeed);
        stepper.setSpeed(rotatingSpeed);
        digitalWrite(pinStepperEn, LOW);
        stepperEnabled = true;
    }
    else
    {
        stepper.setSpeed(0);
        digitalWrite(pinStepperEn, HIGH);
        stepperEnabled = false;
    }

    // === LCD (reduced flicker) ===
    if (millis() - lastDisplayUpdate > 200)
    {
        lastDisplayUpdate = millis();
        lcd.setCursor(0, 0);
        lcd.print((currentMenu == MENU_SPEED) ? (editing ? "[S]" : ">S") : " S");
        lcd.print(" ");
        lcd.print(targetRPM, 1);
        lcd.print("RPM   ");

        lcd.setCursor(0, 1);
        lcd.print((currentMenu == MENU_TEMP) ? (editing ? "[T]" : ">T") : " T");
        lcd.print(" ");
        lcd.print((int)currentTemp);
        lcd.print("/");
        lcd.print((int)setTemp);
        lcd.print("C   ");
    }
}

ISR(TIMER1_COMPA_vect)
{
    TCNT1 = 0;
    if (stepperEnabled)
    {
        stepper.runSpeed();
    }
}
