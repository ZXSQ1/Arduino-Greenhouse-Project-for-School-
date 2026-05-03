// ON 5V 2A POWER SUPPLY

#define PH_PIN A0
#define MOISTURE_PIN A1
#define DHT_PIN 2
#define DHT_TYPE 11
#define WATER_PUMP 3
#define ACID_PUMP 4
#define BASE_PUMP 5
#define FAN_PIN 6
#define SERVO_PIN 9

#include "DHT.h"
#include "Servo.h"
#include <math.h>

float refVoltage = 0.0;

// PLANT CHARACTERISTICS
const float ph_plantUpperBound = 8.0;
const float ph_plantLowerBound = 7.0;
const float dht_plantLowerBound = 60.0;
const float dht_plantUpperBound = 70.0;
const float moisture_plantLowerBound = 20.0;
const float moisture_plantUpperBound = 40.0;
const float temp_plantLowerBoundC = 20.0;
const float temp_plantUpperBoundC = 30.0;

// PH VARIABLES & CONSTANTS
const unsigned long ph_testDuration = 7 * 1000;
const float ph_calibrationConstant = 21.34;

unsigned long ph_lastTest = 0;
float ph_lastValue = 0.0;
float ph_currValue = 0.0;
bool ph_accurate = false;

// HUMIDITY/TEMPERATURE VARIABLES & CONSTANTS
const unsigned long dht_testDuration = 7 * 1000;
int dht_lastTest = 0;
float dht_lastValue = 0.0;
float dht_currValue = 0.0;
bool dht_accurate = false;
float temperature_currValue = 0.0;

DHT dhtObj(DHT_PIN, DHT_TYPE);

// SERVO
Servo servo;
const int servo_onAngle = 90;
const int servo_offAngle = 0;

// MOISTURE VARIABLES & CONSTANTS
const unsigned long moisture_testDuration = 20 * 1000;
unsigned long moisture_lastTest = 0;
unsigned long moisture_dryValue = 834;
unsigned long moisture_wetValue = 248;
float moisture_lastValue = 0.0;
float moisture_currValue = 0.0;
bool moisture_accurate = false;

// PRINT INTERVALS
const unsigned long printDuration = 2000;
unsigned long lastPrint = 0;

// STATES
bool waterPumpOn = false;
bool acidPumpOn = false;
bool basePumpOn = false;
bool fanOn = false;
bool servoOn = false;

// TIME CALCULATION
const float pumpRiseTime = 0.065371;
const float pumpFlowRateLS = (0.119262 - 0.082566) / (6.229 - 4.991);

// ph
const float soilDepthCM = 3.8;
const float soilVolumeM3 = (28 * 0.01) * (19 * 0.01) * (soilDepthCM * 0.01);
const float soilVolumeL = soilVolumeM3 * 1000;
const float bufferingConstant = 0.04; // theoretical approximate
const float acidMolarMass = 192.1;
const float baseMolarMass = 56.1;
const float acidConstant = acidMolarMass / 3;
const float baseConstant = baseMolarMass;
const float acidMolarity = 0.05;
const float baseMolarity = 0.05;

// humidity
const float humidityOut = 29;
const float fanFlowRateCFM = 11.054;
const float fanFlowRateM3S = fanFlowRateCFM * 0.000472;
const float containerVolumeM3 = (28 * 0.01) * (19 * 0.01) * ((19 - soilDepthCM) * 0.01) * 1.5; // approximate; *1.3 for ceiling
const float ventilationEfficiency = 0.6;

void setup() {
  // reference voltage setup
  ADMUX = _BV(REFS0) | _BV(MUX3) | _BV(MUX2) | _BV(MUX1);
  delay(2);
  ADCSRA |= _BV(ADSC);
  while (bit_is_set(ADCSRA, ADSC));

  long result = ADC;
  result = 1125300L / result;
  refVoltage = (float) result / 1000.0;

  // serial setup
  Serial.begin(9600);

  // pin setup
  pinMode(DHT_PIN, INPUT);
  pinMode(WATER_PUMP, OUTPUT);
  pinMode(ACID_PUMP, OUTPUT);
  pinMode(BASE_PUMP, OUTPUT);
  pinMode(FAN_PIN, OUTPUT);

  servo.attach(SERVO_PIN);
  servo.write(servo_offAngle);

  // DHT sensor
  dhtObj.begin();
}

// turn a pin HIGH or rotate a servo
void on(int pin) {
  Serial.print("Turning ON pin: "); Serial.println(pin);

  if (pin == SERVO_PIN) servo.write(servo_onAngle);
  else digitalWrite(pin, HIGH);

  switch (pin) {
    case WATER_PUMP: waterPumpOn = true; break;
    case ACID_PUMP: acidPumpOn = true; break;
    case BASE_PUMP: basePumpOn = true; break;
    case FAN_PIN: fanOn = true; break;
    case SERVO_PIN: servoOn = true; break;
    default: break;
  }
}

// turn a pin LOW
void off(int pin) {
  Serial.print("Turning OFF pin: "); Serial.println(pin);

  if (pin == SERVO_PIN) servo.write(servo_offAngle);
  else digitalWrite(pin, LOW);

  switch (pin) {
    case WATER_PUMP: waterPumpOn = false; break;
    case ACID_PUMP: acidPumpOn = false; break;
    case BASE_PUMP: basePumpOn = false; break;
    case FAN_PIN: fanOn = false; break;
    case SERVO_PIN: servoOn = false; break;
    default: break;
  }
}

// SCHEDULER SYSTEM
struct Toggle { // a structure to turn pins ON then OFF
  int pin;
  unsigned long interval;
  unsigned long startTime;
};

Toggle currToggle;
bool isToggle;

void setToggle(int pin, unsigned long interval) {
  if (isToggle) return;
  currToggle = {pin, interval, 0};
  isToggle = true;
}

void execToggle() {
  if (!isToggle) return;

  unsigned long now = millis();

  if (currToggle.startTime == 0) {
    currToggle.startTime = now;
    on(currToggle.pin);
    
    Serial.print("Running for (ms): ");
    Serial.println(currToggle.interval);
  } else if (now - currToggle.startTime >= currToggle.interval) {
    off(currToggle.pin);
    isToggle = false;
    currToggle = {0, 0, 0}; 
  }
}

// manage the pH sensor
void ph() {
  unsigned long now = millis();
  int reading = analogRead(PH_PIN);
  float readingVoltage = (float) reading * refVoltage / 1023.0;

  if (now - ph_lastTest > ph_testDuration || ph_lastTest == 0) {
    ph_lastTest = now;
    ph_lastValue = ph_currValue;
    ph_currValue = -5.7 * readingVoltage + ph_calibrationConstant;
    ph_currValue += 0.003 * (temperature_currValue - 25.0);

    if (fabs(ph_currValue - ph_lastValue) <= 0.01) {
      ph_accurate = true;
    }
  }
  
  if (ph_accurate && moisture_currValue > moisture_plantLowerBound) {
    ph_accurate = false;

    if (ph_currValue > ph_plantUpperBound && !acidPumpOn) {
      float mass = fabs((ph_plantUpperBound + ph_plantLowerBound) / 2 - ph_currValue) *
        bufferingConstant * soilVolumeL * acidConstant / 2; // safe factor (/ 2)
      float volume = (mass / acidMolarMass) / acidMolarity;
      float time = pumpRiseTime + volume / pumpFlowRateLS;

      setToggle(ACID_PUMP, (unsigned long) round(time * 1000));
    } else if (ph_currValue < ph_plantLowerBound && !basePumpOn) {
      float mass = fabs((ph_plantUpperBound + ph_plantLowerBound) / 2 - ph_currValue) *
        bufferingConstant * soilVolumeL * baseConstant / 2; // safe factor (/ 2)
      float volume = (mass / baseMolarMass) / baseMolarity;
      float time = pumpRiseTime + volume / pumpFlowRateLS;

      setToggle(BASE_PUMP, (unsigned long) round(time * 1000));
    }
  }
}

// manage the humidity sensor
void dht() {
  unsigned long now = millis();

  if (now - dht_lastTest >= dht_testDuration || dht_lastTest == 0) {
    temperature_currValue = dhtObj.readTemperature();
    dht_lastTest = now; 
    dht_lastValue = dht_currValue;
    dht_currValue = dhtObj.readHumidity(); 

    if (fabs(dht_currValue - dht_lastValue) <= 0.01) {
      dht_accurate = true;
    }
  }

  if (dht_accurate && dht_currValue > dht_plantUpperBound && !(fanOn || servoOn)) {
    dht_accurate = false;

    float target = (dht_plantUpperBound + dht_plantLowerBound) / 2.0;
    float timeDelta = (dht_currValue - humidityOut) / (target - humidityOut);
    float time = containerVolumeM3 / (fanFlowRateM3S * ventilationEfficiency) * log(timeDelta) * 1.5;

    setToggle(FAN_PIN, (unsigned long) round(time * 1000));
  }
}

// manages the moisture sensor
void moisture() {
  unsigned long now = millis();

  if (now - moisture_lastTest >= moisture_testDuration || moisture_lastValue == 0) {
    moisture_lastTest = now;
    moisture_lastValue = moisture_currValue;
    moisture_currValue = 100 - map(analogRead(MOISTURE_PIN),
        moisture_wetValue, moisture_dryValue, 0, 100);
    moisture_currValue = constrain(moisture_currValue, 0, 100);

    if (fabs(moisture_currValue - moisture_lastValue) <= 0.01) {
      moisture_accurate = true;
    }
  }

  if (moisture_accurate && moisture_currValue < moisture_plantLowerBound && !waterPumpOn) {
    moisture_accurate = false;
    
    float volume = (moisture_plantUpperBound - moisture_currValue) * 0.01 * soilVolumeL;
    float time = pumpRiseTime + volume / pumpFlowRateLS;

    setToggle(WATER_PUMP, (unsigned long) round(time * 1000));
  }
}

void setSensors() {
  if (Serial.available() > 0) {
    float value = Serial.parseFloat();
    char type = Serial.read();

    switch (type) {
      case 'M':
        moisture_currValue = value;
        moisture_lastValue = value;
        moisture_accurate = true;
        moisture_lastTest = millis();
        break;
      case 'H':
        dht_currValue = value;
        dht_lastValue = value;
        dht_accurate = true;
        dht_lastTest = millis();
        break;
      case 'P':
        ph_currValue = value;
        ph_lastValue = value;
        ph_accurate = true;
        ph_lastTest = millis();
        break;
    }

    Serial.println("\n\n\n\n\n\n\n\n\n\n");
  }
}

void loop() {
  setSensors();

  if (!(fanOn || waterPumpOn || acidPumpOn || basePumpOn)) {
    ph();
    dht();
    moisture();

    unsigned long now = millis();

    if (now - lastPrint >= printDuration) {
      lastPrint = now;
  
      Serial.print("pH: "); Serial.print(ph_currValue); Serial.print(" | ");
      Serial.print("Humidity: "); Serial.print((int) dht_currValue); Serial.print("% | ");
      Serial.print("Moisture: "); Serial.print((int) moisture_currValue); Serial.print("% | ");
      Serial.print("Temperature: "); Serial.print((int) temperature_currValue); Serial.print("C");
      Serial.println();
    }
  }
    
  execToggle(); 
}
