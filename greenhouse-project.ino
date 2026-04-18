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
const unsigned long ph_testDuration = 30 * 1000;
const float ph_calibrationConstant = 21.34 + 0.28;

unsigned long ph_lastTest = millis();
float ph_lastValue = 0.0;
float ph_currValue = 0.0;
bool ph_accurate = false;

// HUMIDITY VARIABLES & CONSTANTS
const unsigned long dht_testDuration = 3000;
int dht_lastTest = millis();
float dht_lastValue = 0.0;
float dht_currValue = 0.0;
bool dht_accurate = false;

DHT dhtObj(DHT_PIN, DHT_TYPE);

// SERVO
Servo servo;
const int servo_onAngle = 90;
const int servo_offAngle = 0;

// MOISTURE VARIABLES & CONSTANTS
const unsigned long moisture_testDuration = 3000;
unsigned long moisture_lastTest = millis();
float moisture_lastValue = 0.0;
float moisture_currValue = 0.0;
bool moisture_accurate = false;

// PRINT INTERVALS
const unsigned long printDuration = 500;
unsigned long lastPrint = millis();

// STATES
bool waterPumpOn = false;
bool acidPumpOn = false;
bool basePumpOn = false;
bool fanOn = false;
bool servoOn = false;

// TIME CALCULATION
const float pumpRiseTime = 0;
const float pumpFlowRateLS = 0.055;

// ph
const float soilDepthCM = 7.8;
const float emptyPhPartVolumeM3 = (9 * 0.01) * (7 * 0.01) * (6 * 0.01); // approximate
const float soilVolumeM3 = (28 * 0.01) * (19 * 0.01) * (soilDepthCM * 0.01) - emptyPhPartVolumeM3;
const float soilVolumeL = soilVolumeM3 * 1000;
const float bufferingConstant = 0.04; // theoretical approximate
const float acidMolarMass = 192.1;
const float baseMolarMass = 56.1;
const float acidConstant = acidMolarMass / 3;
const float baseConstant = baseMolarMass;
const float acidMolarity = 0.05;
const float baseMolarity = 0.05;

// humidity
const float humidityOut = 0;
const float fanFlowRateCFM = 10;
const float fanFlowRateM3S = fanFlowRateCFM * 0.000472;
const float containerVolumeM3 = (28 * 0.01) * (19 * 0.01) * ((19 - soilDepthCM) * 0.01); // approximate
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
  bool done;
};

Toggle toggles[20];
int toggleIdx = 0;

// add a toggle
void addToggle(int pin, unsigned long interval) {
  if (toggleIdx + 1 >= sizeof(toggles)) {
    return;
  }

  toggles[toggleIdx++] = {pin, interval, 0, false};
}

// executes the toggles
void execToggles() {
  unsigned long now = millis();
  bool allDone = true;

  for (int i = 0; i <= toggleIdx; i++) {
    if (toggles[i].pin == 0) continue;

    if (toggles[i].done) continue;
    else allDone = false;

    if (toggles[i].startTime == 0) {
      toggles[i].startTime = now;
      on(toggles[i].pin);

      Serial.print("Period (ms): ");
      Serial.println(toggles[i].interval);
    } else if (now - toggles[i].startTime >= toggles[i].interval) {
      toggles[i].done = true;
      off(toggles[i].pin);
    }
  }

  if (allDone) {
    toggleIdx = 0;
  }
}

// manage the pH sensor
void ph() {
  unsigned long now = millis();
  int reading = analogRead(PH_PIN);
  float readingVoltage = (float) reading * refVoltage / 1024.0;

  if (now - ph_lastTest > ph_testDuration) {
    ph_lastTest = now;
    ph_lastValue = ph_currValue;
    ph_currValue = -5.7 * readingVoltage + ph_calibrationConstant;

    if (fabs(ph_currValue - ph_lastValue) <= 0.01) {
      ph_accurate = true;
    }
  }
  
  if (ph_accurate) {
    ph_accurate = false;

    if (ph_currValue > ph_plantUpperBound && !acidPumpOn) {
      float mass = fabs((ph_plantUpperBound + ph_plantLowerBound) / 2 - ph_currValue) *
        bufferingConstant * soilVolumeL * acidConstant / 2; // safe factor (/ 2)
      float volume = (mass / acidMolarMass) / acidMolarity;
      float time = pumpRiseTime + volume / pumpFlowRateLS;

      addToggle(ACID_PUMP, (unsigned long) round(time * 1000));
    } else if (ph_currValue < ph_plantLowerBound && !basePumpOn) {
      float mass = fabs((ph_plantUpperBound + ph_plantLowerBound) / 2 - ph_currValue) *
        bufferingConstant * soilVolumeL * baseConstant / 2; // safe factor (/ 2)
      float volume = (mass / baseMolarMass) / baseMolarity;
      float time = pumpRiseTime + volume / pumpFlowRateLS;

      addToggle(BASE_PUMP, (unsigned long) round(time * 1000));
    }
  }
}

// finds the absolute humidity ideal to the plant
float getDesiredHumidity() {
  float temp = dht.readTemperature();
  float idealHumidity = (dht_plantUpperBound + dht_plantLowerBound) / 2;

  if (temp < temp_plantLowerBoundC) temp = temp_plantLowerBoundC;
  else if (temp > temp_plantUpperBoundC) temp = temp_plantUpperBoundC;

  return temp * idealHumidity;
}

// manage the humidity sensor
void dht() {
  unsigned long now = millis();

  if (now - dht_lastTest >= dht_testDuration) {
    dht_lastTest = now; 
    dht_lastValue = dht_currValue;
    dht_currValue = dhtObj.readHumidity(); 

    if (fabs(dht_currValue - dht_lastValue) <= 0.01) {
      dht_accurate = true;
    }
  }

  if (dht_accurate && dht_currValue > dht_plantUpperBound && !(fanOn || servoOn)) {
    dht_accurate = false;

    float timeDelta = (dht_currValue - humidityOut) / (getDesiredHumidity() - humidityOut);
    float time = containerVolumeM3 / (fanFlowRateM3S * ventilationEfficiency) * log(timeDelta) * 1.5; // safe factor (1.5)

    Serial.println(timeDelta);
    Serial.println(containerVolumeM3);
    Serial.println(fanFlowRateM3S * ventilationEfficiency);

    addToggle(FAN_PIN, (unsigned long) round(time * 1000));
    addToggle(SERVO_PIN, (unsigned long) round(time * 1000));
  }
}

// manages the moisture sensor
void moisture() {
  unsigned long now = millis();

  if (now - moisture_lastTest >= moisture_testDuration) {
    moisture_lastTest = now;
    moisture_lastValue = moisture_currValue;
    moisture_currValue = (float) analogRead(MOISTURE_PIN) * 100.0 / 1023.0;

    if (fabs(moisture_currValue - moisture_lastValue) <= 0.01) {
      moisture_accurate = true;
    }
  }

  if (moisture_accurate && moisture_currValue < moisture_plantLowerBound && !waterPumpOn) {
    moisture_accurate = false;
    
    float volume = (moisture_plantUpperBound - moisture_currValue) * 0.01 * soilVolumeL;
    float time = pumpRiseTime + volume / pumpFlowRateLS;

    addToggle(WATER_PUMP, (unsigned long) round(time * 1000));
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
  ph();
  dht();
  moisture();

  unsigned long now = millis();

  if (now - lastPrint >= printDuration) {
    lastPrint = now;
  
    Serial.print("pH: "); Serial.print(ph_currValue); Serial.print("\t");
    Serial.print("Humidity: "); Serial.print(dht_currValue); Serial.print("\t");
    Serial.print("Moisture: "); Serial.print(moisture_currValue); Serial.print("\t");
    Serial.println();
  }

  execToggles(); 
}
