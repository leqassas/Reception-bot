/*
   MQ2 + DHT + Ultrasonic Sensor + Bluetooth Command Forwarding
   - Software Serial 1 (btSerial): Connects to Bluetooth module (MIT App Inventor)
   - Software Serial 2 (arduinoSerial): Forwards commands to the 2nd Arduino
   - Hardware Serial: Retained purely for PC debugging
*/

#include <DHT.h>
#include <SoftwareSerial.h>

// =========================
// PINS & CONSTANTS
// =========================
#define MQ2_PIN A0

#define DHT_PIN 8
#define DHT_TYPE DHT22

#define TRIG1_PIN 5
#define ECHO1_PIN 4

#define TRIG2_PIN 7
#define ECHO2_PIN 6

#define threshold  25
#define led13  13
#define SIREN_PIN A1

// =========================
// COMMUNICATION PINS
// =========================
#define BT_RX_PIN 10
#define BT_TX_PIN 9

#define ARDUINO_RX_PIN 11 // Connect to TX of 2nd Arduino (if receiving)
#define ARDUINO_TX_PIN 12 // Connect to RX of 2nd Arduino
#define ULTRA_INT A3
// =========================
// OBJECTS
// =========================
SoftwareSerial btSerial(BT_RX_PIN, BT_TX_PIN); 
SoftwareSerial arduinoSerial(ARDUINO_RX_PIN, ARDUINO_TX_PIN);
DHT dht(DHT_PIN, DHT_TYPE);

// =========================
// TIMING VARIABLES
// =========================
unsigned long previousMillis = 0;
const long interval = 2000; 

void setup() {
  // 1. Hardware Serial -> For PC Debugging
  Serial.begin(115200); 
  Serial.println("System Initializing...");

  // 2. Software Serial -> To Bluetooth Module 
  btSerial.begin(9600); 

  // 3. Software Serial -> To 2nd Arduino 
  // Ensure the 2nd Arduino's serial port is also set to 9600 baud
  arduinoSerial.begin(9600); 

  // Explicitly set the Bluetooth serial to listen for incoming MIT App commands
  btSerial.listen();

  dht.begin();

  pinMode(TRIG1_PIN, OUTPUT);
  pinMode(ECHO1_PIN, INPUT);
  pinMode(TRIG2_PIN, OUTPUT); 
  pinMode(ECHO2_PIN, INPUT);
  pinMode(led13, OUTPUT);
  pinMode(MQ2_PIN, INPUT);
  pinMode(SIREN_PIN, OUTPUT);
  pinMode(ULTRA_INT, OUTPUT);
  digitalWrite(led13, HIGH);

  Serial.println("Initialization Complete.");
}

void loop() {
  
  // =========================
  // 1. BLUETOOTH COMMAND HANDLING 
  // =========================
  if (btSerial.available() > 0) {
    char cmd = btSerial.read();
    
    // Debug print to PC to verify command receipt
    Serial.print("Received BT Command: ");
    Serial.println(cmd);
    
    // Forward valid commands to the 2nd Arduino via the second SoftwareSerial port
    if (cmd == '2' || cmd == '3' || cmd == '4' || cmd == 'r') {
      arduinoSerial.print(cmd); 
    }
  }

  // =========================
  // 2. SENSOR LOGIC & TELEMETRY
  // =========================
  unsigned long currentMillis = millis();
  
  if (currentMillis - previousMillis >= interval) {
    previousMillis = currentMillis;

    // --- Read MQ2 & DHT ---
    int mq2Value = digitalRead(MQ2_PIN);
    float temperature = dht.readTemperature();
    float humidity = dht.readHumidity();

    // --- Read Ultrasonics (with 30ms timeout to prevent blocking) ---
    digitalWrite(TRIG1_PIN, LOW);
    delayMicroseconds(2);
    digitalWrite(TRIG1_PIN, HIGH);
    delayMicroseconds(10);
    digitalWrite(TRIG1_PIN, LOW);
    long duration1 = pulseIn(ECHO1_PIN, HIGH, 30000); 

    digitalWrite(TRIG2_PIN, LOW);
    delayMicroseconds(2);
    digitalWrite(TRIG2_PIN, HIGH);
    delayMicroseconds(10);
    digitalWrite(TRIG2_PIN, LOW);
    long duration2 = pulseIn(ECHO2_PIN, HIGH, 30000);

    float distance1 = duration1 * 0.034 / 2;
    float distance2 = duration2 * 0.034 / 2;

    // --- Distance / LED Logic ---
    if (((distance1 > 0) && (distance1 < 100)) && ((distance2 > 0) && (distance2 < 100))) {
      if ((distance1 < threshold || distance2 < threshold )) {
        digitalWrite(led13, HIGH);
          digitalWrite(led13, LOW);

      } else {
        digitalWrite(led13, LOW);
          digitalWrite(led13, HIGH);

      }
    } else {
      digitalWrite(led13, LOW);
        digitalWrite(led13, HIGH);

    }

    // --- Fire State & Siren Logic ---
    int fireState = 0; // 0 = Safe, 1 = Fire
    if ((temperature > 45) || (mq2Value == 0)) {
      digitalWrite(SIREN_PIN, HIGH);
      fireState = 1;
    } else {
      digitalWrite(SIREN_PIN, LOW);
      fireState = 0;
    }

    // --- Send Data to MIT App Inventor ---
    if (!isnan(temperature) && !isnan(humidity)) {
      btSerial.print(temperature);
      btSerial.print(",");
      btSerial.print(humidity);
      btSerial.print(",");
      btSerial.println(fireState); 
    }
    
    // Optional: Print telemetry to PC Serial Monitor for debugging
    Serial.print("T: "); Serial.print(temperature);
    Serial.print(" H: "); Serial.print(humidity);
    Serial.print(" Fire: "); Serial.println(fireState);
  }
}