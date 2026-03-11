/*
a02yyuw_waterproof_ultrasonic_sensor
Base Code

note: use 3.3V instead of 5V

SoftwareSerial mySerial(11, 10);  
// TX(WHITE), RX(YELLOW)
// RX(YELLOW) useless

*/

#include <Arduino.h>
#include <SoftwareSerial.h>

// Pin assignment
#define A02_BL_RX   19   // Serial1 RX1 (BL)
#define A02_FL_RX   17   // Serial2 RX2 (FL)
#define A02_FR_RX   15   // Serial3 RX3 (FR)
#define A02_BR_RX   11   // SoftwareSerial RX (BR)

// User config
const uint8_t HEADER_BYTE = 0xFF;
const uint16_t READ_TIMEOUT_MS = 200;
const uint16_t STOP_THRESHOLD_CM = 50; // 0.5m
const int ERROR_DISTANCE = 0;  // Error return value
const uint8_t US_OKpin = 7;

// ROS definition
#include <ros.h>
#include <std_msgs/Float32.h>
#include <std_msgs/Bool.h>

ros::NodeHandle nh;

// Dist topic and data type
std_msgs::Float32 msgBL, msgFL, msgFR, msgBR;
ros::Publisher pubBL("/a02/BL/dist_cm", &msgBL);
ros::Publisher pubFL("/a02/FL/dist_cm", &msgFL);
ros::Publisher pubFR("/a02/FR/dist_cm", &msgFR);
ros::Publisher pubBR("/a02/BR/dist_cm", &msgBR);

// Stop topic and data type
std_msgs::Bool msgStop;
ros::Publisher pubStop("/all/stop", &msgStop);

// Hardware Serial Port assignment
#define ssBL Serial1
#define ssFL Serial2
#define ssFR Serial3
SoftwareSerial ssBR(11,10); // due to D11 being a digital pin

// Keep an array of Stream* so readN/getDistance can work on any port
enum SensorIdx { BL = 0, FL = 1, FR = 2, BR = 3, NUM_SENSORS = 4 };
Stream* ports[NUM_SENSORS] = { &ssBL, &ssFL, &ssFR, &ssBR };

// readN 
uint8_t readN(Stream &ser, uint8_t *buf, size_t len) {
  size_t offset = 0;
  unsigned long start = millis();

  while (offset < len) {
    if (ser.available()) {
      buf[offset++] = (uint8_t)ser.read();
    }
    if (millis() - start > READ_TIMEOUT_MS) {
      break; // timeout
    }
  }
  return (uint8_t)offset; // bytes actually read
}

// getDistance
int getDistance(Stream &ser) {
  unsigned long start = millis();
  while (millis() - start <= READ_TIMEOUT_MS) {
    if (ser.available()) {
      uint8_t b = (uint8_t)ser.read();
      if (b == HEADER_BYTE) {
        uint8_t frame[3]; // H, L, SUM
        uint8_t got = readN(ser, frame, 3);
        if (got < 3) return ERROR_DISTANCE;

        uint8_t highB = frame[0];
        uint8_t lowB  = frame[1];
        uint8_t sum   = frame[2];

        uint8_t calc  = (uint8_t)(HEADER_BYTE + highB + lowB);
        if (calc == sum) {
          int dist = ((int)highB << 8) | (int)lowB;
          return dist/10; // cm
        } else {
          // bad checksum; keep listening within timeout
        }
      }
    }
  }
  return ERROR_DISTANCE;
}

// min threshold clamp function
inline int clamp(int d_cm) {
  if (d_cm <= 0) return 0;
  if (d_cm <= STOP_THRESHOLD_CM) return 0;
  return d_cm;
}

void setup() {
  // put your setup code here, to run once:
  pinMode(US_OKpin, OUTPUT);
  digitalWrite(US_OKpin, HIGH); // assume safe on boot

  // Sensor ports
  ssBL.begin(9600); // BL
  ssFL.begin(9600); // FL
  ssFR.begin(9600); // FR
  ssBR.begin(9600); // BR (SoftwareSerial on D11)

  // ROS setup (USB Serial)
  nh.getHardware()->setBaud(57600);
  nh.initNode();

  nh.advertise(pubBL);
  nh.advertise(pubFL);
  nh.advertise(pubFR);
  nh.advertise(pubBR);
  nh.advertise(pubStop);
}

void loop() {
  // put your main code here, to run repeatedly:
  // Round-robin read (simple & clear)
  int distBL_cm = getDistance(*ports[BL]);
  int distFL_cm = getDistance(*ports[FL]);
  int distFR_cm = getDistance(*ports[FR]);
  int distBR_cm = getDistance(*ports[BR]);

  // min threshold application
  distBL_cm = clamp(distBL_cm);
  distFL_cm = clamp(distFL_cm);
  distFR_cm = clamp(distFR_cm);
  distBR_cm = clamp(distBR_cm);

  // Publish distances (use -1.0 for ERROR_DISTANCE)
  msgBL.data = (distBL_cm >= 0) ? (float)distBL_cm : 0.0f; pubBL.publish(&msgBL);
  msgFL.data = (distFL_cm >= 0) ? (float)distFL_cm : 0.0f; pubFL.publish(&msgFL);
  msgFR.data = (distFR_cm >= 0) ? (float)distFR_cm : 0.0f; pubFR.publish(&msgFR);
  msgBR.data = (distBR_cm >= 0) ? (float)distBR_cm : 0.0F; pubBR.publish(&msgBR);

  // Aggregate stop (true if any valid reading <= threshold)
  bool stop = false;
  if (distBL_cm <= STOP_THRESHOLD_CM) stop = true;
  if (distFL_cm <= STOP_THRESHOLD_CM) stop = true;
  if (distFR_cm <= STOP_THRESHOLD_CM) stop = true;
  if (distBR_cm <= STOP_THRESHOLD_CM) stop = true;

  msgStop.data = stop;
  pubStop.publish(&msgStop);

  // Heartbeat (LOW when stop)
  digitalWrite(US_OKpin, stop ? LOW : HIGH);

  nh.spinOnce();

  // Small pacing delay (you can tweak; sensors stream continuously)
  delay(20);
}
