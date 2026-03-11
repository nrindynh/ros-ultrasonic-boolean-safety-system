/* URM37 Multisensor Setup with ROSSerial
Pin Assignment:
BL TRIG:22 , ECHO:2
FL TRIG:24 , ECHO:3
FR TRIG:26 , ECHO:20
BR TRIG:28 , ECHO:21

pin 18 & 19 for Roboteq
*/

// Import lib
#include <Arduino.h>
#include <ros.h>
#include <std_msgs/Float32.h>
#include <std_msgs/Bool.h>

// Set detectable distance range
// remove maximum bound
const float min_cm = 5.0;  // 0.5m = 50 cm
const unsigned long guardtime = 6000UL; //3000 us = 3 ms guard time

// Pin assignment (TRIG can be any digital, ECHO MUST be ext interrupt pins!)
const uint8_t TRIG_BL = 22, ECHO_BL = 2;   
const uint8_t TRIG_FL = 24, ECHO_FL = 3;   
const uint8_t TRIG_FR = 26, ECHO_FR = 20;  
const uint8_t TRIG_BR = 28, ECHO_BR = 21;  

// ECHO mechanism
// fall: ECHO pin goes from HIGH to LOW
// width: how long ECHO pin stays at LOW = dist pulse
// fresh: latest measurement stored in variable and fresh = true
// timeout: set timer when not ECHO received
// Initialise fall, width, fresh, timeout
volatile unsigned long fall_BL = 0;
volatile unsigned long width_BL = 0;
volatile bool fresh_BL = false;
volatile unsigned long timeout_BL = 0;

volatile unsigned long fall_FL = 0;
volatile unsigned long width_FL = 0;
volatile bool fresh_FL = false;
volatile unsigned long timeout_FL = 0;

volatile unsigned long fall_FR = 0;
volatile unsigned long width_FR = 0;
volatile bool fresh_FR = false;
volatile unsigned long timeout_FR = 0;

volatile unsigned long fall_BR = 0;
volatile unsigned long width_BR = 0;
volatile bool fresh_BR = false;
volatile unsigned long timeout_BR = 0;

// Storage for latest measurements (will be constantly updated)
float BL_cm = 0, FL_cm = 0, FR_cm = 0, BR_cm = 0;

// Stop states for each sensor
bool BL_stop = true, FL_stop = true, FR_stop = true, BR_stop = true;

// TRIG Scheduling
byte nextsensor = 0;       // order of sensors: BL[0], FL[1], FR[2], BR[3]
unsigned long lastFire = 0; // lastFire: timestamp of TRIG from prev sensor (working with guardtime)

// ROS message & publish topic
// 1. distance
// 2. persensor stop -> only for debugging and fault detection (don't advertise)
// 3. aggregate stop -> influence braking of robot
std_msgs::Float32 BLdistmsg, FLdistmsg, FRdistmsg, BRdistmsg;
std_msgs::Bool BLstopmsg, FLstopmsg, FRstopmsg, BRstopmsg;
std_msgs::Bool ALLstopmsg;

ros::NodeHandle nh;

ros::Publisher pub_URMBLdist("/urm/BL/dist_cm", &BLdistmsg);
ros::Publisher pub_URMFLdist("/urm/FL/dist_cm", &FLdistmsg);
ros::Publisher pub_URMFRdist("/urm/FR/dist_cm", &FRdistmsg);
ros::Publisher pub_URMBRdist("/urm/BR/dist_cm", &BRdistmsg);

ros::Publisher pub_URMBLstop("/urm/BL/stop", &BLstopmsg);
ros::Publisher pub_URMFLstop("/urm/FL/stop", &FLstopmsg);
ros::Publisher pub_URMFRstop("/urm/FR/stop", &FRstopmsg);
ros::Publisher pub_URMBRstop("/urm/BR/stop", &BRstopmsg);
ros::Publisher pub_ALLstop("/safety/stop", &ALLstopmsg);

// TRIG mechanism
// idle: HIGH for 10 microsec
// start trig: LOW for 20 microsec
// end trig: HIGH (repeat)
void triggerURM(uint8_t TRIG_PIN) {
  digitalWrite(TRIG_PIN, HIGH);
  delayMicroseconds(10);
  digitalWrite(TRIG_PIN, LOW);
  delayMicroseconds(20);
  digitalWrite(TRIG_PIN, HIGH);
}

// Create ISR for each sensor to measure ECHO
// ECHO timeout based on max_cm with 30% extra margin (consider the case when ECHO not received)
const unsigned long ECHO_timeout = 15000UL; // 50us = 1cm

// ISR BL ECHO pin 2
void ISR_BL() {
  uint8_t level = digitalRead(ECHO_BL);
  unsigned long timer = micros();            // takes timestamp of global clock in microseconds

  if (level == LOW) {                        // when ECHO at LOW
    fall_BL = timer;                         // start fall time
  } else {                                   // when ECHO at HIGH
    if (fall_BL != 0 && fall_BL <= timer) {  // fall_BL is time at LOW, timer is time at HIGH
      unsigned long width = timer - fall_BL; // pulse width = end time - start time
      if (width <= (ECHO_timeout + 200UL)) { // ensure width < timeout to validate measurement
        width_BL = width;
        fresh_BL = true;
      }                                      // else; width > timeout means no ECHO thus fresh_BL = false
      fall_BL = 0;
      timeout_BL = 0;
    }
  }
}

// ISR FL ECHO pin 3
void ISR_FL() {
  uint8_t level = digitalRead(ECHO_FL);
  unsigned long timer = micros(); 

  if (level == LOW) {             
    fall_FL = timer;              
  } else {                       
    if (fall_FL != 0 && fall_FL <= timer) {
      unsigned long width = timer - fall_FL;
      if (width <= (ECHO_timeout + 200UL)) {
        width_FL = width;
        fresh_FL = true;
      }
      fall_FL = 0;
      timeout_FL = 0;
    }
  }
}

// ISR FR ECHO pin 20
void ISR_FR() {
  uint8_t level = digitalRead(ECHO_FR);
  unsigned long timer = micros(); 

  if (level == LOW) {             
    fall_FR = timer;              
  } else {                        
    if (fall_FR != 0 && fall_FR <= timer) {
      unsigned long width = timer - fall_FR;
      if (width <= (ECHO_timeout + 200UL)) {
        width_FR = width;
        fresh_FR = true;
      }
      fall_FR = 0;
      timeout_FR = 0;
    }
  }
}

// ISR BR ECHO pin 21
void ISR_BR() {
  uint8_t level = digitalRead(ECHO_BR);
  unsigned long timer = micros();

  if (level == LOW) {            
    fall_BR = timer;             
  } else {                        
    if (fall_BR != 0 && fall_BR <= timer) {
      unsigned long width = timer - fall_BR;
      if (width <= (ECHO_timeout + 200UL)) {
        width_BR = width;
        fresh_BR = true;
      }
      fall_BR = 0;
      timeout_BR = 0;
    }
  }
}

// Function to convert pulse width to distance in cm
float widthToCm(unsigned long w) {
  float dist_cm = w / 50.0f ;      // 50us = 1cm
  if (dist_cm < min_cm) {          // when distance is out of detectable range
    return 0.0f;
  }
  return dist_cm;
}

// Function to check for timeouts and reset if no ECHO received
void checktimeout() {
  unsigned long now = micros();

  // timeout check for BL
  if (timeout_BL !=0 && now > timeout_BL) {
    noInterrupts();
    fall_BL = 0;
    timeout_BL = 0;
    fresh_BL = 0;
    width_BL = 0;
    interrupts();
  }
  // timeout check for FL
  if (timeout_FL !=0 && now > timeout_FL) {
    noInterrupts();
    fall_FL = 0;
    timeout_FL = 0;
    fresh_FL = 0;
    width_FL = 0;
    interrupts();
  }
  // timeout check for FR
  if (timeout_FR !=0 && now > timeout_FR) {
    noInterrupts();
    fall_FR = 0;
    timeout_FR = 0;
    fresh_FR = 0;
    width_FR = 0;
    interrupts();
  }
  // timeout check for BR
  if (timeout_BR !=0 && now > timeout_BR) {
    noInterrupts();
    fall_BR = 0;
    timeout_BR = 0;
    fresh_BR = 0;
    width_BR = 0;
    interrupts();
  }
}

// Setup
void setup() {
  // put your setup code here, to run once:

  // ROS init on USB Serial
  noInterrupts();
  nh.getHardware()->setBaud(57600);
  nh.initNode();
  interrupts();

  // ROS advertise
  nh.advertise(pub_URMBLdist);
  nh.advertise(pub_URMFLdist);
  nh.advertise(pub_URMFRdist);
  nh.advertise(pub_URMBRdist);
  nh.advertise(pub_ALLstop);

  // TRIG pins (output, idle HIGH)
  pinMode(TRIG_BL, OUTPUT); digitalWrite(TRIG_BL, HIGH);
  pinMode(TRIG_FL, OUTPUT); digitalWrite(TRIG_FL, HIGH);
  pinMode(TRIG_FR, OUTPUT); digitalWrite(TRIG_FR, HIGH);
  pinMode(TRIG_BR, OUTPUT); digitalWrite(TRIG_BR, HIGH);

  // ECHO pins (input, clean idle HIGH)
  pinMode(ECHO_BL, INPUT_PULLUP);
  pinMode(ECHO_FL, INPUT_PULLUP);
  pinMode(ECHO_FR, INPUT_PULLUP);
  pinMode(ECHO_BR, INPUT_PULLUP);

  // Attach interrupts + Register callback to main trigger loop
  attachInterrupt(digitalPinToInterrupt(ECHO_BL), ISR_BL, CHANGE); // attachInterrupt() does
  attachInterrupt(digitalPinToInterrupt(ECHO_FL), ISR_FL, CHANGE); // digitalPinToInterrupt(pin) does
  attachInterrupt(digitalPinToInterrupt(ECHO_FR), ISR_FR, CHANGE); // CHANGE means
  attachInterrupt(digitalPinToInterrupt(ECHO_BR), ISR_BR, CHANGE);
}

// Main Loop
void loop() {
  // put your main code here, to run repeatedly:
  unsigned long now = micros();

  if ((now - lastFire) >= guardtime) {
    if (nextsensor == 0) {
      triggerURM(TRIG_BL);
      timeout_BL = now + ECHO_timeout + guardtime;
    }
    else if (nextsensor == 1) {
      triggerURM(TRIG_FL);
      timeout_FL = now + ECHO_timeout + guardtime;
    }
    else if (nextsensor == 2) {
      triggerURM(TRIG_FR);
      timeout_FR = now + ECHO_timeout + guardtime;
    }
    else {
      triggerURM(TRIG_BR); 
      timeout_BR = now + ECHO_timeout + guardtime;
    }

    lastFire = now;
    nextsensor = (nextsensor + 1) % 4; // cycle through 0-3
  }

  // Check for timeouts
  checktimeout();

  // Initialise any_stop as false 
  bool any_stop = false;

  // If an ISR left a fresh width, use widthToCM
  if (fresh_BL) {              // if fresh = true 
    noInterrupts();            // hold ISR
    unsigned long w=width_BL;  
    fresh_BL=false;            // fresh measurement taken, reset
    interrupts();              // continue ISR

    BL_cm = widthToCm(w);      // convert pulse width to dist
    BL_stop = (BL_cm == 0.0f); // sensor stop when dist = 0 (invalid)
    }

  if (fresh_FL) { 
    noInterrupts(); 
    unsigned long w=width_FL; 
    fresh_FL=false; 
    interrupts(); 

    FL_cm = widthToCm(w); 
    FL_stop = (FL_cm == 0.0f);
    }

  if (fresh_FR) { 
    noInterrupts(); 
    unsigned long w=width_FR; 
    fresh_FR=false; 
    interrupts(); 

    FR_cm = widthToCm(w); 
    FR_stop = (FR_cm == 0.0f);
    }

  if (fresh_BR) { 
    noInterrupts(); 
    unsigned long w=width_BR; 
    fresh_BR=false; 
    interrupts(); 

    BR_cm = widthToCm(w); 
    BR_stop = (BR_cm == 0.0f);
    }

  // Publish all messages
  static unsigned long lastpub = 0;
  unsigned long now_ms = millis();    // takes timestamp of global clock in milliseconds
  if (now_ms - lastpub >= 100) { // change publishing freq here 20Hz
    lastpub = now_ms;

    // Publish all distance messages
    BLdistmsg.data = BL_cm; pub_URMBLdist.publish(&BLdistmsg);
    FLdistmsg.data = FL_cm; pub_URMFLdist.publish(&FLdistmsg);
    FRdistmsg.data = FR_cm; pub_URMFRdist.publish(&FRdistmsg);
    BRdistmsg.data = BR_cm; pub_URMBRdist.publish(&BRdistmsg);

    // Publish aggregate stop
    bool agg = (BL_stop || FL_stop || FR_stop || BR_stop);
    ALLstopmsg.data = agg;
    pub_ALLstop.publish(&ALLstopmsg);
  }

  // ROS run
  nh.spinOnce();
  delay(10);

}