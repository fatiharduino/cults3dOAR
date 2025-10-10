// SUPERBOT XP 360  TARİH 11.10.2025 SAAT : 01.20
// Geliştirici: HASSS // Developer: HASSS
// Engellerden kaçan akıllı robot - sıkışma alarmlı // Smart obstacle avoiding robot - with stuck alarm

// ********************** PIN TANIMLAMALARI ********************** // PIN DEFINITIONS
#define motorA1 5     // Sol motor ileri yön kontrol pini // Left motor forward direction control pin
#define motorA2 6     // Sol motor geri yön kontrol pini // Left motor backward direction control pin
#define motorB1 9     // Sağ motor ileri yön kontrol pini // Right motor forward direction control pin
#define motorB2 10    // Sağ motor geri yön kontrol pini // Right motor backward direction control pin
#define ENA 3         // Sol motor hız kontrol pini (PWM) // Left motor speed control pin (PWM)
#define ENB 11        // Sağ motor hız kontrol pini (PWM) // Right motor speed control pin (PWM)
#define trigPin 4     // Ultrasonik sensör trig pini // Ultrasonic sensor trig pin
#define echoPin 7     // Ultrasonik sensör echo pini // Ultrasonic sensor echo pin
#define leftSideSensorPin 8    // Sol yan engel sensör pini // Left side obstacle sensor pin
#define rightSideSensorPin 12  // Sağ yan engel sensör pini // Right side obstacle sensor pin
#define bumperLeftPin A0       // Sol bumper (çarpmalı buton) pini // Left bumper (impact button) pin
#define bumperRightPin A1      // Sağ bumper (çarpmalı buton) pini // Right bumper (impact button) pin
#define warningLedPin 13       // Uyarı LED pini (dahili LED) // Warning LED pin (built-in LED)
#define buzzerPin 2            // Uyarı buzzer pini // Warning buzzer pin

// ************************* AYARLAR *************************** // SETTINGS
#define SLOW_DOWN_DISTANCE 60   // Yavaşlama mesafesi eşiği (cm) // Slow down distance threshold (cm)
#define OBSTACLE_DISTANCE 15    // Engel algılama mesafesi (cm) // Obstacle detection distance (cm)
#define MIN_OBSTACLE_DISTANCE 5 // Minimum engel mesafesi (cm) // Minimum obstacle distance (cm)
#define TURN_DELAY 200          // Standart dönüş süresi (ms) // Standard turn duration (ms)
#define BACKWARD_DELAY 400      // Geri gitme süresi (ms) // Backward movement duration (ms)
#define DEFAULT_SPEED 255       // Varsayılan hareket hızı (0-255) // Default movement speed (0-255)
#define SLOW_SPEED 150          // Yavaş hareket hızı (0-255) // Slow movement speed (0-255)
#define VERY_SLOW_SPEED 110     // Çok yavaş hareket hızı (0-255) // Very slow movement speed (0-255)
#define SIDE_TURN_SPEED 180     // Yan dönüş hızı (0-255) // Side turn speed (0-255)
#define SIDE_TURN_DELAY 40      // Yan sensör dönüş süresi (ms) // Side sensor turn duration (ms)
#define AGGRESSIVE_TURN_SPEED 150 // Sert dönüş hızı (0-255) // Aggressive turn speed (0-255)
#define BUMPER_BACKWARD_DELAY 600 // Bumper geri gitme süresi (ms) // Bumper backward movement duration (ms)
#define BUMPER_TURN_DELAY 600   // Bumper dönüş süresi (ms) // Bumper turn duration (ms)
#define STOP_DURATION 500       // Yumuşak duruş süresi (ms) // Soft stop duration (ms)
#define ACCELERATION_STEP 10    // Geri hareket ivmelenme adımı // Backward acceleration step
#define ACCELERATION_DELAY 30   // İvmelenme adım arası bekleme (ms) // Acceleration step delay (ms)
#define SENSOR_TIMEOUT 30000    // Sensör timeout süresi (μs) // Sensor timeout duration (μs)

// Sıkışma algılama ayarları // Stuck detection settings
#define STUCK_DETECTION_TIME 5000 // Sıkışma algılama süresi (ms) // Stuck detection time (ms)
#define STUCK_CLEAR_TIME 1000     // Sıkışma kalkma süresi (ms) // Stuck clear time (ms)
#define STUCK_ALARM_INTERVAL 200  // Alarm yanıp sönme aralığı (ms) // Alarm blink interval (ms)
#define FRONT_OBSTACLE_THRESHOLD 15 // Ön engel eşiği (cm) // Front obstacle threshold (cm)

// Sensör durum tanımlamaları // Sensor state definitions
#define SENSOR_ACTIVE LOW       // Sensör aktif (LOW seviye) // Sensor active (LOW level)
#define SENSOR_INACTIVE HIGH    // Sensör pasif (HIGH seviye) // Sensor inactive (HIGH level)
#define BUMPER_ACTIVE LOW       // Bumper aktif (LOW seviye) // Bumper active (LOW level)
#define BUMPER_INACTIVE HIGH    // Bumper pasif (HIGH seviye) // Bumper inactive (HIGH level)

// *********************** DEĞİŞKENLER ************************* // VARIABLES
unsigned long lastBumperTime = 0;  // Son bumper aktivite zamanı // Last bumper activity time
const unsigned long bumperCooldown = 500; // Bumper bekleme süresi (ms) // Bumper cooldown period (ms)
int currentLeftSpeed = 0;          // Sol motor anlık hızı // Current left motor speed
int currentRightSpeed = 0;         // Sağ motor anlık hızı // Current right motor speed
bool isStuck = false;              // Sıkışma durumu // Stuck status

// Sıkışma algılama değişkenleri // Stuck detection variables
unsigned long stuckStartTime = 0;   // Sıkışma başlangıç zamanı // Stuck start time
unsigned long clearStuckStart = 0;  // Sıkışma kalkma başlangıç zamanı // Stuck clear start time
unsigned long lastStuckAlarmTime = 0; // Son alarm zamanı // Last alarm time
bool stuckAlarmState = false;       // Alarm durumu // Alarm state

// ******************** FONKSİYON PROTOTİPLERİ ******************* // FUNCTION PROTOTYPES
void avoidSides();                 // Yan sensörlerden kaçınma // Avoid sides using sensors
bool checkBumpers();               // Bumper kontrol fonksiyonu // Bumper check function
long getDistance();                // Mesafe ölçme fonksiyonu // Distance measurement function
void setMotors(int speedLeft, int speedRight); // Motor hız ayarı // Motor speed setting
void moveForward(int speed);       // TEK PARAMETRELİ İleri hareket // SINGLE PARAMETER Forward movement
void moveBackward(int speedLeft, int speedRight); // Geri hareket // Backward movement
void sharpTurnLeft(int turnSpeed); // Sert sola dönüş // Sharp turn left
void sharpTurnRight(int turnSpeed);// Sert sağa dönüş // Sharp turn right
void stopMotors();                 // Motorları durdurma // Stop motors
void smoothStop(int duration);     // Yumuşak duruş fonksiyonu // Smooth stop function
void balancedBackward(int targetSpeed, int duration); // Dengeli geri hareket // Balanced backward movement
void checkStuckCondition(long frontDistance); // Sıkışma durumunu kontrol et // Check stuck condition
void handleStuckCondition();       // Sıkışma durumunu yönet // Handle stuck condition
void triggerStuckAlarm();          // Sıkışma alarmını aktif et // Trigger stuck alarm
bool readIRSensor(int pin);        // Sensör debounce fonksiyonu // Sensor debounce function

// ********************** KURULUM FONKSİYONU ******************** // SETUP FUNCTION
void setup() {
  // Motor pinlerini çıkış olarak ayarla // Set motor pins as output
  pinMode(motorA1, OUTPUT);
  pinMode(motorA2, OUTPUT);
  pinMode(motorB1, OUTPUT);
  pinMode(motorB2, OUTPUT);
  
  // Motor hız kontrol pinlerini ayarla // Set motor speed control pins
  pinMode(ENA, OUTPUT);
  pinMode(ENB, OUTPUT);
  
  // Ultrasonik sensör pinlerini ayarla // Set ultrasonic sensor pins
  pinMode(trigPin, OUTPUT);
  pinMode(echoPin, INPUT);
  
  // Yan sensör pinlerini ayarla (dahili pull-up direnç aktif) // Set side sensor pins (internal pull-up resistor active)
  pinMode(leftSideSensorPin, INPUT_PULLUP);
  pinMode(rightSideSensorPin, INPUT_PULLUP);
  
  // Bumper pinlerini ayarla (dahili pull-up direnç aktif) // Set bumper pins (internal pull-up resistor active)
  pinMode(bumperLeftPin, INPUT_PULLUP);
  pinMode(bumperRightPin, INPUT_PULLUP);
  
  // Uyarı sistem pinleri // Warning system pins
  pinMode(warningLedPin, OUTPUT);
  pinMode(buzzerPin, OUTPUT);
  
  // Motorları başlangıçta durdur // Stop motors initially
  stopMotors();
  currentLeftSpeed = 0;
  currentRightSpeed = 0;
  
  // Rastgele sayı üretici için seed ayarla // Set seed for random number generator
  randomSeed(analogRead(0));
  
  isStuck = false;
  
  // Seri port iletişimi // Serial communication
  Serial.begin(9600);
  
  Serial.println("Sistem baslatildi"); // System started
}

// ****************** MESAFE ÖLÇME FONKSİYONU ******************* // DISTANCE MEASUREMENT FUNCTION
long getDistance() {
  long total = 0;
  int validReadings = 0;
  
  for (int i = 0; i < 3; i++) {
    digitalWrite(trigPin, LOW);
    delayMicroseconds(2);
    digitalWrite(trigPin, HIGH);
    delayMicroseconds(10);
    digitalWrite(trigPin, LOW);
    
    long duration = pulseIn(echoPin, HIGH, SENSOR_TIMEOUT);
    
    if (duration > 0) {
      long distance = duration * 0.034 / 2;
      if (distance >= 2 && distance <= 500) {
        total += distance;
        validReadings++;
      }
    }
    delay(25);
  }
  
  if (validReadings < 2) return 500; 
  return total / validReadings;
}

// *************** SENSÖR DEBOUNCE FONKSİYONU ******************** // SENSOR DEBOUNCE FUNCTION
bool readIRSensor(int pin) {
  int activeCount = 0;
  for (int i = 0; i < 5; i++) {
    if (digitalRead(pin) == SENSOR_ACTIVE) activeCount++;
    delay(2);
  }
  return (activeCount >= 3);
}

// ******************** SIKIŞMA ALGILAMA ************************ // STUCK DETECTION
void checkStuckCondition(long frontDistance) {
  bool leftActive = readIRSensor(leftSideSensorPin);
  bool rightActive = readIRSensor(rightSideSensorPin);
  
  // 1. Köşede sıkışma (ÖN + SOL/SAĞ) // 1. Corner stuck (FRONT + LEFT/RIGHT)
  bool cornerCondition = (frontDistance < FRONT_OBSTACLE_THRESHOLD) && 
                         (frontDistance > 0) && 
                         (leftActive || rightActive);
  
  // 2. Koridorda sıkışma (SOL + SAĞ) // 2. Corridor stuck (LEFT + RIGHT)
  bool corridorCondition = leftActive && rightActive;
  
  // 3. TEK YAN SENSÖR SIKIŞMASI (Yeni eklenen koşul) // 3. SINGLE SIDE SENSOR STUCK (Newly added condition)
  bool singleSideStuck = (leftActive || rightActive) && 
                         (millis() - stuckStartTime > STUCK_DETECTION_TIME);

  // Sıkışma koşulları güncellendi (singleSideStuck eklendi) // Stuck conditions updated (singleSideStuck added)
  if (cornerCondition || corridorCondition || singleSideStuck) {
    if (stuckStartTime == 0) {
      stuckStartTime = millis();
    } else if (millis() - stuckStartTime > STUCK_DETECTION_TIME) {
      isStuck = true;
    }
  } else {
    stuckStartTime = 0; // Reset süreç // Reset process
  }
}

// ******************* MOTOR HIZ AYARLAMA *********************** // MOTOR SPEED SETTING
void setMotors(int speedLeft, int speedRight) {
  if(isStuck) {
    stopMotors();
    return;
  }
  
  // Direk PWM değerleri uygulanıyor // Direct PWM values applied
  analogWrite(ENA, speedLeft);
  analogWrite(ENB, speedRight);
  currentLeftSpeed = speedLeft;
  currentRightSpeed = speedRight;
}

// ******************** İLERİ HAREKET FONKSİYONU  **************** // FORWARD MOVEMENT FUNCTION
void moveForward(int speed) {
  if(isStuck) return;
  
  // Motor devir ayarı. sağ sol ayarlanabilir. // Motor speed adjustment. right left adjustable.
  int leftSpeed = speed;
  int rightSpeed = speed;
  
  // Hızları 0-255 aralığında sınırla // Limit speeds to 0-255 range
  leftSpeed = constrain(leftSpeed, 0, 255);
  rightSpeed = constrain(rightSpeed, 0, 218);
  
  setMotors(leftSpeed, rightSpeed);
  digitalWrite(motorA1, HIGH);
  digitalWrite(motorA2, LOW);
  digitalWrite(motorB1, HIGH);
  digitalWrite(motorB2, LOW);
}

// ******************** GERİ HAREKET FONKSİYONU ***************** // BACKWARD MOVEMENT FUNCTION
void moveBackward(int speedLeft, int speedRight) {
  if(isStuck) return;
  setMotors(speedLeft, speedRight);
  digitalWrite(motorA1, LOW);
  digitalWrite(motorA2, HIGH);
  digitalWrite(motorB1, LOW);
  digitalWrite(motorB2, HIGH);
}

// ******************* SERT SOLA DÖNÜŞ FONKSİYONU *************** // SHARP LEFT TURN FUNCTION
void sharpTurnLeft(int turnSpeed) {
  if(isStuck) return;
  analogWrite(ENA, turnSpeed);
  analogWrite(ENB, turnSpeed);
  digitalWrite(motorA1, LOW);
  digitalWrite(motorA2, HIGH);
  digitalWrite(motorB1, HIGH);
  digitalWrite(motorB2, LOW);
}

// ******************* SERT SAĞA DÖNÜŞ FONKSİYONU *************** // SHARP RIGHT TURN FUNCTION
void sharpTurnRight(int turnSpeed) {
  if(isStuck) return;
  analogWrite(ENA, turnSpeed);
  analogWrite(ENB, turnSpeed);
  digitalWrite(motorA1, HIGH);
  digitalWrite(motorA2, LOW);
  digitalWrite(motorB1, LOW);
  digitalWrite(motorB2, HIGH);
}

// ******************** MOTOR DURDURMA FONKSİYONU *************** // MOTOR STOP FUNCTION
void stopMotors() {
  analogWrite(ENA, 0);
  analogWrite(ENB, 0);
  digitalWrite(motorA1, LOW);
  digitalWrite(motorA2, LOW);
  digitalWrite(motorB1, LOW);
  digitalWrite(motorB2, LOW);
  currentLeftSpeed = 0;
  currentRightSpeed = 0;
}

// ******************** YUMUŞAK DURUŞ FONKSİYONU *************** // SMOOTH STOP FUNCTION
void smoothStop(int duration) {
  int startLeft = currentLeftSpeed;
  int startRight = currentRightSpeed;
  unsigned long startTime = millis();
  
  while (millis() - startTime < duration) {
    float progress = (float)(millis() - startTime) / duration;
    int currentLeft = startLeft - (startLeft * progress);
    int currentRight = startRight - (startRight * progress);
    analogWrite(ENA, currentLeft);
    analogWrite(ENB, currentRight);
    delay(10);
  }
  stopMotors();
}

// ******************** DENGELİ GERİ HAREKET ******************** // BALANCED BACKWARD MOVEMENT
void balancedBackward(int targetSpeed, int duration) {
  if(isStuck) return;
  
  for (int speed = 0; speed <= targetSpeed; speed += ACCELERATION_STEP) {
    digitalWrite(motorA1, LOW);
    digitalWrite(motorA2, HIGH);
    digitalWrite(motorB1, LOW);
    digitalWrite(motorB2, HIGH);
    setMotors(speed, speed);
    delay(ACCELERATION_DELAY);
  }
  delay(duration);
  smoothStop(STOP_DURATION);
}

// **************** YAN SENSÖRLERDEN KAÇINMA ******************** // SIDE SENSOR AVOIDANCE
void avoidSides() {
  if(isStuck) return;
  
  bool leftActive = readIRSensor(leftSideSensorPin);
  bool rightActive = readIRSensor(rightSideSensorPin);
  
  if (leftActive) {
    sharpTurnRight(SIDE_TURN_SPEED);
    delay(SIDE_TURN_DELAY);
    smoothStop(STOP_DURATION/2);
    moveForward(DEFAULT_SPEED);
  }
  else if (rightActive) {
    sharpTurnLeft(SIDE_TURN_SPEED);
    delay(SIDE_TURN_DELAY);
    smoothStop(STOP_DURATION/2);
    moveForward(DEFAULT_SPEED);
  }
}

// ******************** BUMPER KONTROL FONKSİYONU **************** // BUMPER CHECK FUNCTION
bool checkBumpers() {
  if(isStuck) return false;
  
  bool bumperLeft = (digitalRead(bumperLeftPin) == BUMPER_ACTIVE);
  bool bumperRight = (digitalRead(bumperRightPin) == BUMPER_ACTIVE);
  
  if (millis() - lastBumperTime < bumperCooldown) {
    return false;
  }
  
  if (bumperLeft || bumperRight) {
    lastBumperTime = millis();
    smoothStop(STOP_DURATION);
    delay(50);
    balancedBackward(VERY_SLOW_SPEED, BUMPER_BACKWARD_DELAY);
    
    if (bumperLeft && bumperRight) {
      if (random(2) == 0) sharpTurnLeft(AGGRESSIVE_TURN_SPEED);
      else sharpTurnRight(AGGRESSIVE_TURN_SPEED);
    } else if (bumperLeft) {
      sharpTurnRight(AGGRESSIVE_TURN_SPEED);
    } else {
      sharpTurnLeft(AGGRESSIVE_TURN_SPEED);
    }
    delay(BUMPER_TURN_DELAY);
    smoothStop(STOP_DURATION);
    delay(100);
    return true;
  }
  return false;
}

// ******************** SIKIŞMA ALARMİ ************************** // STUCK ALARM
void triggerStuckAlarm() {
  unsigned long currentTime = millis();
  if (currentTime - lastStuckAlarmTime > STUCK_ALARM_INTERVAL) {
    stuckAlarmState = !stuckAlarmState;
    digitalWrite(warningLedPin, stuckAlarmState ? HIGH : LOW);
    if (stuckAlarmState) tone(buzzerPin, 1500);
    else noTone(buzzerPin);
    lastStuckAlarmTime = currentTime;
  }
}

// ******************** SIKIŞMA YÖNETİMİ ************************ // STUCK MANAGEMENT
void handleStuckCondition() {
  stopMotors();
  triggerStuckAlarm();
  
  long frontDistance = getDistance();
  bool leftActive = readIRSensor(leftSideSensorPin);
  bool rightActive = readIRSensor(rightSideSensorPin);
  
  bool cornerCondition = (frontDistance < FRONT_OBSTACLE_THRESHOLD) && 
                         (leftActive || rightActive);
  bool corridorCondition = leftActive && rightActive;
  
  if (!cornerCondition && !corridorCondition) {
    if (clearStuckStart == 0) {
      clearStuckStart = millis();
    } else if (millis() - clearStuckStart > STUCK_CLEAR_TIME) {
      isStuck = false;
      clearStuckStart = 0;
      stuckStartTime = 0;
      digitalWrite(warningLedPin, LOW);
      noTone(buzzerPin);
      balancedBackward(VERY_SLOW_SPEED, 800);
      if (random(2) == 0) sharpTurnLeft(AGGRESSIVE_TURN_SPEED);
      else sharpTurnRight(AGGRESSIVE_TURN_SPEED);
      delay(500);
      smoothStop(300);
    }
  } else {
    clearStuckStart = 0;
  }
}

// *********************** ANA DÖNGÜ **************************** // MAIN LOOP
void loop() {
  if (isStuck) {
    handleStuckCondition();
    return;
  }
  
  long frontDistance = getDistance();
  checkStuckCondition(frontDistance);
  if (isStuck) return;
  if (checkBumpers()) return;
  avoidSides();
  
  // Güncellenmiş hareket mantığı (tek parametreli moveForward) // Updated movement logic (single parameter moveForward)
  if (frontDistance > SLOW_DOWN_DISTANCE) {
    moveForward(DEFAULT_SPEED);
  } 
  else if (frontDistance > OBSTACLE_DISTANCE) {
    moveForward(SLOW_SPEED);
  }
  else {
    balancedBackward(SLOW_SPEED, BACKWARD_DELAY);
    if (random(2) == 0) sharpTurnLeft(AGGRESSIVE_TURN_SPEED);
    else sharpTurnRight(AGGRESSIVE_TURN_SPEED);
    delay(TURN_DELAY);
    smoothStop(STOP_DURATION);
  }
  
  delay(30);
}
