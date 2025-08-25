// SUPERBOT XP 360  TARİH 17.08.2025 SAAT : 21.18
// Geliştirici: HASSS
// Engellerden kaçan akıllı robot - sıkışma alarmlı

// ********************** PIN TANIMLAMALARI **********************
#define motorA1 5     // Sol motor ileri yön kontrol pini
#define motorA2 6     // Sol motor geri yön kontrol pini
#define motorB1 9     // Sağ motor ileri yön kontrol pini
#define motorB2 10    // Sağ motor geri yön kontrol pini
#define ENA 3         // Sol motor hız kontrol pini (PWM)
#define ENB 11        // Sağ motor hız kontrol pini (PWM)
#define trigPin 4     // Ultrasonik sensör trig pini
#define echoPin 7     // Ultrasonik sensör echo pini
#define leftSideSensorPin 8    // Sol yan engel sensör pini
#define rightSideSensorPin 12  // Sağ yan engel sensör pini
#define bumperLeftPin A0       // Sol bumper (çarpmalı buton) pini
#define bumperRightPin A1      // Sağ bumper (çarpmalı buton) pini
#define warningLedPin 13       // Uyarı LED pini (dahili LED)
#define buzzerPin 2            // Uyarı buzzer pini

// ************************* AYARLAR ***************************
#define SLOW_DOWN_DISTANCE 60   // Yavaşlama mesafesi eşiği (cm)
#define OBSTACLE_DISTANCE 15    // Engel algılama mesafesi (cm)
#define MIN_OBSTACLE_DISTANCE 5 // Minimum engel mesafesi (cm)
#define TURN_DELAY 200          // Standart dönüş süresi (ms)
#define BACKWARD_DELAY 400      // Geri gitme süresi (ms)
#define DEFAULT_SPEED 255       // Varsayılan hareket hızı (0-255)
#define SLOW_SPEED 150          // Yavaş hareket hızı (0-255)
#define VERY_SLOW_SPEED 110     // Çok yavaş hareket hızı (0-255)
#define SIDE_TURN_SPEED 180     // Yan dönüş hızı (0-255)
#define SIDE_TURN_DELAY 40      // Yan sensör dönüş süresi (ms)
#define AGGRESSIVE_TURN_SPEED 150 // Sert dönüş hızı (0-255)
#define BUMPER_BACKWARD_DELAY 600 // Bumper geri gitme süresi (ms)
#define BUMPER_TURN_DELAY 600   // Bumper dönüş süresi (ms)
#define STOP_DURATION 500       // Yumuşak duruş süresi (ms)
#define ACCELERATION_STEP 10    // Geri hareket ivmelenme adımı
#define ACCELERATION_DELAY 30   // İvmelenme adım arası bekleme (ms)
#define SENSOR_TIMEOUT 30000    // Sensör timeout süresi (μs)

// Sıkışma algılama ayarları
#define STUCK_DETECTION_TIME 3000 // Sıkışma algılama süresi (ms)
#define STUCK_CLEAR_TIME 1000     // Sıkışma kalkma süresi (ms)
#define STUCK_ALARM_INTERVAL 200  // Alarm yanıp sönme aralığı (ms)
#define FRONT_OBSTACLE_THRESHOLD 15 // Ön engel eşiği (cm)

// Sensör durum tanımlamaları
#define SENSOR_ACTIVE LOW       // Sensör aktif (LOW seviye)
#define SENSOR_INACTIVE HIGH    // Sensör pasif (HIGH seviye)
#define BUMPER_ACTIVE LOW       // Bumper aktif (LOW seviye)
#define BUMPER_INACTIVE HIGH    // Bumper pasif (HIGH seviye)

// *********************** DEĞİŞKENLER *************************
unsigned long lastBumperTime = 0;  // Son bumper aktivite zamanı
const unsigned long bumperCooldown = 500; // Bumper bekleme süresi (ms)
int currentLeftSpeed = 0;          // Sol motor anlık hızı
int currentRightSpeed = 0;         // Sağ motor anlık hızı
bool isStuck = false;              // Sıkışma durumu

// Sıkışma algılama değişkenleri
unsigned long stuckStartTime = 0;   // Sıkışma başlangıç zamanı
unsigned long clearStuckStart = 0;  // Sıkışma kalkma başlangıç zamanı
unsigned long lastStuckAlarmTime = 0; // Son alarm zamanı
bool stuckAlarmState = false;       // Alarm durumu

// ******************** FONKSİYON PROTOTİPLERİ *******************
void avoidSides();                 // Yan sensörlerden kaçınma
bool checkBumpers();               // Bumper kontrol fonksiyonu
long getDistance();                // Mesafe ölçme fonksiyonu
void setMotors(int speedLeft, int speedRight); // Motor hız ayarı
void moveForward(int speed);       // TEK PARAMETRELİ İleri hareket
void moveBackward(int speedLeft, int speedRight); // Geri hareket
void sharpTurnLeft(int turnSpeed); // Sert sola dönüş
void sharpTurnRight(int turnSpeed);// Sert sağa dönüş
void stopMotors();                 // Motorları durdurma
void smoothStop(int duration);     // Yumuşak duruş fonksiyonu
void balancedBackward(int targetSpeed, int duration); // Dengeli geri hareket
void checkStuckCondition(long frontDistance); // Sıkışma durumunu kontrol et
void handleStuckCondition();       // Sıkışma durumunu yönet
void triggerStuckAlarm();          // Sıkışma alarmını aktif et
bool readIRSensor(int pin);        // Sensör debounce fonksiyonu

// ********************** KURULUM FONKSİYONU ********************
void setup() {
  // Motor pinlerini çıkış olarak ayarla
  pinMode(motorA1, OUTPUT);
  pinMode(motorA2, OUTPUT);
  pinMode(motorB1, OUTPUT);
  pinMode(motorB2, OUTPUT);
  
  // Motor hız kontrol pinlerini ayarla
  pinMode(ENA, OUTPUT);
  pinMode(ENB, OUTPUT);
  
  // Ultrasonik sensör pinlerini ayarla
  pinMode(trigPin, OUTPUT);
  pinMode(echoPin, INPUT);
  
  // Yan sensör pinlerini ayarla (dahili pull-up direnç aktif)
  pinMode(leftSideSensorPin, INPUT_PULLUP);
  pinMode(rightSideSensorPin, INPUT_PULLUP);
  
  // Bumper pinlerini ayarla (dahili pull-up direnç aktif)
  pinMode(bumperLeftPin, INPUT_PULLUP);
  pinMode(bumperRightPin, INPUT_PULLUP);
  
  // Uyarı sistem pinleri
  pinMode(warningLedPin, OUTPUT);
  pinMode(buzzerPin, OUTPUT);
  
  // Motorları başlangıçta durdur
  stopMotors();
  currentLeftSpeed = 0;
  currentRightSpeed = 0;
  
  // Rastgele sayı üretici için seed ayarla
  randomSeed(analogRead(0));
  
  isStuck = false;
  
  // Seri port iletişimi
  Serial.begin(9600);
  
  Serial.println("Sistem baslatildi");
}

// ****************** MESAFE ÖLÇME FONKSİYONU *******************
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

// *************** SENSÖR DEBOUNCE FONKSİYONU ********************
bool readIRSensor(int pin) {
  int activeCount = 0;
  for (int i = 0; i < 5; i++) {
    if (digitalRead(pin) == SENSOR_ACTIVE) activeCount++;
    delay(2);
  }
  return (activeCount >= 3);
}

// ******************** SIKIŞMA ALGILAMA ************************
void checkStuckCondition(long frontDistance) {
  bool leftActive = readIRSensor(leftSideSensorPin);
  bool rightActive = readIRSensor(rightSideSensorPin);
  
  // 1. Köşede sıkışma (ÖN + SOL/SAĞ)
  bool cornerCondition = (frontDistance < FRONT_OBSTACLE_THRESHOLD) && 
                         (frontDistance > 0) && 
                         (leftActive || rightActive);
  
  // 2. Koridorda sıkışma (SOL + SAĞ)
  bool corridorCondition = leftActive && rightActive;
  
  // 3. TEK YAN SENSÖR SIKIŞMASI (Yeni eklenen koşul)
  bool singleSideStuck = (leftActive || rightActive) && 
                         (millis() - stuckStartTime > STUCK_DETECTION_TIME);

  // Sıkışma koşulları güncellendi (singleSideStuck eklendi)
  if (cornerCondition || corridorCondition || singleSideStuck) {
    if (stuckStartTime == 0) {
      stuckStartTime = millis();
    } else if (millis() - stuckStartTime > STUCK_DETECTION_TIME) {
      isStuck = true;
    }
  } else {
    stuckStartTime = 0; // Reset süreç
  }
}

// ******************* MOTOR HIZ AYARLAMA ***********************
void setMotors(int speedLeft, int speedRight) {
  if(isStuck) {
    stopMotors();
    return;
  }
  
  // Direk PWM değerleri uygulanıyor
  analogWrite(ENA, speedLeft);
  analogWrite(ENB, speedRight);
  currentLeftSpeed = speedLeft;
  currentRightSpeed = speedRight;
}

// ******************** İLERİ HAREKET FONKSİYONU  ****************
void moveForward(int speed) {
  if(isStuck) return;
  
  // Motor devir ayarı. sağ sol ayarlanabilir.
  int leftSpeed = speed;
  int rightSpeed = speed;
  
  // Hızları 0-255 aralığında sınırla
  leftSpeed = constrain(leftSpeed, 0, 255);
  rightSpeed = constrain(rightSpeed, 0, 218);
  
  setMotors(leftSpeed, rightSpeed);
  digitalWrite(motorA1, HIGH);
  digitalWrite(motorA2, LOW);
  digitalWrite(motorB1, HIGH);
  digitalWrite(motorB2, LOW);
}

// ******************** GERİ HAREKET FONKSİYONU *****************
void moveBackward(int speedLeft, int speedRight) {
  if(isStuck) return;
  setMotors(speedLeft, speedRight);
  digitalWrite(motorA1, LOW);
  digitalWrite(motorA2, HIGH);
  digitalWrite(motorB1, LOW);
  digitalWrite(motorB2, HIGH);
}

// ******************* SERT SOLA DÖNÜŞ FONKSİYONU ***************
void sharpTurnLeft(int turnSpeed) {
  if(isStuck) return;
  analogWrite(ENA, turnSpeed);
  analogWrite(ENB, turnSpeed);
  digitalWrite(motorA1, LOW);
  digitalWrite(motorA2, HIGH);
  digitalWrite(motorB1, HIGH);
  digitalWrite(motorB2, LOW);
}

// ******************* SERT SAĞA DÖNÜŞ FONKSİYONU ***************
void sharpTurnRight(int turnSpeed) {
  if(isStuck) return;
  analogWrite(ENA, turnSpeed);
  analogWrite(ENB, turnSpeed);
  digitalWrite(motorA1, HIGH);
  digitalWrite(motorA2, LOW);
  digitalWrite(motorB1, LOW);
  digitalWrite(motorB2, HIGH);
}

// ******************** MOTOR DURDURMA FONKSİYONU ***************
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

// ******************** YUMUŞAK DURUŞ FONKSİYONU ***************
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

// ******************** DENGELİ GERİ HAREKET ********************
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

// **************** YAN SENSÖRLERDEN KAÇINMA ********************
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

// ******************** BUMPER KONTROL FONKSİYONU ****************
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

// ******************** SIKIŞMA ALARMİ **************************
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

// ******************** SIKIŞMA YÖNETİMİ ************************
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

// *********************** ANA DÖNGÜ ****************************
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
  
  // Güncellenmiş hareket mantığı (tek parametreli moveForward)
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