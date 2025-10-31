
#include <MeAuriga.h>
#include <Wire.h>

#define ALL_LEDS 0
#define LEDNUM 12  // Auriga on-board light ring has 12 LEDs
#define LED_PIN 44

#define TRIG_PIN 3
#define ECHO_PIN 2
#define GYRO_ADDR 0x69
#define PULSE 9
#define BUZZER_PIN 45
float RATIO = 39.267;
float DIAMETER = 6.5;
#define DIST_WHEEL 155
float pi = 3.1416;
float circumference = DIAMETER * pi;
uint8_t currentPWM = 100;
bool debugMode = false;
bool generalFirstTime = false;
int StopDistance = 20;
int distance = 0;
unsigned long currentTime;
bool buzzerActive = false;
unsigned long lastBuzzerTime = 0;
bool buzzerState = false;
bool buzzerTogglePressed = false;
int avant[] = { 1, 2, 3, 5, 4 };
int back[] = { 12, 6, 7, 8, 9, 10, 11 };
int frontLeft[] = { 12, 1, 2, 3 };
int frontRight[] = { 3, 4, 5, 6 };
String lastCommand = "";
bool buttonPressed = false;
bool buttonLastState = false;



MeGyro gyro(0, GYRO_ADDR);
MeEncoderOnBoard encoderRight(SLOT1);
MeEncoderOnBoard encoderLeft(SLOT2);


MeRGBLed led_ring(0, LEDNUM);
MeUltrasonicSensor ultra(PORT_10);


enum RobotCommand { ARRET,
                    FORWARD,
                    BACKWARD,
                    LEFT,
                    RIGHT,
};
RobotCommand currentCommand;
enum AutoRobot { AUTO,
                 NOT_AUTO };
AutoRobot autoR = NOT_AUTO;
String input;


void rightEncoderISR() {
  if (digitalRead(encoderRight.getPortB()) == 0)
    encoderRight.pulsePosMinus();
  else
    encoderRight.pulsePosPlus();
}

void leftEncoderISR() {
  if (digitalRead(encoderLeft.getPortB()) == 0)
    encoderLeft.pulsePosMinus();
  else
    encoderLeft.pulsePosPlus();
}

void setupEncoders() {
  attachInterrupt(encoderRight.getIntNum(), rightEncoderISR, RISING);
  attachInterrupt(encoderLeft.getIntNum(), leftEncoderISR, RISING);

  encoderRight.setPulse(PULSE);
  encoderLeft.setPulse(PULSE);
  encoderRight.setRatio(RATIO);
  encoderLeft.setRatio(RATIO);
  encoderRight.setPosPid(1.8, 0, 1.2);
  encoderLeft.setPosPid(1.8, 0, 1.2);
  encoderRight.setSpeedPid(0.18, 0, 0);
  encoderLeft.setSpeedPid(0.18, 0, 0);

  // Config PWM
  TCCR1A = _BV(WGM10);
  TCCR1B = _BV(CS11) | _BV(WGM12);
  TCCR2A = _BV(WGM21) | _BV(WGM20);
  TCCR2B = _BV(CS21);
}


void setup() {
  // Initialize serial communication
  Serial.begin(115200);
  setupEncoders();
  gyro.begin();
  led_ring.setpin(LED_PIN);
  pinMode(BUZZER_PIN, OUTPUT);


  currentCommand = ARRET;
}

void loop() {
  currentTime = millis();
  distance = distanceTask(currentTime);
  robotTask(distance, currentTime);

  ledTask(currentTime);
  debugPrintTask(currentTime);
  gyro.update();
}

#pragma region RobotTasks

void robotTask(int distance, unsigned long currentTime) {

  switch (autoR) {
    case NOT_AUTO:
      regularTask();
      break;

    case AUTO:
      autoTask(distance);
      break;
  }
  buzzerTask(currentTime);
}


void regularTask() {

  switch (currentCommand) {
    case ARRET:
      arretTask();
      break;
    case BACKWARD:
      backwardTask();
      break;
    case RIGHT:
      rightTask();
      break;
    case LEFT:
      leftTask();
      break;
    case FORWARD:
      forwardTask();
      break;
  }
}

void autoTask(int distance) {

  if (StopDistance >= distance) {

    setAutoMode(NOT_AUTO);
    currentCommand = ARRET;
  } else {
    forwardTask();
  }
}

void arretTask() {

  if (generalFirstTime) {
    encoderLeft.setMotorPwm(0);
    encoderRight.setMotorPwm(0);
    generalFirstTime = false;
  }
}

void forwardTask() {
  static double zAngleGoal = 0.0;
  static double error = 0.0;
  static double previousError = 0.0;
  static double output = 0;
  const double kp = 10;  //6.75 de base
  const double kd = 1.0;


  if (generalFirstTime) {
    zAngleGoal = gyro.getAngleZ();
    encoderLeft.setMotorPwm(currentPWM);
    encoderRight.setMotorPwm(-currentPWM);
    generalFirstTime = false;
    return;
  }
  error = gyro.getAngleZ() - zAngleGoal;
  output = kp * error + kd * (error - previousError);
  previousError = error;

  encoderLeft.setMotorPwm(currentPWM - output);
  encoderRight.setMotorPwm(-currentPWM - output);
}

void backwardTask() {
  static double zAngleGoal = 0.0;
  static double previousError = 0.0;
  static double output = 0;
  const double kp = 10;  //6.75 de base
  const double kd = 1.0;
  static double error = 0.0;


  if (generalFirstTime) {
    zAngleGoal = gyro.getAngleZ();
    encoderLeft.setMotorPwm(-currentPWM);
    encoderRight.setMotorPwm(currentPWM);
    generalFirstTime = false;
    return;
  }

  error = gyro.getAngleZ() - zAngleGoal;
  output = kp * error + kd * (error - previousError);
  previousError = error;

  encoderLeft.setMotorPwm(-currentPWM - output);
  encoderRight.setMotorPwm(currentPWM - output);
}

void rightTask() {


  if (generalFirstTime) {
    encoderLeft.setMotorPwm(0);
    encoderRight.setMotorPwm(0);
    generalFirstTime = false;
  }

  encoderLeft.setMotorPwm(currentPWM);
  encoderRight.setMotorPwm(currentPWM);
}

void leftTask() {


  if (generalFirstTime) {
    encoderLeft.setMotorPwm(0);
    encoderRight.setMotorPwm(0);
    generalFirstTime = false;
  }
  encoderLeft.setMotorPwm(-currentPWM);
  encoderRight.setMotorPwm(-currentPWM);
}

#pragma endregion
void ledTask(unsigned long currentTime) {
  static unsigned long lastBlink = 0;
  static bool blinkFlag = false;
  int blinkRate = 300;
  int frontLed = 5;
  int backLed = 7;
  int headLight = 4;
  static unsigned long lastTime;
  int refreshRate = 75;

  if (currentTime - lastBlink >= blinkRate) {
    lastBlink = currentTime;
    blinkFlag = !blinkFlag;
  }
  if (currentTime - lastTime >= refreshRate) {
    lastTime = currentTime;

    if (autoR == NOT_AUTO) {
      switch (currentCommand) {
        case ARRET:
          for (int i = 0; i < backLed; i++) {
            led_ring.setColor(back[i], 255, 0, 0);
          }
          break;

        case BACKWARD:
          led_ring.setColor(0, 0, 0, 0);
          break;

        case RIGHT:

          if (blinkFlag) {
            for (int i = 0; i < headLight; i++) {
              led_ring.setColor(frontRight[i], 100, 50, 0);
            }
          } else {
            led_ring.setColor(0, 0, 0, 0);
          }
          break;

        case LEFT:
          if (blinkFlag) {
            for (int i = 0; i < headLight; i++) {
              led_ring.setColor(frontLeft[i], 100, 50, 0);
            }
          } else {
            led_ring.setColor(0, 0, 0, 0);
          }
          break;

        case FORWARD:
          led_ring.setColor(0, 0, 0, 0);
          break;

        default:
          break;
      }
    } else {

      if (blinkFlag) {
        ledAction(50, 50, 0);
      } else {
        ledAction(0, 0, 0);
      }
    }

    led_ring.show();
  }
}



void serialEvent() {
  static String receivedData = "";

  if (!Serial.available()) return;

  receivedData = Serial.readStringUntil('\n');
  parseData(receivedData);
}

/**
  Fonction servant à analyser les données reçues.
  "parse" veut dire analyser
*/
void parseData(String& receivedData) {
  bool isFromBLE = false;  // Indicateur de source des données

  if (receivedData.length() >= 2) {
    // Vérifier si les deux premiers octets sont 0xFF55 (BLE)
    if ((uint8_t)receivedData[0] == 0xFF && (uint8_t)receivedData[1] == 0x55) {
      isFromBLE = true;
      // Supprimer les deux premiers octets
      receivedData.remove(0, 2);
    }
    // Vérifier si les deux premiers caractères sont "!!" (Moniteur Série)
    else if (receivedData.startsWith("!!")) {
      // Supprimer les deux premiers caractères
      receivedData.remove(0, 2);
    } else {
      // En-tête non reconnue
      Serial.print(F("Données non reconnues : "));
      Serial.println(receivedData);
      return;
    }
  } else {
    Serial.print(F("Données trop courtes : "));
    Serial.println(receivedData);
    return;
  }

  // Découpage de la commande et des paramètres
  int firstComma = receivedData.indexOf(',');


  if (firstComma == -1) {
    // Pas de virgule, donc c'est une commande sans paramètres
    handleCommand(receivedData);
  } else {
    // Il y a des paramètres
    String command = receivedData.substring(0, firstComma);
    String params = receivedData.substring(firstComma + 1);
    handleCommandWithParams(command, params);
  }
}

// Fonction pour gérer une commande sans paramètres
void handleCommand(String command) {
  // Utilisation d'un switch pour les commandes sans paramètres
  if (lastCommand != command) {
    lastCommand = command;
  }

  char cmd = command[0];
  switch (cmd) {

    case 'd':
      debugMode = !debugMode;
      break;

    case 'K':
      buzzerActive = true;
      buzzerTogglePressed = true;
      break;

    case 'F':
      setCommand(FORWARD);
      break;
    case 'L':
      setCommand(LEFT);
      break;
    case 'B':
      setCommand(BACKWARD);
      break;
    case 'R':
      setCommand(RIGHT);
      break;
    case 'S':
      setCommand(ARRET);
      break;

    default:
      Serial.print(F("Commande inconnue sans paramètres : "));
      Serial.println(command);
      break;
  }
  if (cmd != 'K') {
    buzzerActive = false;
    buzzerTogglePressed = false;
  }
}


// Fonction pour gérer une commande avec paramètres
void handleCommandWithParams(String command, String params) {

  // char cmd = command[0];
  command.trim();
  params.trim();
  if (lastCommand != command) {
    lastCommand = command;
  }

  // on isole juste la partie avant la première virgule (au cas où tu reçois "AUTO,50")
  int firstComma = command.indexOf(',');
  if (firstComma != -1) {
    command = command.substring(0, firstComma);
  }
  if (command == "l") {
    commandLight(params);
  } else if (command == "p") {
    changeSpeed(params);
  } else if (command == "AUTO") {
    autoBegin(params);
  } else {
    Serial.print(F("Commande inconnue avec paramètres : "));
    Serial.print(command);
    Serial.print(F(", "));
    Serial.println(params);
  }
}

#pragma region COMMANDES
void changeSpeed(String param) {
  int newSpeed = param.toInt();
  if (newSpeed >= 0 && newSpeed <= 255) {
    currentPWM = newSpeed;
    Serial.print(F("Vitesse PWM changée à : "));
    Serial.println(currentPWM);
  } else {
    Serial.println(F("Valeur de vitesse invalide (0–255)"));
  }
}

void autoBegin(String param) {
  int min = 10;
  int max = 300;

  if (min <= param.toInt() && max >= param.toInt()) {
    StopDistance = param.toInt();
    setAutoMode(AUTO);
  } else {
    Serial.println("sa la raté le auto");
  }
}


void ledAction(int r, int g, int b) {
  led_ring.setColor(r, g, b);
  led_ring.show();
}

void ledAction(int idx, int r, int g, int b) {
  // Mettre à jour la couleur de toutes les LEDs de l'anneau
  if (idx == 0) {
    led_ring.setColor(r, g, b);
  } else {
    led_ring.setColorAt(idx, r, g, b);
  }

  led_ring.show();
}

void commandLight(String params) {
  int commaCount = countCharOccurrences(params, ',');

  // Vérifie le nombre de paramètres en comptant les virgules
  if (commaCount == 2) {
    // Trois paramètres (r, g, b) pour définir toute la couleur de l'anneau
    int r = params.substring(0, params.indexOf(',')).toInt();
    params = params.substring(params.indexOf(',') + 1);
    int g = params.substring(0, params.indexOf(',')).toInt();
    int b = params.substring(params.indexOf(',') + 1).toInt();

    ledAction(r, g, b);  // Appel pour affecter l'ensemble de l'anneau
  } else if (commaCount == 3) {
    // Quatre paramètres (idx, r, g, b) pour définir une LED spécifique
    int idx = params.substring(0, params.indexOf(',')).toInt();
    params = params.substring(params.indexOf(',') + 1);
    int r = params.substring(0, params.indexOf(',')).toInt();
    params = params.substring(params.indexOf(',') + 1);
    int g = params.substring(0, params.indexOf(',')).toInt();
    int b = params.substring(params.indexOf(',') + 1).toInt();

    ledAction(idx, r, g, b);  // Appel pour affecter une LED spécifique
  } else {
    Serial.println(F("Commande lumière invalide"));
  }
}

#pragma endregion

#pragma region HELPERS
int countCharOccurrences(const String& str, char ch) {
  int count = 0;
  for (int i = 0; i < str.length(); i++) {
    if (str[i] == ch) {
      count++;
    }
  }
  return count;
}
#pragma endregion

int distanceTask(unsigned long currentTime) {

  static unsigned long lastTime;
  static int newDistance;
  int rate = 50;

  if (currentTime - lastTime >= rate) {
    lastTime = currentTime;
    distance = ultra.distanceCm();
  }

  return distance;
}

void setCommand(RobotCommand newCommand) {
  if (newCommand != currentCommand) {
    currentCommand = newCommand;
    generalFirstTime = true;
  }
}
void setAutoMode(AutoRobot newMode) {
  if (newMode != autoR) {
    autoR = newMode;
    generalFirstTime = true;
  }
}

void buzzerTask(unsigned long currentTime) {

  if (buzzerActive) {
    analogWrite(BUZZER_PIN, 100);
    return;
  }


  if (currentCommand == BACKWARD) {
    unsigned long interval = 300;
    if (currentTime - lastBuzzerTime >= interval) {
      lastBuzzerTime = currentTime;
      buzzerState = !buzzerState;
      analogWrite(BUZZER_PIN, buzzerState ? 100 : 0);
    }
  } else {

    analogWrite(BUZZER_PIN, 0);
  }
}

void debugPrintTask(unsigned long currentTime) {
  static unsigned long lastTime = 0;
  int rate = 200;

  if (currentTime - lastTime >= rate) {
    lastTime = currentTime;
    if (debugMode) {

      if (autoR == AUTO) {
        Serial.println("EN auto");
        Serial.print("Distance de stop");
        Serial.println(StopDistance);
        Serial.print("Distance detecté :");
        Serial.println(distance);
      } else {
        Serial.print("Vitesse en pwm:");
        Serial.println(currentPWM);
        Serial.print("Buzzer ");
        Serial.println(buzzerActive ? "activé" : "désactivé");
      }
      Serial.print("Derniere commande : ");
      Serial.println(lastCommand);
    }
  }
}

void checkButton(bool currentState) {
  if (currentState && !buttonLastState) {

    buzzerActive = !buzzerActive;
  }
  buttonLastState = currentState;
}
