#include <SoftwareSerial.h>

// =====================================================
// PIN CONNECTIONS
// =====================================================

// HC-05 Bluetooth
const byte BT_RX_PIN = 2;  // Arduino RX  <- HC-05 TXD
const byte BT_TX_PIN = 3;  // Arduino TX  -> HC-05 RXD through divider

// HC-SR04 ultrasonic sensor
const byte TRIG_PIN = 4;
const byte ECHO_PIN = 7;

// L298N speed pins
const byte ENA_PIN = 5;    // Left motor PWM
const byte ENB_PIN = 6;    // Right motor PWM

// L298N direction pins
const byte IN1_PIN = 8;
const byte IN2_PIN = 9;
const byte IN3_PIN = 10;
const byte IN4_PIN = 12;

// SoftwareSerial uses the order: Arduino RX, Arduino TX
SoftwareSerial bluetooth(BT_RX_PIN, BT_TX_PIN);


// =====================================================
// MOTOR SETTINGS
// =====================================================

// Change this from 0 to 255 to adjust the car's speed.
const int MOTOR_SPEED = 180;

// Change either value to true if that motor runs backward
// when the car is commanded to move forward.
const bool LEFT_MOTOR_REVERSED  = true;
const bool RIGHT_MOTOR_REVERSED = true;


// =====================================================
// BLUETOOTH SETTINGS
// =====================================================

// No stop button is needed.
//
// The app should repeatedly send F, B, L, or R while
// the corresponding button is held.
//
// When commands stop arriving, the car stops automatically.
const unsigned long COMMAND_TIMEOUT_MS = 400;

char currentCommand = 'N';  // N means no active command
unsigned long lastCommandTime = 0;


// =====================================================
// ULTRASONIC SETTINGS
// =====================================================

// The car stops only when an obstacle is 10 cm or closer.
const float STOP_DISTANCE_CM = 10.0;

// The car is only considered "clear" once it's back out past
// this distance. Keeping this above STOP_DISTANCE_CM (hysteresis)
// stops the state machine from flickering in and out of avoidance
// mode when an obstacle sits right at the boundary.
const float CLEAR_DISTANCE_CM = STOP_DISTANCE_CM + 5.0;

// HC-SR04 measurements should not be taken too rapidly.
const unsigned long PING_INTERVAL_MS = 60;

// Three close (or three clear) measurements are required before
// switching state. This rejects occasional false readings.
const byte REQUIRED_CLOSE_READINGS = 3;
const byte REQUIRED_CLEAR_READINGS = 3;

// pulseIn() blocks execution while it waits for the echo pin to
// go low, and that block can eat incoming Bluetooth bytes on
// SoftwareSerial (each byte is ~1.15ms at 9600 baud, and a dropped
// byte during a blocking window is exactly what causes commands to
// go missing intermittently). The old 25000UL timeout covered the
// sensor's full 400cm range, which is far more than this car needs.
// Since only obstacles within ~15cm matter for stopping, we only
// need to wait long enough for an echo from about 50cm away:
//   50cm * 2 / 0.0343 (speed of sound, cm/us) =~ 2915us
// Rounded up with margin. This cuts the max blocking window from
// 25ms down to ~3ms, roughly an 8x reduction.
const unsigned long PULSE_TIMEOUT_US = 3000UL;

unsigned long lastPingTime = 0;
float distanceCm = -1.0;

byte consecutiveCloseReadings = 0;
byte consecutiveClearReadings = 0;
bool obstacleTooClose = false;


// =====================================================
// CAR STATE MACHINE
// =====================================================
//
// FREE_DRIVE: normal manual control. F/B/L/R apply directly.
//             The sensor only intervenes on F -- B/L/R always
//             work, matching the original design intent.
//
// AVOIDING:   entered when the user holds F into an obstacle.
//             The car ignores incoming commands and reverses
//             on its own until the obstacle clears (hysteresis)
//             or a maximum reverse time elapses. The max-time
//             cap exists because there's no rear sensor, so an
//             obstacle behind the car could otherwise let it
//             reverse indefinitely -- tune MAX_REVERSE_MS once
//             you've tested this on your actual course.

enum CarState { FREE_DRIVE, AVOIDING };
CarState carState = FREE_DRIVE;

const unsigned long MAX_REVERSE_MS = 1500;
unsigned long avoidStartTime = 0;


// =====================================================
// SETUP
// =====================================================

void setup() {
  pinMode(TRIG_PIN, OUTPUT);
  pinMode(ECHO_PIN, INPUT);

  pinMode(ENA_PIN, OUTPUT);
  pinMode(ENB_PIN, OUTPUT);

  pinMode(IN1_PIN, OUTPUT);
  pinMode(IN2_PIN, OUTPUT);
  pinMode(IN3_PIN, OUTPUT);
  pinMode(IN4_PIN, OUTPUT);

  digitalWrite(TRIG_PIN, LOW);

  stopMotors();

  Serial.begin(9600);
  bluetooth.begin(9600);

  Serial.println("Bluetooth RC car ready.");
  Serial.println("Commands: F, B, L, R");
}


// =====================================================
// MAIN LOOP
// =====================================================

void loop() {
  readBluetooth();
  updateUltrasonicSensor();

  // Since there is no stop button, stop when commands
  // have not been received recently.
  if (millis() - lastCommandTime > COMMAND_TIMEOUT_MS) {
    currentCommand = 'N';
  }

  switch (carState) {
    case FREE_DRIVE:
      if (currentCommand == 'F' && obstacleTooClose) {
        carState = AVOIDING;
        avoidStartTime = millis();
        Serial.println("Obstacle detected -- auto-reversing.");
      } else {
        applyCommand(currentCommand);
      }
      break;

    case AVOIDING:
      if (!obstacleTooClose) {
        stopMotors();
        carState = FREE_DRIVE;
        Serial.println("Obstacle cleared -- resuming manual control.");
      } else if (millis() - avoidStartTime > MAX_REVERSE_MS) {
        stopMotors();
        carState = FREE_DRIVE;
        Serial.println("Max reverse time reached -- stopping.");
      } else {
        setMotorSpeeds(-MOTOR_SPEED, -MOTOR_SPEED);
      }
      break;
  }
}


// =====================================================
// BLUETOOTH INPUT
// =====================================================

void readBluetooth() {
  while (bluetooth.available() > 0) {
    char incoming = bluetooth.read();

    // Convert lowercase letters to uppercase.
    if (incoming >= 'a' && incoming <= 'z') {
      incoming = incoming - 'a' + 'A';
    }

    // Accept only the four requested commands.
    if (
      incoming == 'F' ||
      incoming == 'B' ||
      incoming == 'L' ||
      incoming == 'R'
    ) {
      currentCommand = incoming;
      lastCommandTime = millis();

      Serial.print("Bluetooth command: ");
      Serial.println(currentCommand);
    }
  }
}


// =====================================================
// COMMAND CONTROL
// =====================================================

void applyCommand(char command) {
  switch (command) {
    case 'F':
      // Both wheels move forward.
      setMotorSpeeds(MOTOR_SPEED, MOTOR_SPEED);
      break;

    case 'B':
      // Both wheels move backward.
      setMotorSpeeds(-MOTOR_SPEED, -MOTOR_SPEED);
      break;

    case 'L':
      // Left motor backward, right motor forward.
      // This rotates the car left.
      setMotorSpeeds(-MOTOR_SPEED, MOTOR_SPEED);
      break;

    case 'R':
      // Left motor forward, right motor backward.
      // This rotates the car right.
      setMotorSpeeds(MOTOR_SPEED, -MOTOR_SPEED);
      break;

    default:
      stopMotors();
      break;
  }
}


// =====================================================
// MOTOR FUNCTIONS
//
// Positive speed = forward
// Negative speed = backward
// Zero = stop
// =====================================================

void setMotorSpeeds(int leftSpeed, int rightSpeed) {
  if (LEFT_MOTOR_REVERSED) {
    leftSpeed = -leftSpeed;
  }

  if (RIGHT_MOTOR_REVERSED) {
    rightSpeed = -rightSpeed;
  }

  driveMotor(
    ENA_PIN,
    IN1_PIN,
    IN2_PIN,
    leftSpeed
  );

  driveMotor(
    ENB_PIN,
    IN3_PIN,
    IN4_PIN,
    rightSpeed
  );
}


void driveMotor(
  byte enablePin,
  byte directionPin1,
  byte directionPin2,
  int requestedSpeed
) {
  requestedSpeed = constrain(requestedSpeed, -255, 255);

  if (requestedSpeed > 0) {
    digitalWrite(directionPin1, HIGH);
    digitalWrite(directionPin2, LOW);
    analogWrite(enablePin, requestedSpeed);
  }
  else if (requestedSpeed < 0) {
    digitalWrite(directionPin1, LOW);
    digitalWrite(directionPin2, HIGH);
    analogWrite(enablePin, -requestedSpeed);
  }
  else {
    analogWrite(enablePin, 0);
    digitalWrite(directionPin1, LOW);
    digitalWrite(directionPin2, LOW);
  }
}


void stopMotors() {
  setMotorSpeeds(0, 0);
}


// =====================================================
// ULTRASONIC SENSOR
// =====================================================

void updateUltrasonicSensor() {
  if (millis() - lastPingTime < PING_INTERVAL_MS) {
    return;
  }

  lastPingTime = millis();
  distanceCm = measureDistanceCm();

  // Only accept measurements inside the HC-SR04's
  // practical measuring range.
  bool validMeasurement =
    distanceCm >= 2.0 &&
    distanceCm <= 400.0;

  if (validMeasurement && distanceCm <= STOP_DISTANCE_CM) {
    // Clearly too close.
    if (consecutiveCloseReadings < REQUIRED_CLOSE_READINGS) {
      consecutiveCloseReadings++;
    }
    consecutiveClearReadings = 0;
  } else if (!validMeasurement || distanceCm >= CLEAR_DISTANCE_CM) {
    // Clearly clear (including "no echo", which means nothing
    // is in range at all).
    if (consecutiveClearReadings < REQUIRED_CLEAR_READINGS) {
      consecutiveClearReadings++;
    }
    consecutiveCloseReadings = 0;
  }
  // else: reading falls in the hysteresis band between
  // STOP_DISTANCE_CM and CLEAR_DISTANCE_CM -- hold both
  // counters steady rather than resetting either one.

  if (!obstacleTooClose && consecutiveCloseReadings >= REQUIRED_CLOSE_READINGS) {
    obstacleTooClose = true;
  } else if (obstacleTooClose && consecutiveClearReadings >= REQUIRED_CLEAR_READINGS) {
    obstacleTooClose = false;
  }

  // Debugging information
  if (validMeasurement) {
    Serial.print("Distance: ");
    Serial.print(distanceCm);
    Serial.print(" cm");

    if (obstacleTooClose) {
      Serial.print(" -- TOO CLOSE");
    }

    Serial.println();
  } else {
    Serial.println("No valid echo -- path treated as clear.");
  }
}


float measureDistanceCm() {
  digitalWrite(TRIG_PIN, LOW);
  delayMicroseconds(2);

  digitalWrite(TRIG_PIN, HIGH);
  delayMicroseconds(10);

  digitalWrite(TRIG_PIN, LOW);

  // Stop waiting after PULSE_TIMEOUT_US. If nothing returns,
  // pulseIn gives zero. See the comment on PULSE_TIMEOUT_US
  // above for why this was shortened from the original 25ms.
  unsigned long echoDuration =
    pulseIn(ECHO_PIN, HIGH, PULSE_TIMEOUT_US);

  if (echoDuration == 0) {
    // No echo is not an obstacle.
    return -1.0;
  }

  return echoDuration * 0.0343 / 2.0;
}
