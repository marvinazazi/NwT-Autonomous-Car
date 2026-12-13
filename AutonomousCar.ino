
const int LEFT_MOTOR_A  = 5;
const int LEFT_MOTOR_B  = 6;
const int RIGHT_MOTOR_A = 9;
const int RIGHT_MOTOR_B = 10;

const int BUTTON_PIN  = 2;
const int TRIGGER_PIN = 7;
const int ECHO_PIN    = 8;

const int MAX_PWM      = 255;
const int CRUISE_SPEED = 180;

const bool SENSOR_ENABLED = false;

const float SAFETY_DISTANCE_CM       = 20.0;
const float SPEED_OF_SOUND_CM_PER_US = 0.0343;
const float NO_ECHO                  = -1.0;

const unsigned long ECHO_TIMEOUT_US          = 25000UL;
const unsigned long MEASUREMENT_INTERVAL_MS = 70UL;

const int BLOCKED_READINGS_TO_STOP = 2;


class WheelDrive {
private:
    const int forwardPin;
    const int reversePin;

public:
    WheelDrive(int pin1, int pin2)
        : forwardPin(pin1), reversePin(pin2) {}

    void initialize() {
        pinMode(forwardPin, OUTPUT);
        pinMode(reversePin, OUTPUT);

        halt();
    }

    void forward(int power) {
        power = constrain(power, 0, MAX_PWM);

        analogWrite(reversePin, 0);
        analogWrite(forwardPin, power);
    }

    void backward(int power) {
        power = constrain(power, 0, MAX_PWM);

        analogWrite(forwardPin, 0);
        analogWrite(reversePin, power);
    }

    void halt() {
        analogWrite(forwardPin, 0);
        analogWrite(reversePin, 0);
    }
};


WheelDrive leftWheel(LEFT_MOTOR_A, LEFT_MOTOR_B);
WheelDrive rightWheel(RIGHT_MOTOR_A, RIGHT_MOTOR_B);


void moveForward(int power) {
    leftWheel.forward(power);
    rightWheel.forward(power);
}

void moveBackward(int power) {
    leftWheel.backward(power);
    rightWheel.backward(power);
}

void rotateLeft(int power) {
    leftWheel.backward(power);
    rightWheel.forward(power);
}

void rotateRight(int power) {
    leftWheel.forward(power);
    rightWheel.backward(power);
}

void stopVehicle() {
    leftWheel.halt();
    rightWheel.halt();
}


unsigned long lastMeasurementTime = 0;

float currentDistance = NO_ECHO;

int blockedReadings = 0;

bool hasValidMeasurement = false;
bool sensorPathClear     = false;


float measureDistance() {
    digitalWrite(TRIGGER_PIN, LOW);
    delayMicroseconds(2);

    digitalWrite(TRIGGER_PIN, HIGH);
    delayMicroseconds(10);

    digitalWrite(TRIGGER_PIN, LOW);

    unsigned long travelTime = pulseIn(
        ECHO_PIN,
        HIGH,
        ECHO_TIMEOUT_US
    );

    if (travelTime == 0) {
        return NO_ECHO;
    }

    return travelTime * SPEED_OF_SOUND_CM_PER_US / 2.0;
}


void updateObstacleDetection() {
    if (!SENSOR_ENABLED) {
        return;
    }

    unsigned long currentTime = millis();

    if (currentTime - lastMeasurementTime < MEASUREMENT_INTERVAL_MS) {
        return;
    }

    lastMeasurementTime = currentTime;

    currentDistance = measureDistance();

    if (currentDistance == NO_ECHO) {
        hasValidMeasurement = false;
        sensorPathClear = false;
        blockedReadings = BLOCKED_READINGS_TO_STOP;

        stopVehicle();

        Serial.println(F("Warning: No ultrasonic echo"));

        return;
    }

    hasValidMeasurement = true;

    bool obstacleDetected = currentDistance <= SAFETY_DISTANCE_CM;

    if (obstacleDetected) {
        if (blockedReadings < BLOCKED_READINGS_TO_STOP) {
            blockedReadings++;
        }

        if (blockedReadings >= BLOCKED_READINGS_TO_STOP) {
            sensorPathClear = false;
            stopVehicle();
        }
    } else {
        blockedReadings = 0;
        sensorPathClear = true;
    }

    Serial.print(F("Distance: "));
    Serial.print(currentDistance, 1);
    Serial.print(F(" cm | Path: "));

    if (sensorPathClear) {
        Serial.println(F("CLEAR"));
    } else {
        Serial.println(F("BLOCKED"));
    }
}


bool pathIsClear() {
    if (!SENSOR_ENABLED) {
        return true;
    }

    return hasValidMeasurement && sensorPathClear;
}


void setup() {
    Serial.begin(9600);

    leftWheel.initialize();
    rightWheel.initialize();

    pinMode(BUTTON_PIN, INPUT_PULLUP);

    if (SENSOR_ENABLED) {
        pinMode(TRIGGER_PIN, OUTPUT);
        pinMode(ECHO_PIN, INPUT);

        digitalWrite(TRIGGER_PIN, LOW);
    }

    stopVehicle();

    Serial.println(F("NwT Autonomous Car initialized"));

    if (SENSOR_ENABLED) {
        Serial.println(F("Ultrasonic sensor enabled"));
    } else {
        Serial.println(F("Manual operation mode"));
    }
}


void loop() {
    bool buttonPressed = digitalRead(BUTTON_PIN) == LOW;

    if (!buttonPressed) {
        stopVehicle();
    }

    updateObstacleDetection();

    buttonPressed = digitalRead(BUTTON_PIN) == LOW;

    if (buttonPressed && pathIsClear()) {
        moveForward(CRUISE_SPEED);
    } else {
        stopVehicle();
    }
}

// Next: Implement obstacle avoidance.
