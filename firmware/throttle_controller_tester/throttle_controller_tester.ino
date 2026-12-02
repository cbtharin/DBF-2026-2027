#include "HX711.h"
#include <Arduino.h>
#include <string.h>
HX711 scale;
// =====================================
// 1. HARDWARE CONFIGURATION
// =====================================

const int PWM_PIN = 27;
const int PWM_FREQ = 50;
const int PWM_RESOLUTION = 14;

const int PERIOD_US = 20000;
const int MIN_PULSE_US = 1000; // from rc reciever ER8 radiomaster espresslrs2.4
const int MAX_PULSE_US = 2000; //from rc reciever

const uint32_t COUNTER_STATES = 1UL << PWM_RESOLUTION;
// Load-cell configuration
const int DT_PIN = 26;
const int SCK_PIN = 25;

// Last three raw measurements
long r1, r2, r3;

// Load-cell state
bool loadCellReady = false;

unsigned long lastLoadSampleTime = 0;
unsigned long lastPrintTime = 0;

const unsigned long PRINT_INTERVAL_MS = 100;
const unsigned long SENSOR_TIMEOUT_MS = 500;

// Initial testing limit
const int MAX_THROTTLE = 100;

// Communication timeout in milliseconds
const unsigned long TIMEOUT_MS = 60000;

// =====================================
// 2. SYSTEM STATE
// =====================================

int currentThrottle = 0;
bool enabled = false;

unsigned long lastCommandTime = 0;

char commandBuffer[24];
int bufferIndex = 0;


// =====================================
// 3. MATHEMATICAL CONVERSIONS
// =====================================

int throttleToPulseWidth(int throttlePercent) {

    return MIN_PULSE_US +
        (throttlePercent *
        (MAX_PULSE_US - MIN_PULSE_US)) / 100;
}


uint32_t pulseWidthToDuty(int pulseWidth) {

    return (uint32_t)(
        ((float)pulseWidth / PERIOD_US)
        * COUNTER_STATES + 0.5f
    );
}


// =====================================
// 4. PWM CONTROL
// =====================================

bool setThrottle(int throttlePercent) {

    if (throttlePercent < 0 ||
        throttlePercent > MAX_THROTTLE) {

        Serial.println("ERROR: Invalid throttle");
        return false;
    }

    int pulseWidth =
        throttleToPulseWidth(throttlePercent);

    uint32_t duty =
        pulseWidthToDuty(pulseWidth);

    if (!ledcWrite(PWM_PIN, duty)) {
        Serial.println("ERROR: PWM write failed");
        return false;
    }

    currentThrottle = throttlePercent;

    Serial.print("Throttle: ");
    Serial.print(currentThrottle);
    Serial.print("% | Pulse: ");
    Serial.print(pulseWidth);
    Serial.print(" us | Duty count: ");
    Serial.println(duty);

    return true;
}


// =====================================
// 5. SOFTWARE STOP
// =====================================

void stopMotor() {

    enabled = false;

    if (setThrottle(0)) {
        Serial.println("STOP: Minimum throttle commanded");
    } else {
        Serial.println("FAULT: Disconnect motor power");
    }
}

// =====================================
// LOAD-CELL DATA ACQUISITION
// =====================================

long medianOf3(long a, long b, long c) {

    if ((a <= b && b <= c) ||
        (c <= b && b <= a)) return b;

    if ((b <= a && a <= c) ||
        (c <= a && a <= b)) return a;

    return c;
}


bool initializeLoadCell() {

    scale.begin(DT_PIN, SCK_PIN);

    // Establish zero using 10 readings
    long sum = 0;

    for (int i = 0; i < 10; i++) {

        if (!scale.wait_ready_timeout(1000)) {
            Serial.println("ERROR: HX711 not ready");
            return false;
        }

        sum += scale.read();
    }

    scale.set_offset(sum / 10);

    r1 = r2 = r3 = scale.get_offset();

    lastLoadSampleTime = millis();

    Serial.println("Load cell initialized");

    return true;
}


void readLoadCell() {

    if (!loadCellReady) {
        return;
    }

    if (scale.is_ready()) {

        // Shift measurement history
        r1 = r2;
        r2 = r3;
        r3 = scale.read();

        lastLoadSampleTime = millis();

        long zero = scale.get_offset();

        long raw = r3 - zero;

        long filtered =
            medianOf3(r1, r2, r3) - zero;

        // Transmit measurements every 100 ms
        if (millis() - lastPrintTime >=
            PRINT_INTERVAL_MS) {

            lastPrintTime = millis();

            Serial.print("DATA,");
            Serial.print(lastLoadSampleTime);
            Serial.print(",");
            Serial.print(currentThrottle);
            Serial.print(",");
            Serial.print(raw);
            Serial.print(",");
            Serial.println(filtered);
        }
    }

    // Detect missing sensor measurements
    if (millis() - lastLoadSampleTime >=
        SENSOR_TIMEOUT_MS) {

        loadCellReady = false;

        stopMotor();

        Serial.println("FAULT: Load cell timeout");
    }
}



// =====================================
// 6. COMMAND PROCESSING
// =====================================

void processCommand(char* command) {

    if (strcmp(command, "STOP") == 0) {
        stopMotor();
        return;
    }

    if (strcmp(command, "ARM") == 0) {

        enabled = setThrottle(0);
        lastCommandTime = millis();

        if (enabled) {
            Serial.println("Throttle control enabled");
        }

        return;
    }

    // Reject empty commands
    if (command[0] == '\0') {
        return;
    }

    // Validate numerical input
    int throttle = 0;

    for (int i = 0; command[i] != '\0'; i++) {

        if (command[i] < '0' ||
            command[i] > '9') {

            Serial.println("ERROR: Invalid command");
            stopMotor();
            return;
        }

        throttle = throttle * 10 +
                   (command[i] - '0');

        if (throttle > MAX_THROTTLE) {
            Serial.println("ERROR: Throttle limit");
            stopMotor();
            return;
        }
    }

    if (!enabled) {
        Serial.println("ERROR: Send ARM first");
        return;
    }

    if (setThrottle(throttle)) {
        lastCommandTime = millis();
    } else {
        stopMotor();
    }
}


// =====================================
// 7. SERIAL COMMUNICATION
// =====================================

void readSerialCommands() {

    // Limit work per loop iteration
    int bytesRead = 0;

    while (Serial.available() > 0 &&
           bytesRead < 64) {

        char received = Serial.read();
        bytesRead++;

        if (received == '\r') {
            continue;
        }

        if (received == '\n') {

            commandBuffer[bufferIndex] = '\0';

            processCommand(commandBuffer);

            bufferIndex = 0;

        } else if (bufferIndex <
                   sizeof(commandBuffer) - 1) {

            commandBuffer[bufferIndex++] = received;

        } else {

            bufferIndex = 0;
            stopMotor();

            Serial.println("ERROR: Command too long");
        }
    }
}


// =====================================
// 8. INITIALIZATION
// =====================================

void setup() {

    Serial.begin(115200);

    bool success = ledcAttach(
        PWM_PIN,
        PWM_FREQ,
        PWM_RESOLUTION
    );

    if (!success) {

        Serial.println("ERROR: PWM initialization failed");

        while (true) {
            delay(1000);
        }
    }

    stopMotor();
    loadCellReady = initializeLoadCell();
    Serial.println("------------------------");
    Serial.println("DBF Throttle Controller");
    Serial.println("------------------------");
    Serial.println("ARM  - Enable commands");
    Serial.println("0-10 - Set throttle");
    Serial.println("STOP - Disable throttle");
    Serial.println("Timeout: 5 seconds");
}


// =====================================
// 9. MAIN PROGRAM LOOP
// =====================================


void loop() {

    // 1. Receive and process throttle commands
    readSerialCommands();

    // 2. Check throttle communication timeout
    if (enabled &&
        millis() - lastCommandTime >= TIMEOUT_MS) {

        Serial.println("TIMEOUT: Command expired");

        stopMotor();
    }

    // 3. Collect and transmit load-cell data
    readLoadCell();
}


