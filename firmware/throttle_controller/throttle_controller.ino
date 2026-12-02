// // set gpio pins as constant
// const int PWM_PIN = 27;
// const int PWM_FREQ = 50;
// const int PWM_RESOLUTION = 16;

// const int PERIOD_US = 20000;
// const int MAX_DUTY = 65535;

// void setup() {
//     Serial.begin(115200); // inititalizes usb serial connection

//     bool success = ledcAttach( //this fuunction configures the hardware PWM peripheral and success stores a boolean value correlating to if it worked
//         PWM_PIN,
//         PWM_FREQ,
//         PWM_RESOLUTION
//     );

//     if (!success) {
//         Serial.println("PWM initialization failed");

//         while (true) {
//             delay(1000);
//         }
//     }

//     int pulseWidth = 1000;

//     uint32_t duty = (uint32_t)( // var type is ungigned 32-bit integer
//         (pulseWidth / (float)PERIOD_US) * MAX_DUTY // need to float to prevent integer division truncation i.e 1/2 gives 0 instead of 0.5
//     );

//     ledcWrite(PWM_PIN, duty); // updates the PWM output duty cycle

//     Serial.println("PWM initialized");
//     Serial.println(duty);
// }

// //The expected output is a repeating 1000 µs HIGH pulse every 20 ms. The expected calculated duty value is approximately 3276.
// void loop() {
//     // Hardware generates PWM continuously.
// }

// int throttleToPulseWidth(int throttlePercent) {
//   //convert 0-100% to 1000-2000 us
// }

// uint32_t pulseWidthToDuty() {
//   //convert pulse with to LEDC duty value
// }
// when making the gui have a dial that is 10 position to get to full throttle or even in 5% increments 

#include <Arduino.h>
#include <string.h>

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

    readSerialCommands();

    if (enabled &&
        millis() - lastCommandTime >= TIMEOUT_MS) {

        Serial.println("TIMEOUT: Command expired");

        stopMotor();
    }
}


