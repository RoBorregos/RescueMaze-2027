#include <Arduino.h>
#include <stdint.h>
#include "config.h"
#include "chassis.h"
#include "imu.h"
#include "movements.h"

// Global and never copied: the encoder interrupts keep pointers into the Chassis motors.
Chassis g_chassis;
Imu g_imu;
Movements g_movements;

static constexpr uint32_t kImuWaitMs = 2000;     // Max wait for the first heading at startup
static constexpr uint32_t kPrintPeriodMs = 100;  // Telemetry over USB, 10 times per second

static uint32_t last_loop_us = 0;
static uint32_t last_print_ms = 0;
static MoveStatus last_status = MoveStatus::kIdle;

// Text typed in the serial monitor, until Enter is pressed.
static char command_buffer[32];
static uint8_t command_length = 0;

// Motor test (command m): one motor at fixed power, PIDs off.
static constexpr uint32_t kMotorTestMs = 1000;
static const char* const kMotorNames[MotorID::kCount] = {"FL", "FR", "BL", "BR"};
static int8_t test_motor = -1;       // Index 0..3 of the motor under test, -1 = no test running
static uint32_t test_start_ms = 0;

static void printHelp() {
    Serial.println("Commands (type and press Enter):");
    Serial.println("  a <cm>   advance, negative = backward   e.g. a 28");
    Serial.println("  t <deg>  turn, + right / - left         e.g. t 90");
    Serial.println("  p        pause the current move");
    Serial.println("  r        resume the paused move");
    Serial.println("  s        stop and cancel the move");
    Serial.println("  i        print the current state");
    Serial.println("  m <n> <pwr> test motor n (1-4) for 1 s   e.g. m 1 80");
    Serial.println("  k <w|t|h> <kp> <ki> <kd>  PID gains: wheels/turn/heading");
}

static void printTelemetry() {
    Serial.print(millis());
    Serial.print(",status=");
    Serial.print(static_cast<int>(g_movements.getStatus()));
    Serial.print(",heading=");
    Serial.print(g_imu.getHeading());
    Serial.print(",target=");
    Serial.print(g_movements.getTargetHeading());
    Serial.print(",dist_l=");
    Serial.print(g_chassis.getLeftDistance());
    Serial.print(",dist_r=");
    Serial.print(g_chassis.getRightDistance());
    Serial.print(",speed_l=");
    Serial.print(g_chassis.getLeftSpeed());
    Serial.print(",speed_r=");
    Serial.println(g_chassis.getRightSpeed());
}

// "m <motor 1-4> <power>". Does not wait: updateMotorTest() stops it later.
static void startMotorTest(const char* args) {
    char* rest;
    long number = strtol(args, &rest, 10);  // First number: the motor
    int power = atoi(rest);                 // Second number: the power
    if (number < 1 || number > MotorID::kCount || power == 0) {
        Serial.println("use: m <motor 1-4> <power -255..255>   e.g. m 1 80");
        return;
    }
    test_motor = number - 1;                // M1 is index 0
    test_start_ms = millis();
    g_chassis.testMotor(test_motor, power);
    Serial.print("testing M");
    Serial.print(number);
    Serial.print(" ");
    Serial.println(kMotorNames[test_motor]);
}

// Stops the motor test after kMotorTestMs and prints what the encoder counted.
static void updateMotorTest() {
    if (test_motor < 0) return;                              // No test running
    if (millis() - test_start_ms < kMotorTestMs) return;     // Not finished yet
    g_chassis.stop();
    Serial.print("M");
    Serial.print(test_motor + 1);
    Serial.print(" ");
    Serial.print(kMotorNames[test_motor]);
    Serial.print(": ticks=");
    Serial.print(g_chassis.getMotorTicks(test_motor));
    Serial.print(", distance_cm=");
    Serial.println(g_chassis.getMotorDistance(test_motor));
    test_motor = -1;
}

// "k <w|t|h> <kp> <ki> <kd>": change PID gains without recompiling. Lost on reboot.
static void setGains(const char* args) {
    while (*args == ' ') args++;          // Skip spaces
    char which = args[0];                 // w = wheels, t = turn, h = heading

    float gains[3];                       // kp, ki, kd
    const char* cursor = args + 1;
    for (uint8_t n = 0; n < 3; n++) {
        char* end;
        gains[n] = strtod(cursor, &end);
        if (end == cursor) {              // No number found there
            Serial.println("use: k <w|t|h> <kp> <ki> <kd>   e.g. k w 2 10 0");
            return;
        }
        cursor = end;                     // Next number starts where this one ended
    }

    switch (which) {
        case 'w': g_chassis.setWheelGains(gains[0], gains[1], gains[2]);     Serial.print("wheel");   break;
        case 't': g_movements.setTurnGains(gains[0], gains[1], gains[2]);    Serial.print("turn");    break;
        case 'h': g_movements.setHeadingGains(gains[0], gains[1], gains[2]); Serial.print("heading"); break;
        default:
            Serial.println("use: k <w|t|h> <kp> <ki> <kd>   e.g. k w 2 10 0");
            return;
    }
    Serial.print(" gains: kp=");
    Serial.print(gains[0]);
    Serial.print(" ki=");
    Serial.print(gains[1]);
    Serial.print(" kd=");
    Serial.println(gains[2]);
}

// Runs one typed line
static void runCommand(const char* line) {
    while (*line == ' ') line++;          // Skip spaces at the start
    char command = line[0];
    float value = atof(line + 1);         // The number after the letter (0 if none)

    bool is_move = (command == 'a' || command == 't');
    if (is_move && !g_imu.isReady()) {
        Serial.println("no heading from the BNO085, cannot move");
        return;
    }
    if (is_move && g_movements.isBusy() || test_motor >= 0) {
        Serial.println("busy: wait for 'done' or send s");
        return;
    }

    switch (command) {
        case 'a':
            g_movements.startAdvance(value);
            Serial.print("advance ");
            Serial.print(value);
            Serial.println(" cm");
            break;
        case 't':
            g_movements.startTurn(value);
            Serial.print("turn ");
            Serial.print(value);
            Serial.println(" deg");
            break;
        case 'p':
            Serial.println(g_movements.pause() ? "paused" : "nothing to pause");
            break;
        case 'r':
            Serial.println(g_movements.resume() ? "resumed" : "nothing to resume");
            break;
        case 's':
            g_movements.cancel();
            test_motor = -1; 
            Serial.println("stopped");
            break;
        case 'm':
            if (g_movements.isBusy() || test_motor >= 0) {
                Serial.println("busy: wait for 'done' or send s");
                break;
            }
            startMotorTest(line + 1);
            break;
        case 'k':
            setGains(line + 1);
            break;
        case 'i':
            printTelemetry();
            break;
        default:
            printHelp();
            break;
    }
}

// Collects the characters typed in the serial monitor. Only reads what has already arrived, the control loop keeps 10 ms.
static void readSerialCommands() {
    while (Serial.available() > 0) {
        char c = static_cast<char>(Serial.read());
        if (c == '\n' || c == '\r') {
            if (command_length > 0) {
                command_buffer[command_length] = '\0';
                runCommand(command_buffer);
                command_length = 0;
            }
        } 
        
        else if (command_length < sizeof(command_buffer) - 1) {
            command_buffer[command_length] = c;
            command_length++;
        }
    }
}

// Prints a line when a move finishes or is aborted.
static void reportStatusChange() {
    MoveStatus status = g_movements.getStatus();
    if (status == last_status) return;
    if (status == MoveStatus::kDone) {
        Serial.println("done");
        printTelemetry();
    } else if (status == MoveStatus::kTimeout) {
        Serial.println("timeout: move aborted");
        printTelemetry();
    }
    last_status = status;
}

void setup() {
    Serial.begin(Comms::kUsbBaudRate);

    printHelp();

    g_chassis.begin(); //Motor and PID setup for each wheel
    if (!g_imu.begin()) {
        Serial.println("IMU failed to initialize");
    }

     // Wait for the first heading, so the robot starts with heading 0.
    uint32_t wait_start_ms = millis();
    while (!g_imu.isReady() && millis() - wait_start_ms < kImuWaitMs) {
        g_imu.update();
    }

    g_movements.begin(&g_chassis, &g_imu); //Connect the Movements class to the Chassis class

    Serial.println(g_imu.isReady() ? "start" : "no heading, moves disabled");
    last_loop_us = micros();
}

void loop() {
    // Fixed period control loop. Nothing in here blocks or waits.
    uint32_t now_us = micros();
    if (now_us - last_loop_us < Control::kPeriodMs * 1000UL) return;

    float dt = (now_us - last_loop_us) / 1000000.0f;
    last_loop_us = now_us;

    readSerialCommands();     // 1. Orders typed in the monitor
    g_imu.update();           // 2. Read the heading
    g_movements.update(dt);   // 3. Advance / turn logic
    g_chassis.update(dt);     // 4. Wheel speed PIDs
    reportStatusChange();     // 5. Say "done" when a move ends
    updateMotorTest();        // 6. Stop the motor test after kMotorTestMs

    // Telemetry only while something is moving, so the monitor stays readable.
    if (g_movements.isBusy() && millis() - last_print_ms >= kPrintPeriodMs) {
        last_print_ms = millis();
        printTelemetry();   
    }
}