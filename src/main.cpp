#include <Arduino.h>
#include <BasicStepperDriver.h>
#include <DRV8825.h>
#include <Servo.h>
#include <Wire.h>
#include <U8g2lib.h>

// ============================================================
// CONFIGURATION - Change these values to calibrate your MMU
// ============================================================

// Stepper
#define MICROSTEPS 16
#define RPM 300
#define STEPS_PER_REV 200
#define MOTOR_STEPS (STEPS_PER_REV * MICROSTEPS)

// Pin mappings
#define STEP_PIN 55
#define DIR_PIN 54
#define ENABLE_PIN 38
#define SERVO_PIN 11

// Sensors (HIGH = filament detected)
#define LANE1_PIN 3      // X_MIN
#define LANE2_PIN 2      // X_MAX
#define LANE3_PIN 14     // Y_MIN
#define LANE4_PIN 15     // Y_MAX
#define COLLECTOR_PIN 19 // Z_MIN

// Calibration values (tune these!)
#define SERVO_ANGLE_LANE1 55
#define SERVO_ANGLE_LANE2 95
#define SERVO_ANGLE_LANE3 130
#define SERVO_ANGLE_LANE4 160
#define SERVO_ANGLE_DISENGAGE 0 // Return to 0 to disengage lanes

#define FEED_STEPS_COLLECTOR 10000
#define FEED_STEPS_FORWARD 180000 // Steps to push filament to extruder
#define FEED_STEPS_REVERSE 190000 // Steps to retract
#define FORWARD_ACCELL 8000
#define REVERSE_ACCELL 200
#define EXTRUDE_MM 10.0  // mm to extrude after load
#define RETRACT_MM -10.0 // mm to retract after unload


#define TIMEOUT_MS 30000 // Max time for sensor detection

// ============================================================
// GLOBALS
// ============================================================

// Objects
DRV8825 stepper(MOTOR_STEPS, STEP_PIN, DIR_PIN, ENABLE_PIN);
Servo servo;
// U8G2_SSD1306_128x32_UNIVISION_F_HW_I2C display(U8G2_R0);
U8G2_SSD1306_128X32_UNIVISION_F_HW_I2C display(U8G2_R0);

// State machine
enum State
{
    IDLE,
    LOADING_SERVO,
    LOADING_FEED,
    LOADING_WAIT,
    LOADING_EXTRUDE,
    LOADING_DISENGAGE,
    UNLOADING_RETRACT,
    UNLOADING_REVERSE,
    UNLOADING_DISENGAGE,
    ERROR_STATE
};

State currentState = IDLE;
int currentLane = 1;
int defaultLane = 1;
bool hasFilament = false;
unsigned long stateStartTime = 0;
int errorCode = 0;
uint8_t next_lane = 0;

// Command buffer
String inputBuffer = "";

// ============================================================
// FUNCTION PROTOTYPES
// ============================================================

void processCommand(String cmd);
void updateDisplay();
void handleError(int code);
void sendGCode(String gcode);
void moveServo(int angle);
// void feedStepper(long steps);
void enableStepper(bool enable);
void mmu_state_machine();

String scheduled_command = "";
unsigned long scheduled_command_time;

// schedule a gcode command to send
// only one scheduled command allowed
// time in millis
void schedule_gcode(unsigned long time = 0, String msg = ""){
    if(time == 0 && msg.length() <= 1){
        if(scheduled_command_time != 0){
            if(millis() >= scheduled_command_time){
                sendGCode(scheduled_command);
                scheduled_command = "";
                scheduled_command_time = 0;
            }
        }
    }else{
        Serial.println("Scheduled msg: " + msg + " will send in " + String(time) + " ms");
        scheduled_command = msg;
        scheduled_command_time = time + millis();
    }
    
}

// ============================================================
// SETUP
// ============================================================

void setup()
{
    // Serial for debug
    Serial.begin(115200);

    // Serial1 for printer communication
    Serial2.begin(115200);

    // Initialize pins
    pinMode(ENABLE_PIN, OUTPUT);
    digitalWrite(ENABLE_PIN, HIGH); // Start with stepper disabled

    pinMode(LANE1_PIN, INPUT_PULLUP);
    pinMode(LANE2_PIN, INPUT_PULLUP);
    pinMode(LANE3_PIN, INPUT_PULLUP);
    pinMode(LANE4_PIN, INPUT_PULLUP);
    pinMode(COLLECTOR_PIN, INPUT_PULLUP);

    // Initialize stepper
    stepper.setEnableActiveState(LOW);
    stepper.begin(RPM, MICROSTEPS);
    stepper.setRPM(RPM); // Speed in mm/min
    stepper.setSpeedProfile(BasicStepperDriver::Mode::LINEAR_SPEED, FORWARD_ACCELL, FORWARD_ACCELL);
    // stepper.disable();
    enableStepper(false); // Disabled by default

    // Initialize servo
    servo.attach(SERVO_PIN);
    moveServo(SERVO_ANGLE_DISENGAGE); // Start at disengaged position

    // Initialize display
    // display.setBusClock(400000);
    display.begin();
    display.setFont(u8g2_font_helvB08_tr);

    Serial.println("LH Stinger Pico MMU Ready");
    // Serial.println("Send A1 P1 to load lane 1");

    updateDisplay();
}
static unsigned long preDisplayUpdate = 0;
static unsigned long lastDisplayUpdate = 0;
static unsigned int displayUpdateMs = 0;
long steps_remaining;

// ============================================================
// MAIN LOOP
// ============================================================

void loop()
{
    // 1. Handle incoming printer commands
    while (Serial2.available())
    {
        char c = Serial2.read();
        if (c == '\n')
        {
            processCommand(inputBuffer);
            inputBuffer = "";
        }
        else if (c != '\r')
        {
            inputBuffer += c;
        }
    }

    while (Serial.available())
    {
        char c = Serial.read();
        if (c == '\n')
        {
            processCommand(inputBuffer);
            inputBuffer = "";
        }
        else if (c != '\r')
        {
            inputBuffer += c;
        }
    }

    // 2. Update stepper (non-blocking)
    stepper.nextAction();
    steps_remaining = stepper.getStepsRemaining();
    
    schedule_gcode();

    mmu_state_machine();

    // 4. Update display periodically
    
    if (millis() - lastDisplayUpdate > 200 && stepper.getCurrentState() == BasicStepperDriver::STOPPED)
    {
        preDisplayUpdate = millis();
        updateDisplay();
        lastDisplayUpdate = millis();
        displayUpdateMs = lastDisplayUpdate - preDisplayUpdate;
    }


}

void mmu_state_machine(){
    // 3. State machine
    switch (currentState)
    {
    case IDLE:
        if(steps_remaining == 0 && stepper.isEnabled()){
            stepper.disable();
        }
        break;

    case LOADING_SERVO:
        // Enable stepper for upcoming movement
        enableStepper(true);
        stepper.setSpeedProfile(BasicStepperDriver::Mode::LINEAR_SPEED, FORWARD_ACCELL, REVERSE_ACCELL);
        // Wait for servo to move
        // delay(100); // Simple delay for servo movement
        currentState = LOADING_FEED;
        stateStartTime = millis();
        break;

    case LOADING_FEED:
        // Feed filament forward
        // feedStepper(FEED_STEPS_FORWARD);
        stepper.startMove(FEED_STEPS_FORWARD);
        currentState = LOADING_WAIT;
        stateStartTime = millis();
        break;

    case LOADING_WAIT:
        // Wait for filament to reach collector
        if (digitalRead(COLLECTOR_PIN) == HIGH)
        {
            // Filament detected!
            hasFilament = true;
            stepper.stop();
            stepper.startMove(FEED_STEPS_FORWARD);
            // feedStepper(FEED_STEPS_FORWARD);
            currentState = LOADING_EXTRUDE;
            stateStartTime = millis();
            Serial.println("Filament loaded successfully");
        }
        else if (millis() - stateStartTime > TIMEOUT_MS)
        {
            handleError(1); // No filament detected
        }
        break;

    case LOADING_EXTRUDE:
        // Send extrude command to printer

        //   Serial.println(steps_remaining);
        if (steps_remaining == 500)
        {
            // marlin on elegoo is a pice of shit
            // this is the workaround for resuming the printer
            sendGCode("M876 S1");
            schedule_gcode(20000, "M876 S1");

        }
        if (steps_remaining == 0)
        {
            currentState = LOADING_DISENGAGE;
            updateDisplay();
        }

        break;

    case LOADING_DISENGAGE:
        // Move servo back to disengaged position
        moveServo(SERVO_ANGLE_DISENGAGE);
        //   delay(100); // Wait for servo to move

        // Disable stepper since we're done moving
        enableStepper(false);

        // marlin on elegoo is a pice of shit
        // this is the workaround for resuming the printer

        // sendGCode("M876 S1");
        // schedule_gcode(20000, "M876 S1");

        currentState = IDLE;
        Serial.println("Load complete - Servo disengaged");
        updateDisplay();
        break;

    case UNLOADING_RETRACT:
        // Enable stepper for retraction
        // sendGCode("G0 E" + String(RETRACT_MM) + " F3000");
        delay(100);

        enableStepper(true);
        stepper.setSpeedProfile(BasicStepperDriver::Mode::LINEAR_SPEED, REVERSE_ACCELL, FORWARD_ACCELL);
        // Retract filament
        // feedStepper(-FEED_STEPS_REVERSE);
        stepper.startMove(-FEED_STEPS_REVERSE);
        currentState = UNLOADING_REVERSE;
        stateStartTime = millis();
        break;

    case UNLOADING_REVERSE:
        // Wait for retract to complete
        if (steps_remaining == 0 && !hasFilament && next_lane == 0)
        {
            // Send retract command to printer
            // sendGCode("G0 E" + String(RETRACT_MM) + " F3000");
            hasFilament = false;
            currentState = UNLOADING_DISENGAGE;
            stateStartTime = millis();
        }

        // A3 special, swap fillament
        if (steps_remaining == 0 && !hasFilament && next_lane != 0){
            currentLane = next_lane;
            next_lane = 0;
            // Move servo to lane
            int angle;
            switch (currentLane)
            {
            case 1:
                angle = SERVO_ANGLE_LANE1;
                break;
            case 2:
                angle = SERVO_ANGLE_LANE2;
                break;
            case 3:
                angle = SERVO_ANGLE_LANE3;
                break;
            case 4:
                angle = SERVO_ANGLE_LANE4;
                break;
            }
            moveServo(angle);
            currentState = LOADING_SERVO;
            stateStartTime = millis();
        }

        if (digitalRead(COLLECTOR_PIN) == LOW && hasFilament)
        {
            // Filament detected!
            hasFilament = false;
            stepper.stop();
            stepper.startMove(-FEED_STEPS_COLLECTOR);
            // feedStepper(-FEED_STEPS_COLLECTOR);
            stateStartTime = millis();
            Serial.println("Filament unloaded successfully");
        }
        else if (millis() - stateStartTime > TIMEOUT_MS)
        {
            handleError(2); // fillament stuck unloading
        }

        break;

    case UNLOADING_DISENGAGE:
        // Move servo to disengaged position
        moveServo(SERVO_ANGLE_DISENGAGE);
        delay(100); // Wait for servo to move

        // Disable stepper
        enableStepper(false);

        currentState = IDLE;
        Serial.println("Unload complete - Servo disengaged");
        updateDisplay();
        break;

    case ERROR_STATE:
        // Disable stepper in error state
        enableStepper(false);
        break;
    }
}

// ============================================================
// COMMAND PROCESSING
// ============================================================

void processCommand(String cmd)
{
    cmd.trim();
    if (cmd.length() == 0)
        return;

    Serial.print("Received: ");
    Serial.println(cmd);

    // Parse command
    if (!cmd.startsWith("MMU.")){
        return;
    }
    char cmdType = cmd.charAt(4);

    // Extract parameter (everything after 'P')
    int param = 0;
    int pIndex = cmd.indexOf('P');
    if (pIndex != -1)
    {
        param = cmd.substring(pIndex + 1).toInt();
    }

    if (cmdType != 'A')
    {
        Serial.println("unknown command " + cmdType);
        return;
    }
    // Get the number
    int cmdNum = cmd.substring(5, pIndex == -1 ? cmd.length() : pIndex).toInt();

    switch (cmdNum)
    {
    case 1:
    { // A1 P<n> - Load lane
        if (currentState == ERROR_STATE)
        {
            Serial.println("ERROR: Must reset first (A13)");
            return;
        }
        if (currentState != IDLE)
        {
            Serial.println("ERROR: Busy with another operation");
            return;
        }
        if (param < 1 || param > 4)
        {
            Serial.println("ERROR: Lane must be 1-4");
            return;
        }

        // Check if lane has filament
        int lanePin;
        switch (param)
        {
        case 1:
            lanePin = LANE1_PIN;
            break;
        case 2:
            lanePin = LANE2_PIN;
            break;
        case 3:
            lanePin = LANE3_PIN;
            break;
        case 4:
            lanePin = LANE4_PIN;
            break;
        }

        if (digitalRead(lanePin) != HIGH)
        {
            Serial.println("ERROR: No filament in lane " + String(param));
            // handleError(2); // disable errors in lane inputs for now
            // return;
        }
        // sendGCode("M104 S200");
        // Start loading sequence
        currentLane = param;
        currentState = LOADING_SERVO;

        // Move servo to lane
        int angle;
        switch (param)
        {
        case 1:
            angle = SERVO_ANGLE_LANE1;
            break;
        case 2:
            angle = SERVO_ANGLE_LANE2;
            break;
        case 3:
            angle = SERVO_ANGLE_LANE3;
            break;
        case 4:
            angle = SERVO_ANGLE_LANE4;
            break;
        }
        moveServo(angle);

        Serial.println("Loading lane " + String(param));
        updateDisplay();
        break;
    }

    case 2:
    { // A2 - Unload
        if (currentState == ERROR_STATE)
        {
            Serial.println("ERROR: Must reset first (A13)");
            return;
        }
        if (currentState != IDLE)
        {
            Serial.println("ERROR: Busy with another operation");
            return;
        }
        if (!hasFilament)
        {
            Serial.println("No filament to unload");
            return;
        }
        // sendGCode("M104 S200");
        currentState = UNLOADING_RETRACT;

        int angle;
        switch (currentLane)
        {
        case 1:
            angle = SERVO_ANGLE_LANE1;
            break;
        case 2:
            angle = SERVO_ANGLE_LANE2;
            break;
        case 3:
            angle = SERVO_ANGLE_LANE3;
            break;
        case 4:
            angle = SERVO_ANGLE_LANE4;
            break;
        }
        moveServo(angle);
        Serial.println("Unloading filament");
        updateDisplay();
        break;
    }

    // A3 Px unload previus lane, load next
    case 3:

        if (currentState == ERROR_STATE)
            {
                Serial.println("ERROR: Must reset first (A13)");
                return;
            }
            if (currentState != IDLE)
            {
                Serial.println("ERROR: Busy with another operation");
                return;
            }
            if (param < 1 || param > 4)
            {
                Serial.println("ERROR: Lane must be 1-4");
                return;
            }

            // Check if lane has filament
            int lanePin;
            switch (param)
            {
            case 1:
                lanePin = LANE1_PIN;
                break;
            case 2:
                lanePin = LANE2_PIN;
                break;
            case 3:
                lanePin = LANE3_PIN;
                break;
            case 4:
                lanePin = LANE4_PIN;
                break;
            }

            if (digitalRead(lanePin) != HIGH)
            {
                Serial.println("ERROR: No filament in lane " + String(param));
                // handleError(2); // ingnore lane inputs for now
                // return;
            }

            // Start loading sequence2
            // currentLane = param;
            // sendGCode("M104 S200");
            next_lane = param;
            currentState = UNLOADING_RETRACT;

            Serial.println("current lane " + String(currentLane));
            Serial.println("next lane " + String(next_lane));

            // Move servo to lane
            int angle;
            switch (currentLane)
            {
            case 1:
                angle = SERVO_ANGLE_LANE1;
                break;
            case 2:
                angle = SERVO_ANGLE_LANE2;
                break;
            case 3:
                angle = SERVO_ANGLE_LANE3;
                break;
            case 4:
                angle = SERVO_ANGLE_LANE4;
                break;
            }
            moveServo(angle);

            Serial.println("Unloading lane " + String(param));
            updateDisplay();

    break;

    case 9:
    { // A9 - Status (debug only)
        Serial.println("--- MMU Status ---");
        Serial.println("State: " + String(currentState));
        Serial.println("Loaded Lane: " + String(currentLane));
        Serial.println("Filament loaded: " + String(hasFilament? "YES" : "NO"));
        Serial.println("Default lane: " + String(defaultLane));
        Serial.println("Error code: " + String(errorCode));
        Serial.println("Stepper enabled: " + String(!digitalRead(ENABLE_PIN)));
        Serial.println("Lanes 1:" + String(digitalRead(LANE1_PIN)? 'F' : 'E') + " 2:" + String(digitalRead(LANE2_PIN)? 'F' : 'E') + \
                        " 3:" + String(digitalRead(LANE3_PIN)? 'F' : 'E') + " 4:" + String(digitalRead(LANE4_PIN)? 'F' : 'E'));
        Serial.println("Colector: " + String(digitalRead(COLLECTOR_PIN)? 'F' : 'E'));
        Serial.println("Display time: " + String(lastDisplayUpdate - preDisplayUpdate) + " ms");
        break;
    }

    case 13:
    { // A13 - Reset error
        if (currentState == ERROR_STATE)
        {
            currentState = IDLE;
            errorCode = 0;
            hasFilament = false;
            enableStepper(false);
            moveServo(SERVO_ANGLE_DISENGAGE);
            Serial.println("Error reset");
            updateDisplay();
        }
        break;
    }

    case 18:
    { // A18 P<n> - Set default lane
        if (param < 1 || param > 4)
        {
            Serial.println("ERROR: Lane must be 1-4");
            return;
        }
        defaultLane = param;
        Serial.println("Default lane set to " + String(param));
        break;
    }

    case 25:
    { // A25 P<a> - Move servo (calibration)
        if (param < 0 || param > 180)
        {
            Serial.println("ERROR: Angle must be 0-180");
            return;
        }
        moveServo(param);
        Serial.println("Servo moved to " + String(param) + " degrees");
        break;
    }

    case 40:
    { // A40 P<steps> - Feed forward (calibration)
        enableStepper(true);
        // feedStepper(param);
        stepper.startMove(param);
        // Note: stepper will remain enabled, you can send A40 again or A41
        // Or wait for auto-disable? For calibration, better to keep enabled
        // We'll disable after a timeout in the calibration handler
        Serial.println("Feeding forward " + String(param) + " steps");
        break;
    }

    case 41:
    { // A41 P<steps> - Feed reverse (calibration)
        enableStepper(true);
        // feedStepper(-param);
        stepper.startMove(-param);
        Serial.println("Feeding reverse " + String(param) + " steps");
        break;
    }

    default:
        Serial.println("Unknown command: A" + String(cmdNum));
        break;
    }
}

// ============================================================
// HELPER FUNCTIONS
// ============================================================

void moveServo(int angle)
{
    servo.write(angle);
    delay(100); // Simple delay for servo movement
}

// void feedStepper(long steps)
// {
//     stepper.startMove(steps);
//     // Wait for movement to start
//     //   while (stepper.getStepsRemaining() > 0) {
//     //     stepper.nextAction();
//     //   }
// }

void sendGCode(String gcode)
{
    Serial2.println(gcode);
    Serial.println("Sent to printer: " + gcode);
}

void enableStepper(bool enable)
{
    if (enable)
    {
        // digitalWrite(ENABLE_PIN, LOW); // LOW = enabled (active low)
                                       // Serial.println("Stepper ENABLED");
        stepper.enable();
    }
    else
    {
        // digitalWrite(ENABLE_PIN, HIGH); // HIGH = disabled
                                        // Serial.println("Stepper DISABLED");
        stepper.disable();
    }
}

void handleError(int code)
{
    currentState = ERROR_STATE;
    errorCode = code;
    enableStepper(false); // Disable stepper on error
    Serial.println("ERROR " + String(code));
    updateDisplay();
}

// Add these at the top of your file
#define OLED_WIDTH 128
#define OLED_HEIGHT 32

// Lane status structure
struct LaneStatus {
    bool hasFilament;
    bool isActive;
    bool isFeeding;
    bool isUnfeeding;
};

LaneStatus lanes[5]; // Index 1-4 for lanes, 0 unused

// Helper function to check filament in a lane
bool checkLaneFilament(uint8_t lane) {
    int lanePin;
    switch (lane) {
        case 1: lanePin = LANE1_PIN; break;
        case 2: lanePin = LANE2_PIN; break;
        case 3: lanePin = LANE3_PIN; break;
        case 4: lanePin = LANE4_PIN; break;
        default: return false;
    }
    return (digitalRead(lanePin) == HIGH); // HIGH means filament present (adjust based on your wiring)
}

// Update lane statuses
void updateLaneStatus() {
    for (int i = 1; i <= 4; i++) {
        lanes[i].hasFilament = checkLaneFilament(i);
        lanes[i].isActive = (currentLane == i);
        lanes[i].isFeeding = (currentState == LOADING_FEED && currentLane == i);
        lanes[i].isUnfeeding = (currentState == UNLOADING_REVERSE && currentLane == i);
    }
}

// Get state symbol
const char* getStateSymbol(uint8_t state) {
    switch (state) {
        case IDLE: return "IDLE";
        case LOADING_SERVO: return "LOAD";
        case LOADING_FEED: return "FEED";
        case LOADING_WAIT: return "WAIT";
        case LOADING_EXTRUDE: return "EXTRD";
        case LOADING_DISENGAGE: return "DISC";
        case UNLOADING_RETRACT: return "RETR";
        case UNLOADING_REVERSE: return "REV";
        case UNLOADING_DISENGAGE: return "DISC";
        case ERROR_STATE: return "ERR";
        default: return "UNKN";
    }
}

// Draw lane indicator with arrow
void drawLane(int x, int y, uint8_t laneNum, bool hasFilament, bool isActive, bool isFeeding, bool isUnfeeding) {
    // Draw lane box
    display.drawFrame(x, y, 28, 14);
    
    // Draw lane number
    display.setCursor(x + 2, y + 10);
    display.print(laneNum);
    
    // Draw filament indicator (filled circle if present)
    if (hasFilament) {
        display.drawDisc(x + 20, y + 7, 3);
    } else {
        display.drawCircle(x + 20, y + 7, 3);
    }
    
    // Draw arrow above active lane
    if (isActive) {
        // Arrow pointing up to active lane
        // display.drawTriangle(
        //     x + 14, y - 4,     // Top point
        //     x + 10, y,         // Bottom left
        //     x + 18, y          // Bottom right
        // );
        display.drawDisc(x + 14, y - 2, 3);
        
        // If feeding, draw down arrow inside
        if (isFeeding) {
            display.drawTriangle(
                x + 14, y + 14,    // Bottom point
                x + 10, y + 10,    // Top left
                x + 18, y + 10     // Top right
            );
        }
        
        // If unfeeding, draw up arrow inside
        if (isUnfeeding) {
            display.drawTriangle(
                x + 14, y,         // Top point
                x + 10, y + 4,     // Bottom left
                x + 18, y + 4      // Bottom right
            );
        }
    }
}

void updateDisplay() {
    display.clearBuffer();
    // display.setFont(u8g2_font_helvB08_tr);
    
    // Update lane statuses
    updateLaneStatus();
    
    // === TOP ROW: State and Lane Info ===
    display.setCursor(0, 11);
    display.print("[");
    display.print(getStateSymbol(currentState));
    display.print("]");
    
    // Show current lane
    display.setCursor(56, 11);
    display.print("L");
    display.print(currentLane);
    
    // Collector filament status
    display.setCursor(80, 11);
    display.print("C: ");

    if (digitalRead(COLLECTOR_PIN) == HIGH) {
        display.drawDisc(display.getCursorX() + 5, display.getCursorY() - 5, 3);
    } else {
        display.drawCircle(display.getCursorX() + 5, display.getCursorY() - 5, 3);
    }
    
    // Error code if in error state
    if (currentState == ERROR_STATE) {
        display.setCursor(100, 11);
        display.print("E");
        display.print(errorCode);
    }
    
    // === Separator Line ===
    display.drawHLine(0, 14, 128);
    
    // === BOTTOM ROW: 4 Lanes ===
    int laneWidth = 28;
    int spacing = 4;
    int startX = 4;
    
    for (int i = 1; i <= 4; i++) {
        int x = startX + (i - 1) * (laneWidth + spacing);
        int y = 18;
        
        drawLane(
            x, 
            y, 
            i,
            lanes[i].hasFilament,
            lanes[i].isActive,
            lanes[i].isFeeding,
            lanes[i].isUnfeeding
        );
    }
    
    display.sendBuffer();
}