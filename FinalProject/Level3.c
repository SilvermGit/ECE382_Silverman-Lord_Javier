#include <stdbool.h>
#include <stdint.h>
#include "msp.h"                    // MSP432 microcontroller library
#include "../inc/Clock.h"           // System clock management
#include "../inc/CortexM.h"         // Cortex M specific functions
#include "../inc/PWM.h"             // PWM signal control
#include "../inc/LaunchPad.h"       // MSP432 LaunchPad functionality
#include "../inc/UART0.h"           // UART for data transmission
#include "../inc/Motor.h"           // Motor control
#include "../inc/Bump.h"            // Bump sensors
#include "../inc/ADC14.h"           // Analog-to-digital converter
#include "../inc/TimerA1.h"         // Timer A1
#include "../inc/TimerA2.h"         // Timer A2
#include "../inc/IRDistance.h"      // Infrared distance measurement
#include "../inc/Nokia5110.h"       // Nokia LCD
#include "../inc/LPF.h"             // Low-pass filter
#include "../inc/Classifier.h"
#include "../inc/Tachometer.h"      // Tachometer for motor feedback

#define SIDEMIN    212   // smallest side distance to the wall in mm
#define SIDEMAX    354   // largest side distance to wall in mm
#define CENTERMIN  150   // min distance to the wall in the front
#define CENTEROPEN 600   // distance to the wall between open/blocked
#define IRMIN      50    // min possible reading of IR sensor
#define IRMAX      800   // max possible reading of IR sensor

// This macro limits a value within a specified minimum and maximum range.
// MINMAX ensures that the value of X stays within the bounds [Min, Max].
// If X is less than Min, it’s set to Min. If X is greater than Max, it’s set to Max.
// This helps prevent overflows or invalid values that could interfere with system stability.
// Usage example:
//      x = MINMAX(0, 100, x);  // This limits x to be between 0 and 100.
// Parameters:
// - Min: The minimum allowable value for X.
// - Max: The maximum allowable value for X.
// - X: The variable being constrained.
#define MINMAX(Min, Max, X) ((X) < (Min) ? (Min) : ((X) > (Max) ? (Max) : (X)))

// PWM parameters for controlling motor speeds.
#define PWM_AVERAGE 320                // Average PWM for balancing
#define SWING 300
#define PWMIN (PWM_AVERAGE - SWING)    // Minimum PWM threshold
#define PWMAX (PWM_AVERAGE + SWING)    // Maximum PWM threshold

// This divider scales down the controller output by dividing it inside the Controller.
// Specifically, (Kp * error) / GAIN_DIVIDER is used to compute the controller output.
// This allows us to select real (non-integer) values for Kp, such as 1.01, 2.43, and 3.75,
// which increases flexibility in tuning Kp.
// Without this scaling, we would be restricted to integer values like 1, 2, and 3.
// Note: Using a floating-point type for Kp would slow down computations significantly—over 1000 times.
// By using integers with a divider, we maintain computational efficiency while achieving precise tuning.
#define GAIN_DIVIDER 100

#define TURN_VALUE 100
#define LEFT_MOTOR_VALUE 450
#define RIGHT_MOTOR_VALUE 465
#define FORWARD_DIST 290

// Controller gain: experimentally determined to achieve system stability.
// static int16_t Kp = 250; // This Kp value is actually 2.5  because it will be divided by GAIN_DIVIDER.
// static int16_t Kp = 0;               // Stable Kp value of 100 (1.0 due to GAIN_DIVIDER)
static int16_t Kp = 75; // 75 works well

// Boolean flag to enable or disable the controller function.
static bool IsControllerEnabled = false;

// LCD update rate: used to track number of controller executions for display.
static uint8_t NumControllerExecuted = 0;

// Data buffers for storing performance data, such as error and duty cycle values.
#define BUFFER_SIZE 3000             // Buffer for 20 seconds of data (at 50Hz controller rate)
static int32_t ErrorBuffer[BUFFER_SIZE];          // Stores controller error values
static uint16_t LeftDutyBuffer[BUFFER_SIZE];      // Stores left motor duty cycles
static uint16_t RightDutyBuffer[BUFFER_SIZE];     // Stores right motor duty cycles
static uint16_t BufferIndex = 0;                  // Index for data buffering
static int16_t  LeftDistance_mm;   // Distance traveled by the left motor (in mm)
static int16_t  RightDistance_mm;  // Distance traveled by the right motor (in mm)

// IR distance variables to store readings from wall sensors (in mm).
int32_t Left, Center, Right;          // Distances to the left, center, and right walls
int32_t Error = 0;                    // Error signal for wall following

// Control parameters for various states (distances and duty cycles)
#define FRWD_DIST       700   // Replace this line for forward distance
#define BKWD_DIST       90    // Replace this line for backward distance
#define TR90_DIST       112   // Replace this line for 90 degree turn
#define TR60_DIST       74    // Replace this line for 60 degree turn
#define TR30_DIST       37    // Replace this line for 30 degree turn
#define TR15_DIST       18    // Replace this line for 15 degree turn

#define NUM_STATES      5     // Number of robot states
#define LEN_STR_STATE   5     // String length for state names
static char strState[NUM_STATES][LEN_STR_STATE] = {"STOP", "FRWD", "BKWD", "LFTR", "RGTR"};  // State names

typedef enum {
    Stop = 0,      // Stop state
    Forward = 1,       // Move forward
    ManualForward = 2,      // Move backward
    TurnLeft = 3,      // Turn left
    TurnRight = 4      // Turn right
} state_t;

static state_t CurrentState = Forward;  // Initial state: Forward
static state_t NextState = Forward;     // Next state variable

typedef struct command {
    uint16_t left_permil;     // PWM duty cycle for the left wheel
    uint16_t right_permil;    // PWM duty cycle for the right wheel
    void (*MotorFunction)(uint16_t, uint16_t);  // Motor function to call (e.g., Motor_Forward)
    int32_t dist_mm;          // Wheel displacement in mm
} command_t;

static command_t ControlCommands[NUM_STATES] = {
    {0,   0,   &Motor_Stop,        0},          // Stop indefinitely
    {LEFT_MOTOR_VALUE, RIGHT_MOTOR_VALUE, &Motor_Forward,   FORWARD_DIST},  // Move forward until bump sensor triggered
    {LEFT_MOTOR_VALUE, RIGHT_MOTOR_VALUE, &Motor_Forward,  FORWARD_DIST},  // Move backward for 90mm
    {TURN_VALUE, TURN_VALUE, &Motor_TurnLeft,    0},          // Turn left
    {TURN_VALUE, TURN_VALUE, &Motor_TurnRight,   0}           // Turn right
};


scenario_t Classification;

// string representation for LCD display
char StrScenario[][11] = {  "Error     ",
                            "L2Close   ",
                            "R2Close   ",
                            "RL2Close  ",
                            "C2Close   ",
                            "LC2Close  ",
                            "RC2Close  ",
                            "RLC2Close ",
                            "Straight  ",
                            "LeftTurn  ",
                            "RightTurn ",
                            "TeeJoint  ",
                            "LeftJoint ",
                            "RightJoint",
                            "CrossRoad ",
                            "Blocked   "};

// Function to send analysis data to PC via UART communication.
static void TxBuffer(void) {

    // Step 1: Wait for button release.
    // Ensures the function starts only after any active button press is released.
    while(LaunchPad_SW() || Bump_Read()) {
        Clock_Delay1ms(200); LaunchPad_RGB(RGB_OFF); // Turn off LED
        Clock_Delay1ms(200); LaunchPad_RGB(RED);     // Turn on red LED
    }

    uint8_t isTxEnabled = 0; // Flag to determine if data transmission is enabled

    while(1) {
        // Display prompt on LCD screen
        Nokia5110_Clear();
        Nokia5110_OutString("Tx Buffer?");
        Nokia5110_SetCursor2(2,1);  Nokia5110_OutString("Bump: Y/N");
        Nokia5110_SetCursor2(4,1);  Nokia5110_OutString("SW to Cont.");

        // Step 2: Wait for SW button press.
        while(!LaunchPad_SW()) {
            // Update Y/N indicator based on `isTxEnabled` status.
            Nokia5110_SetCursor2(1,12);
            Nokia5110_OutString(isTxEnabled ? "Y" : "N");

            // Toggle `isTxEnabled` if a bump switch is pressed.
            if (Bump_Read()) {
                isTxEnabled ^= 1; // Toggle between Y/N
            }

            // Flash the blue LED during screen update.
            BLUELED ^= 1;
            Clock_Delay1ms(200);
        }

        // Step 3: Transmit buffer data if `isTxEnabled` is true.
        if(isTxEnabled) {
            UART0_OutString("\n\r***Receiving buffer data***\n\r");

            // Transmit each buffer element over UART
            for (int i = 0; i < BUFFER_SIZE; i++) {
                UART0_OutUDec(i); UART0_OutChar(',');
                UART0_OutSDec(ErrorBuffer[i]); UART0_OutChar(',');
                UART0_OutSDec(LeftDutyBuffer[i]); UART0_OutChar(',');
                UART0_OutSDec(RightDutyBuffer[i]); UART0_OutString("\n\r");
            }

            // Display transmission completion message.
            Nokia5110_SetCursor2(4,1);
            Nokia5110_OutString("TX is Done   ");
            Nokia5110_SetCursor2(5,1);
            Nokia5110_OutString("SW to Cont.");

            // Wait for SW button press to exit transmission mode.
            while(!LaunchPad_SW());
            Clock_Delay1ms(500);
        } else {
            // If `isTxEnabled` is false, exit the function.
            break;
        }
    }

    // Flash the yellow LED to indicate the end of the function.
    for(int k = 0; k < 5; k++){
        LaunchPad_RGB(YELLOW);
        Clock_Delay1ms(100);
        LaunchPad_RGB(RGB_OFF);
        Clock_Delay1ms(100);
    }
}

// Clears and initializes the LCD display with default text and formatting
static void LCDClear(void) {

    // Set the contrast level; 0xB1 works well on the red SparkFun display.
    // Adjust this from 0xA0 (lighter) to 0xCF (darker) if needed.
    uint8_t const contrast = 0xB1;
    Nokia5110_SetContrast(contrast);  // Apply the contrast setting
    Nokia5110_Clear();                // Clear the entire display screen

    // Display initial text for each measurement label on the LCD.
    Nokia5110_OutString("Kp:");  // Display program ID and Kp label at the top
    Nokia5110_SetCursor2(2,1); Nokia5110_OutString("Classifier");

    Nokia5110_SetCursor2(4, 1); Nokia5110_OutString("CRD  X   Y  ");

}

// Updates the LCD display with real-time data values for Kp, left, center, right distances, and error.
static void LCDOut(void) {
    // Update the Kp gain value at a predefined position.
    Nokia5110_SetCursor2(1,8); Nokia5110_OutUDec(Kp, 5);

    // Display classification.
    Nokia5110_SetCursor2(3,1); Nokia5110_OutString(StrScenario[Classification]); // Taking the value at the array, and outputting the string

    Nokia5110_SetCursor2(5, 1); Nokia5110_OutSDec(LeftDistance_mm, 6);
    Nokia5110_SetCursor2(5, 7); Nokia5110_OutSDec(RightDistance_mm, 6);
}

// Periodic ADC sampling function for IR sensors.
// This function should be triggered periodically by TimerA ISR.
static void IRsampling(void){

    uint16_t raw17, raw14, raw16;               // Variables to store raw ADC values for each sensor
    ADC_In17_14_16(&raw17, &raw14, &raw16);     // Read ADC values from channels 17, 14, and 16

    uint32_t nr = LPF_Calc(raw17);              // Apply low-pass filter (LPF) to smooth right sensor data
    uint32_t nc = LPF_Calc2(raw14);             // Apply LPF to smooth center sensor data
    uint32_t nl = LPF_Calc3(raw16);             // Apply LPF to smooth left sensor data

    Left = LeftConvert(nl);                     // Convert smoothed left data to distance (or other scaled units)
    Center = CenterConvert(nc);                 // Convert smoothed center data to distance
    Right = RightConvert(nr);                   // Convert smoothed right data to distance

    Classification = Classify(Left, Center, Right);
}

// Proportional controller function to keep the robot centered between two walls using IR sensors.
// Runs at 100 Hz (configured by TimerA ISR).
static void Controller(void){

    // If the controller is disabled, exit the function without performing any control actions
    if (!IsControllerEnabled) {
        return;
    }

    static uint16_t Time_20ms = 0;

    // Use Time_1ms to keep the LED light RED for 5 ms and BLUE for 5 ms.
    if (Time_20ms < 25) { // Have red light for 5ms
        LaunchPad_RGB(RED); // Turn on red light
    }
    if (Time_20ms >= 25) { // Have blue light on for 5ms
        LaunchPad_RGB(BLUE); // Turn on blue light
    }
    // increment Time_1ms every time this function is executed.
    // if it increments to 10, roll over to 0.
    Time_20ms++; // Increment timer
    if (Time_20ms >= 50) { //Check to see if it is 10
        Time_20ms=0; // Reset timer to 0
    }

    static uint16_t count = 0;
    static uint16_t dontTurn = 0;

    if(CurrentState == Forward) {
        // Calculate error as the difference between Left and Right wall distances
        Error = Left - Right; // Subtract left from right

        // Calculate the left and right motor duty cycles based on proportional control
        // Adjust left motor speed based on error difference of left from right
        int16_t leftDuty_permil = PWM_AVERAGE - (Kp*Error / GAIN_DIVIDER);
        // Adjust right motor speed based on error difference of left from right
        int16_t rightDuty_permil = PWM_AVERAGE + (Kp*Error / GAIN_DIVIDER);

        // Ensure the calculated PWM duty cycles are within the motor's operational range
        // Make sure the robot can only go up to and down to max and min respectively
        leftDuty_permil = MINMAX(PWMIN, PWMAX, leftDuty_permil);
        rightDuty_permil = MINMAX(PWMIN, PWMAX, rightDuty_permil);


        Motor_Forward(leftDuty_permil, rightDuty_permil); // Set motor speeds to maintain center position

        // If there is remaining space in the buffer, store control data for analysis
        if (BufferIndex < BUFFER_SIZE) {
            ErrorBuffer[BufferIndex] = Error;                 // Store current error value
            LeftDutyBuffer[BufferIndex] = leftDuty_permil;    // Store left motor duty cycle
            RightDutyBuffer[BufferIndex] = rightDuty_permil;  // Store right motor duty cycle
            BufferIndex++;                                    // Increment buffer index
        }
    }

    else {
        uint16_t left_permil = ControlCommands[CurrentState].left_permil;
        uint16_t right_permil = ControlCommands[CurrentState].right_permil;

        ControlCommands[CurrentState].MotorFunction(left_permil, right_permil);

        // If there is remaining space in the buffer, store control data for analysis
        if (BufferIndex < BUFFER_SIZE) {
            ErrorBuffer[BufferIndex] = Error;                 // Store current error value
            LeftDutyBuffer[BufferIndex] =left_permil;    // Store left motor duty cycle
            RightDutyBuffer[BufferIndex] = right_permil;  // Store right motor duty cycle
            BufferIndex++;                                    // Increment buffer index
        }

    }

    Tachometer_GetDistances(&LeftDistance_mm, &RightDistance_mm);  // Get current wheel distances
    if (LeftDistance_mm < 0) {
        LeftDistance_mm = -LeftDistance_mm; // Make sure distance reading is positive when left motor is going backwards
    }
    if (RightDistance_mm < 0) {
        RightDistance_mm = -RightDistance_mm; // Make sure distance reading is positive when right motor is going backwards
    }

    // Check if either button SW1 or SW2 is pressed on the LaunchPad.
    // If pressed, disable the controller to allow for user intervention
    if (LaunchPad_SW()) {
        IsControllerEnabled = false;
        return;
    }

    switch (CurrentState) {
        case Stop:  // Remain in Stop state indefinitely}
            IsControllerEnabled = false;      // Start with controller disabled
            break;

        case Forward:  // Moving forward

            // Write your code here
            if (Classification == LeftTurn && count < 4) {
                NextState = ManualForward;
                count++;
            }
            else if (Classification == TeeJoint) {
                NextState = ManualForward;
                count++;
            }
            else if (Classification == LeftJoint || Classification == RightJoint) {
                NextState = ManualForward;
                dontTurn++;
            }
            else if (Classification == Blocked && count >= 4 && Center <= 280) {
                NextState = Stop;
            }
            else {
                NextState = Forward;
            }
            break;

        case ManualForward:  // Moving backward

            // Write your code here
            if (LeftDistance_mm >= ControlCommands[CurrentState].dist_mm && dontTurn == 0) { // If backwards distance is greater than or equal to max backwards distance, turn left
                if (count <= 3) {
                    NextState = TurnLeft;
                    ControlCommands[NextState].dist_mm = TR90_DIST; // Set the next state to have a left turn arc length for a 90 degree turn
                }
                else if(count > 3 && dontTurn == 0) {
                    NextState = TurnRight;
                    ControlCommands[NextState].dist_mm = TR90_DIST; // Set the next state to have a left turn arc length for a 90 degree turn

                }
            }
            else if (LeftDistance_mm >= (ControlCommands[CurrentState].dist_mm + 30) && dontTurn == 1) { // If backwards distance is greater than or equal to max backwards distance, turn left
                dontTurn = 0;
                NextState = Forward;
            }
            else {
                NextState = ManualForward;
            }
            break;

        case TurnLeft:  // Turning left

            // Write your code here
            if ((LeftDistance_mm + RightDistance_mm)/2 >= ControlCommands[CurrentState].dist_mm) {  // Finished left turn
                NextState = Forward;  // Move forward again
            }
            break;

        case TurnRight:  // Turning right
            if ((LeftDistance_mm + RightDistance_mm)/2 >= ControlCommands[CurrentState].dist_mm) {  // Finished right turn
                NextState = Forward;  // Move forward again
            }
            break;

        default:
            break;

    }
    // Update the timer or reset if transitioning to a new state
    if (CurrentState == NextState) {
    }
    else {
        LeftDistance_mm = 0;
        RightDistance_mm = 0;
        Tachometer_ResetSteps();
    }


    NumControllerExecuted++;  // Increment counter every time the controller runs

    // Set the current state to the next state for the next iteration
    CurrentState = NextState;

}


void Level3(void){

    DisableInterrupts();             // Disable interrupts during initialization
    Clock_Init48MHz();               // Set the system clock to 48 MHz
    LaunchPad_Init();                // Initialize LaunchPad buttons and LEDs
    Bump_Init();                     // Initialize bump sensors
    Motor_Init();                    // Initialize motor controls
    Nokia5110_Init();                // Initialize the Nokia LCD
    LCDClear();                      // Clear the LCD screen
    Tachometer_Init();

    uint32_t const baudrate = 115200; // Set UART baud rate for PC communication
    UART0_Init(baudrate);             // Initialize UART0 communication with set baud rate

    // Use TimerA2 to run the controller at 50 Hz (every 20ms)
    uint16_t const period_4us = 5000;       // Timer period to achieve 20ms (5000 x 4us)
    TimerA2_Init(&Controller, period_4us);  // Initialize TimerA2 for controller

    // Use TimerA1 to sample the IR sensors at 2000 Hz
    uint16_t const period_2us = 250;        // Timer period to achieve 0.5ms (250 x 2us)
    TimerA1_Init(&IRsampling, period_2us);  // Initialize TimerA1 for controller


    // Initialize ADC channels for sensors on pins 17, 14, and 16
    ADC0_InitSWTriggerCh17_14_16();
    uint16_t raw17, raw14, raw16;
    ADC_In17_14_16(&raw17, &raw14, &raw16); // Initial ADC sampling for calibration

    LPF_Init(raw17, 64);     // Initialize low-pass filter for right sensor (P9.0/channel 17)
    LPF_Init2(raw14, 64);    // Initialize LPF for center sensor (P4.1/channel 12)
    LPF_Init3(raw16, 64);    // Initialize LPF for left sensor (P9.1/channel 16)

    // Set rate for updating the LCD display: updates every 5 controller cycles (10 Hz)
    uint16_t const LcdUpdateRate = 5;

    IsControllerEnabled = false;      // Start with controller disabled
    NumControllerExecuted = 0;        // Reset execution count

    EnableInterrupts();               // Enable global interrupts to start periodic tasks

    while(1) {

        // Enter low-power mode, waiting for interrupts
        WaitForInterrupt();

        // Update the LCD display every 10 Hz (5 controller runs)
        // Note: Avoid adding LCDOut inside the ISR since Nokia5110 is a slow device.
        if (NumControllerExecuted == LcdUpdateRate) {
            LCDOut();                  // Call function to output data on the LCD
            NumControllerExecuted = 0; // Reset count after LCD update
        }

        // Skip the following code if the controller is enabled, returning to low-power mode
        if (IsControllerEnabled) {
            continue;
        }


        LaunchPad_RGB(RGB_OFF); // Turn off RGB LED on LaunchPad
        Motor_Coast();          // Set motors to coast mode (stop gradually)
        Clock_Delay1ms(300);    // Delay to stabilize



        // Transmit the buffer data to the PC for analysis
        TxBuffer();

        LCDClear();               // Clear the LCD screen
        BufferIndex = 0;

        // Enable the controller for active speed control
        IsControllerEnabled = true;

    }
}
