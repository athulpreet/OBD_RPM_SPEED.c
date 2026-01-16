#include <mcp_can.h>
#include <SPI.h>
#include <avr/io.h>
#include <util/delay.h>
#include <EEPROM.h>
#include <avr/wdt.h>

// Pins and timing definitions
#define LED_PIN 6
#define CAN0_INT 2
#define PWM_PIN_SPEED 9   // Timer1 (Existing)
#define PWM_PIN_RPM 3     // Timer2 (New for RPM)

#define LED_BLINK_INTERVAL 500
#define CAN_MODE_SWITCH_TIMEOUT 3000
#define CAN_RESPONSE_TIMEOUT 1000
#define MESSAGE_RETRY_COUNT 3

// CAN configuration
int standard = 1;
unsigned long FUNCTIONAL_ID = 0;

// Request Data: We need two different requests now
// Byte 2 (0x0D) is Speed, Byte 2 (0x0C) is RPM
byte txDataSpeed[] = {0x02,0x01,0x0D,0x55,0x55,0x55,0x55,0x55};
byte txDataRPM[]   = {0x02,0x01,0x0C,0x55,0x55,0x55,0x55,0x55};

// CAN communication variables
unsigned long rxID;
byte dlc;
byte rxBuf[8];
char msgString[128];

// Data storage
volatile int speeds = 0;
volatile int rpm = 0;

// PWM Calculation variables
int var1 = 0;
int var2 = 0;
int rpmOcr = 0; 

// Timing and control variables
unsigned long prevTx = 0;
unsigned int invlTx = 50; // Decreased interval to get both data types faster
unsigned long lastCanMessage = 0;
unsigned long lastModeSwitch = 0;
unsigned long lastLedToggle = 0;
int messageFailCount = 0;

// Toggle state to switch between requesting Speed and RPM
bool queryToggle = false; 

// Status flags
bool ledState = false;
bool canConnected = false;
bool vehicleConnected = false;

// CAN instance
MCP_CAN CAN0(10);

void reinitializeCAN() {
    if(CAN0.begin(standard ? MCP_STDEXT : MCP_EXT, CAN_500KBPS, MCP_8MHZ) == CAN_OK) {
        if (standard) {
            FUNCTIONAL_ID = 0x7DF;
            CAN0.init_Mask(0, 0x7F00000);
            CAN0.init_Filt(0, 0x7DF0000);
            CAN0.init_Filt(1, 0x7E80000); // Added 7E8 (Standard Reply ID)
            CAN0.init_Mask(1, 0x7F00000);
            CAN0.init_Filt(2, 0x7DF0000);
            CAN0.init_Filt(3, 0x7E80000);
            CAN0.init_Filt(4, 0x7DF0000);
            CAN0.init_Filt(5, 0x7E10000);
        } else {
            FUNCTIONAL_ID = 0x98DB33F1;
            CAN0.init_Mask(0, 0x90FF0000);
            CAN0.init_Filt(0, 0x90DA0000);
            CAN0.init_Filt(1, 0x90DB0000);
            CAN0.init_Mask(1, 0x90FF0000);
            CAN0.init_Filt(2, 0x90DA0000);
            CAN0.init_Filt(3, 0x90DB0000);
            CAN0.init_Filt(4, 0x90DA0000);
            CAN0.init_Filt(5, 0x90DB0000);
        }
       
        CAN0.setMode(MCP_NORMAL);
        Serial.print(standard ? "Standard" : "Extended");
        Serial.println(" Mode Initialized");
        canConnected = true;
    } else {
        Serial.println("CAN Init Failed");
        canConnected = false;
    }
}

void switchCANMode() {
    standard = !standard;
    Serial.print("Switching to ");
    Serial.println(standard ? "Standard Mode" : "Extended Mode");
    messageFailCount = 0;
    reinitializeCAN();
    lastModeSwitch = millis();
}

void updateLedStatus() {
    if (!vehicleConnected) {
        if (millis() - lastLedToggle >= LED_BLINK_INTERVAL) {
            ledState = !ledState;
            digitalWrite(LED_PIN, ledState);
            lastLedToggle = millis();
        }
    } else {
        digitalWrite(LED_PIN, HIGH);
    }
}

void setup() {
    // Initialize pins
    pinMode(LED_PIN, OUTPUT);
    pinMode(CAN0_INT, INPUT);
    pinMode(PWM_PIN_SPEED, OUTPUT); // Pin 9
    pinMode(PWM_PIN_RPM, OUTPUT);   // Pin 3
   
    // --- TIMER 1 SETUP (SPEED) ---
    // Fast PWM mode with ICR1 as TOP (Mode 14)
    // Prescaler = 64
    TCCR1A = _BV(COM1A1) | _BV(WGM11); 
    TCCR1B = _BV(WGM13) | _BV(WGM12) | _BV(CS11) | _BV(CS10);
    ICR1 = 2000; // Initial value
   
    // --- TIMER 2 SETUP (RPM) ---
    // We use Pin 3 (OC2B). Pin 11 (OC2A) is used by SPI, so we can't use it.
    // We use CTC Mode (WGM21) to generate frequency.
    // We set OCR2A as the "TOP" (controls frequency).
    // We toggle OC2B (Pin 3) on Match. 
    // Prescaler = 1024 (To get low freq from 16MHz)
    
    TCCR2A = _BV(COM2B0) | _BV(WGM21); // COM2B0 = Toggle OC2B on match, WGM21 = CTC
    TCCR2B = _BV(CS22) | _BV(CS21) | _BV(CS20); // Prescaler 1024
    OCR2A = 255; // Initial Low Frequency
    OCR2B = 0;   // Trigger toggle immediately at bottom of count

    // Initialize communication
    Serial.begin(115200);
    Serial.println("CAN System Starting");
   
    // Load last mode from EEPROM
    standard = EEPROM.read(0);
   
    // Initialize variables
    lastLedToggle = 0;
    ledState = false;
    canConnected = false;
    vehicleConnected = false;
    messageFailCount = 0;
   
    // Initial CAN setup
    reinitializeCAN();
}

void loop() {
    // --- UPDATE SPEED PWM (TIMER 1) ---
    if (speeds > 0) {
        // Existing user logic
        var1 = 2 * 64 * speeds;
        // Safety check to prevent divide by zero
        if(var1 > 0) {
            var2 = 16000000 / var1;
            // Constrain to preventing timer overflow
            if(var2 > 65535) var2 = 65535;
            ICR1 = var2;
            OCR1A = var2 / 2; // 50% Duty cycle
        }
    }

    // --- UPDATE RPM PWM (TIMER 2) ---
    if (rpm > 0) {
        // Goal: RPM 1000 -> 100 Hz Output
        // Formula: Frequency = 16,000,000 / (2 * Prescaler * (1 + OCR2A))
        // We want Frequency = RPM / 10
        // OCR2A = (16,000,000 / (2 * 1024 * (RPM/10))) - 1
        // Simplified: OCR2A = (78125 / RPM) - 1
        
        // Safety: Ensure RPM is high enough to avoid div-by-zero or overflow
        if (rpm > 200) { 
             long calcOcr = (78125 / rpm) - 1;
             
             // Constrain to 8-bit timer limits
             if (calcOcr > 255) calcOcr = 255;
             if (calcOcr < 10) calcOcr = 10; // Cap max freq
             
             OCR2A = (byte)calcOcr;
        }
    }
   
    // --- CHECK CAN MESSAGE ---
    if(!digitalRead(CAN0_INT)) {
        CAN0.readMsgBuf(&rxID, &dlc, rxBuf);
       
        // Valid message received
        lastCanMessage = millis();
        vehicleConnected = true;
        messageFailCount = 0;
       
        // Identify Data Type based on PID (Byte 2 in Mode 1 response)
        // Response format: [Len, Mode+0x40, PID, A, B, C, D]
        // Example Speed: 04 41 0D 32 ...
        // Example RPM:   04 41 0C 0B 54 ...
        
        if (rxBuf[2] == 0x0D) { // PID 0x0D is SPEED
            speeds = rxBuf[3];
            Serial.print("Speed: "); Serial.println(speeds);
        }
        else if (rxBuf[2] == 0x0C) { // PID 0x0C is RPM
            // RPM formula: ((A * 256) + B) / 4
            rpm = ((int)rxBuf[3] * 256 + (int)rxBuf[4]) / 4;
            Serial.print("RPM: "); Serial.println(rpm);
        }
    }
   
    // --- SEND REQUESTS ---
    // We alternate requests to get updates for both parallel-ish
    if(millis() - prevTx >= invlTx) {
        prevTx = millis();
        byte sndStat;
        
        if(queryToggle == false) {
            // Request SPEED
            sndStat = CAN0.sendMsgBuf(FUNCTIONAL_ID, 8, txDataSpeed);
        } else {
            // Request RPM
            sndStat = CAN0.sendMsgBuf(FUNCTIONAL_ID, 8, txDataRPM);
        }
        
        // Flip toggle for next time
        queryToggle = !queryToggle; 

        if(sndStat == CAN_OK) {
            // Serial.println("Msg Sent"); // Commented out to reduce serial noise
            messageFailCount = 0;
        } else {
            Serial.println("Send Failed");
            messageFailCount++;
           
            if (messageFailCount >= MESSAGE_RETRY_COUNT) {
                vehicleConnected = false;
                if (millis() - lastModeSwitch >= CAN_MODE_SWITCH_TIMEOUT) {
                    switchCANMode();
                }
            }
        }
    }
   
    // Check for vehicle disconnection
    if (vehicleConnected && (millis() - lastCanMessage > CAN_RESPONSE_TIMEOUT)) {
        vehicleConnected = false;
        rpm = 0; // Reset RPM on disconnect
        speeds = 0; // Reset Speed on disconnect
        OCR2A = 255; // Set RPM output to lowest freq
    }
   
    updateLedStatus();
   
    if (vehicleConnected) {
        EEPROM.update(0, standard);
    }
   
    wdt_reset();
}
