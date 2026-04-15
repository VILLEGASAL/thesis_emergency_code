#include "arduinoFFT.h"

#define SAMPLES 128             
#define SAMPLING_FREQUENCY 4000 
#define SENSOR_PIN A0

const int relayPin = 9; 

double vReal[SAMPLES];
double vImag[SAMPLES];
int sirenMatchCount = 0;
const int requiredMatches = 3;

unsigned long lastSirenTime = 0; 
// REDUCED TIMEOUT: 500 milliseconds (half a second). 
// This feels immediate but prevents the relay from rapidly clicking/breaking.
const unsigned long sirenTimeout = 500; 
bool relayIsOn = false; 

ArduinoFFT<double> FFT = ArduinoFFT<double>(vReal, vImag, SAMPLES, SAMPLING_FREQUENCY);

void setup() {
    Serial.begin(115200); 
    
    pinMode(relayPin, OUTPUT);
    digitalWrite(relayPin, HIGH); // Default to OFF on boot (Active Low)
    
    while(Serial.available() > 0) Serial.read(); 
}

void loop() {
    long sum = 0;
    for(int i=0; i<32; i++) sum += analogRead(SENSOR_PIN);
    int midPoint = sum / 32; 

    for (int i = 0; i < SAMPLES; i++) {
        vReal[i] = (analogRead(SENSOR_PIN) - midPoint);
        vImag[i] = 0;
        delayMicroseconds(240);
    }

    FFT.windowing(FFT_WIN_TYP_HAMMING, FFT_FORWARD);
    FFT.compute(FFT_FORWARD);
    FFT.complexToMagnitude();

    double peakFreq = FFT.majorPeak();
    double vol = 0;
    for(int i = 5; i < (SAMPLES/2); i++) {
        if(vReal[i] > vol) vol = vReal[i];
    }

    // --- SIREN DETECTION LOGIC ---
    if (vol > 12 && peakFreq >= 600 && peakFreq <= 2000) {
        sirenMatchCount++;
    } else {
        sirenMatchCount = 0;
    }

    if (sirenMatchCount >= requiredMatches) {
        lastSirenTime = millis(); 
        sirenMatchCount = 0;      
        
        if (!relayIsOn) {
            Serial.println("<SIREN>"); 
            digitalWrite(relayPin, LOW); // Turn Relay ON
            relayIsOn = true;
        }
    }

    // --- IMMEDIATE SHUTOFF LOGIC ---
    // Will trigger almost instantly when the sound stops, 
    // but safely bridges the micro-gaps in the audio reading.
    if (relayIsOn && (millis() - lastSirenTime > sirenTimeout)) {
        digitalWrite(relayPin, HIGH); // Turn Relay OFF
        relayIsOn = false;            
    }
}