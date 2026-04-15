#include "arduinoFFT.h"

#define SAMPLES 128             
#define SAMPLING_FREQUENCY 4000 
#define SENSOR_PIN A0

const int redPin = 9;
const int bluePin = 10;

double vReal[SAMPLES];
double vImag[SAMPLES];
int sirenMatchCount = 0;
const int requiredMatches = 3;

ArduinoFFT<double> FFT = ArduinoFFT<double>(vReal, vImag, SAMPLES, SAMPLING_FREQUENCY);

void setup() {
    // 115200 is more efficient for Pi 5's high-speed USB bus
    Serial.begin(115200); 
    pinMode(redPin, OUTPUT);
    pinMode(bluePin, OUTPUT);
    
    // Clear any junk data from the serial buffer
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

    if (vol > 12 && peakFreq >= 600 && peakFreq <= 2000) {
        sirenMatchCount++;
    } else {
        sirenMatchCount = 0;
    }

    if (sirenMatchCount >= requiredMatches) {
        // OPTIMIZED SERIAL: Use a clear start and end marker
        // The Pi will look for <SIREN> to avoid partial reads
        Serial.println("<SIREN>"); 
        
        for(int i = 0; i < 2; i++) {
            digitalWrite(redPin, HIGH); delay(70);
            digitalWrite(redPin, LOW); digitalWrite(bluePin, HIGH); delay(70);
            digitalWrite(bluePin, LOW);
        }
        sirenMatchCount = 0;
        
        // Wait briefly so we don't spam the Pi's CPU
        delay(300); 
    }
}