/*
 Nano HX711 thrust + E18-D80NK RPM, V15 measurement only.
 HX711 DOUT=D4, SCK=D3; RPM sensor open collector output D2 (INPUT_PULLUP).
 115200 baud. Commands: TARE, CALG,<grams>, GETCAL, PPR,<n>, GETPPR,
 RATE,<1|2|5|10|20>, GETRATE.
 CALG calibration factor stored as counts / kg in EEPROM. Calibrate with a
 known mass large enough to exceed sensor noise, e.g. 100-500 g if suitable
 for the load cell range. Never calibrate with motor running.
 New EEPROM magic intentionally invalidates older potentially incorrect factors.
 */

#include <EEPROM.h>
#include <math.h>
const byte HX_DT=4, HX_SCK=3, RPM_PIN=2;
const float GRAVITY=9.80665f;
const uint32_t RPM_WINDOW_MS=500;
const uint32_t NO_SAMPLE_TIMEOUT_MS=2000;
const uint32_t DEBOUNCE_US=500;
const uint32_t MAGIC=0x54525039UL; // V9; old V8 factors not trusted
struct Settings {uint32_t magic; float factor; uint16_t ppr;};
class NanoHX711 {
  byte dout, clk;
public:
  void begin(byte d, byte c) {
    dout=d; clk=c;
    pinMode(dout,INPUT); pinMode(clk,OUTPUT);
    digitalWrite(clk,LOW);
  }
  bool is_ready() const { return digitalRead(dout)==LOW; }
  long read() {
    // Caller must check is_ready first. 24-bit signed, MSB first.
    uint32_t value=0;
    noInterrupts();
    for(byte i=0;i<24;i++) {
      digitalWrite(clk,HIGH);
      value=(value<<1) | (digitalRead(dout)==HIGH ? 1UL : 0UL);
      digitalWrite(clk,LOW);
    }
    digitalWrite(clk,HIGH); // 25th pulse: gain 128, channel A
    digitalWrite(clk,LOW);
    interrupts();
    if(value & 0x800000UL)value|=0xFF000000UL;
    return (long)value;
  }
};
NanoHX711 scale;

volatile uint32_t pulseCount=0, lastPulseUs=0;
uint16_t ppr=1, outputMs=100;
float factor=0.0f, rpm=0;
bool calibrated=false, haveSample=false;
long lastRaw=0;
long offset=0;
uint32_t lastSensorMs=0, lastOutputMs=0, lastRpmMs=0;
bool sensorFault=false;
String rxLine;
enum Operation { NORMAL, ZEROING, CALIBRATING };
Operation op=NORMAL;
const uint8_t AVG_SAMPLES=10;
uint8_t opCount=0;
int64_t opSum=0;
float targetMassKg=0;
void onPulse(){uint32_t us=micros();if((uint32_t)(us-lastPulseUs)>=DEBOUNCE_US){pulseCount++;lastPulseUs=us;}}
void saveSettings(){Settings s={MAGIC,factor,ppr};EEPROM.put(0,s);}
void error(const __FlashStringHelper *msg){Serial.print(F("ERR,"));Serial.println(msg);}
void startZero(){op=ZEROING;opSum=0;opCount=0;haveSample=false;Serial.println(F("STATE,TARING"));}
void handle(String cmd){
 cmd.trim();cmd.toUpperCase();
 if(cmd=="TARE") {startZero();return;}
 if(cmd.startsWith("CALG,")) {
   if(op!=NORMAL){error(F("BUSY"));return;}
   if(!haveSample && (uint32_t)(millis()-lastSensorMs)>500){error(F("HX711_NOT_READY"));return;}
   float grams=cmd.substring(5).toFloat();
   if(!(grams>0 && grams<=1000000 && isfinite(grams))){error(F("INVALID_MASS_GRAMS"));return;}
   targetMassKg=grams/1000.0f;op=CALIBRATING;opSum=0;opCount=0;
   Serial.println(F("STATE,CALIBRATING"));return;
 }
 if(cmd=="GETCAL") {if(calibrated){Serial.print(F("CAL,"));Serial.println(factor,6);}else Serial.println(F("CAL,UNCALIBRATED"));return;}
 if(cmd.startsWith("PPR,")) {long v=cmd.substring(4).toInt();if(v<1||v>1000){error(F("INVALID_PPR"));return;}ppr=(uint16_t)v;saveSettings();Serial.print(F("ACK,PPR,"));Serial.println(ppr);return;}
 if(cmd=="GETPPR") {Serial.print(F("PPR,"));Serial.println(ppr);return;}
 if(cmd.startsWith("RATE,")){long hz=cmd.substring(5).toInt();if(hz!=1&&hz!=2&&hz!=5&&hz!=10&&hz!=20){error(F("INVALID_RATE"));return;}outputMs=1000/hz;lastOutputMs=millis();Serial.print(F("ACK,RATE,"));Serial.println(hz);return;}
 if(cmd=="GETRATE"){Serial.print(F("RATE,"));Serial.println(1000/outputMs);return;}
 error(F("UNKNOWN_COMMAND"));
}
void processRaw(long raw){
 lastRaw=raw;lastSensorMs=millis();haveSample=true;
 if(sensorFault){sensorFault=false;Serial.println(F("STATE,HX711_READY"));}
 if(op==NORMAL)return;
 opSum+=raw;opCount++;
 if(opCount<AVG_SAMPLES)return;
 float mean=(float)opSum/(float)opCount;
 if(op==ZEROING){
   offset=(long)mean;op=NORMAL;
   Serial.println(F("ACK,TARE"));return;
 }
 if(op==CALIBRATING){
   float f=(mean-(float)offset)/targetMassKg;
   op=NORMAL;
   if(!isfinite(f)||fabs(f)<1.0f){error(F("CALIBRATION_SIGNAL_TOO_SMALL"));return;}
   factor=f;calibrated=true;saveSettings();
   Serial.print(F("ACK,CALG,"));Serial.println(factor,6);
 }
}
void setup(){
 Serial.begin(115200);
 pinMode(RPM_PIN,INPUT_PULLUP);
 attachInterrupt(digitalPinToInterrupt(RPM_PIN),onPulse,FALLING);
 Settings s;EEPROM.get(0,s);
 if(s.magic==MAGIC && s.ppr>=1 && s.ppr<=1000) ppr=s.ppr;
 if(s.magic==MAGIC && isfinite(s.factor) && fabs(s.factor)>=1.0f){factor=s.factor;calibrated=true;}
 scale.begin(HX_DT,HX_SCK);
 lastSensorMs=lastOutputMs=lastRpmMs=millis();
 Serial.println(F("INFO,NANO_THRUST_RPM_V15"));
 if(!calibrated)Serial.println(F("STATE,UNCALIBRATED"));
 Serial.print(F("PPR,"));Serial.println(ppr);
 Serial.print(F("RATE,"));Serial.println(1000/outputMs);
 startZero();
}
void loop(){
 while(Serial.available()){
   char c=(char)Serial.read();
   if(c=='\n'||c=='\r'){if(rxLine.length()){handle(rxLine);rxLine="";}}
   else if(rxLine.length()<70)rxLine+=c;else rxLine="";
 }
 uint32_t now=millis();
 if((uint32_t)(now-lastRpmMs)>=RPM_WINDOW_MS){
   noInterrupts();uint32_t n=pulseCount;pulseCount=0;interrupts();
   uint32_t elapsed=now-lastRpmMs;lastRpmMs=now;
   rpm=(60000.0f*(float)n)/((float)elapsed*(float)ppr);
 }
 // Read only when HX711 asserts DATA READY; never block on missing data.
 if(scale.is_ready()){
   processRaw(scale.read());
 }
 now=millis();
 if((uint32_t)(now-lastSensorMs)>NO_SAMPLE_TIMEOUT_MS && !sensorFault){
   sensorFault=true;haveSample=false;
   if(op!=NORMAL){op=NORMAL;error(F("HX711_TIMEOUT_DURING_TARE_OR_CAL"));}
   else error(F("HX711_NOT_READY"));
 }
 if((uint32_t)(now-lastOutputMs)>=outputMs){
   lastOutputMs=now;
   // No fabricated force value without a real fresh sample or calibration.
   if(!haveSample||sensorFault||op!=NORMAL)return;
   if(!calibrated){
     Serial.print(F("RAW,"));Serial.print(now);Serial.print(',');Serial.print(lastRaw);
     Serial.print(',');Serial.println(rpm,1);
   }else{
     float kg=((float)lastRaw-(float)offset)/factor;
     Serial.print(F("DATA,"));Serial.print(now);Serial.print(',');Serial.print(lastRaw);Serial.print(',');
     Serial.print(kg,5);Serial.print(',');Serial.print(kg*GRAVITY,4);Serial.print(',');
     Serial.print(rpm,1);Serial.print(',');Serial.println(ppr);
   }
   haveSample=false;
 }
}
