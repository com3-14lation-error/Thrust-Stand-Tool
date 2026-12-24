// V15.2 Mega 2560 only. ESC D11/OC1A. Pushpak V4 Timer1 mode 14.
// Physical power cutoff required. No autonomous control or high-throttle calibration.
#include <Arduino.h>
#include <avr/wdt.h>
const int THROTTLE_PIN=11, ESC_DISARM_US=1000, ESC_MAX_US=1600;
uint16_t pwmFrequency=50, pulse=1000;
enum Mode {DISARMED, ARMING, ARMED_IDLE, MANUAL};
Mode mode=DISARMED;
uint32_t lastHB=0, armStart=0, armDuration=0, lastReport=0;
bool hbSeen=false, armStage2=false;
char line[48]; byte used=0; bool overflow=false;
const char* state(){switch(mode){case ARMING:return "ARMING";case ARMED_IDLE:return "ARMED_IDLE";case MANUAL:return "MANUAL";default:return "DISARMED";}}
void initPWM(){
 TCCR1A=0; TCCR1B=0; pinMode(THROTTLE_PIN,OUTPUT); digitalWrite(THROTTLE_PIN,LOW); TCNT1=0;
 ICR1=(F_CPU/(8UL*pwmFrequency))-1; OCR1A=ESC_DISARM_US*2;
 TCCR1A=_BV(COM1A1)|_BV(WGM11); TCCR1B=_BV(WGM13)|_BV(WGM12)|_BV(CS11);
}
void writePWM(int us){pulse=constrain(us,ESC_DISARM_US,ESC_MAX_US); OCR1A=pulse*2;}
void report(){Serial.print(F("MOTOR,"));Serial.print(millis());Serial.print(',');Serial.print(state());Serial.print(',');Serial.print(pulse);Serial.print(',');Serial.println(pwmFrequency);}
void stopMotor(const char* why){mode=DISARMED;writePWM(1000);Serial.print(F("STOPPED,"));Serial.println(why);report();}
void err(const char* msg){Serial.print(F("ERR,"));Serial.println(msg);}
bool parse(const char* s,long &n){char* end;n=strtol(s,&end,10);return end!=s && *end==0;}
void command(char* s){
 if(!strcmp(s,"STOP")||!strcmp(s,"DISARM")){stopMotor("USER");return;}
 if(!strcmp(s,"HB")){lastHB=millis();hbSeen=true;return;}
 if(!strcmp(s,"ID")){Serial.println(F("INFO,MEGA_ESC_V15_2"));return;}
 if(!strcmp(s,"GETMOTOR")){report();return;}
 if(!strcmp(s,"ARM")||!strcmp(s,"ESCARM")){
   if(mode!=DISARMED){err("DISARM_FIRST");return;}if(!hbSeen || millis()-lastHB>750){err("HEARTBEAT_REQUIRED");return;}
   writePWM(1000);mode=ARMING;armStart=millis();armStage2=false;armDuration=!strcmp(s,"ESCARM")?10000:5000;Serial.println(F("STATUS,ARM_LOW_1000"));report();return;
 }
 if(!strcmp(s,"REINIT")){
   if(mode!=DISARMED){err("DISARM_FIRST");return;}
   initPWM();writePWM(1000);Serial.println(F("STATUS,PWM_REINITIALIZED_LOW_1000"));report();return;
 }
 long n;
 if(!strncmp(s,"FREQ,",5)){
   if(mode!=DISARMED){err("DISARM_FIRST");return;}
   if(!parse(s+5,n)||n<50||n>490){err("INVALID_FREQ");return;}pwmFrequency=n;initPWM();writePWM(1000);report();return;
 }
 if(!strncmp(s,"RUNPWM,",7)){
   if(mode!=ARMED_IDLE&&mode!=MANUAL){err("ARM_FIRST");return;}
   if(!hbSeen || millis()-lastHB>750){stopMotor("HEARTBEAT");return;}
   if(!parse(s+7,n)||n<1000||n>ESC_MAX_US){stopMotor("INVALID_PWM");return;}
   writePWM(n);mode=n==1000?ARMED_IDLE:MANUAL;report();return;
 }
 err("UNKNOWN_COMMAND");
}
void setup(){
 // Do not enable the hardware watchdog in this diagnostic release.
 // Clear inherited WDRF and disable WDT if execution reaches the sketch.
 MCUSR &= ~_BV(WDRF); wdt_disable();
 initPWM();writePWM(1000);Serial.begin(115200);
 Serial.println(F("INFO,MEGA_ESC_V15_2"));
 Serial.println(F("STATUS,BOOT_LOW_1000_50HZ_WDT_DISABLED"));report();
}
void loop(){
 uint32_t now=millis();
 if(mode!=DISARMED&&now-lastHB>1500)stopMotor("HEARTBEAT_TIMEOUT");
 if(mode==ARMING){
   if(!armStage2 && now-armStart>=3000){armStage2=true;writePWM(1000);Serial.println(F("STATUS,ARM_IDLE_1000"));}
   if(now-armStart>=armDuration){mode=ARMED_IDLE;Serial.println(F("STATUS,ARM_SIGNAL_COMPLETE_NOT_ESC_CONFIRMATION"));report();}
 }
 for(byte i=0;i<64&&Serial.available();i++){
   char c=Serial.read();if(c=='\r'||c=='\n'){if(used&&!overflow){line[used]=0;command(line);}used=0;overflow=false;}
   else if(!overflow){if(used<sizeof(line)-1)line[used++]=c;else{overflow=true;stopMotor("LINE_OVERFLOW");}}
 }
 if(now-lastReport>=100 && Serial.availableForWrite()>=48){lastReport=now;report();}
}
