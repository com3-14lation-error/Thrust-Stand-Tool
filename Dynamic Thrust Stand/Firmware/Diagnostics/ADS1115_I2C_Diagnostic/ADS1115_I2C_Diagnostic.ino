// Pushpak Arduino Mega 2560 ADS1115 I2C diagnostic.
// Run with motor power DISCONNECTED and propeller removed.
// Serial Monitor: 115200 baud. Mega SDA=20, SCL=21.
#include <Wire.h>
const uint8_t ADS_ADDR=0x48;
bool wr(uint8_t r,uint16_t v){
  Wire.beginTransmission(ADS_ADDR);
  Wire.write(r); Wire.write((uint8_t)(v>>8));Wire.write((uint8_t)v);
  return Wire.endTransmission()==0;
}
bool rd(uint8_t r,uint16_t &v){
  Wire.beginTransmission(ADS_ADDR);Wire.write(r);
  if(Wire.endTransmission(false)!=0)return false;
  if(Wire.requestFrom((int)ADS_ADDR,2)!=2||Wire.available()<2)return false;
  v=((uint16_t)Wire.read()<<8)|Wire.read();return true;
}
bool readChannel(uint8_t ch, int16_t &value){
  uint16_t mux=(uint16_t)(0x04+ch)<<12;
  uint16_t cfg=0x8000|mux|0x0200|0x0100|0x00E0|0x0003;
  if(!wr(0x01,cfg))return false;
  delay(4);
  uint16_t raw;
  if(!rd(0x00,raw))return false;
  value=(int16_t)raw;return true;
}
void scan(){
  Serial.println(F("I2C scan: expected ADS1115 0x48; airspeed possibly 0x28"));
  uint8_t n=0;
  for(uint8_t a=0x08;a<=0x77;a++){
    Wire.beginTransmission(a);
    if(Wire.endTransmission()==0){Serial.print(F("ACK 0x"));if(a<16)Serial.print('0');Serial.println(a,HEX);n++;}
  }
  if(!n)Serial.println(F("ERROR: no I2C devices. Check VCC/GND/SDA20/SCL21."));
}
void setup(){
  Serial.begin(115200);Wire.begin();Wire.setClock(100000UL);
  delay(1000);
  Serial.println(F("PUSHPAK ADS1115 DIAGNOSTIC - NO MOTOR TEST"));
  scan();
}
void loop(){
  int16_t i=0,v=0;
  bool okI=readChannel(0,i);
  bool okV=readChannel(1,v);
  Serial.print(F("A0 raw="));if(okI)Serial.print(i);else Serial.print(F("READ FAIL"));
  Serial.print(F(" | A1 raw="));if(okV)Serial.print(v);else Serial.print(F("READ FAIL"));
  Serial.println();delay(1000);
}
