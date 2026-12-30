#include <Arduino.h>
void setup(){
  Serial.begin(115200); delay(2500);
  Serial.println("\n=== GPS on 15/16 ===");
  for(int p: {15,16}){
    pinMode(p,INPUT_PULLDOWN); delay(3); int dn=digitalRead(p);
    pinMode(p,INPUT_PULLUP); delay(3); int up=digitalRead(p);
    Serial.printf("GPIO %d: %s\n",p,(dn==up)?(dn?"тримається HIGH (GPS живий)":"тримається LOW"):"висить");
  }
  for(int p: {15,16}) for(long b: {9600L,38400L,115200L,4800L,57600L}){
    Serial1.begin(b,SERIAL_8N1,p,-1); delay(20); while(Serial1.available())Serial1.read();
    uint32_t t=millis(); int n=0,d=0; String s;
    while(millis()-t<2500) while(Serial1.available()){char c=Serial1.read();n++; if(c=='$')d++; if(s.length()<400&&(isPrintable(c)||c=='\n'))s+=c;}
    Serial1.end();
    Serial.printf("RX=GPIO %d @%ld: %d байт, %d рядків NMEA\n",p,b,n,d);
    if(d>=2){ Serial.println(s); goto done; }
  }
  done: Serial.println("=== DONE ===");
}
void loop(){}
