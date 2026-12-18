/*
 ESP32-S3 Caterpillar controller v2 — Arduino-ESP32 core 3.x
 PWM GPIO 10,11,12,13; DIR GPIO 4,5,6,7; ADC GPIO3; buzzer driver GPIO20.
 Battery divider: 100k battery+ to ADC, 10k ADC to battery- (ratio 11).
 Serial 115200 newline:
 M,s1,s2,s3,s4 (legacy); M,seq,s1,s2,s3,s4 (sequence optional)
 H heartbeat; S stop; E software E-stop latch; R clear software latch.
 Replies ACK... and BATT telemetry.

 Important: software E-stop is not a physical E-stop. Hardwire an E-stop to
 disable/remove driver power. Current/encoder/driver-fault features require
 sensors/pins not specified and are not fabricated in this sketch.
 GPIO20 must drive buzzer via transistor/MOSFET, not directly if high current.
*/

#include <Arduino.h>
#include <stdlib.h>
#include <string.h>

constexpr uint32_t BAUD=115200, WATCHDOG_MS=1500, CONTROL_MS=10, TELEMETRY_MS=1000;
constexpr uint8_t N=4;
const uint8_t PWM_PIN[N]={10,11,12,13}, DIR_PIN[N]={4,5,6,7};
const bool INVERT[N]={false,false,false,false};
constexpr uint32_t PWM_HZ=20000;
constexpr uint8_t PWM_BITS=10;
constexpr int PWM_MAX=(1<<PWM_BITS)-1;
constexpr int16_t RAMP_STEP=3; // 3% per 10ms: about 333ms from 0 to full speed

constexpr uint8_t ADC_PIN=3, BUZZER_PIN=21;
constexpr float DIVIDER_RATIO=11.0f, ADC_CAL=1.000f; // calibrate vs multimeter
constexpr float WARNING_V=22.2f, WARNING_RECOVER_V=22.6f;
constexpr float CUTOFF_V=20.4f, CUTOFF_RECOVER_V=21.6f; // confirm cell limits/manufacturer
constexpr uint32_t BATTERY_MS=250;
constexpr uint8_t ADC_SAMPLES=16;
constexpr bool BUZZER_ACTIVE_HIGH=true;
constexpr uint32_t WARN_ON=180, WARN_OFF=820, CUTOFF_ON=500, CUTOFF_OFF=500;

int16_t target[N]={0}, applied[N]={0};
uint32_t lastCmd=0,lastControl=0,lastBattery=0,lastTelemetry=0;
float batteryV=0;
bool batteryValid=false, warning=false, cutoff=false, estop=false;
char rx[96]; size_t rxLen=0; bool rxOverflow=false;

void buzzer(bool on){ digitalWrite(BUZZER_PIN,(on==BUZZER_ACTIVE_HIGH)?HIGH:LOW); }
void hardStopOutputs(){
  for(uint8_t i=0;i<N;i++){ target[i]=0; applied[i]=0; ledcWrite(PWM_PIN[i],0); digitalWrite(DIR_PIN[i],LOW); }
}
void motorApply(uint8_t i,int16_t pct){
  pct=constrain(pct,-100,100); if(INVERT[i]) pct=-pct;
  if(!pct){ledcWrite(PWM_PIN[i],0);digitalWrite(DIR_PIN[i],LOW);return;}
  digitalWrite(DIR_PIN[i],pct>0?HIGH:LOW);
  ledcWrite(PWM_PIN[i],(abs(pct)*PWM_MAX)/100);
}
bool parseLongStrict(char *s,long &v){
  if(!s||!*s)return false; char *end=nullptr; v=strtol(s,&end,10); return end!=s&&*end=='\0';
}
void err(const char *s){Serial.printf("ERR,%s\n",s);}

void handleMotor(char *line){
  char *tok[7]={nullptr}; uint8_t count=0; char *save=nullptr;
  for(char *p=strtok_r(line,",",&save);p&&count<7;p=strtok_r(nullptr,",",&save))tok[count++]=p;
  if(count!=5&&count!=6){err("M_FORMAT");return;}
  if(strcmp(tok[0],"M")){err("M_PREFIX");return;}
  long seq=-1; uint8_t first=1;
  if(count==6){if(!parseLongStrict(tok[1],seq)){err("SEQ");return;}first=2;}
  int vals[N];
  for(uint8_t i=0;i<N;i++){long v;if(!parseLongStrict(tok[first+i],v)){err("M_VALUE");return;}vals[i]=constrain(v,-100L,100L);}
  if(estop){err("ESTOP_LATCHED");return;}
  if(cutoff){err("BATTERY_CUTOFF");return;}
  for(uint8_t i=0;i<N;i++)target[i]=vals[i];
  lastCmd=millis();
  if(seq>=0)Serial.printf("ACK,M,OK,%ld\n",seq);else Serial.println("ACK,M,OK");
}
void handleLine(char *line){
  while(*line==' '||*line=='\t')line++; if(!*line)return;
  if(line[0]=='M'&&line[1]==','){handleMotor(line);return;}
  if(!strcmp(line,"H")){lastCmd=millis();Serial.println("ACK,H,OK");return;}
  if(!strcmp(line,"S")){hardStopOutputs();lastCmd=millis();Serial.println("ACK,S,OK");return;}
  if(!strcmp(line,"E")){estop=true;hardStopOutputs();Serial.println("ACK,E,OK");return;}
  if(!strcmp(line,"R")){estop=false;lastCmd=millis();Serial.println("ACK,R,OK");return;}
  err("UNKNOWN_COMMAND");
}
void readSerial(){
  while(Serial.available()){
    char c=(char)Serial.read();
    if(c=='\n'){
      if(!rxOverflow){rx[rxLen]='\0';handleLine(rx);}else err("RX_OVERFLOW");
      rxLen=0;rxOverflow=false;
    }else if(c!='\r'){
      if(rxLen<sizeof(rx)-1)rx[rxLen++]=c;else rxOverflow=true;
    }
  }
}
void rampMotors(){
  uint32_t now=millis();if(now-lastControl<CONTROL_MS)return;lastControl=now;
  bool timeout=(now-lastCmd>WATCHDOG_MS);
  bool inhibit=estop||cutoff||timeout;
  for(uint8_t i=0;i<N;i++){
    int16_t desired=inhibit?0:target[i], cur=applied[i];
    if(cur<desired)cur=min<int16_t>(cur+RAMP_STEP,desired);
    else if(cur>desired)cur=max<int16_t>(cur-RAMP_STEP,desired);
    applied[i]=cur;motorApply(i,cur);
    if(timeout)target[i]=0;
  }
}
void sampleBattery(){
  uint32_t now=millis();if(now-lastBattery<BATTERY_MS)return;lastBattery=now;
  uint32_t sum=0;
  for(uint8_t i=0;i<ADC_SAMPLES;i++){sum+=(uint32_t)analogReadMilliVolts(ADC_PIN);delayMicroseconds(120);}
  float adcV=(sum/(float)ADC_SAMPLES)/1000.0f;
  batteryV=adcV*DIVIDER_RATIO*ADC_CAL;
  batteryValid=(adcV>0.05f&&batteryV<35.0f);
  if(!batteryValid){warning=false;return;}
  if(!warning&&batteryV<=WARNING_V)warning=true;else if(warning&&batteryV>=WARNING_RECOVER_V)warning=false;
  if(!cutoff&&batteryV<=CUTOFF_V){cutoff=true;hardStopOutputs();}
  else if(cutoff&&batteryV>=CUTOFF_RECOVER_V)cutoff=false;
}
void updateBuzzer(){
  if(!batteryValid||(!warning&&!cutoff)){buzzer(false);return;}
  uint32_t on=cutoff?CUTOFF_ON:WARN_ON, off=cutoff?CUTOFF_OFF:WARN_OFF;
  buzzer((millis()%(on+off))<on);
}
void telemetry(){
  uint32_t now=millis();if(now-lastTelemetry<TELEMETRY_MS)return;lastTelemetry=now;
  if(!batteryValid)Serial.println("BATT,INVALID");
  else Serial.printf("BATT,%.2f,%s\n",batteryV,cutoff?"CUTOFF":(warning?"LOW":"OK"));
}
void setup(){
  Serial.begin(BAUD);
  for(uint8_t i=0;i<N;i++){
    pinMode(DIR_PIN[i],OUTPUT);digitalWrite(DIR_PIN[i],LOW);
    bool ok=ledcAttach(PWM_PIN[i],PWM_HZ,PWM_BITS);
    if(!ok){pinMode(PWM_PIN[i],OUTPUT);digitalWrite(PWM_PIN[i],LOW);}
    ledcWrite(PWM_PIN[i],0);
  }
  pinMode(BUZZER_PIN,OUTPUT);buzzer(false);
  pinMode(ADC_PIN,INPUT);analogReadResolution(12);analogSetPinAttenuation(ADC_PIN,ADC_11db);
  hardStopOutputs();uint32_t now=millis();lastCmd=lastControl=now;lastBattery=now-BATTERY_MS;
  Serial.println("ESP32_READY");
}
void loop(){readSerial();sampleBattery();rampMotors();updateBuzzer();telemetry();}
