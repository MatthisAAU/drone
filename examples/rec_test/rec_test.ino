#include <Receiver.h>
using itc::Receiver;
using itc::RcState;

bool receiverStarted = false;
Receiver radio;

unsigned long lastMillis = 0;

void setup() {
  receiverStarted = radio.begin();
  Serial.begin(9600);
  // put your setup code here, to run once:

}

void loop() {
  if (!receiverStarted) return;

  const RcState rc = radio.update();

  if(millis() - lastMillis >= 100){
    Serial.println(rc.auxUs);
    lastMillis = millis();
  }
  // put your main code here, to run repeatedly:

}
