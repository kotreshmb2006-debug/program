
int stime=0;
float seconds=0;
void setup() {
  pinMode(26,INPUT_PULLUP);
  // pinMode(2,OUTPUT);
   Serial.begin(115200); 
  // // put your setup code here, to run once:
}
void loop() {
  int push=digitalRead(26);
  if(push==0){
  stime=millis();
  seconds=stime/1000.0;
  Serial.print(seconds);
  // push=digitalRead(26);
  // if(push==0){
  //   digitalWrite(2,HIGH);
  //   Serial.print("BUTTON PRESSED");
   }
  // else{
  //   digitalWrite(2,LOW);
  //   Serial.print("BUTTON NOT PRESSED");
  // }

  
  // put your main code here, to run repeatedly:

}
