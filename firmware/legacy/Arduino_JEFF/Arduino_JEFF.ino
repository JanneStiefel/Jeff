
#include "03_defines.h" 


void setup()
{
  initMotorShield();   // Initialisiert das Motorschield zur Steuerung der Motoren

  Serial.begin(9600); 

  pinMode(TRIG_PIN, OUTPUT); 
  pinMode(ECHO_PIN, INPUT);

}


void loop()
{

  //checkSafety();
  //watchdog();

  if (Serial.available() > 0){

    // 2. Read until newline character
    String incoming = Serial.readStringUntil('\n');
    incoming.trim();

    // 3. Split into command + parameter
    int spaceIndex = incoming.indexOf(' ');
    String cmd = incoming.substring(0, spaceIndex);
    int spaceIndex2 = incoming.indexOf(' ', spaceIndex + 1);
    int param1 = incoming.substring(spaceIndex + 1, spaceIndex2).toInt();
    int param2 = incoming.substring(spaceIndex2 + 1).toInt();

    // 4. Match command to your functions
    if (cmd == "stop") {
      stop();
      Serial.println("OK:stop");
    
    } else if (cmd == "drive") {
      drive(param1);
      Serial.println("OK:drive"); 

    } else if (cmd == "drive_forward") {
      drive_forward(param1);
      Serial.println("OK:drive_forward");

    } else if (cmd == "setspeed") {
      setSpeed(param1);
      Serial.println("OK:setSpeed");   
    
    } else if (cmd == "getposition") {
      getPosition();

    } else if (cmd == "driveEncode") {
      driveEncode(param1, param2);
      Serial.println("OK:driveEncode");

    } else if (cmd == "drive_timed") {
      drive_timed(param1, param2);
      Serial.println("OK:drive_timed");

    } else if (cmd == "turnx") {
      turnx(param1, param2);            // param = 1 or -1
      Serial.println("OK:turnx");

    } else if (cmd == "distance") {
    updateDistance();
    Serial.print("DIST:");
    Serial.println(lastDistance);

    } else if (cmd == "pan") {
      setPan(param1);
      Serial.println("OK:pan");

    } else if (cmd == "tilt") {
      setTilt(param1);
      Serial.println("OK:tilt");

    } else if (cmd == "getpantilt") {
      Serial.print("PT:");
      Serial.print(panAngle);
      Serial.print(",");
      Serial.println(tiltAngle);

    } else {
      Serial.println("ERR:unknown_cmd");  // debugging
    }


  }
}





























