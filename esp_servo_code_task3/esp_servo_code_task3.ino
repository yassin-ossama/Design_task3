
#include <ESP32Servo.h>

// Five servo objects
Servo servo1;
Servo servo2;
Servo servo3;
Servo servo4;
Servo gripper;

// ESP32 GPIO pins
const int SERVO1_PIN = 18;
const int SERVO2_PIN = 19;
const int SERVO3_PIN = 21;
const int SERVO4_PIN = 22;
const int GRIPPER_PIN = 23;

// Store received angles
int angles[5] = {0, 0, 0, 0, 0};

// Servo order:
// joint1, joint2, joint3, joint4, gripper_joint

void setup() {

  Serial.begin(115200);

  // Attach servos
  servo1.attach(SERVO1_PIN);
  servo2.attach(SERVO2_PIN);
  servo3.attach(SERVO3_PIN);
  servo4.attach(SERVO4_PIN);
  gripper.attach(GRIPPER_PIN);

  // Initial positions
  servo1.write(90);
  servo2.write(90);
  servo3.write(90);
  servo4.write(90);
  gripper.write(90);

  Serial.println("Five-servo system ready!");
}


void loop() {

  if (Serial.available()) {

    String data = Serial.readStringUntil('\n');

    int values[5];
    int count = 0;

    char buffer[100];
    data.toCharArray(buffer, sizeof(buffer));

    char *token = strtok(buffer, ",");

    while (token != NULL && count < 5) {

      values[count] = atoi(token);

      count++;

      token = strtok(NULL, ",");
    }

    // Accept only complete five-angle messages
    if (count == 5) {

      for (int i = 0; i < 5; i++) {
        angles[i] = values[i];
      }

      // Clamp arm joints
      for (int i = 0; i < 4; i++) {
        angles[i] = constrain(angles[i], -90, 90);
      }

      // Clamp gripper
      angles[4] = constrain(angles[4], 0, 90);

      // Convert arm angles to servo positions
      // Preserve the inverted direction used by your
      // previous two-servo implementation.
      servo1.write(90 - angles[0]);
      servo2.write(90 - angles[1]);

      // Initial direction convention for the new joints
      servo3.write(90 - angles[2]);
      servo4.write(90 - angles[3]);

      // Gripper uses its own 0-90 degree mapping
      gripper.write(angles[4]);

      Serial.println("All five servo commands received!");
    }
    else {
      Serial.println("Invalid message: expected five angles");
    }
  }
}
