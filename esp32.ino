#include <ESP32Servo.h>

Servo servo1;
Servo servo2;
Servo servo3;

const int pinServo1 = 13;
const int pinServo2 = 12;
const int pinServo3 = 14;

const int pinElectroiman = 27;

int pos1 = 90;
int pos2 = 90;
int pos3 = 90;

String data = "";


// ==========================
// MOVIMIENTO SUAVE
// ==========================

void moverSuave(Servo &servo, int &actual, int destino, int vel) {

  if (destino > actual) {

    for (int i = actual; i <= destino; i++) {

      servo.write(i);
      delay(vel);
    }

  } else {

    for (int i = actual; i >= destino; i--) {

      servo.write(i);
      delay(vel);
    }
  }

  actual = destino;
}


// ==========================
// SETUP
// ==========================

void setup() {

  Serial.begin(115200);

  servo1.setPeriodHertz(50);
  servo2.setPeriodHertz(50);
  servo3.setPeriodHertz(50);

  servo1.attach(pinServo1, 500, 2400);
  servo2.attach(pinServo2, 500, 2400);
  servo3.attach(pinServo3, 500, 2400);

  pinMode(pinElectroiman, OUTPUT);

  digitalWrite(pinElectroiman, LOW);

  servo1.write(pos1);
  servo2.write(pos2);
  servo3.write(pos3);
}


// ==========================
// LOOP
// ==========================

void loop() {

  if (Serial.available()) {

    data = Serial.readStringUntil('\n');

    int q1, q2, q3, electro;

    sscanf(data.c_str(), "%d,%d,%d,%d",
           &q1, &q2, &q3, &electro);

    q1 = constrain(q1, 0, 180);
    q2 = constrain(q2, 0, 180);
    q3 = constrain(q3, 0, 180);

    moverSuave(servo1, pos1, q1, 10);
    delay(50);

    moverSuave(servo2, pos2, q2, 10);
    delay(50);

    moverSuave(servo3, pos3, q3, 10);

    digitalWrite(pinElectroiman, electro);
  }
}