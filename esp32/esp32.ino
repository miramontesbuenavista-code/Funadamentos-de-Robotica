#include <ESP32Servo.h>

Servo servo1;
Servo servo2;
Servo servo3;

const int pinServo1 = 13;
const int pinServo2 = 12;
const int pinServo3 = 14;

const int pinElectroiman = 26;

// HOME mecánico ajustado a tu diseño
int pos1 = 90;
int pos2 = 180; // Tu nuevo "cero" para bajar
int pos3 = 180; // Tu nuevo "cero" para bajar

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

  // Inicializa en posición segura para no golpear la mesa
  servo1.write(pos1);
  servo2.write(pos2);
  servo3.write(pos3);
}


// ... (El setup y moverSuave se quedan igual) ...

void loop() {
  if (Serial.available()) {
    
    // Limpiamos la basura del buffer para leer solo el último clic
    while (Serial.available() > 0) {
      data = Serial.readStringUntil('\n');
    }

    int q1, q2, q3, electro;

    // Si la lectura desde Python es exitosa:
    if (sscanf(data.c_str(), "%d,%d,%d,%d", &q1, &q2, &q3, &electro) == 4) {

      // 1. ¡ENCENDEMOS EL IMÁN PRIMERO Y DE FORMA INSTANTÁNEA!
      if (electro == 1) {
        digitalWrite(pinElectroiman, HIGH);
      } else {
        digitalWrite(pinElectroiman, LOW);
      }

      // 2. Después movemos los motores
      q1 = constrain(q1, 0, 180);
      q2 = constrain(q2, 0, 180);
      q3 = constrain(q3, 0, 180);

      moverSuave(servo1, pos1, q1, 10);
      delay(20);

      moverSuave(servo2, pos2, q2, 10);
      delay(20);

      moverSuave(servo3, pos3, q3, 10);
    }
  }
}