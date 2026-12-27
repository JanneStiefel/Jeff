/*
 * 03_defines.h
 * 
 * Diese Datei dient als zentrale Konfigurationsdatei für das Arduino-Projekt und enthält die Definitionen der Pins, Konstanten sowie die Erstellung von Instanzen für die verwendeten Hardware-Komponenten.
 * 
 * Enthaltene Komponenten:
 * - **I2C-Kommunikation:** Einbindung der Wire-Bibliothek für die I2C-Kommunikation.
 * - **Adafruit Motor Shield:** Einbindung der Adafruit_MotorShield-Bibliothek zur Ansteuerung von DC-Motoren.
 * - **QTR-Sensoren:** Einbindung der QTRSensors-Bibliothek zur Nutzung von Linienverfolgungssensoren.
 * - **Servo:** Einbindung der Servo-Bibliothek zur Steuerung von Servomotoren.
 * 
 * Pin-Definitionen:
 * - Hier werden alle Pins für die Motoren, Servos und QTR-Sensoren festgelegt.
 * - Beispiel:
 *   - `MOTOR_RIGHT`, `MOTOR_LEFT`: Motoren-Pins für das Adafruit Motor Shield.
 *   - `QTR_1` bis `QTR_5`: Pins für die QTR-Liniensensoren.
 *   - `SERVOPIN1`, `SERVOPIN2`: Pins für die Servomotoren.
 * 
 * Konstanten:
 * - Definition der Konstanten für den PI-Regler und die Motorsteuerung.
 * - Beispiel:
 *   - `REGLER_KP`, `REGLER_KI`: Parameter für den PI-Regler.
 *   - `MOTORDEFAULTSPEED`: Standardgeschwindigkeit der Motoren.
 * 
 * Instanz-Erstellungen:
 * - Erstellung von Instanzen für Hardware-Komponenten wie Motoren, Servos und Sensoren.
 * - Beispiel:
 *   - `Adafruit_MotorShield AFMS`: Instanz des Motor Shields.
 *   - `QTRSensors qtr`: Instanz für das QTR-Sensorarray.
 * 
 * Datenstrukturen:
 * - Definition von benutzerdefinierten Datentypen und Strukturen, z.B. für den PI-Regler.
 * - Beispiel:
 *   - `PIController`: Struktur zur Speicherung der PI-Regler-Parameter und -Variablen.
 * 
 * Hinweise:
 * - Änderungen an dieser Datei können Auswirkungen auf den gesamten Code haben und sollten mit Vorsicht vorgenommen werden.
 * - Diese Datei sollte in den Haupt-Sketch eingebunden werden, um die definierten Konstanten und Instanzen nutzen zu können.
 */

#ifndef DEFINES_H
#define DEFINES_H

#include <Wire.h>  // Bibliothek zur I2C-Kommunikation
// Verwendete Version: 2.1 (Die Wire-Bibliothek ist Teil des Arduino Cores und wird in der Regel mit der IDE aktualisiert)
#include <Adafruit_MotorShield.h>  // Bibliothek für das Adafruit Motor Shield
// Verwendete Version: 1.1.3 von Adafruit (Prüfen Sie regelmäßig den Arduino Library Manager für Updates)
#include <Servo.h>  // Bibliothek zur Servo-Ansteuerung
// Verwendete Version: 1.2.2 von Michael Margolis, Arduino (Die Servo-Bibliothek ist weit verbreitet und regelmäßig aktualisiert, siehe Arduino Library Manager)



#define MOTORDEFAULTSPEED 110     // Standardgeschwindigkeit für die Motoren
#define ENCODER_P 15
#define ENCODER_P_BACK 50

// Definition der Pinbelegung für die Motoren auf dem Adafruit Motor Shield
#define MOTOR_RIGHT 4            // Pin für den rechten Motor
#define MOTOR_LEFT 4            // Pin für den linken Motor
#define R_A 2
#define L_A 3

#define VERT 3                // Pin für einen zusätzlichen Motor
#define HORI 3                // Pin für einen zusätzlichen Motor
#define DC_PFLUECK_VERTICAL 2
#define DC_PFLUECK_HORIZONTAL 2
#define ROTATION 1

// Definition der Pinbelegung für die Servomotoren
#define SERVOPIN1 10             // Pan-Servo (Kamera + Ultraschall horizontal)
#define SERVOPIN2 9              // Tilt-Servo (Kamera vertikal)
#define SERVOPIN3 3              // Pin für den driten Servomotor (Konflikt mit L_A, ungenutzt)

// Pan/Tilt limits (tune to mechanical range after assembly)
#define PAN_MIN     0
#define PAN_MAX     180
#define PAN_CENTER  90
#define TILT_MIN    0
#define TILT_MAX    180
#define TILT_CENTER 90

int panAngle  = PAN_CENTER;
int tiltAngle = TILT_CENTER;

// ultrasonic sensor
#define TRIG_PIN 0
#define ECHO_PIN 1
#define SAFETY_DISTANCE 8  // cm — emergency stop threshold
long lastDistance = 999;  // safe default: assume no obstacle
bool emergencyStopped = false;


// Erstellen einer Instanz des Adafruit Motor Shields zur Ansteuerung der Motoren
Adafruit_MotorShield AFMSbot = Adafruit_MotorShield(0x61);  //bottom motor shield
Adafruit_MotorShield AFMStop = Adafruit_MotorShield(0x60);  //top motor shield


// Erstellen von Motorobjekten für die Ansteuerung der Motoren über das Motor Shield
Adafruit_DCMotor *motorR = AFMStop.getMotor(MOTOR_RIGHT);  // Rechter Motor
Adafruit_DCMotor *motorL = AFMSbot.getMotor(MOTOR_LEFT);   // Linker Motor

Adafruit_DCMotor *vert = AFMStop.getMotor(VERT);  // Zusätzlicher Motor 1
Adafruit_DCMotor *hori = AFMSbot.getMotor(HORI);  // Zusätzlicher Motor 2

Adafruit_DCMotor *dcpfluecken_vertical = AFMStop.getMotor(DC_PFLUECK_VERTICAL);  // Zusätzlicher Motor 1
Adafruit_DCMotor *dcpfluecken_horizontal = AFMSbot.getMotor(DC_PFLUECK_HORIZONTAL);  // Zusätzlicher Motor 2

Adafruit_DCMotor *rotation = AFMStop.getMotor(ROTATION);  // Zusätzlicher Motor 2


// Erstellen von Servo-Objekten zur Steuerung von Servomotoren
Servo panServo;
Servo tiltServo;

// Endschalter 
const int ENDSCHALTER_ROT = A0;
const int ENDSCHALTER_PIN_VERTICAL = A1;
const int ENDSCHALTER_PIN_HORIZONTAL = A2 ;


// Counter
int pos = 1;
volatile long rTicks = 0;
volatile long lTicks = 0;

//Pfluecken
const uint8_t plattform_rein  = BACKWARD;
const uint8_t plattform_raus  = FORWARD;
const uint8_t tower_hoch      = FORWARD;
const uint8_t tower_runter    = BACKWARD;
const int pflueck_speed = 200; 



// Definition der Motorsteuerungs-Variablen
int defaultSpeed = MOTORDEFAULTSPEED;            // Standardgeschwindigkeit der Motoren
int backwardsLimit = defaultSpeed / 1.5;         // Geschwindigkeitslimit für Rückwärtsbewegung

#endif  // Ende der DEFINES_H-Deklaration