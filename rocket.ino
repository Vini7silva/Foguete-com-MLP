#include <Wire.h>
#include <ESP32Servo.h>
#include <Adafruit_BMP280.h>
#include "model.h"

// --- VARIÁVEIS DE COMPARTILHAMENTO ENTRE CORES ---
volatile float g_pitch = 0, g_roll = 0, g_vibracao = 0, g_gx = 0, g_gy = 0;
volatile bool g_modoApogeu = false; 
volatile float g_altitude = 0;

// --- CONFIGURAÇÕES DE MISSÃO ---
const float ALTURA_MINIMA_VOO = 3.0;
const float QUEDA_PARA_ACIONAR = 1.5;
const int ANGULO_ABERTO = 130;  
const int ANGULO_FECHADO = 0;

// --- PINOS ---
const int pinoBotaoReset = 12;
const int pinoBotaoCoifa = 4;
const int pinoLED = 2;
const int pinX = 13;
const int pinY = 14;
const int pinCoifa = 15;

Adafruit_BMP280 bmp;
Servo servoX, servoY, servoCoifa;
TaskHandle_t TaskPiloto;

float offsetRoll = 0, offsetPitch = 0, offsetGiroX = 0, offsetGiroY = 0;
float altBase = 0, altMaxima = 0;

// --- CORE 1: PILOTO AUTOMÁTICO (MPU + MLP + GIMBAL) ---
void TaskPilotoLoop(void * pvParameters) {
  float accAnterior = 0;
  float pitchFiltro = 0, rollFiltro = 0;
  unsigned long tempoAnteriorTask = micros();

  for (;;) {
    unsigned long tempoAtual = micros();
    float dt = (tempoAtual - tempoAnteriorTask) / 1000000.0;
    tempoAnteriorTask = tempoAtual;

    // LEITURA MPU6050
    Wire.beginTransmission(0x68);
    Wire.write(0x3B);
    Wire.endTransmission(false);
    Wire.requestFrom(0x68, 14, true);

    if (Wire.available() >= 14) {
      int16_t ax = (Wire.read() << 8 | Wire.read());
      int16_t ay = (Wire.read() << 8 | Wire.read());
      int16_t az = (Wire.read() << 8 | Wire.read());
      Wire.read(); Wire.read(); 
      int16_t gx = (Wire.read() << 8 | Wire.read());
      int16_t gy = (Wire.read() << 8 | Wire.read());

      float aX = ax / 16384.0, aY = ay / 16384.0, aZ = az / 16384.0;
      float gX = gx / 131.0, gY = gy / 131.0;

      float pitchL = atan2(aY, aZ) * 180 / PI;
      float rollL = atan2(-aX, sqrt(aY * aY + aZ * aZ)) * 180 / PI;
      
      // FILTRO COMPLEMENTAR ESTÁVEL
      pitchFiltro = 0.96 * (pitchFiltro + (gY - offsetGiroY) * dt) + 0.04 * (pitchL - offsetPitch);
      rollFiltro = 0.96 * (rollFiltro + (gX - offsetGiroX) * dt) + 0.04 * (rollL - offsetRoll);

      float accTotal = sqrt(aX * aX + aY * aY + aZ * aZ);
      g_vibracao = abs(accTotal - accAnterior) * 100.0f;
      accAnterior = accTotal;
      
      g_pitch = pitchFiltro; g_roll = rollFiltro;
      g_gx = gY - offsetGiroY; g_gy = gX - offsetGiroX;

      // CÁLCULO MLP
      calcular_mlp_robusta(g_pitch, g_roll, g_vibracao, g_gx, g_gy);

      // ATUAÇÃO NOS SERVOS (X e Y independentes)
      servoX.writeMicroseconds(constrain((int)saidas_pwm[0], 1100, 1900));
      servoY.writeMicroseconds(constrain((int)saidas_pwm[1], 1100, 1900));
    }

    if (g_modoApogeu) servoCoifa.write(ANGULO_ABERTO);
    else servoCoifa.write(ANGULO_FECHADO);

    vTaskDelay(pdMS_TO_TICKS(5)); 
  }
}

void setup() {
  Serial.begin(115200);
  Wire.begin(21, 22);
  Wire.setClock(400000); 

  pinMode(pinoLED, OUTPUT);
  pinMode(pinoBotaoReset, INPUT_PULLUP);
  pinMode(pinoBotaoCoifa, INPUT_PULLUP);

  bmp.begin(0x76);
  servoX.attach(pinX, 1000, 2000);
  servoY.attach(pinY, 1000, 2000);
  servoCoifa.attach(pinCoifa, 500, 2400);

  digitalWrite(pinoLED, HIGH);
  Serial.println("CALIBRANDO...");
  float sR = 0, sP = 0, sGX = 0, sGY = 0;
  for (int i = 0; i < 100; i++) {
    Wire.beginTransmission(0x68); Wire.write(0x3B); Wire.endTransmission(false);
    Wire.requestFrom(0x68, 14, true);
    if (Wire.available() >= 14) {
      int16_t ax = (Wire.read() << 8 | Wire.read());
      int16_t ay = (Wire.read() << 8 | Wire.read());
      int16_t az = (Wire.read() << 8 | Wire.read());
      Wire.read(); Wire.read();
      int16_t gx = (Wire.read() << 8 | Wire.read());
      int16_t gy = (Wire.read() << 8 | Wire.read());
      sR += atan2(-(ax/16384.0), sqrt(pow(ay/16384.0,2) + pow(az/16384.0,2))) * 180 / PI;
      sP += atan2((ay/16384.0), (az/16384.0)) * 180 / PI;
      sGX += gx / 131.0; sGY += gy / 131.0;
    }
    delay(10);
  }
  offsetRoll = sR / 100.0; offsetPitch = sP / 100.0;
  offsetGiroX = sGX / 100.0; offsetGiroY = sGY / 100.0;
  
  for(int i=0; i<20; i++) altBase += bmp.readAltitude(1013.25);
  altBase /= 20;

  digitalWrite(pinoLED, LOW);
  xTaskCreatePinnedToCore(TaskPilotoLoop, "Piloto", 10000, NULL, 3, &TaskPiloto, 1);
}

void loop() {
  float altitudeReal = bmp.readAltitude(1013.25) - altBase;
  g_altitude = (0.1 * altitudeReal) + (0.9 * g_altitude);

  if (g_altitude > altMaxima) altMaxima = g_altitude;
  if (altMaxima > ALTURA_MINIMA_VOO && g_altitude < (altMaxima - QUEDA_PARA_ACIONAR)) {
    static int contD = 0; contD++;
    if (contD > 10) g_modoApogeu = true; 
  }

  static bool ultimoEstadoBotao = HIGH;
  bool estadoAtualBotao = digitalRead(pinoBotaoCoifa);
  if (estadoAtualBotao == LOW && ultimoEstadoBotao == HIGH) {
    g_modoApogeu = !g_modoApogeu; 
    delay(200); 
  }
  ultimoEstadoBotao = estadoAtualBotao;

  if (digitalRead(pinoBotaoReset) == LOW) ESP.restart();

  // TELEMETRIA PROCESSING
  Serial.print(g_pitch); Serial.print(",");
  Serial.print(g_roll); Serial.print(",");
  Serial.print(g_vibracao); Serial.print(",");
  Serial.print(g_altitude); Serial.print(",");
  Serial.println(g_modoApogeu ? 1 : 0);

  delay(40); 
}
