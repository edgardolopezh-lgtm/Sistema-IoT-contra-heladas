#include <Arduino.h>
#include <SPI.h>
#include <Wire.h>
#include <LoRa.h>
#include <Adafruit_Sensor.h>
#include <Adafruit_BME280.h>
#include <OneWire.h>
#include <DallasTemperature.h>

// =====================================================
// 1. UMBRALES CONFIGURABLES
// =====================================================

// MODIFICA ESTOS DOS VALORES A TU GUSTO

const float TEMP_ACTIVAR_PROTECCION_C = 31.5;  // <=31 C: ABRIR
const float TEMP_RECUPERACION_C = 32.0;        // >=32 C: CERRAR
const float TEMP_ENCENDER_CALEFACTOR_C = 33.0; // >34 C: encender calefactor
const float TEMP_APAGAR_CALEFACTOR_C = 32.5;  // <=33 C: apagar calefactor

// Intervalos de lectura y transmision

const unsigned long INTERVALO_BME = 2000;
const unsigned long INTERVALO_DS18B20 = 2000;
const unsigned long ESPERA_CONVERSION_DS_MS = 400; // 11 bits: aprox. 375 ms
const unsigned long INTERVALO_LORA = 5000;

// =====================================================
// 2. CONFIGURACION DE MOTORES
// =====================================================

#define VELOCIDAD_MOTOR 140
#define PWM_FRECUENCIA 500
#define PWM_RESOLUCION 8

#define TIEMPO_RAMPA 30
#define PASO_RAMPA 10

#define TIEMPO_PAUSA_MOTORES 300
#define TIEMPO_MAX_MOTOR 15000
#define TIEMPO_RECUPERACION 750

// =====================================================
// 3. PINES TB6612FNG
// =====================================================

#define PIN_STBY 33

// Motor A

#define PIN_PWMA 32
#define PIN_AIN1 16
#define PIN_AIN2 17

// Motor B

#define PIN_PWMB 13
#define PIN_BIN1 12
#define PIN_BIN2 15

// =====================================================
// 4. FINALES DE CARRERA
// =====================================================

// Activos en LOW.
// Necesitan resistencias pull-up externas.

#define FIN_A_ABAJO 35
#define FIN_A_ARRIBA 34

#define FIN_B_ABAJO 39
#define FIN_B_ARRIBA 36

// =====================================================
// 5. SENSOR BME280 - I2C
// =====================================================

#define PIN_SDA 21
#define PIN_SCL 22

Adafruit_BME280 bme;

bool bmeDisponible = false;
bool bmeValido = false;
bool dsDisponible = false;
bool sensorValido = false; // Validez de la temperatura DS18B20

float temperatura = NAN; // Temperatura principal: DS18B20
float humedad = NAN;     // BME280
float presion = NAN;     // BME280, hPa

unsigned long tiempoUltimaLecturaBME = 0;
unsigned long tiempoSolicitudDS = 0;
unsigned long tiempoUltimaSolicitudDS = 0;
bool conversionDSPendiente = false;

#define PIN_DS18B20 4  // DATA del DS18B20; resistencia 4.7k a 3.3V
OneWire oneWire(PIN_DS18B20);
DallasTemperature sensorDS(&oneWire);

// =====================================================
// 6. LoRa SX1278 - 433 MHz
// =====================================================

#define LORA_SCK 18
#define LORA_MISO 19
#define LORA_MOSI 23
#define LORA_CS 27
#define LORA_RST 14
#define LORA_DIO0 26

bool loraDisponible = false;

unsigned long tiempoUltimaTransmision = 0;

// =====================================================
// 7. MOSFET Y CALEFACTOR
// =====================================================

#define PIN_MOSFET_CALEF 25

// HIGH = calefactor encendido
// LOW  = calefactor apagado

bool calefactorEncendido = false;

// =====================================================
// 8. COMPATIBILIDAD PWM ESP32
// =====================================================

#if __has_include(<esp_arduino_version.h>)
#include <esp_arduino_version.h>
#endif

#if defined(ESP_ARDUINO_VERSION_MAJOR) && \
    ESP_ARDUINO_VERSION_MAJOR >= 3

#define PWM_ESP32_V3

#else

#define PWM_ESP32_V2

#endif

const int CANAL_PWM_A = 0;
const int CANAL_PWM_B = 1;

void configurarPWM() {

#ifdef PWM_ESP32_V3

  ledcAttach(PIN_PWMA, PWM_FRECUENCIA, PWM_RESOLUCION);
  ledcAttach(PIN_PWMB, PWM_FRECUENCIA, PWM_RESOLUCION);

#else

  ledcSetup(CANAL_PWM_A, PWM_FRECUENCIA, PWM_RESOLUCION);
  ledcSetup(CANAL_PWM_B, PWM_FRECUENCIA, PWM_RESOLUCION);

  ledcAttachPin(PIN_PWMA, CANAL_PWM_A);
  ledcAttachPin(PIN_PWMB, CANAL_PWM_B);

#endif
}

void escribirPWMA(int valor) {

#ifdef PWM_ESP32_V3
  ledcWrite(PIN_PWMA, valor);
#else
  ledcWrite(CANAL_PWM_A, valor);
#endif

}

void escribirPWMB(int valor) {

#ifdef PWM_ESP32_V3
  ledcWrite(PIN_PWMB, valor);
#else
  ledcWrite(CANAL_PWM_B, valor);
#endif

}

// =====================================================
// 9. ESTADOS DEL SISTEMA
// =====================================================

enum EstadoSistema {

  REPOSO,

  RAMPA_MOTOR_A,
  MOVIENDO_A,

  PAUSA_ENTRE_MOTORES,

  RAMPA_MOTOR_B,
  MOVIENDO_B,

  RECUPERACION

};

enum ModoTermico {

  SIN_DEFINIR,
  MODO_NORMAL,
  MODO_PROTECCION

};

enum EstadoMotor {

  MOTOR_DETENIDO,
  MOTOR_ABRIENDO,
  MOTOR_CERRANDO

};

EstadoSistema estado = REPOSO;
ModoTermico modoTermico = SIN_DEFINIR;

EstadoMotor estadoMotorA = MOTOR_DETENIDO;
EstadoMotor estadoMotorB = MOTOR_DETENIDO;

// 0 = desconocida
// 1 = abierta
// 2 = cerrada
// 3 = error

int estadoCortina = 0;

bool ordenCerrar = false;
bool falloMotor = false;

int velocidadActual = 0;

unsigned long tiempoEstado = 0;
unsigned long tiempoRampa = 0;
unsigned long tiempoInicioMotor = 0;

// =====================================================
// 10. TEXTOS DE ESTADOS
// =====================================================

const char* textoCortina() {

  switch (estadoCortina) {

    case 1: return "ABIERTA";
    case 2: return "CERRADA";
    case 3: return "ERROR";

    default: return "DESCONOCIDA";

  }

}

const char* textoModoTermico() {

  switch (modoTermico) {

    case MODO_NORMAL:
      return "ORDEN_ABRIR";

    case MODO_PROTECCION:
      return "ORDEN_CERRAR";

    default:
      return "SIN_DEFINIR";

  }

}

const char* textoMotor(int motor) {
  switch (motor) {
    case MOTOR_ABRIENDO:
      return "ABRIENDO";

    case MOTOR_CERRANDO:
      return "CERRANDO";

    default:
      return "DETENIDO";
  }
}

// =====================================================
// 11. FINALES DE CARRERA
// =====================================================

bool finalAActivo() {

  if (ordenCerrar) {
    return digitalRead(FIN_A_ABAJO) == LOW;
  }

  return digitalRead(FIN_A_ARRIBA) == LOW;

}

bool finalBActivo() {

  if (ordenCerrar) {
    return digitalRead(FIN_B_ABAJO) == LOW;
  }

  return digitalRead(FIN_B_ARRIBA) == LOW;

}

// =====================================================
// 12. CONTROL PWM
// =====================================================

void escribirPWM(int motor, int velocidad) {

  velocidad = constrain(velocidad, 0, 255);

  if (motor == 1) {
    escribirPWMA(velocidad);
  }

  if (motor == 2) {
    escribirPWMB(velocidad);
  }

}

// =====================================================
// 13. DIRECCION DE MOTORES
// =====================================================

void configurarDireccion(int motor) {

  int direccion1 = ordenCerrar ? HIGH : LOW;
  int direccion2 = ordenCerrar ? LOW : HIGH;

  if (motor == 1) {

    digitalWrite(PIN_AIN1, direccion1);
    digitalWrite(PIN_AIN2, direccion2);

  }

  if (motor == 2) {

    digitalWrite(PIN_BIN1, direccion1);
    digitalWrite(PIN_BIN2, direccion2);

  }

}

// =====================================================
// 14. DETENER MOTORES
// =====================================================

void detenerMotor(int motor) {

  escribirPWM(motor, 0);

  if (motor == 1) {
    estadoMotorA = MOTOR_DETENIDO;
  }

  if (motor == 2) {
    estadoMotorB = MOTOR_DETENIDO;
  }

}

void detenerTodosLosMotores() {

  escribirPWMA(0);
  escribirPWMB(0);

  digitalWrite(PIN_STBY, LOW);

  estadoMotorA = MOTOR_DETENIDO;
  estadoMotorB = MOTOR_DETENIDO;

  velocidadActual = 0;

}

// =====================================================
// 15. CALEFACTOR
// =====================================================

void controlarCalefactor(bool encender) {

  calefactorEncendido = encender;

  digitalWrite(
    PIN_MOSFET_CALEF,
    encender ? HIGH : LOW
  );

}

// =====================================================
// 16. ACTIVAR MOTOR
// =====================================================

void activarMotor(int motor) {

  detenerTodosLosMotores();

  configurarDireccion(motor);

  digitalWrite(PIN_STBY, HIGH);

  velocidadActual = 50;

  escribirPWM(motor, velocidadActual);

  tiempoInicioMotor = millis();
  tiempoRampa = millis();

  if (motor == 1) {

    estadoMotorA = ordenCerrar ?
      MOTOR_CERRANDO : MOTOR_ABRIENDO;

  }

  if (motor == 2) {

    estadoMotorB = ordenCerrar ?
      MOTOR_CERRANDO : MOTOR_ABRIENDO;

  }

}

// =====================================================
// 17. RAMPA PROGRESIVA
// =====================================================

bool actualizarRampa(int motor) {

  if (millis() - tiempoRampa < TIEMPO_RAMPA) {
    return false;
  }

  tiempoRampa = millis();

  if (velocidadActual < VELOCIDAD_MOTOR) {

    velocidadActual += PASO_RAMPA;

    if (velocidadActual > VELOCIDAD_MOTOR) {
      velocidadActual = VELOCIDAD_MOTOR;
    }

    escribirPWM(motor, velocidadActual);

  }

  return velocidadActual >= VELOCIDAD_MOTOR;

}

// =====================================================
// 18. INICIAR SECUENCIA
// =====================================================

void iniciarMovimiento(bool cerrar) {

  if (estado != REPOSO || falloMotor) {
    return;
  }

  if (estadoCortina == (cerrar ? 2 : 1)) {
    return;
  }

  ordenCerrar = cerrar;

  if (finalAActivo()) {

    estado = PAUSA_ENTRE_MOTORES;
    tiempoEstado = millis();

    detenerTodosLosMotores();

  } else {

    activarMotor(1);

    estado = RAMPA_MOTOR_A;

  }

}

// =====================================================
// 19. FINALIZAR MOTOR A
// =====================================================

void finalizarMotorA() {

  detenerMotor(1);

  estado = PAUSA_ENTRE_MOTORES;
  tiempoEstado = millis();

}

// =====================================================
// 20. FINALIZAR MOTOR B
// =====================================================

void finalizarMotorB() {

  detenerMotor(2);

  detenerTodosLosMotores();

  estadoCortina = ordenCerrar ? 2 : 1;

  estado = RECUPERACION;

  tiempoEstado = millis();

}

// =====================================================
// 21. PARADA POR FALLO
// =====================================================

void detenerPorFalloMotor() {

  detenerTodosLosMotores();

  estado = REPOSO;

  estadoCortina = 3;

  falloMotor = true;

}

// =====================================================
// 22. ACTUALIZAR SECUENCIA DE MOTORES
// =====================================================

void actualizarMovimiento() {

  unsigned long ahora = millis();

  switch (estado) {

    case RAMPA_MOTOR_A: {

      if (finalAActivo()) {

        finalizarMotorA();
        break;

      }

      if (ahora - tiempoInicioMotor >= TIEMPO_MAX_MOTOR) {

        detenerPorFalloMotor();
        break;

      }

      if (actualizarRampa(1)) {

        estado = MOVIENDO_A;

      }

      break;

    }

    case MOVIENDO_A: {

      if (finalAActivo()) {

        finalizarMotorA();
        break;

      }

      if (ahora - tiempoInicioMotor >= TIEMPO_MAX_MOTOR) {

        detenerPorFalloMotor();

      }

      break;

    }

    case PAUSA_ENTRE_MOTORES: {

      if (ahora - tiempoEstado >= TIEMPO_PAUSA_MOTORES) {

        if (finalBActivo()) {

          finalizarMotorB();

        } else {

          activarMotor(2);

          estado = RAMPA_MOTOR_B;

        }

      }

      break;

    }

    case RAMPA_MOTOR_B: {

      if (finalBActivo()) {

        finalizarMotorB();
        break;

      }

      if (ahora - tiempoInicioMotor >= TIEMPO_MAX_MOTOR) {

        detenerPorFalloMotor();
        break;

      }

      if (actualizarRampa(2)) {

        estado = MOVIENDO_B;

      }

      break;

    }

    case MOVIENDO_B: {

      if (finalBActivo()) {

        finalizarMotorB();
        break;

      }

      if (ahora - tiempoInicioMotor >= TIEMPO_MAX_MOTOR) {

        detenerPorFalloMotor();

      }

      break;

    }

    case RECUPERACION: {

      if (ahora - tiempoEstado >= TIEMPO_RECUPERACION) {

        estado = REPOSO;

      }

      break;

    }

    default:
      break;

  }

}

// =====================================================
// 23. INICIALIZAR SENSORES
// =====================================================

void iniciarBME() {

  Wire.begin(PIN_SDA, PIN_SCL);

  if (bme.begin(0x76, &Wire)) {
    bmeDisponible = true;
  } else if (bme.begin(0x77, &Wire)) {
    bmeDisponible = true;
  } else {
    bmeDisponible = false;
    bmeValido = false;
  }

}

void iniciarDS18B20() {

  sensorDS.begin();
  sensorDS.setResolution(11);
  sensorDS.setWaitForConversion(false); // No bloquear el control de motores

  dsDisponible = (sensorDS.getDeviceCount() > 0);

  if (!dsDisponible) {
    sensorValido = false;
    controlarCalefactor(false);
    Serial.println("ERROR: DS18B20 no detectado en GPIO 4");
  } else {
    Serial.println("DS18B20 detectado en GPIO 4");
  }

}

// =====================================================
// 24. LECTURA BME280: SOLO HUMEDAD Y PRESION
// =====================================================

void actualizarBME() {

  if (!bmeDisponible) {
    bmeValido = false;
    return;
  }

  if (millis() - tiempoUltimaLecturaBME < INTERVALO_BME) return;
  tiempoUltimaLecturaBME = millis();

  float nuevaHumedad = bme.readHumidity();
  float nuevaPresion = bme.readPressure() / 100.0F;

  if (!isfinite(nuevaHumedad) || !isfinite(nuevaPresion) ||
      nuevaHumedad < 0.0 || nuevaHumedad > 100.0 ||
      nuevaPresion < 300.0 || nuevaPresion > 1100.0) {
    bmeValido = false;
    return;
  }

  humedad = nuevaHumedad;
  presion = nuevaPresion;
  bmeValido = true;

}

// =====================================================
// 24B. LECTURA NO BLOQUEANTE DS18B20: TEMPERATURA PRINCIPAL
// =====================================================

void actualizarDS18B20() {

  if (!dsDisponible) {
    sensorValido = false;
    controlarCalefactor(false);
    return;
  }

  unsigned long ahora = millis();

  // Recoger la conversion solicitada anteriormente.
  if (conversionDSPendiente && ahora - tiempoSolicitudDS >= ESPERA_CONVERSION_DS_MS) {
    float nuevaTemperatura = sensorDS.getTempCByIndex(0);
    conversionDSPendiente = false;

    if (nuevaTemperatura == DEVICE_DISCONNECTED_C ||
        !isfinite(nuevaTemperatura) ||
        nuevaTemperatura < -55.0 || nuevaTemperatura > 125.0) {
      sensorValido = false;
      temperatura = NAN;
      controlarCalefactor(false);
      modoTermico = SIN_DEFINIR;

      // Si se pierde el sensor térmico durante un movimiento, detener motores.
      if (estado != REPOSO) {
        detenerTodosLosMotores();
        estado = REPOSO;
        estadoCortina = 0;
      }
      return;
    }

    temperatura = nuevaTemperatura;
    sensorValido = true;
  }

  // Iniciar la siguiente conversion sin bloquear el loop.
  if (!conversionDSPendiente && ahora - tiempoUltimaSolicitudDS >= INTERVALO_DS18B20) {
    sensorDS.requestTemperatures();
    tiempoSolicitudDS = ahora;
    tiempoUltimaSolicitudDS = ahora;
    conversionDSPendiente = true;
  }

}

// =====================================================
// 25. CONTROL AUTOMATICO POR TEMPERATURA
// =====================================================

void actualizarControlAutomatico() {

  // La temperatura de control proviene exclusivamente del DS18B20.
  if (!sensorValido || !dsDisponible) {
    controlarCalefactor(false);
    modoTermico = SIN_DEFINIR;
    return;
  }

  if (TEMP_ACTIVAR_PROTECCION_C >= TEMP_RECUPERACION_C ||
      TEMP_APAGAR_CALEFACTOR_C >= TEMP_ENCENDER_CALEFACTOR_C) {
    controlarCalefactor(false);
    modoTermico = SIN_DEFINIR;
    return;
  }

  // Control independiente del calefactor con histéresis 34/33 C.
  if (!calefactorEncendido && temperatura > TEMP_ENCENDER_CALEFACTOR_C) {
    controlarCalefactor(true);
    Serial.println("TEMPERATURA >34 C: CALEFACTOR ENCENDIDO (GPIO 25)");
  } else if (calefactorEncendido && temperatura <= TEMP_APAGAR_CALEFACTOR_C) {
    controlarCalefactor(false);
    Serial.println("TEMPERATURA <=33 C: CALEFACTOR APAGADO (GPIO 25)");
  }

  // Control de cortinas: <=31 C abrir; >=32 C cerrar.
  if (modoTermico == SIN_DEFINIR) {
    if (temperatura >= TEMP_RECUPERACION_C) {
      modoTermico = MODO_PROTECCION;
      Serial.println("TEMPERATURA >=32 C: ORDEN AUTOMATICA CERRAR CORTINAS");
    } else if (temperatura <= TEMP_ACTIVAR_PROTECCION_C) {
      modoTermico = MODO_NORMAL;
      Serial.println("TEMPERATURA <=31 C: ORDEN AUTOMATICA ABRIR CORTINAS");
    }
  } else if (modoTermico == MODO_NORMAL && temperatura >= TEMP_RECUPERACION_C) {
    modoTermico = MODO_PROTECCION;
    Serial.println("TEMPERATURA >=32 C: ORDEN AUTOMATICA CERRAR CORTINAS");
  } else if (modoTermico == MODO_PROTECCION && temperatura <= TEMP_ACTIVAR_PROTECCION_C) {
    modoTermico = MODO_NORMAL;
    Serial.println("TEMPERATURA <=31 C: ORDEN AUTOMATICA ABRIR CORTINAS");
  }

  // No interrumpir una secuencia en curso ni reintentar tras un fallo.
  if (estado != REPOSO || falloMotor) return;

  if (modoTermico == MODO_PROTECCION && estadoCortina != 2) {
    iniciarMovimiento(true);
  } else if (modoTermico == MODO_NORMAL && estadoCortina != 1) {
    iniciarMovimiento(false);
  }

}

// =====================================================
// 26. TRANSMISION LoRa
// =====================================================

void transmitirLoRa() {

  if (!loraDisponible) {
    return;
  }

  // Evitar transmitir durante el movimiento.

  if (estado != REPOSO) {
    return;
  }

  if (millis() - tiempoUltimaTransmision <
      INTERVALO_LORA) {
    return;
  }

  char paquete[180];

  if (sensorValido) {

    snprintf(
      paquete,
      sizeof(paquete),

      "N1,T:%.2f,H:%s,P:%s,MA:%s,MB:%s,CUR:%s,HEAT:%d,MODE:%s",

      temperatura,
      bmeValido ? String(humedad, 2).c_str() : "NA",
      bmeValido ? String(presion, 2).c_str() : "NA",

      textoMotor(estadoMotorA),
      textoMotor(estadoMotorB),

      textoCortina(),

      calefactorEncendido ? 1 : 0,

      textoModoTermico()
    );

  } else {

    snprintf(
      paquete,
      sizeof(paquete),

      "N1,T:NA,H:%s,P:%s,MA:%s,MB:%s,CUR:%s,HEAT:0,MODE:DS18B20_ERROR",

      bmeValido ? String(humedad, 2).c_str() : "NA",
      bmeValido ? String(presion, 2).c_str() : "NA",
      textoMotor(estadoMotorA),
      textoMotor(estadoMotorB),
      textoCortina()
    );

  }

  LoRa.beginPacket();

  LoRa.print(paquete);

  LoRa.endPacket();

  tiempoUltimaTransmision = millis();

}

// =====================================================
// 27. CONFIGURACION INICIAL
// =====================================================

void setup() {

  Serial.begin(115200);

  delay(500);

  // Pines de motores.

  pinMode(PIN_STBY, OUTPUT);

  pinMode(PIN_AIN1, OUTPUT);
  pinMode(PIN_AIN2, OUTPUT);

  pinMode(PIN_BIN1, OUTPUT);
  pinMode(PIN_BIN2, OUTPUT);

  // Finales de carrera.

  pinMode(FIN_A_ABAJO, INPUT);
  pinMode(FIN_A_ARRIBA, INPUT);

  pinMode(FIN_B_ABAJO, INPUT);
  pinMode(FIN_B_ARRIBA, INPUT);

  // MOSFET.

  pinMode(PIN_MOSFET_CALEF, OUTPUT);

  controlarCalefactor(false);

  // PWM.

  configurarPWM();

  detenerTodosLosMotores();

  // Sensores ambientales.

  iniciarBME();
  iniciarDS18B20();

  // LoRa.

  SPI.begin(
    LORA_SCK,
    LORA_MISO,
    LORA_MOSI,
    LORA_CS
  );

  LoRa.setPins(
    LORA_CS,
    LORA_RST,
    LORA_DIO0
  );

  if (LoRa.begin(433E6)) {

    loraDisponible = true;

    LoRa.setTxPower(17);

  } else {

    loraDisponible = false;

  }

  Serial.println("Nodo 1 iniciado.");
  Serial.println("Control ambiental automatico.");
  Serial.println("Temperatura: DS18B20 | Humedad y presion: BME280");
  Serial.println("Calefactor: ON >34 C / OFF <=33 C");

}

// =====================================================
// 28. BUCLE PRINCIPAL
// =====================================================

void loop() {

  // Lectura de sensores: DS18B20 para temperatura; BME280 para H/P.

  actualizarDS18B20();
  actualizarBME();

  // Control ambiental.

  actualizarControlAutomatico();

  // Secuencia de motores.

  if (estado != REPOSO) {

    actualizarMovimiento();

  }

  // Transmision LoRa.

  transmitirLoRa();

    static unsigned long ultimoReporte = 0;

  if (millis() - ultimoReporte >= 2000) {
    ultimoReporte = millis();

    Serial.println("===== ESTADO DEL NODO 1 =====");

    Serial.print("BME280 (humedad/presion): ");
    Serial.println(bmeDisponible ? (bmeValido ? "DISPONIBLE / VALIDO" : "DISPONIBLE / SIN LECTURA VALIDA") : "NO DETECTADO");

    Serial.print("DS18B20: ");
    Serial.println(dsDisponible ? (sensorValido ? "DISPONIBLE / VALIDO" : "DISPONIBLE / ESPERANDO LECTURA") : "NO DETECTADO");

    Serial.print("Temperatura DS18B20: ");
    Serial.println(temperatura);

    Serial.print("Sensor valido: ");
    Serial.println(sensorValido ? "SI" : "NO");

    Serial.print("Humedad BME280 (%): ");
    Serial.println(bmeValido ? String(humedad, 2) : String("NA"));

    Serial.print("Presion BME280 (hPa): ");
    Serial.println(bmeValido ? String(presion, 2) : String("NA"));

    Serial.print("Calefactor: ");
    Serial.println(calefactorEncendido ? "ENCENDIDO" : "APAGADO");

    Serial.print("LoRa: ");
    Serial.println(loraDisponible ? "DISPONIBLE" : "NO DETECTADO");

    Serial.print("Estado del motor A: ");
    Serial.println(textoMotor(estadoMotorA));

    Serial.print("Estado del motor B: ");
    Serial.println(textoMotor(estadoMotorB));

    Serial.println("==============================");
    Serial.print("Modo termico: ");
    Serial.println(textoModoTermico());

    Serial.print("Estado cortina: ");
    Serial.println(textoCortina());

    Serial.print("Fallo motor: ");
    Serial.println(falloMotor ? "SI" : "NO");

    Serial.print("Estado secuencia: ");
    Serial.println((int)estado);
  }
}
