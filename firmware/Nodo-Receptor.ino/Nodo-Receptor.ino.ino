
#include <Arduino.h>
#include <SPI.h>
#include <LoRa.h>
#include <WiFi.h>
#include <InfluxDbClient.h>

// =====================================================
// 1. CONFIGURACION WIFI
// =====================================================

#define WIFI_SSID       "TU_RED_WIFI"
#define WIFI_PASSWORD   "TU_CLAVE_WIFI"

// =====================================================
// 2. CONFIGURACION INFLUXDB 2.x
// =====================================================

// Ejemplo de servidor local:
// http://192.168.1.100:8086
// Coloca la IP real del equipo donde funciona InfluxDB.

#define INFLUXDB_URL     "http://IP_DE_TU_SERVIDOR:8086"
#define INFLUXDB_TOKEN   "TU_TOKEN"
#define INFLUXDB_ORG     "TU_ORGANIZACION"
#define INFLUXDB_BUCKET  "TU_BUCKET"

// Cliente InfluxDB
InfluxDBClient influx(
  INFLUXDB_URL,
  INFLUXDB_ORG,
  INFLUXDB_BUCKET,
  INFLUXDB_TOKEN
);

// =====================================================
// 3. CONFIGURACION LoRa SX1278 - 433 MHz
// =====================================================

#define LORA_SCK   18
#define LORA_MISO  19
#define LORA_MOSI  23
#define LORA_CS    27
#define LORA_RST   14
#define LORA_DIO0  26

bool loraDisponible = false;

// =====================================================
// 4. VARIABLES DE RECEPCION
// =====================================================

String paqueteRecibido;

float temperatura = NAN;
float humedad = NAN;
float presion = NAN;

String motorA = "NA";
String motorB = "NA";
String cortina = "NA";
String modoTermico = "NA";

int calefactor = -1;

int rssi = 0;
float snr = 0;

// =====================================================
// 5. CONEXION WIFI
// =====================================================

void conectarWiFi() {

  if (WiFi.status() == WL_CONNECTED) {
    return;
  }

  Serial.println();
  Serial.println("Conectando a WiFi...");

  WiFi.mode(WIFI_STA);
  WiFi.begin(WIFI_SSID, WIFI_PASSWORD);

  unsigned long inicio = millis();

  while (WiFi.status() != WL_CONNECTED &&
         millis() - inicio < 15000) {

    delay(500);
    Serial.print(".");
  }

  if (WiFi.status() == WL_CONNECTED) {

    Serial.println();
    Serial.println("WiFi conectado.");

    Serial.print("IP receptor: ");
    Serial.println(WiFi.localIP());

  } else {

    Serial.println();
    Serial.println("ERROR: No se pudo conectar a WiFi.");

  }
}

// =====================================================
// 6. EXTRAER VALORES DEL PAQUETE
// =====================================================

String obtenerCampo(String paquete, String nombre) {

  String clave = nombre + ":";

  int inicio = paquete.indexOf(clave);

  if (inicio < 0) {
    return "";
  }

  inicio += clave.length();

  int fin = paquete.indexOf(',', inicio);

  if (fin < 0) {
    fin = paquete.length();
  }

  String valor = paquete.substring(inicio, fin);
  valor.trim();

  return valor;
}

// =====================================================
// 7. CONVERTIR TEXTO A NUMERO
// =====================================================

bool convertirFloat(String valor, float &resultado) {

  valor.trim();

  if (valor.length() == 0 || valor == "NA") {
    return false;
  }

  char *fin;
  resultado = strtof(valor.c_str(), &fin);

  return fin != valor.c_str() &&
         *fin == '\0' &&
         isfinite(resultado);
}

// =====================================================
// 8. PROCESAR PAQUETE LoRa
// =====================================================

bool procesarPaquete(String paquete) {

  paquete.trim();

  // Verificar que pertenezca al Nodo 1.
  if (!paquete.startsWith("N1,")) {

    Serial.println("Paquete ignorado: origen desconocido.");
    return false;

  }

  String valor;

  // Temperatura DS18B20
  valor = obtenerCampo(paquete, "T");

  if (!convertirFloat(valor, temperatura)) {
    temperatura = NAN;
  }

  // Humedad BME280
  valor = obtenerCampo(paquete, "H");

  if (!convertirFloat(valor, humedad)) {
    humedad = NAN;
  }

  // Presion BME280
  valor = obtenerCampo(paquete, "P");

  if (!convertirFloat(valor, presion)) {
    presion = NAN;
  }

  // Estados de motores
  motorA = obtenerCampo(paquete, "MA");
  motorB = obtenerCampo(paquete, "MB");

  // Estado de cortinas
  cortina = obtenerCampo(paquete, "CUR");

  // Estado del calefactor
  valor = obtenerCampo(paquete, "HEAT");

  if (valor == "0") {
    calefactor = 0;
  } else if (valor == "1") {
    calefactor = 1;
  } else {
    calefactor = -1;
  }

  // Modo termico
  modoTermico = obtenerCampo(paquete, "MODE");

  return true;
}

// =====================================================
// 9. MOSTRAR DATOS RECIBIDOS
// =====================================================

void mostrarDatos() {

  Serial.println();
  Serial.println("==================================");
  Serial.println("       DATOS DEL NODO 1");
  Serial.println("==================================");

  Serial.print("Temperatura: ");
  Serial.println(isfinite(temperatura) ?
                 String(temperatura, 2) + " C" : "NA");

  Serial.print("Humedad: ");
  Serial.println(isfinite(humedad) ?
                 String(humedad, 2) + " %" : "NA");

  Serial.print("Presion: ");
  Serial.println(isfinite(presion) ?
                 String(presion, 2) + " hPa" : "NA");

  Serial.print("Motor A: ");
  Serial.println(motorA);

  Serial.print("Motor B: ");
  Serial.println(motorB);

  Serial.print("Cortina: ");
  Serial.println(cortina);

  Serial.print("Calefactor: ");

  if (calefactor == 1) {
    Serial.println("ENCENDIDO");
  } else if (calefactor == 0) {
    Serial.println("APAGADO");
  } else {
    Serial.println("NA");
  }

  Serial.print("Modo termico: ");
  Serial.println(modoTermico);

  Serial.print("RSSI LoRa: ");
  Serial.print(rssi);
  Serial.println(" dBm");

  Serial.print("SNR LoRa: ");
  Serial.print(snr);
  Serial.println(" dB");

  Serial.println("==================================");
}

// =====================================================
// 10. ENVIAR DATOS A INFLUXDB
// =====================================================

void enviarInfluxDB() {

  if (WiFi.status() != WL_CONNECTED) {

    conectarWiFi();

  }

  if (WiFi.status() != WL_CONNECTED) {

    Serial.println("ERROR: Sin WiFi. Datos no enviados.");
    return;

  }

  // Crear registro de InfluxDB
  Point registro("nodo1");

  // Etiquetas
  registro.addTag("dispositivo", "Nodo_1");
  registro.addTag("protocolo", "LoRa");

  // Mediciones numericas
  if (isfinite(temperatura)) {
    registro.addField("temperatura", temperatura);
  }

  if (isfinite(humedad)) {
    registro.addField("humedad", humedad);
  }

  if (isfinite(presion)) {
    registro.addField("presion", presion);
  }

  // Estados del sistema
  if (motorA.length() > 0) {
    registro.addField("motor_a", motorA.c_str());
  }

  if (motorB.length() > 0) {
    registro.addField("motor_b", motorB.c_str());
  }

  if (cortina.length() > 0) {
    registro.addField("cortina", cortina.c_str());
  }

  if (calefactor >= 0) {
    registro.addField("calefactor", calefactor);
  }

  if (modoTermico.length() > 0) {
    registro.addField("modo_termico", modoTermico.c_str());
  }

  // Calidad de comunicacion LoRa
  registro.addField("rssi", rssi);
  registro.addField("snr", snr);

  // Calidad de conexion WiFi
  registro.addField("wifi_rssi", WiFi.RSSI());

  // Enviar a InfluxDB
  Serial.println();
  Serial.println("Enviando datos a InfluxDB...");

  if (influx.writePoint(registro)) {

    Serial.println("OK: Datos almacenados en InfluxDB.");

  } else {

    Serial.print("ERROR InfluxDB: ");
    Serial.println(influx.getLastErrorMessage());

  }
}

// =====================================================
// 11. INICIALIZAR LoRa
// =====================================================

void iniciarLoRa() {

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

    Serial.println("LoRa SX1278 iniciado.");
    Serial.println("Frecuencia: 433 MHz");

  } else {

    loraDisponible = false;

    Serial.println("ERROR: No se pudo iniciar LoRa.");

  }
}

// =====================================================
// 12. RECIBIR PAQUETES LoRa
// =====================================================

void recibirLoRa() {

  if (!loraDisponible) {
    return;
  }

  int tamanoPaquete = LoRa.parsePacket();

  if (tamanoPaquete == 0) {
    return;
  }

  paqueteRecibido = "";

  while (LoRa.available()) {

    paqueteRecibido += (char)LoRa.read();

  }

  // Obtener indicadores de señal
  rssi = LoRa.packetRssi();
  snr = LoRa.packetSnr();

  Serial.println();
  Serial.println("PAQUETE LoRa RECIBIDO:");

  Serial.println(paqueteRecibido);

  if (procesarPaquete(paqueteRecibido)) {

    mostrarDatos();

    enviarInfluxDB();

  }

}

// =====================================================
// 13. SETUP
// =====================================================

void setup() {

  Serial.begin(115200);

  delay(1000);

  Serial.println();
  Serial.println("==================================");
  Serial.println("       NODO RECEPTOR LoRa");
  Serial.println("==================================");

  conectarWiFi();

  iniciarLoRa();

  Serial.println();
  Serial.println("Sistema receptor iniciado.");
  Serial.println("Esperando paquetes del Nodo 1...");

}

// =====================================================
// 14. LOOP PRINCIPAL
// =====================================================

void loop() {

  recibirLoRa();

  // Recuperar WiFi si se pierde la conexion.
  static unsigned long ultimaRevisionWiFi = 0;

  if (millis() - ultimaRevisionWiFi >= 5000) {

    ultimaRevisionWiFi = millis();

    if (WiFi.status() != WL_CONNECTED) {

      conectarWiFi();

    }

  }

}
