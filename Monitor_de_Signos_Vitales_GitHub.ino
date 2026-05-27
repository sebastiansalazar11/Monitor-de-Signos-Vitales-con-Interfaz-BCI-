// ============================================================
//  SISTEMA BIOMÉDICO IoT CON ESP32, MQTT Y NODE-RED
//  ------------------------------------------------------------


// ============================================================
//  LIBRERÍAS
// ============================================================

// Permite usar el Bluetooth clásico del ESP32 para conectar el MindWave.
#include "BluetoothSerial.h"

// Librería para comunicación I2C, usada por la pantalla OLED y el MAX30102.
#include <Wire.h>

// Librerías necesarias para el sensor MAX30102 y el cálculo del pulso.
#include "MAX30105.h"
#include "heartRate.h"

// Librerías de la pantalla OLED.
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>

// Librerías para el sensor de temperatura DS18B20.
#include <OneWire.h>
#include <DallasTemperature.h>

// Librerías para conectar el ESP32 a WiFi y usar MQTT.
#include <WiFi.h>
#include <PubSubClient.h>


// ============================================================
//  CONFIGURACIÓN WIFI Y MQTT
// ============================================================

// Nombre y contraseña de la red WiFi a la que se conecta el ESP32.
const char* ssid        = "iPhone de Sebastián";
const char* password    = "iPhone de Sebas11";

// Broker MQTT usado para comunicar el ESP32 con Node-RED.
const char* mqtt_server = "broker.hivemq.com";

// Cliente WiFi y cliente MQTT. Estos objetos permiten hacer la conexión.
WiFiClient espClient;
PubSubClient client(espClient);


// ============================================================
//  VARIABLES MQTT
// ============================================================

// Guarda el último momento en que se enviaron datos por MQTT.
// Se usa para publicar cada cierto tiempo y no saturar el envío.
unsigned long lastMsg = 0;


// ============================================================
//  PINES
// ============================================================

// Pin donde está conectado el LED de alerta.
const int ledPin        = 13;

// Pin donde está conectado el buzzer.
const int buzzerPin     = 33;

// Pin del sensor de temperatura DS18B20.
const int pinSensorTemp = 4;


// ============================================================
//  OLED
// ============================================================

// Tamaño de la pantalla OLED.
#define SCREEN_WIDTH   128
#define SCREEN_HEIGHT  64

// Pines I2C definidos para la pantalla.
#define OLED_SDA       14
#define OLED_SCL       27

// Dirección I2C de la pantalla OLED.
#define SCREEN_ADDRESS 0x3C


// ============================================================
//  OBJETOS
// ============================================================

// Objeto para manejar la conexión Bluetooth con el MindWave.
BluetoothSerial SerialBT;

// Objeto de la pantalla OLED.
// El -1 indica que no se usa pin de reset físico.
Adafruit_SSD1306 display(SCREEN_WIDTH, SCREEN_HEIGHT, &Wire, -1);

// Objeto del sensor MAX30102.
MAX30105 particleSensor;

// Configuración del bus OneWire para el DS18B20.
OneWire oneWire(pinSensorTemp);

// Objeto que permite leer la temperatura del sensor DS18B20.
DallasTemperature sensorTemp(&oneWire);


// ============================================================
//  VARIABLES GENERALES
// ============================================================

// Se usa para corregir la lectura de temperatura.
// Este valor se ajusta porque el sensor puede dar una lectura más alta o baja.
const float offsetTemp = -6.0;


// ============================================================
//  VARIABLES CONFIGURABLES DESDE NODE-RED
// ============================================================

// Estos umbrales se pueden cambiar desde Node-RED sin modificar el código.
// El LED se activa cuando la concentración supera este valor.
int umbralLED = 60;

// El buzzer se activa cuando el promedio de concentración supera este valor.
int umbralBuzzer = 70;


// ============================================================
//  VARIABLES MINDWAVE
// ============================================================

// Dirección MAC del dispositivo MindWave.
// Con esta dirección el ESP32 sabe a qué dispositivo Bluetooth conectarse.
String mindwaveMAC = "A4:DA:32:6F:FD:4B";

// Aquí se guarda la información que llega desde el MindWave.
byte payload[256];

// Tamaño del paquete de datos recibido.
int payloadLength = 0;

// Indica si el MindWave está conectado o no.
bool conectado = false;

// Valor de concentración recibido desde el MindWave.
// Normalmente va de 0 a 100.
int concentracion = 0;


// ============================================================
//  FILTRO DE CONCENTRACIÓN
// ============================================================

// Cantidad de datos usados para suavizar la lectura de concentración.
#define TAM_FILTRO_CONC 3

// Arreglo donde se guardan las últimas lecturas de concentración.
int historicoConcentracion[TAM_FILTRO_CONC] = {0, 0, 0};

// Posición actual dentro del arreglo anterior.
int indiceFiltroConc = 0;

// Cronómetro usado para evitar que el buzzer suene por cambios muy rápidos.
unsigned long cronometroConcentracion = 0;


// ============================================================
//  VARIABLES MAX30102
// ============================================================

// Promedios de las señales roja e infrarroja.
// Sirven para calcular la saturación de oxígeno.
double avered = 0;
double aveir = 0;

// Acumuladores usados para el cálculo RMS de las señales.
double sumirrms = 0;
double sumredrms = 0;

// Contador de muestras.
int i = 0;

// Número de muestras usadas antes de actualizar el cálculo de SpO2.
int Num = 200;

// Valor estimado de saturación de oxígeno.
// Se inicia en 95 para tener un valor base mientras se estabiliza.
double ESpO2 = 95.0;

// Factor para suavizar el cambio del SpO2.
double FSpO2 = 0.7;

// Factor de filtro para las señales roja e infrarroja.
double frate = 0.95;


// ============================================================
//  CONSTANTES
// ============================================================

// Tiempo inicial para dejar que el sistema arranque.
#define TIMETOBOOT 3000

// Cada cuántas muestras se actualiza la pantalla.
#define SAMPLING 5

// Valor mínimo de infrarrojo para considerar que hay un dedo en el sensor.
#define FINGER_ON 30000

// Tiempo de espera para que las mediciones se estabilicen.
#define TIEMPO_CALIBRACION 20000


// ============================================================
//  VARIABLES BPM
// ============================================================

// Cantidad de lecturas de pulso usadas para sacar un promedio.
#define RATE_SIZE 10

// Guarda las últimas mediciones de pulso.
byte rates[RATE_SIZE];

// Posición actual donde se guarda el nuevo BPM.
byte rateSpot = 0;

// Tiempo en que se detectó el último latido.
long lastBeat = 0;

// Valor instantáneo de latidos por minuto.
float beatsPerMinute;

// Promedio de pulso mostrado y enviado.
int beatAvg = 0;


// ============================================================
//  VARIABLES GENERALES DE MEDICIÓN
// ============================================================

// Indica si el sensor MAX30102 detectó un dedo.
bool dedoDetectado = false;

// Marca el momento en que se puso el dedo.
// Sirve para contar el tiempo de calibración.
unsigned long tiempoInicio = 0;

// Variable auxiliar para impresiones o controles de tiempo.
unsigned long ultimoPrint = 0;

// Temperatura corregida que luego se muestra y se envía.
float tCorregida = 0;

// Se usa el modo FIFO del MAX30102 para leer las muestras disponibles.
#define USEFIFO


// ============================================================
//  PROTOTIPOS DE FUNCIONES
// ============================================================

// Estas líneas avisan al programa que estas funciones existen más abajo.
void setup_wifi();
void reconnect();
void callback(char* topic, byte* payload, unsigned int length);
void tareaMindWave();
void parsePayload();
void tareaSensores();
void mostrarPantalla();


// ============================================================
//  SETUP
// ============================================================

void setup() 
{

  // Inicia la comunicación serial para ver mensajes en el monitor serial.
  Serial.begin(115200);

  delay(1000);

  // ==========================================================
  // WIFI Y MQTT
  // ==========================================================

  // Primero se conecta el ESP32 a la red WiFi.
  setup_wifi();

  // Se configura el servidor MQTT y el puerto.
  client.setServer(mqtt_server, 1883);

  // Se indica qué función se ejecuta cuando llega un mensaje MQTT.
  client.setCallback(callback);

  // ==========================================================
  // PINES
  // ==========================================================

  // El LED y el buzzer funcionan como salidas.
  pinMode(ledPin, OUTPUT);
  pinMode(buzzerPin, OUTPUT);

  // Se apagan al iniciar para evitar falsas alarmas.
  digitalWrite(ledPin, LOW);
  digitalWrite(buzzerPin, LOW);

  // ==========================================================
  // OLED
  // ==========================================================

  // Inicia la comunicación I2C con los pines definidos.
  Wire.begin(OLED_SDA, OLED_SCL);

  // Se intenta iniciar la pantalla OLED.
  // Si falla, el programa se queda detenido porque no podría mostrar datos.
  if (!display.begin(SSD1306_SWITCHCAPVCC, SCREEN_ADDRESS)) 
  {

    Serial.println("Error OLED");

    while (1);
  }

  // Limpia la pantalla al comenzar.
  display.clearDisplay();
  display.display();

  // ==========================================================
  // TEMPERATURA
  // ==========================================================

  // Inicializa el sensor DS18B20.
  sensorTemp.begin();

  // ==========================================================
  // MAX30102
  // ==========================================================

  Serial.println("Inicializando MAX30102...");

  // El programa insiste hasta encontrar el sensor MAX30102.
  while (!particleSensor.begin(Wire, I2C_SPEED_FAST)) 
  {

    Serial.println("MAX30102 no encontrado");

    delay(1000);
  }

  // Configuración del MAX30102:
  // brillo LED, promedios, modo de lectura, frecuencia, ancho de pulso y rango ADC.
  particleSensor.setup(0x7F, 4, 2, 200, 411, 16384);

  // ==========================================================
  // MINDWAVE
  // ==========================================================

  // Inicia el Bluetooth del ESP32 en modo maestro para conectarse al MindWave.
  SerialBT.begin("ESP32_EEG", true);

  // PIN de emparejamiento del dispositivo.
  SerialBT.setPin("0000", 4);

  Serial.println("Sistema biomédico listo");
}


// ============================================================
//  LOOP PRINCIPAL
// ============================================================

void loop() 
{

  // ==========================================================
  // MQTT
  // ==========================================================

  // Si el ESP32 se desconecta del broker MQTT, intenta reconectarse.
  if (!client.connected()) 
  {

    reconnect();
  }

  // Mantiene activa la comunicación MQTT y permite recibir mensajes.
  client.loop();

  // ==========================================================
  // TAREAS PRINCIPALES
  // ==========================================================

  // Lee y procesa los datos del MindWave.
  tareaMindWave();

  // Lee los sensores fisiológicos y actualiza la pantalla.
  tareaSensores();

  // ==========================================================
  // ENVÍO MQTT
  // ==========================================================

  unsigned long now = millis();

  // Envía datos cada 2 segundos.
  if (now - lastMsg > 2000) 
  {

    lastMsg = now;

    // Solo envía datos si el dedo está detectado y ya terminó la calibración.
    if (dedoDetectado && (now - tiempoInicio >= TIEMPO_CALIBRACION)) 
    {

      // Los datos se convierten a String para publicarlos por MQTT.
      String strPulso = String(beatAvg);
      String strTemp = String(tCorregida, 1);
      String strSpO2 = String(ESpO2, 1);
      String strConc = String(concentracion);

      // ======================================================
      // PUBLICACIONES MQTT
      // ======================================================

      // Cada dato se envía en su propio tópico para que Node-RED lo lea fácil.
      client.publish("/pulso", strPulso.c_str());
      client.publish("/temp", strTemp.c_str());
      client.publish("/sat", strSpO2.c_str());
      client.publish("/conc", strConc.c_str());

      // ======================================================
      // SERIAL
      // ======================================================

      // También se imprimen los datos para revisar el funcionamiento.
      Serial.println();
      Serial.println("===== DATOS ENVIADOS =====");

      Serial.print("Pulso: ");
      Serial.println(strPulso);

      Serial.print("Temperatura: ");
      Serial.println(strTemp);

      Serial.print("SpO2: ");
      Serial.println(strSpO2);

      Serial.print("Concentracion: ");
      Serial.println(strConc);

    } 
    
    else 
    {

      // Mientras no haya dedo o no termine la calibración, no se publican datos.
      Serial.println("Esperando calibración o dedo...");

    }
  }
}


// ============================================================
//  FUNCIONES WIFI Y MQTT
// ============================================================

void setup_wifi() 
{

  delay(10);

  Serial.println();

  Serial.print("Conectando a ");

  Serial.println(ssid);

  // El ESP32 se configura como estación, es decir, se conecta a una red existente.
  WiFi.mode(WIFI_STA);

  WiFi.begin(ssid, password);

  // Espera hasta que el WiFi quede conectado.
  while (WiFi.status() != WL_CONNECTED) 
  {

    delay(500);

    Serial.print(".");

  }

  Serial.println();

  Serial.println("WiFi conectado");

  Serial.print("IP: ");

  Serial.println(WiFi.localIP());
}


// ============================================================
//  CALLBACK MQTT
// ============================================================

void callback(char* topic, byte* payload, unsigned int length) 
{

  String mensaje = "";

  // Convierte el mensaje recibido de bytes a texto.
  for (int i = 0; i < length; i++) 
  {

    mensaje += (char)payload[i];
  }

  String topico = String(topic);

  Serial.print("Mensaje recibido [");

  Serial.print(topico);

  Serial.print("] -> ");

  Serial.println(mensaje);

  // ==========================================================
  // UMBRAL LED
  // ==========================================================

  // Si Node-RED publica en /config/led, se actualiza el umbral del LED.
  if (topico == "/config/led") 
  {

    umbralLED = mensaje.toInt();

    Serial.print("Nuevo umbral LED: ");

    Serial.println(umbralLED);
  }

  // ==========================================================
  // UMBRAL BUZZER
  // ==========================================================

  // Si Node-RED publica en /config/buzzer, se actualiza el umbral del buzzer.
  if (topico == "/config/buzzer") 
  {

    umbralBuzzer = mensaje.toInt();

    Serial.print("Nuevo umbral BUZZER: ");

    Serial.println(umbralBuzzer);
  }
}


// ============================================================
//  RECONEXIÓN MQTT
// ============================================================

void reconnect() 
{

  // Repite el intento hasta quedar conectado al broker.
  while (!client.connected()) 
  {

    Serial.print("Intentando conexión MQTT...");

    // Se crea un ID aleatorio para evitar conflictos con otros clientes MQTT.
    String clientId = "ESP32_MED_";

    clientId += String(random(0xffff), HEX);

    if (client.connect(clientId.c_str())) 
    {

      Serial.println(" conectado");

      // ======================================================
      // SUSCRIPCIONES
      // ======================================================

      // Estos tópicos permiten cambiar los umbrales desde Node-RED.
      client.subscribe("/config/led");
      client.subscribe("/config/buzzer");

    } 
    
    else 
    {

      Serial.print("Falló rc=");

      Serial.print(client.state());

      Serial.println(" reintentando en 5 segundos");

      delay(5000);
    }
  }
}


// ============================================================
//  MINDWAVE
// ============================================================

void tareaMindWave() 
{

  // Si todavía no está conectado, intenta conectarse al MindWave por Bluetooth.
  if (!conectado) 
  {

    Serial.println("Intentando conectar a MindWave...");

    conectado = SerialBT.connect(mindwaveMAC, 0, ESP_SPP_SEC_NONE, ESP_SPP_ROLE_MASTER);

    if (conectado) 
    {

      Serial.println("MindWave conectado");

      // Parpadeo del LED para indicar que la conexión fue correcta.
      for (int k = 0; k < 3; k++) 
      {

        digitalWrite(ledPin, HIGH);

        delay(150);

        digitalWrite(ledPin, LOW);

        delay(150);
      }

    } 
    
    else 
    {

      // Si falla, espera antes de intentar otra vez.
      delay(3000);
    }

    return;
  }

  // Si se pierde la conexión, apaga alertas y deja listo el sistema para reconectar.
  if (!SerialBT.connected()) 
  {

    conectado = false;

    digitalWrite(ledPin, LOW);

    digitalWrite(buzzerPin, LOW);

    SerialBT.disconnect();

    delay(1000);

    return;
  }

  // El MindWave envía paquetes que empiezan con dos bytes 0xAA.
  if (SerialBT.available() >= 2) 
  {

    if (SerialBT.read() == 0xAA && SerialBT.peek() == 0xAA) 
    {

      SerialBT.read();

      unsigned long t0 = millis();

      // Espera a que llegue el tamaño del paquete.
      while (SerialBT.available() < 1 && millis() - t0 < 50) 
      {

      }

      if (SerialBT.available() < 1) return;

      payloadLength = SerialBT.read();

      // Se descartan paquetes demasiado grandes para evitar errores.
      if (payloadLength > 169) return;

      t0 = millis();

      // Espera a que llegue todo el paquete y el checksum.
      while (SerialBT.available() < payloadLength + 1 && millis() - t0 < 100) 
      {

      }

      if (SerialBT.available() < payloadLength + 1) return;

      // Guarda el contenido del paquete recibido.
      for (int j = 0; j < payloadLength; j++) 
      {

        payload[j] = SerialBT.read();
      }

      // Lee el checksum. En este caso solo se consume para avanzar.
      SerialBT.read();

      // Después de recibir el paquete, se interpreta su contenido.
      parsePayload();
    }
  }
}


// ============================================================
//  LECTURA DEL PAQUETE DEL MINDWAVE
// ============================================================

void parsePayload() 
{

  int idx = 0;

  // Recorre el paquete recibido buscando los códigos que interesan.
  while (idx < payloadLength) 
  {

    byte code = payload[idx++];

    if (code == 0x02) 
    {

      // Código de calidad de señal. Aquí se salta porque no se usa directamente.
      idx++;

    } 
    
    else if (code == 0x04) 
    {

      // Código de atención o concentración.
      concentracion = payload[idx++];

      // Se guarda la concentración en un historial corto para suavizar la lectura.
      historicoConcentracion[indiceFiltroConc++] =
        concentracion;

      indiceFiltroConc %= TAM_FILTRO_CONC;

      long sumaConc = 0;

      for (int f = 0; f < TAM_FILTRO_CONC; f++) 
      {

        sumaConc += historicoConcentracion[f];
      }

      int promedioConcentracion = sumaConc / TAM_FILTRO_CONC;

      // ======================================================
      // CONTROL LED
      // ======================================================

      // El LED se prende cuando la concentración actual supera el umbral.
      if (concentracion > umbralLED) 
      {

        digitalWrite(ledPin, HIGH);

      } 
      
      else 
      {

        digitalWrite(ledPin, LOW);
      }

      // ======================================================
      // CONTROL BUZZER
      // ======================================================

      // El buzzer usa el promedio para no activarse por un pico momentáneo.
      if (promedioConcentracion > umbralBuzzer) 
      {

        if (cronometroConcentracion == 0) 
        {

          cronometroConcentracion = millis();
        }

        // El buzzer solo se activa si la concentración se mantiene alta por 3 segundos.
        if (millis() - cronometroConcentracion >= 3000) 
        {

          digitalWrite(buzzerPin, HIGH);
        }

      } 
      
      else 
      {

        // Si baja la concentración, se reinicia el conteo y se apaga el buzzer.
        cronometroConcentracion = 0;

        digitalWrite(buzzerPin, LOW);
      }

    } 
    
    else if (code == 0x05) 
    {

      // Código de meditación. Se salta porque el proyecto usa concentración.
      idx++;

    } 
    
    else if (code == 0x16) 
    
    {

      // Otro dato del MindWave que no se usa en esta versión.
      idx++;

    } 
    
    else if (code < 0x80) 
    {

      // Si es un código simple no utilizado, se salta su valor.
      idx++;

    } 
    
    else 
    {

      // Si el dato es extendido, primero lee su longitud y luego lo salta.
      int vlength = payload[idx++];

      idx += vlength;
    }
  }
}


// ============================================================
//  SENSORES
// ============================================================

void tareaSensores() 
{

  uint32_t ir, red;

  double fred, fir;

  double SpO2 = 0;

#ifdef USEFIFO

  // Revisa si hay nuevas muestras en el sensor MAX30102.
  particleSensor.check();

  // Procesa todas las muestras que tenga disponibles el sensor.
  while (particleSensor.available()) 
  {

    red = particleSensor.getFIFORed();

    ir = particleSensor.getFIFOIR();

    // Si la señal infrarroja supera el valor mínimo, se considera que hay dedo.
    if (ir > FINGER_ON) 
    {

      if (!dedoDetectado) 
      {

        dedoDetectado = true;

        // Inicia el tiempo de calibración cuando se detecta el dedo.
        tiempoInicio = millis();

        ultimoPrint = 0;
      }

    } 
    
    else 
    {

      // Si no hay dedo, se reinicia el promedio del pulso.
      dedoDetectado = false;

      beatAvg = 0;
    }

    // Detecta latidos a partir de la señal infrarroja.
    if (checkForBeat(ir)) 
    {

      long delta = millis() - lastBeat;

      lastBeat = millis();

      // Calcula los latidos por minuto usando el tiempo entre latidos.
      beatsPerMinute = 60 / (delta / 1000.0);

      // Se aceptan solo valores dentro de un rango lógico para evitar errores.
      if (beatsPerMinute > 40 && beatsPerMinute < 180) 
      {

        rates[rateSpot++] = (byte)beatsPerMinute;

        rateSpot %= RATE_SIZE;

        int suma = 0;

        int contador = 0;

        // Calcula un promedio con las últimas lecturas válidas.
        for (byte x = 0; x < RATE_SIZE; x++) 
        {

          if (rates[x] > 0) 
          {

            suma += rates[x];

            contador++;
          }
        }

        if (contador > 0) 
        {

          beatAvg = suma / contador;
        }
      }
    }

    i++;

    // Convierte las señales a double para los cálculos.
    fred = (double)red;

    fir = (double)ir;

    // Filtro para obtener el promedio de las señales roja e infrarroja.
    avered = avered * frate + red * (1.0 - frate);

    aveir = aveir * frate + ir * (1.0 - frate);

    // Acumula la variación de las señales para calcular la relación usada en SpO2.
    sumredrms += (fred - avered) * (fred - avered);

    sumirrms += (fir - aveir) * (fir - aveir);

    // Actualiza la pantalla cada cierto número de muestras.
    if ((i % SAMPLING) == 0 && millis() > TIMETOBOOT) 
    {

      mostrarPantalla();
    }

    // Cuando se completan las muestras necesarias, se calcula el SpO2.
    if ((i % Num) == 0) 
    {

      double R = (sqrt(sumredrms) / avered) / (sqrt(sumirrms) / aveir);

      // Fórmula aproximada para calcular la saturación de oxígeno.
      SpO2 = -23.3 * (R - 0.4) + 100;

      // Se limita el valor máximo a 100%.
      if (SpO2 > 100) SpO2 = 100;

      // Se suaviza el SpO2 para que no cambie de forma brusca.
      ESpO2 = FSpO2 * ESpO2 + (1.0 - FSpO2) * SpO2;

      // Limpia acumuladores para el siguiente cálculo.
      sumredrms = 0.0;
      sumirrms = 0.0;
      i = 0;
      break;
    }

    // Avanza a la siguiente muestra del FIFO.
    particleSensor.nextSample();
  }

#endif
}


// ============================================================
//  OLED
// ============================================================

void mostrarPantalla() 
{

  // Limpia la pantalla antes de escribir los nuevos datos.
  display.clearDisplay();
  display.setTextColor(SSD1306_WHITE);

  if (!dedoDetectado) 
  {

    // Mensaje inicial cuando el usuario aún no pone el dedo en el sensor.
    display.setCursor(0, 20);
    display.setTextSize(1);
    display.println("Coloque el dedo");
    display.setCursor(0, 30);
    display.println("en el sensor");

    // Aunque no haya dedo, se sigue mostrando el valor de concentración.
    display.setCursor(0, 52);
    display.print("CONC: ");
    display.print(concentracion);
    display.print(" / 100");

  } 
  
  else 
  {

    unsigned long tiempoActual = millis();

    // Durante la calibración se muestra una cuenta regresiva.
    if (tiempoActual - tiempoInicio < TIEMPO_CALIBRACION) 
    {

      unsigned long tiempoRestante = (TIEMPO_CALIBRACION - (tiempoActual - tiempoInicio)) / 1000;

      display.setTextSize(1);
      display.setCursor(0, 10);
      display.print("Calibrando...");
      display.setTextSize(3);
      display.setCursor(45, 30);
      display.print(tiempoRestante);

    } 
    
    else 
    {

      // Después de la calibración se toma la temperatura.
      sensorTemp.requestTemperatures();

      tCorregida = sensorTemp.getTempCByIndex(0) + offsetTemp;

      // Muestra temperatura.
      display.setTextSize(1);
      display.setCursor(0, 0);
      display.print("TEMP:");
      display.setTextSize(2);
      display.setCursor(40, 0);
      display.print(tCorregida, 1);
      display.print(" C");

      // Muestra pulso promedio.
      display.setTextSize(1);
      display.setCursor(0, 18);
      display.print("BPM:");
      display.setTextSize(2);
      display.setCursor(40, 16);
      display.print(beatAvg);

      // Muestra saturación de oxígeno.
      display.setTextSize(1);
      display.setCursor(0, 36);
      display.print("SpO2:");
      display.setTextSize(2);
      display.setCursor(40, 34);
      display.print(ESpO2, 1);
      display.print("%");

      // Muestra concentración.
      display.setTextSize(1);
      display.setCursor(0, 54);
      display.print("CONC:");
      display.setCursor(40, 54);
      display.print(concentracion);
      display.print(" / 100");
    }
  }

  // Finalmente manda todo lo escrito a la pantalla física.
  display.display();
}
