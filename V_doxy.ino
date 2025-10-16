/**
 * @file main.ino
 * @brief Proyecto: Maquina de estados integrada VF (Sistema de Confort Termico y Seguridad)
 * @hardware Arduino Mega
 * @libs AsyncTaskLib, StateMachineLib, Keypad, LiquidCrystal, MFRC522, EEPROM, Servo, DHT
 */

/* ---------- LIBS ---------- */

#include "StateMachineLib.h"
#include "AsyncTaskLib.h"
#include "DHT.h"
#include <LiquidCrystal.h>
#include <Keypad.h>
#include <SPI.h>
#include <MFRC522.h>
#include <EEPROM.h>
#include <Servo.h>

/* ---------- CONSTANTES / PINES ---------- */
/** @def CLAVE
 * @brief Clave de acceso para la configuracion.
 */
#define CLAVE "1234"

/** @def beta
 * @brief Constante beta para el calculo de la temperatura del termistor (NTC).
 */
#define beta 3950.0

// LCD
const int rs = 12, en = 11, d4 = 5, d5 = 4, d6 = 3, d7 = 2;
LiquidCrystal lcd(rs, en, d4, d5, d6, d7);

// Keypad
const byte ROWS = 4;
const byte COLS = 4;
char keys[ROWS][COLS] = {
    {'1','2','3','A'},
    {'4','5','6','B'},
    {'7','8','9','C'},
    {'*','0','#','D'}
};
byte rowPins[ROWS] = {40, 42, 44, 46};
byte colPins[COLS] = {34, 36, 38, 48};
Keypad keypad = Keypad(makeKeymap(keys), rowPins, colPins, ROWS, COLS);

// LEDs
#define RED_PIN 24
#define BLUE_PIN 26
#define GREEN_PIN 28

// IR sensor
#define IR_SENSOR_PIN 30

// Servo (PMV bajo)
Servo servoPMV;
#define SERVO_PIN 10

// Ventilador (relay)
#define RELAY_PIN 9

// Sensor humedad y temperatura
#define DHTTYPE DHT11
#define DHTPIN 13
DHT dht(DHTPIN, DHTTYPE);

// Buzzer
#define BUZZER_PIN 8

// Sensores analogicos
#define TEMP_PIN A8 ///< Termistor para temperatura radiante.
#define LIGHT_PIN A3

// RFID (SPI)
const int RST_PIN = 7;
const int SS_PIN  = 53;
MFRC522 mfrc522(SS_PIN, RST_PIN);

// EEPROM
const int EE_ADDR_BASE = 0;

/* ---------- ESTRUCTURAS ---------- */
/** @def NUM_USUARIOS
 * @brief Numero de usuarios predefinidos en la base de datos local.
 */
#define NUM_USUARIOS 2

/** @brief Bandera para activar la transicion a estado Alarma. */
bool activadorAlarma = false;

/**
 * @brief Estructura para almacenar la información de configuracion de un usuario.
 */
struct ConfigInfo {
    byte flag_config;    ///< 0xFA si configurado.
    char nombre[9];      ///< Nombre (8 chars + terminador).
    byte umbralBajo;     ///< Umbral de temperatura bajo 
    byte umbralAlto;     ///< Umbral de temperatura alto 
    char uid[11];        ///< ID de la tarjeta RFID asociada.
};

/** @brief Base de datos local de usuarios para configuracion por RFID. */
ConfigInfo usuarios[NUM_USUARIOS] = {
    {
        0xFA,
        "Sebas",
        22,
        50,
        "53 F3 D2 2E"
    },
    {
        0xFA,
        "Rokko",
        14,
        23,
        "59 D8 C0 18"
    }
};

/** @brief Indice del usuario actualmente autenticado (-1 si ninguno). */
int usuarioActual = -1;

/** @brief Configuracion actual del sistema (leida de EEPROM o por defecto). */
ConfigInfo cfg;

/* ---------- ESTADO / ENTRADAS ---------- */
/**
 * @brief Enumeracion de los estados de la maquina.
 */
enum State {
    Inicio = 0,
    Config = 1,
    Bloqueo = 2,
    Monitor = 3,
    Alarma = 4,
    PMValto = 5,
    PMVbajo = 6
};

/**
 * @brief Enumeracion de las entradas (eventos) de la maquina.
 */
enum Entrada {
    ClaveCorrecta = 0,
    SistemaBloqueado = 1,
    Tiempo3 = 2,
    Tiempo4 = 3,
    Tiempo5 = 4,
    Tiempo7 = 5,
    PMVmenor = 6,
    PMVmayor = 7,
    Temperatura = 8,
    Tecla = 9,
    Sensor = 10,
    Unknown = 11
};

/** @brief Instancia de la maquina de estados. */
StateMachine stateMachine(7, 12);

/** @brief Entrada (evento) actual para la maquina de estados. */
Entrada input = Entrada::Unknown;

/* ---------- VARIABLES GLOBALES ---------- */
/** @brief Buffer para almacenar la clave ingresada por el teclado. */
String claveIngresada = "";

/** @brief Contador de intentos fallidos de ingreso de clave. */
unsigned char intentos = 0;

/* ---------- TAREAS ASINCRONAS ---------- */

/** @brief Posicion actual del servomotor (0-180). */
int servoPos = 0;

/** @brief Direccion de movimiento del servomotor (true = subiendo, false = bajando). */
bool servoSubiendo = true;

/**
 * @brief Tarea asincrona para mover el servomotor entre 0 y 180 grados.
 */
AsyncTask servoTask(20, true, []() {
    if (servoSubiendo) {
        servoPos += 5;
        if (servoPos >= 180) {
            servoPos = 180;
            servoSubiendo = false;
        }
    } else {
        servoPos -= 5;
        if (servoPos <= 0) {
            servoPos = 0;
            servoSubiendo = true;
            servoTask.Stop();
        }
    }
    servoPMV.write(servoPos);
});

/** @brief Valor actual del sensor IR (HIGH/LOW). */
unsigned char valueIR = HIGH;

/**
 * @brief Funcion de callback para la tarea de lectura del sensor IR.
 */
void readIRTask(void);

/**
 * @brief Tarea asincrona para la lectura periodica del sensor IR.
 */
AsyncTask TaskIR(50, true, readIRTask);

void readIRTask(void){
    valueIR = digitalRead(IR_SENSOR_PIN);
    if (valueIR == LOW) { // detecta obstaculo/presencia
        input = Entrada::Sensor;
    }
}

/**
 * @brief Funcion de callback para el temporizador generico.
 */
void run_time(void);

/**
 * @brief Tarea asincrona para generar eventos de tiempo. Intervalo ajustado por estado.
 */
AsyncTask TaskTime(1000, false, run_time);

void run_time(void) {
    switch (stateMachine.GetState()) {
        case Config:  input = Entrada::Tiempo5; break;
        case Monitor: input = Entrada::Tiempo7; break;
        case PMVbajo: input = Entrada::Tiempo3; break;
        case PMValto: input = Entrada::Tiempo4; break;
        default: break;
    }
}

/** @brief Estado de LED rojo. */
bool rojoEncendido = false;
void ledRojoTask(void);
/** @brief Tarea asincrona para el parpadeo del LED rojo. */
AsyncTask TaskRojo(100, true, ledRojoTask);

void ledRojoTask(void){
    if (rojoEncendido){
        digitalWrite(RED_PIN, LOW);
        rojoEncendido = false;
        TaskRojo.SetIntervalMillis(300); // OFF 300ms
    } else {
        digitalWrite(RED_PIN, HIGH);
        rojoEncendido = true;
        TaskRojo.SetIntervalMillis(100); // ON 100ms
    }
}

/** @brief Estado de LED azul. */
bool azulEncendido = false;
void ledAzulTask(void);
/** @brief Tarea asincrona para el parpadeo del LED azul. */
AsyncTask TaskAzul(100, true, ledAzulTask);

void ledAzulTask(void){
    if (azulEncendido){
        digitalWrite(BLUE_PIN, LOW);
        azulEncendido = false;
        TaskAzul.SetIntervalMillis(400); // OFF 400ms
    } else {
        digitalWrite(BLUE_PIN, HIGH);
        azulEncendido = true;
        TaskAzul.SetIntervalMillis(300); // ON 300ms
    }
}

/** @brief Estado de LED verde. */
bool verdeEncendido = false;
void ledVerdeTask(void);
/** @brief Tarea asincrona para el parpadeo del LED verde. */
AsyncTask TaskVerde(100, true, ledVerdeTask);

void ledVerdeTask(void){
    if (verdeEncendido){
        digitalWrite(GREEN_PIN, LOW);
        verdeEncendido = false;
        TaskVerde.SetIntervalMillis(300); // OFF 300ms
    } else {
        digitalWrite(GREEN_PIN, HIGH);
        verdeEncendido = true;
        TaskVerde.SetIntervalMillis(200); // ON 200ms
    }
}

/* ---------- FUNCIONES DE LECTURA/ESCRITURA EEPROM ---------- */
/**
 * @brief Escribe la estructura ConfigInfo en la EEPROM.
 * @param c Estructura de configuracion a guardar.
 */
void writeConfigToEEPROM(const ConfigInfo &c) {
    EEPROM.put(EE_ADDR_BASE, c);
}

/**
 * @brief Lee la estructura ConfigInfo de la EEPROM.
 * @return Estructura de configuracion leida.
 */
ConfigInfo readConfigFromEEPROM() {
    ConfigInfo tmp;
    EEPROM.get(EE_ADDR_BASE, tmp);
    return tmp;
}


/* ---------- SALIDAS / ACCIONES DE ESTADO ---------- */
/* Prototipos de funciones de salida */
void outputInicio();
void outputConfig();
void outputBloqueo();
void outputMonitor();
void outputPMValto();
void outputPMVbajo();
void outputAlarma();

/**
 * @brief Configura las transiciones y acciones de la maquina de estados.
 */
void setupStateMachine() {
    // Transiciones
    stateMachine.AddTransition(Inicio, Config, [](){ return input == ClaveCorrecta; });
    stateMachine.AddTransition(Inicio, Bloqueo, [](){ return input == SistemaBloqueado; });
    stateMachine.AddTransition(Bloqueo, Inicio, [](){ return input == Tecla; });
    stateMachine.AddTransition(Config, Monitor, [](){ return input == Tiempo5; });
    stateMachine.AddTransition(Monitor, Config, [](){ return input == Tiempo7; });
    stateMachine.AddTransition(Monitor, PMVbajo, [](){ return input == PMVmenor; });
    stateMachine.AddTransition(Monitor, PMValto, [](){ return input == PMVmayor; });
    stateMachine.AddTransition(PMVbajo, Monitor, [](){ return input == Tiempo3; });
    stateMachine.AddTransition(PMValto, Monitor, [](){ return input == Tiempo4; });
    stateMachine.AddTransition(PMValto, Alarma, [](){ return input == Temperatura; });
    stateMachine.AddTransition(Alarma, Inicio, [](){ return input == Sensor; });

    // Acciones On entering 
    stateMachine.SetOnEntering(Inicio, outputInicio);

    stateMachine.SetOnEntering(Config, [](){
        outputConfig();
        TaskTime.SetIntervalMillis(5000);
        TaskTime.Start();
    });

    stateMachine.SetOnEntering(Bloqueo, [](){
        outputBloqueo();
        TaskRojo.Start();
    });

    stateMachine.SetOnEntering(Monitor, [](){
        outputMonitor();
        TaskTime.SetIntervalMillis(7000);
        TaskTime.Start();
    });

    stateMachine.SetOnEntering(PMVbajo, [](){
        outputPMVbajo();
        servoTask.Start();
        TaskTime.SetIntervalMillis(3000);
        TaskTime.Start();
        TaskVerde.Start();
    });

    stateMachine.SetOnEntering(PMValto, [](){
        outputPMValto();
        digitalWrite(RELAY_PIN, HIGH); // Activar ventilador
        TaskTime.SetIntervalMillis(4000);
        TaskTime.Start();
        TaskAzul.Start();
    });

    stateMachine.SetOnEntering(Alarma, [](){
        outputAlarma();
        tone(BUZZER_PIN, 1000); // Buzzer ON
        TaskRojo.Start(); // LED rojo parpadeando
    });

    // Acciones On leaving 
    stateMachine.SetOnLeaving(Inicio, [](){ Serial.println("Leaving Inicio"); });
    stateMachine.SetOnLeaving(Config, [](){
        Serial.println("Leaving Config");
        TaskTime.Stop();
    });
    stateMachine.SetOnLeaving(Bloqueo, [](){
        Serial.println("Leaving Bloqueo");
        TaskRojo.Stop();
        digitalWrite(RED_PIN, LOW);
    });
    stateMachine.SetOnLeaving(Monitor, [](){
        Serial.println("Leaving Monitor");
        TaskTime.Stop();
    });
    stateMachine.SetOnLeaving(PMVbajo, [](){
        Serial.println("Leaving PMVbajo");
        servoTask.Stop();
        servoPMV.write(0); // Volver servo a 0
        TaskVerde.Stop();
        digitalWrite(GREEN_PIN, LOW);
        TaskTime.Stop();
    });
    stateMachine.SetOnLeaving(PMValto, [](){
        Serial.println("Leaving PMValto");
        digitalWrite(RELAY_PIN, LOW); // Apagar ventilador
        TaskAzul.Stop();
        digitalWrite(BLUE_PIN, LOW);
        TaskTime.Stop();
    });
    stateMachine.SetOnLeaving(Alarma, [](){
        Serial.println("Leaving Alarma");
        noTone(BUZZER_PIN); // Buzzer OFF
        TaskRojo.Stop();
        digitalWrite(RED_PIN, LOW);
    });
}

/* ---------- IMPLEMENTACIONES DE SALIDAS (debug / LCD) ---------- */
/**
 * @brief Acciones al entrar al estado Inicio.
 */
void outputInicio(){
    Serial.println("Inicio    Config    Bloqueo    Monitor    PMV-alto    PMV-bajo    Alarma");
    Serial.println("  X                                                                   ");
    Serial.println();
    lcd.clear();
    lcd.print("Ingresar clave:");
}

/**
 * @brief Acciones al entrar al estado Config.
 */
void outputConfig(){
    Serial.println("Inicio    Config    Bloqueo    Monitor    PMV-alto    PMV-bajo    Alarma");
    Serial.println("          X                                                             ");
    Serial.println();
    lcd.clear();
    lcd.print("Configurando...");
    lcd.setCursor(0,1);
    lcd.print("Acercar RFID");
}

/**
 * @brief Acciones al entrar al estado Bloqueo.
 */
void outputBloqueo(){
    Serial.println("Inicio    Config    Bloqueo    Monitor    PMV-alto    PMV-bajo    Alarma");
    Serial.println("                    X                                                   ");
    Serial.println();
    lcd.clear();
    lcd.print("Sistema bloqueado");
}

/**
 * @brief Acciones al entrar al estado Monitor.
 */
void outputMonitor(){
    Serial.println("Inicio    Config    Bloqueo    Monitor    PMV-alto    PMV-bajo    Alarma");
    Serial.println("                                X                                     ");
    Serial.println();
    lcd.clear();
}

/**
 * @brief Acciones al entrar al estado PMValto.
 */
void outputPMValto(){
    Serial.println("Inicio    Config    Bloqueo    Monitor    PMV-alto    PMV-bajo    Alarma");
    Serial.println("                                            X                           ");
    Serial.println();
    lcd.clear();
    lcd.print("PMV ALTO!");
}

/**
 * @brief Acciones al entrar al estado PMVbajo.
 */
void outputPMVbajo(){
    Serial.println("Inicio    Config    Bloqueo    Monitor    PMV-alto    PMV-bajo    Alarma");
    Serial.println("                                                        X               ");
    Serial.println();
    lcd.clear();
    lcd.print("PMV BAJO!");
}

/**
 * @brief Acciones al entrar al estado Alarma.
 */
void outputAlarma(){
    Serial.println("Inicio    Config    Bloqueo    Monitor    PMV-alto    PMV-bajo    Alarma");
    Serial.println("                                                                    X   ");
    Serial.println();
    lcd.clear();
    lcd.print("ALARMA!");
    lcd.setCursor(0,1);
    lcd.print("IR sensor ON");
}

/* ---------- LECTURA DE KEYPAD (sin bloquear) ---------- */
/**
 * @brief Maneja la pulsacion de una tecla del keypad.
 * @param k Caracter de la tecla pulsada.
 */
void leerTeclado(char k) {
    if (!k) return;
    if (stateMachine.GetState() == Bloqueo) {
        if (k == '*') {
            claveIngresada = "";
            lcd.clear();
            lcd.print("Ingresar clave:");
            input = Entrada::Tecla; // Transicion Bloqueo -> Inicio
            return;
        }
        return; // Ignorar otras teclas en Bloqueo
    }

    if (stateMachine.GetState() == Inicio) {
        if (k == '#') {
            // Evaluar clave
            if (claveIngresada.equals(CLAVE)) {
                lcd.clear();
                lcd.print("Clave correcta");
                input = Entrada::ClaveCorrecta;
                claveIngresada = "";
            } else {
                lcd.clear();
                lcd.print("Clave incorrecta");
                input = Entrada::SistemaBloqueado;
                claveIngresada = "";
            }
            intentos++;
            return;
        } else if (k == '*') {
            // Borrar
            claveIngresada = "";
            lcd.clear();
            lcd.print("Clave borrada");
            lcd.clear();
            lcd.print("Ingresar clave:");
            return;
        } else {
            // Agregar digito (max 4)
            if (claveIngresada.length() < 4 && isdigit(k)) {
                claveIngresada += k;
                lcd.setCursor(0,1);
                String s = "";
                for (int i=0;i<claveIngresada.length();i++) s += '*';
                lcd.print(s);
            }
        }
    }
}

/* ---------- LECTURA DE SENSORES Y DECISIONES (MONITOR) ---------- */
/** @brief Valor actual del PMV. */
float pmv = 0;
/** @brief Contador de lecturas de temperatura alta consecutivas. */
static int consecutiveHighTemp = 0;
/** @brief Ultima temperatura ambiente leida. */
float tempC_normal = 0.0;
/** @brief Ultima humedad relativa leida. */
float lastHum = 0.0;

/**
 * @brief Lee los sensores (Temperatura, Humedad, PMV, Luz) y actualiza el estado.
 */
void readSensors(){
    // Temperatura normal (DHT)
    tempC_normal = dht.readTemperature();

    // Temperatura radiante (Termistor)
    float lectura2 = analogRead(TEMP_PIN);
    float tempC_radiante = beta / (log((1025.0 * 10 / lectura2 - 10) / 10) + beta / 298.0) - 273.0;

    // Humedad (DHT)
    float rawHum = dht.readHumidity();
    lastHum = rawHum;

    static unsigned long lastUpdate = 0;
    const unsigned long updateInterval = 500;
    unsigned long now = millis();
    if (now - lastUpdate < updateInterval) return;
    lastUpdate = now;

    // Mostrar en LCD
    lcd.setCursor(0, 0);
    lcd.print("T:");
    lcd.print(tempC_normal,1);
    lcd.print("C ");
    lcd.setCursor(0, 1);
    lcd.print(" Hum:");
    lcd.print((lastHum),1); 
    lcd.print(" PMV:");
    lcd.print(pmv, 1);

    // ****************** CALCULO DEL PMV ******************
    // Parametros personales
    float met = 1.2;
    float clo = 0.5;
    float M = met * 58.15;

    // Parametros ambientales
    float Ta = tempC_normal;
    float Tr = tempC_radiante;
    float RH = lastHum;

    // Calculo de presion de vapor (Pa)
    float Pa = RH * 10 * exp(16.6536 - 4030.183 / (Ta + 235.0));

    // Calculo simplificado del PMV 
    float term1 = (0.303 * exp(-0.036 * M) + 0.028);
    float term2 = (Ta - 22.0) + 0.00305 * (5733 - 6.99 * M - Pa) +
                  0.42 * ((Ta - Tr) - 58.15) + 0.000017 * M * (5867 - Pa) +
                  0.0014 * M * (34 - Ta);
    pmv = term1 * term2;

    // Evaluar confort termico para transiciones
    if (pmv > 1.0) input = Entrada::PMVmayor;
    else if (pmv < -1.0) input = Entrada::PMVmenor;
    // ******************************************************

    // Evaluar umbral de temperatura para Alarma
    if (tempC_normal > cfg.umbralAlto) {
        consecutiveHighTemp++;
    } else {
        consecutiveHighTemp = 0;
    }

    if (consecutiveHighTemp >= 3) {
        activadorAlarma = true;
        consecutiveHighTemp = 0;
    }
}

/**
 * @brief Escribe la configuracion del usuario actual en la EEPROM.
 */
void escribirConfigUsuarioActualEEPROM() {
    if (usuarioActual < 0 || usuarioActual >= NUM_USUARIOS) {
        Serial.print("ERROR: Indice de usuario (");
        Serial.print(usuarioActual);
        Serial.println(") fuera de rango. No se realizo la escritura en EEPROM.");
        return;
    }

    ConfigInfo cfgUsuario = usuarios[usuarioActual];
    cfgUsuario.flag_config = 0xFA;

    EEPROM.put(EE_ADDR_BASE, cfgUsuario);
}

/**
 * @brief Lee y procesa tarjetas RFID para autenticacion y carga de configuracion.
 */
void leerRFID() {
    if (!mfrc522.PICC_IsNewCardPresent() || !mfrc522.PICC_ReadCardSerial()) {
        return;
    }

    String contenido = "";
    for (byte i = 0; i < mfrc522.uid.size; i++) {
        contenido.concat(String(mfrc522.uid.uidByte[i] < 0x10 ? " 0" : " "));
        contenido.concat(String(mfrc522.uid.uidByte[i], HEX));
    }
    contenido.toUpperCase();
    contenido = contenido.substring(1);

    // Buscar usuario
    for (int i = 0; i < NUM_USUARIOS; i++) {
        String uidRef = String(usuarios[i].uid);
        uidRef.toUpperCase();
        uidRef.trim();
        if (contenido == uidRef) {
            usuarioActual = i;
            lcd.clear();
            lcd.print("Valido");
            escribirConfigUsuarioActualEEPROM();
            return;
        }
    }
    lcd.clear();
    lcd.print("Invalido");
}

/* ---------- SETUP / LOOP ---------- */
void setup(){
    Serial.begin(9600);
    dht.begin();
    lcd.begin(16,2);
    pinMode(RED_PIN, OUTPUT);
    pinMode(BLUE_PIN, OUTPUT);
    pinMode(GREEN_PIN, OUTPUT);

    pinMode(IR_SENSOR_PIN, INPUT);
    pinMode(RELAY_PIN, OUTPUT);
    pinMode(BUZZER_PIN, OUTPUT);
    digitalWrite(RELAY_PIN, LOW);
    digitalWrite(BUZZER_PIN, LOW);

    // RFID init
    SPI.begin();
    mfrc522.PCD_Init();

    // Servo init
    servoPMV.attach(SERVO_PIN);
    servoPMV.write(0);

    // Leer EEPROM
    ConfigInfo stored = readConfigFromEEPROM();
    if (stored.flag_config == 0xFA) {
        cfg = stored;
        Serial.print("Cfg from EEPROM: ");
        Serial.println(cfg.nombre);
    } else {
        // Valores por defecto
        Serial.print("No hay configuracion guardada");
        stored.flag_config = 0x00;
        strncpy(cfg.nombre, "NoCfg", sizeof(cfg.nombre));
        cfg.umbralBajo = 18;
        cfg.umbralAlto = 28;
        writeConfigToEEPROM(cfg);
    }

    // Init machine
    setupStateMachine();
    stateMachine.SetState(Inicio, false, true);

    // Iniciar tareas siempre activas
    TaskIR.Start();
}

void loop(){
    // Actualizar tareas asincronas
    TaskIR.Update();
    TaskRojo.Update();
    TaskAzul.Update();
    TaskVerde.Update();
    TaskTime.Update();
    servoTask.Update();

    // Leer keypad
    char k = keypad.getKey();
    if (k) leerTeclado(k);

    // Ejecutar acciones periodicas segun el estado
    switch (stateMachine.GetState()) {
        case Inicio:
            break;
        case Config:
            leerRFID();
            break;
        case Monitor:
            readSensors();
            break;
        case PMVbajo:
            break;
        case PMValto:
            if (activadorAlarma) {
                input = Entrada::Temperatura;
                activadorAlarma = false;
            }
            break;
        case Alarma:
            break;
        case Bloqueo:
            break;
        default:
            break;
    }

    // Actualizar maquina de estados
    stateMachine.Update();
    input = Entrada::Unknown; // Resetear input despues de cada ciclo
}