/*
 * ============================================================================
 * CODE & PLAY - Plataforma Educativa de Electronica
 * ESP32-S3 Edition v4.0 - OPTIMIZADO
 * UI Industrial Profesional - Pantalla 320x240 (2.8")
 * ============================================================================
 * 
 * Este proyecto controla:
 * - Pantalla TFT ILI9341 (SPI)
 * - Joystick analogico con boton
 * - Botones A/B
 * - Buzzer
 * - Pines configurables por menu (LED, Pulsador, DHT, Buzzer, Motor, Servo)
 * - Sensores: DHT11/22, Ultrasonico HC-SR04, PIR HC-SR501
 * 
 * NO modificar:
 * - Calibracion de joystick (joyCenterX, joyCenterY, JOY_DEADZONE)
 * - Pines de hardware fijos (TFT, JOY, BTN, BUZZER)
 * - Formulas de lectura de sensores
 * 
 * ARQUITECTURA:
 * - Estados centralizados con SystemState
 * - Componentes configurables con Component struct
 * - Bloques de programa con ProgramBlock struct
 * - Abstraccion de pines libres con PinConfig
 * 
 * PINES EDUCATIVOS (mapeo GPIO -> Nombre):
 * 20=A2, 19=A1, 35=D1, 0=E0, 45=B1, 48=D8, 47=D7, 21=A3
 * 18=A4, 17=A5, 46=B2, 3=E3, 44=D6, 1=E1, 42=D5, 41=D4, 37=D3, 36=D2
 * ============================================================================
 */

#include <Adafruit_GFX.h>
#include <Adafruit_ILI9341.h>
#include <SPI.h>
#include <Preferences.h>
#include <ESP32Servo.h>

// ============================================================================
// FORWARD DECLARATIONS (necesario para compilador Arduino)
// ============================================================================
enum BlockType : uint8_t;
enum EventType : uint8_t;
enum Operator : uint8_t;
enum SensorValue : uint8_t;
enum LogicOp : uint8_t;
struct ProgramBlock;
struct Program;
struct Component;
struct GroupAction;
struct SecondCondition;
struct UserFunction;
struct WaveTheme;

// ============================================================================
// MODOS DE INTERFAZ (NAVEGACION / EDICION)
// ============================================================================
enum UIMode { UI_NAVIGATION, UI_EDIT };
UIMode uiMode = UI_NAVIGATION;
bool inEditMode = false;  // Alias para compatibilidad

// COL_EDIT definido en SECCION 3 junto con los demas colores

// ============================================================================
// SECCION 1: CONFIGURACION DE HARDWARE (PINES FIJOS - NO MODIFICAR)
// ============================================================================

// Pantalla TFT
#define TFT_CS    10
#define TFT_DC    5
#define TFT_RST   4
#define TFT_MOSI  11
#define TFT_MISO  13
#define TFT_SCK   12
#define TFT_LED   3

// Joystick
#define JOY_X     7
#define JOY_Y     6
#define JOY_BTN   8

// Botones y otros
#define BTN_A     16
#define BTN_B     15
#define BUZZER    14
#define BATTERY_PIN 2
#define ESP32_RGB_LED 48

// Pantalla
#define SCREEN_W  320
#define SCREEN_H  240

// Ultrasonico fijo (placa acople)
#define ULTRASONIC_TRIG 19
#define ULTRASONIC_ECHO 20

// ============================================================================
// SECCION 2: CONFIGURACION DE PINES EDUCATIVOS
// ============================================================================

#define MAX_PINS 18
#define MAX_COMP_PINS 4  // Maximo pines por componente

// Estructura para configuracion de pines
struct PinConfig {
  uint8_t gpio;
  const char* name;
  bool isAnalog;
  bool isPWM;
  bool isInput;    // Puede usarse como entrada
  bool isOutput;   // Puede usarse como salida
};

// Mapeo de pines educativos con capacidades
const PinConfig PIN_MAP[MAX_PINS] = {
  {20, "A2", true,  true,  true,  true},
  {19, "A1", true,  true,  true,  true},
  {35, "D1", false, true,  true,  true},
  {0,  "E0", false, false, true,  true},
  {45, "B1", false, true,  true,  true},
  {48, "D8", false, true,  true,  true},
  {47, "D7", false, true,  true,  true},
  {21, "A3", true,  true,  true,  true},
  {18, "A4", true,  true,  true,  true},
  {17, "A5", true,  true,  true,  true},
  {46, "B2", false, true,  true,  true},
  {3,  "E3", false, false, true,  true},
  {44, "D6", false, true,  true,  true},
  {1,  "E1", false, false, true,  true},
  {42, "D5", false, true,  true,  true},
  {41, "D4", false, true,  true,  true},
  {37, "D3", false, true,  true,  true},
  {36, "D2", false, true,  true,  true}
};

// Pines recomendados por tipo de uso
const uint8_t PINS_OUTPUT[] = {0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14, 15, 16, 17};
const uint8_t PINS_OUTPUT_COUNT = 18;
const uint8_t PINS_INPUT[] = {0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14, 15, 16, 17};
const uint8_t PINS_INPUT_COUNT = 18;

// ============================================================================
// SISTEMA DE PINES MULTI-SENAL (ESCALABLE)
// ============================================================================

// Tipos de senal para pines
enum SignalType : uint8_t {
  SIG_DIGITAL_OUT = 0,  // Salida digital ON/OFF
  SIG_DIGITAL_IN,       // Entrada digital
  SIG_PWM_OUT,          // Salida PWM
  SIG_ANALOG_IN,        // Entrada analogica (ADC)
  SIG_I2C_SDA,          // I2C Data
  SIG_I2C_SCL,          // I2C Clock
  SIG_SPI_MOSI,         // SPI Master Out
  SIG_SPI_MISO,         // SPI Master In
  SIG_SPI_SCK,          // SPI Clock
  SIG_SPI_CS,           // SPI Chip Select
  SIG_UART_TX,          // UART Transmit
  SIG_UART_RX           // UART Receive
};

const char* SIGNAL_TYPE_NAMES[] = {
  "OUT", "IN", "PWM", "ADC", "SDA", "SCL", "MOSI", "MISO", "SCK", "CS", "TX", "RX"
};

const char* SIGNAL_TYPE_DESC[] = {
  "Salida Digital", "Entrada Digital", "Salida PWM", "Entrada Analogica",
  "I2C Data", "I2C Clock", "SPI Master Out", "SPI Master In", 
  "SPI Clock", "SPI Chip Select", "UART TX", "UART RX"
};

// Definicion de un pin de senal de componente
struct SignalPin {
  const char* name;     // Nombre del pin (TRIG, ECHO, EN, etc.)
  SignalType type;      // Tipo de senal requerido
  bool required;        // Si es obligatorio asignarlo
};

// Forward declaration - ComponentDef definido despues de ComponentType
struct ComponentDef;

// Variables para configuracion de pines multi-senal
int8_t tempPins[MAX_COMP_PINS];       // Pines temporales durante configuracion
uint8_t currentSignalIdx = 0;          // Indice de senal siendo configurada
bool allPinsAssigned = false;          // Flag de asignacion completa

// ============================================================================
// SECCION 3: COLORES Y TEMA VISUAL
// ============================================================================

// Colores dinamicos (cambian con el tema)
uint16_t COL_BG = 0x0841;
uint16_t COL_BG_DARK = 0x0000;
uint16_t COL_PANEL = 0x18E3;
uint16_t COL_PANEL_LIGHT = 0x2945;
uint16_t COL_TEXT = 0xE71C;
uint16_t COL_TEXT_SEC = 0x6B4D;
uint16_t COL_TEXT_DIM = 0x39E7;

// Colores tema claro (constantes)
#define COL_LIGHT_BG          0xFFFF
#define COL_LIGHT_BG_DARK     0xEF5D
#define COL_LIGHT_PANEL       0xDEFB
#define COL_LIGHT_PANEL_LIGHT 0xC618
#define COL_LIGHT_TEXT        0x2104
#define COL_LIGHT_TEXT_SEC    0x632C
#define COL_LIGHT_TEXT_DIM    0x9CD3

// Colores tema invertido: fondo naranja, texto/acentos oscuros
#define COL_INV_BG            0xFB40  // Naranja brillante (= COL_ACCENT original)
#define COL_INV_BG_DARK       0xCA80  // Naranja oscuro
#define COL_INV_PANEL         0xDBA0  // Naranja suave
#define COL_INV_PANEL_LIGHT   0xFC80  // Naranja claro
#define COL_INV_TEXT          0x0841  // Casi negro (= fondo oscuro original)
#define COL_INV_TEXT_SEC      0x2945  // Gris muy oscuro
#define COL_INV_TEXT_DIM      0x4A49  // Gris oscuro

// Colores tema PINK: fondo purpura oscuro (#231123), acento claret (#C30F45), texto blanco
#define COL_PINK_BG           0x2084  // #231123 - Dark Purple profundo
#define COL_PINK_BG_DARK      0x1842  // Mas oscuro que BG (casi negro purpura)
#define COL_PINK_PANEL        0x30C5  // Purpura ligeramente mas claro para paneles
#define COL_PINK_PANEL_LIGHT  0x4107  // Purpura claro para seleccion
#define COL_PINK_TEXT         0xFFFF  // #FFFFFF - Blanco puro
#define COL_PINK_TEXT_SEC     0xCE79  // Blanco grisaceo para texto secundario
#define COL_PINK_TEXT_DIM     0x8C51  // Gris lavanda para texto tenue
#define COL_PINK_ACCENT       0xC068  // #C30F45 - Claret rojo intenso

// Colores fijos (no cambian con tema)
#define COL_ACCENT      0xFB40
#define COL_ACCENT_DIM  0xCA80
#define COL_SUCCESS     0x2CA4
#define COL_DANGER      0x8920
#define COL_INFO        0x2B4D
#define COL_WARNING     0xFD20
#define COL_EDIT        0xFD20
#define COL_LINE        0x2945

// Colores de componentes
#define COL_COMP_LED      0x2CA4
#define COL_COMP_BUTTON   0x2B4D
#define COL_COMP_HUMIDITY 0x0B4D
#define COL_COMP_BUZZER   0xCA80
#define COL_COMP_MOTOR    0x7BEF
#define COL_COMP_SERVO    0xF81F

// Colores de bloques
#define COL_BLOCK_ACTION    0x2CA4
#define COL_BLOCK_WAIT      0xCA80
#define COL_BLOCK_IF        0x2B4D
#define COL_BLOCK_ELSE      0x234A
#define COL_BLOCK_ENDIF     0x1B27
#define COL_BLOCK_REPEAT    0x5014
#define COL_BLOCK_ENDREP    0x3810
#define COL_BLOCK_LOOPSTART 0x07E0
#define COL_BLOCK_GROUP     0xFD20
#define COL_BLOCK_VAR       0x7BEF
#define COL_BLOCK_EVENT     0xF81F
#define COL_BLOCK_TIMER     0x07FF
#define COL_BLOCK_AWRITE    0xFC80  // Naranja PWM
#define COL_BLOCK_AREAD     0x3BEF  // Azul claro analogico
#define COL_BLOCK_FUNC      0xD69A  // Gris lila funcion
#define COL_BLOCK_CALL      0xB5B6  // Gris claro llamada

// ============================================================================
// SECCION 4: CONFIGURACION DE SONIDOS
// ============================================================================

struct SoundConfig {
  uint16_t freq;
  uint16_t duration;
};

const SoundConfig SND_NAV     = {220, 15};
const SoundConfig SND_SELECT  = {440, 30};
const SoundConfig SND_CONFIRM = {880, 50};
const SoundConfig SND_CANCEL  = {165, 30};
const SoundConfig SND_ERROR   = {110, 100};
const SoundConfig SND_EDIT_IN = {550, 30};
const SoundConfig SND_EDIT_OUT = {330, 30};
const SoundConfig SND_WARNING = {330, 100};

// ============================================================================
// SECCION 5: ESTADOS DEL SISTEMA (CENTRALIZADOS)
// ============================================================================

// Estados principales del sistema
enum SystemState {
  // Pantallas principales
  STATE_SPLASH,
  STATE_MENU,
  
  // Prueba de componentes
  STATE_TEST_MENU,
  STATE_TEST_ACOPLE,
  STATE_TEST_DHT,
  STATE_TEST_ULTRASONIC,
  STATE_TEST_PIR,
  STATE_TEST_MOTORS,
  STATE_TEST_LEDS,
  STATE_MANUAL_CONTROL,
  
  // Programador
  STATE_PROGRAMMER,
  STATE_PROG_COMPONENTS,
  STATE_PROG_ASSIGN_PIN,
  STATE_PROG_ASSIGN_MULTI_PIN,  // Configuracion multi-pin por senal
  STATE_PROG_MANAGE,
  STATE_PROG_EDIT_COMPONENT,   // Editar componente existente
  STATE_PROG_CHANGE_PIN,       // Cambiar pin de componente
  STATE_PROG_BLOCKS,
  STATE_PROG_EDIT_BLOCK,
  STATE_PROG_ADD_BLOCK,
  STATE_PROG_PROGRAMS,
  STATE_PROG_RUN,
  STATE_PROG_CONFIRM_DELETE,
  
  // Configuracion
  STATE_CONFIG,
  STATE_CONFIG_AUDIO,
  STATE_CONFIG_INTERFACE,
  STATE_CONFIG_SYSINFO,
  STATE_CONFIG_MAINTENANCE,
  
  // Calibracion de Joystick
  STATE_JOY_MENU,             // Menu principal joystick
  STATE_JOY_CALIBRATE_DIR,    // Calibrar direcciones
  STATE_JOY_ADJUST_SPEED,     // Ajustar velocidad/sensibilidad
  STATE_JOY_TEST_LIVE,        // Prueba en tiempo real
  STATE_JOY_CONFIRM_SAVE,     // Confirmar guardar
  STATE_JOY_SENSITIVITY        // Calibrar sensibilidad interactiva
};

// ============================================================================
// SECCION 6: TIPOS DE COMPONENTES
// ============================================================================

enum ComponentType { 
  COMP_NONE = 0, 
  COMP_LED, 
  COMP_BUTTON, 
  COMP_HUMIDITY, 
  COMP_BUZZER,
  COMP_MOTOR,
  COMP_SERVO,
  COMP_ULTRASONIC,
  COMP_PIR,
  COMP_TYPE_COUNT  // Para iterar
};

const char* COMP_NAMES[] = {
  "NINGUNO", "LED", "PULSADOR", "HUMEDAD", "BUZZER", "MOTOR", "SERVO", "ULTRASONIC", "PIR"
};

// Colores adicionales para nuevos componentes
#define COL_COMP_ULTRASONIC 0x051F
#define COL_COMP_PIR        0xFD00

const uint16_t COMP_COLORS[] = {
  COL_TEXT_DIM, COL_COMP_LED, COL_COMP_BUTTON, COL_COMP_HUMIDITY, 
  COL_COMP_BUZZER, COL_COMP_MOTOR, COL_COMP_SERVO, COL_COMP_ULTRASONIC, COL_COMP_PIR
};

const char* COMP_DESCRIPTIONS[] = {
  "",
  "Indicador luminoso. Salida digital ON/OFF.",
  "Boton de entrada. Detecta presion y flancos.",
  "Sensor DHT11/22. Lee temp y humedad.",
  "Genera sonido. Salida PWM.",
  "Motor DC. Control de velocidad PWM.",
  "Servo motor. Control de angulo 0-180.",
  "HC-SR04. Mide distancia (TRIG/ECHO).",
  "HC-SR501. Detecta movimiento."
};

// Indica si el componente es de entrada o salida
bool isInputComponent(ComponentType type) {
  return (type == COMP_BUTTON || type == COMP_HUMIDITY || type == COMP_ULTRASONIC || type == COMP_PIR);
}

// ============================================================================
// SECCION 6B: DEFINICIONES MULTI-PIN DE COMPONENTES
// ============================================================================

// Definicion completa de tipo de componente con sus pines
struct ComponentDef {
  const char* name;
  const char* description;
  uint8_t pinCount;
  SignalPin pins[MAX_COMP_PINS];
};

// Definiciones de componentes con sus pines de senal
const ComponentDef COMP_DEFINITIONS[] = {
  // COMP_NONE
  {"NINGUNO", "", 0, {}},
  
  // COMP_LED - 1 pin de salida
  {"LED", "Indicador luminoso ON/OFF", 1, {
    {"SIGNAL", SIG_DIGITAL_OUT, true}
  }},
  
  // COMP_BUTTON - 1 pin de entrada
  {"PULSADOR", "Boton de entrada digital", 1, {
    {"INPUT", SIG_DIGITAL_IN, true}
  }},
  
  // COMP_HUMIDITY (DHT) - 1 pin de datos
  {"HUMEDAD", "Sensor DHT11/22 Temp+Hum", 1, {
    {"DATA", SIG_DIGITAL_IN, true}
  }},
  
  // COMP_BUZZER - 1 pin PWM
  {"BUZZER", "Generador de sonido PWM", 1, {
    {"PWM", SIG_PWM_OUT, true}
  }},
  
  // COMP_MOTOR - 3 pines (driver L298N)
  {"MOTOR", "Motor DC con driver L298N", 3, {
    {"EN", SIG_PWM_OUT, true},      // Enable (velocidad PWM)
    {"IN1", SIG_DIGITAL_OUT, true}, // Direccion 1
    {"IN2", SIG_DIGITAL_OUT, true}  // Direccion 2
  }},
  
  // COMP_SERVO - 1 pin PWM
  {"SERVO", "Servo motor 0-180 grados", 1, {
    {"PWM", SIG_PWM_OUT, true}
  }},
  
  // COMP_ULTRASONIC - 2 pines (HC-SR04)
  {"ULTRASONIC", "Sensor distancia HC-SR04", 2, {
    {"TRIG", SIG_DIGITAL_OUT, true},  // Trigger (salida)
    {"ECHO", SIG_DIGITAL_IN, true}    // Echo (entrada)
  }},
  
  // COMP_PIR - 1 pin de entrada
  {"PIR", "Sensor movimiento HC-SR501", 1, {
    {"OUT", SIG_DIGITAL_IN, true}
  }}
};

// Obtener cantidad de pines para un tipo de componente
uint8_t getCompPinCount(ComponentType type) {
  if(type >= COMP_TYPE_COUNT) return 0;
  return COMP_DEFINITIONS[type].pinCount;
}

// Obtener definicion de pin de senal
const SignalPin* getSignalPin(ComponentType type, uint8_t pinIndex) {
  if(type >= COMP_TYPE_COUNT) return nullptr;
  if(pinIndex >= COMP_DEFINITIONS[type].pinCount) return nullptr;
  return &COMP_DEFINITIONS[type].pins[pinIndex];
}

// Verificar si un GPIO es compatible con un tipo de senal
bool isPinCompatible(uint8_t pinMapIdx, SignalType sigType) {
  if(pinMapIdx >= MAX_PINS) return false;
  const PinConfig& pin = PIN_MAP[pinMapIdx];
  
  switch(sigType) {
    case SIG_DIGITAL_OUT:
      return pin.isOutput;
    case SIG_DIGITAL_IN:
      return pin.isInput;
    case SIG_PWM_OUT:
      return pin.isPWM && pin.isOutput;
    case SIG_ANALOG_IN:
      return pin.isAnalog && pin.isInput;
    case SIG_I2C_SDA:
    case SIG_I2C_SCL:
      return pin.isInput && pin.isOutput;
    case SIG_SPI_MOSI:
    case SIG_SPI_SCK:
    case SIG_SPI_CS:
    case SIG_UART_TX:
      return pin.isOutput;
    case SIG_SPI_MISO:
    case SIG_UART_RX:
      return pin.isInput;
    default:
      return false;
  }
}

// Contar pines disponibles compatibles para un tipo de senal
int countAvailablePinsForSignal(SignalType sigType, int8_t excludeCompIdx, int8_t* usedPins, uint8_t usedCount) {
  int cnt = 0;
  for(int i = 0; i < MAX_PINS; i++) {
    if(!isPinCompatible(i, sigType)) continue;
    // Verificar si esta en uso por otro componente
    bool inUse = false;
    // (Se verificara despues cuando tengamos acceso a components[])
    // Por ahora solo verificar usedPins
    for(uint8_t u = 0; u < usedCount; u++) {
      if(usedPins[u] == i) { inUse = true; break; }
    }
    if(!inUse) cnt++;
  }
  return cnt;
}

// Obtener siguiente pin disponible compatible
int8_t getNextAvailablePin(SignalType sigType, int8_t currentPinIdx, int8_t direction, int8_t* excludePins, uint8_t excludeCount) {
  int8_t startIdx = (currentPinIdx < 0) ? 0 : currentPinIdx;
  int8_t idx = startIdx;
  int attempts = 0;
  
  do {
    idx += direction;
    if(idx >= MAX_PINS) idx = 0;
    if(idx < 0) idx = MAX_PINS - 1;
    
    if(isPinCompatible(idx, sigType)) {
      bool excluded = false;
      if(excludePins && excludeCount > 0) {
        for(uint8_t e = 0; e < excludeCount; e++) {
          if(excludePins[e] == idx) { excluded = true; break; }
        }
      }
      if(!excluded) return idx;
    }
    attempts++;
  } while(idx != startIdx && attempts < MAX_PINS * 2);
  
  return -1;
}

// Obtener primer pin disponible para un tipo de senal
int8_t getFirstAvailablePin(SignalType sigType, int8_t* excludePins, uint8_t excludeCount) {
  for(int i = 0; i < MAX_PINS; i++) {
    if(isPinCompatible(i, sigType)) {
      bool excluded = false;
      if(excludePins && excludeCount > 0) {
        for(uint8_t e = 0; e < excludeCount; e++) {
          if(excludePins[e] == i) { excluded = true; break; }
        }
      }
      if(!excluded) return i;
    }
  }
  return -1;
}

// ============================================================================
// SECCION 7: TIPOS DE BLOQUES DE PROGRAMA
// ============================================================================

enum BlockType : uint8_t {
  BLOCK_NONE = 0,
  BLOCK_ACTION,
  BLOCK_WAIT,
  BLOCK_IF,
  BLOCK_ELSE,
  BLOCK_ENDIF,
  BLOCK_REPEAT,
  BLOCK_ENDREPEAT,
  BLOCK_LOOP_START,
  BLOCK_GROUP,
  BLOCK_VAR_SET,
  BLOCK_EVENT,
  BLOCK_TIMER,
  BLOCK_ANALOG_WRITE,   // PWM arbitrario (0-255)
  BLOCK_ANALOG_READ,    // Leer sensor analogico -> variable
  BLOCK_FUNC_DEF,       // Definir funcion (subrutina)
  BLOCK_FUNC_CALL,      // Llamar funcion
  BLOCK_TYPE_COUNT
};

const char* BLOCK_NAMES[] = {
  "", "ACCION", "ESPERAR", "SI", "SINO", "FIN SI", 
  "REPETIR", "FIN REP", "INICIO LOOP", "GRUPO",
  "VARIABLE", "EVENTO", "TEMPORIZADOR",
  "PWM WRITE", "LEER ANALOGO", "DEF FUNCION", "LLAMAR FUNC"
};

const uint16_t BLOCK_COLORS[] = {
  COL_TEXT_DIM, COL_BLOCK_ACTION, COL_BLOCK_WAIT, COL_BLOCK_IF, 
  COL_BLOCK_ELSE, COL_BLOCK_ENDIF, COL_BLOCK_REPEAT, COL_BLOCK_ENDREP,
  COL_BLOCK_LOOPSTART, COL_BLOCK_GROUP, COL_BLOCK_VAR, COL_BLOCK_EVENT,
  COL_BLOCK_TIMER, COL_BLOCK_AWRITE, COL_BLOCK_AREAD, COL_BLOCK_FUNC, COL_BLOCK_CALL
};

const char* BLOCK_DESCRIPTIONS[] = {
  "",
  "Cambia estado de un componente",
  "Pausa el programa (bloqueante)",
  "Condicion simple o compuesta (AND/OR)",
  "Ejecuta si condicion es falsa",
  "Cierra bloque SI",
  "Repite N veces o infinito",
  "Cierra bloque REPETIR",
  "Marca donde empieza el LOOP",
  "Ejecuta varias acciones A LA VEZ",
  "Guarda valor en variable (V1-V5)",
  "Detecta flanco: PRESIONADO/SOLTADO",
  "Espera sin bloquear el programa",
  "Escribe PWM (0-255) en un pin",
  "Lee valor analogico -> variable (V1-V5)",
  "Define una subrutina reutilizable",
  "Ejecuta una subrutina definida"
};

// ============================================================================
// SECCION 8: OPERADORES Y ENUMS AUXILIARES
// ============================================================================

enum Operator : uint8_t { OP_GT = 0, OP_LT, OP_GTE, OP_LTE, OP_EQ, OP_NEQ };
const char* OP_SYMBOLS[] = {">", "<", ">=", "<=", "==", "!="};

enum SensorValue : uint8_t { VAL_TEMP = 0, VAL_HUMID, VAL_DIST, VAL_STATE, VAL_ANALOG, VAL_VAR };
const char* VAL_NAMES[] = {"TEMP", "HUM", "DIST", "ESTADO", "ANALOG", "VARIABLE"};

enum LogicOp : uint8_t { LOGIC_NONE = 0, LOGIC_AND, LOGIC_OR };
const char* LOGIC_NAMES[] = {"", "AND", "OR"};

enum EventType : uint8_t { EVT_PRESSED = 0, EVT_RELEASED, EVT_CHANGED };
const char* EVENT_NAMES[] = {"PRESIONADO", "SOLTADO", "CAMBIADO"};

// ============================================================================
// SECCION 9: LIMITES Y CONSTANTES
// ============================================================================

#define MAX_COMPONENTS    12
#define MAX_BLOCKS        50
#define MAX_PROGRAMS      5
#define MAX_PROG_NAME     12
#define MAX_VARIABLES     5
#define MAX_TIMERS        3
#define MAX_GROUP_ACTIONS 4
#define MAX_FUNCTIONS     4    // Subrutinas del usuario (F1-F4)
#define MAX_FUNC_BLOCKS   20   // Bloques por funcion
#define MAX_FUNC_NAME     10   // Nombre de funcion

// Duraciones predefinidas para bloques WAIT
const uint16_t DURATIONS[] = {50, 100, 250, 500, 1000, 1500, 2000, 3000, 5000, 10000};
#define NUM_DURATIONS 10

// Joystick - Sistema D-Pad Digital Optimizado
// NOTA: Constantes de deadzone y threshold movidas a Seccion de Constantes
// Configurables del Joystick (buscar "CONSTANTES CONFIGURABLES DEL JOYSTICK")

// Input delays - Optimizados para respuesta MUY rapida
const uint16_t INPUT_DELAY_NAV = 90;    // Delay navegacion normal (muy rapido)
const uint16_t INPUT_DELAY_EDIT = 50;   // Delay en modo edicion (ultrarapido)
const uint16_t INPUT_DELAY_REPEAT = 180; // Delay inicial antes de repetir

// ============================================================================
// SISTEMA DE RENDERIZADO PARCIAL (Anti-Flicker)
// ============================================================================
// Solo redibujar lo que cambia. Las pantallas se dividen en:
// - Fondo estatico: se dibuja UNA VEZ al entrar a la pantalla (init)
// - Elementos dinamicos: se redibujan solo cuando su valor cambia

struct RenderState {
  bool fullRedraw;           // Forzar redibujado completo (al entrar a pantalla)
  bool dynamicDirty;         // Hay datos dinamicos que actualizar
  
  // Cache de valores previos para comparar cambios
  float prevDistance;
  float prevTemperature;
  float prevHumidity;
  bool prevPirState;
  uint8_t prevMotorSpeed;
  uint8_t prevMotorDir;
  uint8_t prevManualIdx;
  bool prevCompEnabled;
  uint16_t prevCompValue;
  uint8_t prevLedStates[MAX_COMPONENTS]; // Cache de estados de LEDs
};

RenderState render = {true, true, -1, -1, -1, false, 0, 0, 0, false, 0, {0}};

// Marcar pantalla para redibujado completo (llamar al cambiar de estado)
void markFullRedraw() {
  render.fullRedraw = true;
  render.dynamicDirty = true;
  render.prevDistance = -1;
  render.prevTemperature = -1;
  render.prevHumidity = -1;
  render.prevPirState = false;
  render.prevMotorSpeed = 255;
  render.prevManualIdx = 255;
}

// Estructura para eventos D-Pad
enum DPadDir : uint8_t { DPAD_NONE = 0, DPAD_UP, DPAD_DOWN, DPAD_LEFT, DPAD_RIGHT };

struct DPadState {
  DPadDir current;              // Direccion actual
  DPadDir previous;             // Direccion anterior
  bool triggered;               // Evento disparado este frame
  bool held;                    // Joystick sostenido
  bool centeredX;               // Eje X volvio al centro desde ultimo movimiento
  bool centeredY;               // Eje Y volvio al centro desde ultimo movimiento
  unsigned long holdStart;      // Inicio del hold
  unsigned long lastRepeat;     // Ultimo repeat
};

// ============================================================================
// SECCION 10: ESTRUCTURAS DE DATOS
// ============================================================================

// Componente de hardware configurable
struct Component {
  ComponentType type;
  int8_t pins[MAX_COMP_PINS];  // Array de pines (-1 = no asignado)
  uint8_t pinCount;            // Cantidad de pines usados
  bool enabled;
  uint8_t value;               // Motor: velocidad PWM, Servo: angulo
  char name[12];
  bool lastState;              // Estado anterior (flancos)
  bool currentState;           // Estado actual
};

// Alias para compatibilidad con codigo existente
#define pinIdx pins[0]
#define pinIdx2 pins[1]

// Accion dentro de un grupo
struct GroupAction {
  uint8_t componentIdx;
  uint8_t action;
  bool active;
};

// Condicion secundaria para AND/OR
struct SecondCondition {
  uint8_t sensorCompIdx;
  SensorValue sensorVal;
  Operator op;
  uint16_t value;
};

// Bloque de programa
struct ProgramBlock {
  BlockType type;
  uint8_t componentIdx;
  uint8_t action;         // 0=OFF, 1=ON, 2=TOGGLE, 3-255=PWM/angulo
  uint16_t value;
  Operator op;
  uint8_t sensorCompIdx;
  SensorValue sensorVal;
  uint8_t repeatCount;
  uint8_t indent;
  
  // Grupo de acciones
  GroupAction groupActions[MAX_GROUP_ACTIONS];
  uint8_t groupActionCount;
  
  // Condiciones compuestas
  LogicOp logicOp;
  SecondCondition secondCond;
  
  // Variables
  uint8_t varIndex;
  int16_t varValue;
  
  // Eventos
  EventType eventType;
  
  // Temporizadores
  uint8_t timerIndex;
  bool timerAction;
  
  // Analog Write (PWM)
  uint8_t pwmValue;        // 0-255

  // Analog Read -> Variable
  uint8_t analogReadPin;   // Indice en PIN_MAP (pin con capacidad analogica)
  uint8_t targetVarIndex;  // Variable destino (0-4 para V1-V5)
  
  // Funciones
  uint8_t funcIndex;       // Indice de funcion (0-3 para F1-F4)
};

// Variable del usuario
struct UserVariable {
  int16_t value;
  bool used;
};

// Temporizador no bloqueante
struct UserTimer {
  unsigned long startTime;
  uint16_t duration;
  bool running;
  bool finished;
};

// Funcion del usuario (subrutina)
struct UserFunction {
  char name[MAX_FUNC_NAME];
  ProgramBlock blocks[MAX_FUNC_BLOCKS];
  uint8_t blockCount;
  bool defined;
};

// Programa completo
struct Program {
  char name[MAX_PROG_NAME];
  ProgramBlock blocks[MAX_BLOCKS];
  uint8_t blockCount;
  bool runOnce;
  int8_t loopStartBlock;
};

// Estado de ejecucion
struct ExecutionState {
  bool running;
  uint8_t currentBlock;
  unsigned long blockStartTime;
  uint8_t repeatCounters[10];
  uint8_t repeatStackPtr;
  uint8_t repeatStartBlocks[10];
  bool skipToEndif;
  uint8_t skipIndent;
  uint16_t loopCount;
  bool initialPartDone;
};

// Configuracion del sistema
struct SystemConfig {
  uint8_t volume;
  bool buzzerEnabled;
  uint8_t themeId;    // 0=Oscuro, 1=Claro, 2=Invertido, 3=Pink
  bool waveEnabled;   // Fondo animado (ola decorativa)
};

// Estado de entrada (joystick y botones)
struct InputState {
  int16_t joyX;
  int16_t joyY;
  bool btnA;
  bool btnB;
  bool joyBtn;
  bool prevBtnA;
  bool prevBtnB;
  bool prevJoyBtn;
  unsigned long lastInputTime;
};

// Estado de sensores
struct SensorState {
  float distance;
  float temperature;
  float humidity;
  unsigned long lastReadTime;
};

// ============================================================================
// SECCION 11: VARIABLES GLOBALES
// ============================================================================

// Hardware
Adafruit_ILI9341 tft = Adafruit_ILI9341(TFT_CS, TFT_DC, TFT_RST);

// Solo borrar un area rectangular (para actualizar valores sin flicker)
void clearArea(int16_t x, int16_t y, int16_t w, int16_t h, uint16_t color = COL_BG) {
  tft.fillRect(x, y, w, h, color);
}

Preferences prefs;
Servo servos[MAX_COMPONENTS];

// Calibracion joystick
int16_t joyCenterX = 2048;
int16_t joyCenterY = 2048;
uint16_t autocalQuietCycles = 0;  // Auto-recalibracion: ciclos en zona tranquila

// Estado del D-Pad digital
DPadState dpad = {DPAD_NONE, DPAD_NONE, false, false, true, true, 0, 0};

// Estados
SystemState currentState = STATE_SPLASH;
InputState input = {0, 0, false, false, false, false, false, false, 0};
SensorState sensors = {0, 25.0, 50.0, 0};

// Datos
Component components[MAX_COMPONENTS];
uint8_t compCount = 0;

Program programs[MAX_PROGRAMS];
uint8_t programCount = 0;
uint8_t currentProgramIdx = 0;

UserVariable userVars[MAX_VARIABLES];
UserTimer userTimers[MAX_TIMERS];
UserFunction userFunctions[MAX_FUNCTIONS];

ExecutionState execState;
SystemConfig sysConfig = {50, true, 0, true};  // vol=50, buzzer=ON, tema=oscuro, wave=ON

// Indices de navegacion
uint8_t menuIdx = 0;
uint8_t selectedCompType = 1;
uint8_t selectedCompIdx = 0;
uint8_t selectedPinIdx = 0;
uint8_t selectedBlockIdx = 0;
uint8_t blockScroll = 0;
uint8_t editField = 0;
uint8_t configMenuIdx = 0;
uint8_t testMenuIdx = 0;
uint8_t manualControlIdx = 0;

BlockType addBlockType = BLOCK_ACTION;
uint8_t blockToDelete = 0;
bool confirmDelete = false;

// Variables para pantalla de ejecucion
bool runScreenInit = false;

// Variables para animaciones de prueba de componentes
int8_t motorDirection = 0;       // -1=izq, 0=parado, 1=der
bool motorRunning = false;
uint16_t motorDuration = 2000;
unsigned long motorStartTime = 0;
bool pirDetected = false;
unsigned long pirDetectTime = 0;
bool testLedStates[MAX_COMPONENTS];
uint8_t selectedLedIdx = 0;
uint8_t testMotorIdx = 0;

// Bateria
uint8_t batteryPct = 100;
unsigned long lastBatteryTime = 0;

// ============================================================================
// SISTEMA DE ENTRADA PROFESIONAL - MAQUINA DE ESTADOS
// ============================================================================

// Estados del boton A
enum ButtonState : uint8_t {
  BTN_IDLE = 0,              // Boton no presionado
  BTN_PRESSED,               // Recien presionado, esperando determinar tipo
  BTN_LONG_PRESS_PROGRESS,   // Progreso de pulsacion larga (visual feedback)
  BTN_LONG_PRESS_TRIGGERED,  // Pulsacion larga completada, esperando release
  BTN_ACTION_EXECUTED,       // Accion ejecutada, esperando release
  BTN_COOLDOWN               // Cooldown post-accion
};

// Tipos de accion del boton
enum ButtonAction : uint8_t {
  BTN_ACTION_NONE = 0,       // Sin accion
  BTN_ACTION_SHORT,          // Pulsacion corta detectada
  BTN_ACTION_LONG            // Pulsacion larga detectada
};

// Estructura completa del estado del boton
struct ButtonController {
  ButtonState state;
  unsigned long pressStart;       // Cuando se empezo a presionar
  unsigned long releaseTime;      // Cuando se solto
  unsigned long cooldownEnd;      // Fin del cooldown
  ButtonAction pendingAction;     // Accion pendiente de procesar
  bool actionConsumed;            // Si la accion ya fue consumida este frame
  uint8_t longPressProgress;      // Progreso 0-100 para barra visual
  bool canDelete;                 // Si el contexto permite borrado
};

// Constantes de tiempo (en ms)
const uint16_t BTN_DEBOUNCE_TIME = 30;       // Debounce de hardware
const uint16_t BTN_SHORT_PRESS_MAX = 400;    // Maximo para pulsacion corta
const uint16_t BTN_LONG_PRESS_TIME = 2000;   // Tiempo para pulsacion larga (2 segundos)
const uint16_t BTN_COOLDOWN_TIME = 150;      // Cooldown post-accion
const uint16_t BTN_LONG_PRESS_CANCEL = 100;  // Margen para cancelar long press

// ============================================================================
// CONSTANTES DEL JOYSTICK - SISTEMA PROFESIONAL ANTI-DRIFT v2.0
// ============================================================================

// --- LECTURA Y FILTRADO ---
const uint8_t  JOY_HW_SAMPLES     = 16;      // Muestras hardware por lectura (potencia de 2)
const float    JOY_EMA_ALPHA       = 0.20f;   // Suavizado EMA agresivo (menor = mas filtro, menos drift)

// --- DEADZONES MINIMAS GARANTIZADAS (pre-escalado) ---
const int16_t  JOY_DEADZONE_MIN_X  = 150;     // Deadzone X (el eje X tiene poco rango, no subir mas)
const int16_t  JOY_DEADZONE_MIN_Y  = 250;     // Deadzone Y

// --- SENSIBILIDAD POR EJE ---
const int16_t  JOY_SENSITIVITY_X   = 3;       // Multiplicador eje X (compensa rango fisico menor)
const int16_t  JOY_SENSITIVITY_Y   = 1;       // Multiplicador eje Y

// --- THRESHOLDS DE ACTIVACION (post-escalado, segunda barrera) ---
const int16_t  JOY_THRESHOLD_X     = 200;     // Umbral X post-escalado (X ya esta *3)
const int16_t  JOY_THRESHOLD_Y     = 280;     // Umbral Y post-escalado

// --- REPETICION TIPO TECLADO ---
const uint16_t JOY_INITIAL_DELAY   = 320;     // Delay antes de primera repeticion (ms)
const uint16_t JOY_REPEAT_SLOW     = 180;     // Repeticion lenta (ms)
const uint16_t JOY_REPEAT_FAST     = 50;      // Repeticion maxima (ms)
const uint16_t JOY_ACCEL_RAMP_MS   = 2000;    // Rampa slow->fast (ms)

// --- RETURN-TO-CENTER: el joystick DEBE volver al centro antes de nuevo movimiento ---
// IMPORTANTE: estos valores son fallback minimos. En readInputs() se usa
// max(este valor, effectiveDeadZone) para garantizar que la zona de centro
// siempre sea >= la dead zone (si no, el joystick queda en zona muerta).
const int16_t  JOY_CENTER_RETURN_X = 160;     // Zona de "centro" X (>= JOY_DEADZONE_MIN_X)
const int16_t  JOY_CENTER_RETURN_Y = 260;     // Zona de "centro" Y (>= JOY_DEADZONE_MIN_Y)

// --- AUTO-RECALIBRACION SUAVE ---
const int16_t  JOY_AUTOCAL_ZONE    = 100;     // Zona "quieto" para auto-recal (conservadora)
const uint16_t JOY_AUTOCAL_CYCLES  = 200;     // Ciclos quietos antes de corregir (~1s)
const float    JOY_AUTOCAL_RATE    = 0.02f;   // Velocidad correccion (suave, no agresiva)

// --- ANTI-SPIKE: rechazar cambios bruscos imposibles en un frame ---
const int16_t  JOY_MAX_DELTA_FRAME = 400;     // Max cambio por frame (elimina spikes electricos)

// Controlador del boton A
ButtonController btnACtrl = {BTN_IDLE, 0, 0, 0, BTN_ACTION_NONE, false, 0, false};

// Variables legacy para compatibilidad (se eliminaran gradualmente)
const uint16_t LONG_PRESS_TIME = 2000;
unsigned long btnAHoldStart = 0;
bool btnAWasHeld = false;

// ============================================================================
// CALIBRACION DE JOYSTICK - CONFIGURACION PERSISTENTE
// ============================================================================

struct JoyCalibration {
  // Mapeo de ejes: que rawAxis y que signo para cada eje logico
  // axisX: 0 = rawX, 1 = rawY.  invertX: true = negar
  uint8_t axisX;          // Que eje fisico usar para X logico (0=rawX, 1=rawY)
  uint8_t axisY;          // Que eje fisico usar para Y logico (0=rawX, 1=rawY)
  bool invertX;           // Invertir eje X logico
  bool invertY;           // Invertir eje Y logico
  
  // Centro calibrado
  int16_t centerX;
  int16_t centerY;
  
  // Sensibilidad por direccion
  int16_t deadzoneUp;
  int16_t deadzoneDown;
  int16_t deadzoneLeft;
  int16_t deadzoneRight;
  
  // Velocidad de repeticion por direccion (ms)
  // Nota: int16_t para evitar casts inseguros en arrays de punteros
  int16_t repeatUp;
  int16_t repeatDown;
  int16_t repeatLeft;
  int16_t repeatRight;
  
  // Delay inicial antes de repetir
  int16_t initialDelay;
  
  // Umbral de activacion
  int16_t threshold;
  
  // Flag de calibracion valida
  uint32_t magic;  // 0xCAFEJOY1 si calibrado
};

// Valores por defecto
const uint32_t JOY_CAL_MAGIC = 0xCAFE0001;

JoyCalibration joyCal = {
  0, 1,           // axisX=rawX, axisY=rawY
  true, false,    // invertX=true (negar rawX), invertY=false
  2048, 2048,     // centro (se sobreescribe con calibracion real al iniciar)
  300, 300, 150, 150,    // deadzones (X usa JOY_DEADZONE_MIN_X=150)
  90, 90, 90, 90,        // repeat rates
  160,                    // initial delay
  200,                    // threshold (= JOY_THRESHOLD_X)
  0                       // no calibrado
  };

// Copia temporal para edicion (cambios no se aplican hasta confirmar)
JoyCalibration joyCalTemp;

// Variables del menu de joystick
uint8_t joyMenuIdx = 0;           // Indice menu principal joystick
uint8_t joyCalStep = 0;           // Paso de calibracion (0=arriba, 1=abajo, 2=izq, 3=der)
uint8_t joyAdjustField = 0;       // Campo siendo ajustado en velocidad
bool joyCalCapturing = false;     // Capturando direccion
int16_t joyCalCapturedAxis = -1;  // Eje capturado
bool joyCalCapturedInvert = false;// Signo capturado
unsigned long joyCalCaptureTime = 0;

// Anti auto-seleccion: guardia de entrada a menus
bool joyMenuEntryGuard = false;   // true = recien entrado, ignorar primer A
bool joyScreenInit = false;       // false = necesita dibujar pantalla completa

// Posicion anterior del punto (para borrado parcial en prueba en vivo)
int16_t prevDotX = -1, prevDotY = -1;
int16_t prevDX = 0, prevDY = 0;
DPadDir prevDetectedDir = DPAD_NONE;

// Variables para pantalla de sensibilidad interactiva
uint8_t joySensMode = 0;         // 0=deadzone, 1=threshold, 2=resultado
int16_t joySensTempDZ = 0;       // Deadzone temporal en ajuste
int16_t joySensTempTH = 0;       // Threshold temporal en ajuste
uint8_t joySensAnimFrame = 0;    // Frame de animacion
unsigned long joySensLastAnim = 0;
int16_t joySensPrevBarX = -1;    // Para borrado parcial barras
int16_t joySensPrevBarY = -1;
int16_t joySensPrevRawX = -1;    // Para detectar cambio en valores raw
int16_t joySensPrevRawY = -1;
uint8_t joySensPrevMode = 255;   // Detectar cambio de modo
bool joySensPrevDetected = false; // Detectar cambio de activacion

// Variables para redibujado parcial de calibrateDir
uint8_t joyCalDirPrevStep = 255;
bool joyCalDirPrevCapturing = false;
int16_t joyCalDirPrevDotX = -1;
int16_t joyCalDirPrevDotY = -1;

// Guardar calibracion en NVS
void saveJoyCalibration() {
  prefs.begin("joycal", false);
  prefs.putBytes("cal", &joyCal, sizeof(JoyCalibration));
  prefs.end();
}

// Cargar calibracion de NVS
void loadJoyCalibration() {
  prefs.begin("joycal", true);
  size_t len = prefs.getBytes("cal", &joyCal, sizeof(JoyCalibration));
  prefs.end();
  
  // Verificar si es valida
  if(len != sizeof(JoyCalibration) || joyCal.magic != JOY_CAL_MAGIC) {
    // Restaurar defaults
    joyCal.axisX = 0;
    joyCal.axisY = 1;
    joyCal.invertX = true;
    joyCal.invertY = false;
    joyCal.centerX = 2048;
    joyCal.centerY = 2048;
    joyCal.deadzoneUp = 300;
    joyCal.deadzoneDown = 300;
    joyCal.deadzoneLeft = 150;     // = JOY_DEADZONE_MIN_X
    joyCal.deadzoneRight = 150;    // = JOY_DEADZONE_MIN_X
    joyCal.repeatUp = 90;
    joyCal.repeatDown = 90;
    joyCal.repeatLeft = 90;
    joyCal.repeatRight = 90;
    joyCal.initialDelay = 160;
    joyCal.threshold = 200;        // = JOY_THRESHOLD_X
    joyCal.magic = 0;
  }
}

// Restaurar valores por defecto
void resetJoyCalibration() {
  joyCal.axisX = 0;
  joyCal.axisY = 1;
  joyCal.invertX = true;
  joyCal.invertY = false;
  joyCal.centerX = joyCenterX;
  joyCal.centerY = joyCenterY;
  joyCal.deadzoneUp = 300;
  joyCal.deadzoneDown = 300;
  joyCal.deadzoneLeft = 150;      // = JOY_DEADZONE_MIN_X
  joyCal.deadzoneRight = 150;     // = JOY_DEADZONE_MIN_X
  joyCal.repeatUp = 90;
  joyCal.repeatDown = 90;
  joyCal.repeatLeft = 90;
  joyCal.repeatRight = 90;
  joyCal.initialDelay = 160;
  joyCal.threshold = 200;         // = JOY_THRESHOLD_X
  joyCal.magic = 0;
  // Resetear auto-recalibracion
  autocalQuietCycles = 0;
}

// Micro-animaciones UI
unsigned long lastAnimTime = 0;
uint8_t animFrame = 0;
int8_t prevSelectedIdx = -1;    // Para detectar cambio de seleccion
bool transitionActive = false;  // Flag de transicion activa
uint8_t transitionProgress = 0; // Progreso de transicion 0-100

// Info del dispositivo
const char* FIRMWARE_VERSION = "4.0.0";
const char* DEVICE_NAME = "Code and Play";

// ============================================================================
// SECCION 12: FUNCIONES DE SONIDO
// ============================================================================

void playTone(SoundConfig snd) { 
  if(sysConfig.buzzerEnabled && sysConfig.volume > 0) {
    tone(BUZZER, snd.freq, snd.duration); 
  }
}

void playToneRaw(uint16_t freq, uint16_t dur) {
  if(sysConfig.buzzerEnabled && sysConfig.volume > 0) {
    tone(BUZZER, freq, dur);
  }
}

void sndNav()     { playTone(SND_NAV); }
void sndSelect()  { playTone(SND_SELECT); }
void sndConfirm() { playTone(SND_CONFIRM); }
void sndCancel()  { playTone(SND_CANCEL); }
void sndError()   { playTone(SND_ERROR); }
void sndEditIn()  { playTone(SND_EDIT_IN); }
void sndEditOut() { playTone(SND_EDIT_OUT); }
void sndWarning() { playTone(SND_WARNING); }

// ============================================================================
// SECCION 13: FUNCIONES DE TEMA Y CONFIGURACION
// ============================================================================

void applyTheme() {
  switch(sysConfig.themeId) {
    case 0:  // Oscuro (por defecto)
      COL_BG = 0x0841;
      COL_BG_DARK = 0x0000;
      COL_PANEL = 0x18E3;
      COL_PANEL_LIGHT = 0x2945;
      COL_TEXT = 0xE71C;
      COL_TEXT_SEC = 0x6B4D;
      COL_TEXT_DIM = 0x39E7;
      break;
    case 1:  // Claro
      COL_BG = COL_LIGHT_BG;
      COL_BG_DARK = COL_LIGHT_BG_DARK;
      COL_PANEL = COL_LIGHT_PANEL;
      COL_PANEL_LIGHT = COL_LIGHT_PANEL_LIGHT;
      COL_TEXT = COL_LIGHT_TEXT;
      COL_TEXT_SEC = COL_LIGHT_TEXT_SEC;
      COL_TEXT_DIM = COL_LIGHT_TEXT_DIM;
      break;
    case 2:  // Invertido (naranja fondo, negro texto)
      COL_BG = COL_INV_BG;
      COL_BG_DARK = COL_INV_BG_DARK;
      COL_PANEL = COL_INV_PANEL;
      COL_PANEL_LIGHT = COL_INV_PANEL_LIGHT;
      COL_TEXT = COL_INV_TEXT;
      COL_TEXT_SEC = COL_INV_TEXT_SEC;
      COL_TEXT_DIM = COL_INV_TEXT_DIM;
      break;
    case 3:  // Pink (fondo purpura oscuro, acento claret, texto blanco)
      COL_BG = COL_PINK_BG;
      COL_BG_DARK = COL_PINK_BG_DARK;
      COL_PANEL = COL_PINK_PANEL;
      COL_PANEL_LIGHT = COL_PINK_PANEL_LIGHT;
      COL_TEXT = COL_PINK_TEXT;
      COL_TEXT_SEC = COL_PINK_TEXT_SEC;
      COL_TEXT_DIM = COL_PINK_TEXT_DIM;
      break;
    default:
      sysConfig.themeId = 0;
      applyTheme();
      return;
  }
}

void saveConfig() {
  prefs.begin("codeplay", false);
  prefs.putUChar("volume", sysConfig.volume);
  prefs.putBool("buzzer", sysConfig.buzzerEnabled);
  prefs.putUChar("themeId", sysConfig.themeId);
  prefs.putBool("waveOn", sysConfig.waveEnabled);
  prefs.end();
}

void loadConfig() {
  prefs.begin("codeplay", true);  // Solo lectura
  sysConfig.volume = prefs.getUChar("volume", 50);
  sysConfig.buzzerEnabled = prefs.getBool("buzzer", true);
  // Migrar de bool antiguo a themeId: si themeId no existe, leer darkTheme viejo
  if(prefs.isKey("themeId")) {
    sysConfig.themeId = prefs.getUChar("themeId", 0);
  } else {
    // Compatibilidad: darkTheme true=0(oscuro), false=1(claro)
    sysConfig.themeId = prefs.getBool("darkTheme", true) ? 0 : 1;
  }
  if(sysConfig.themeId > 3) sysConfig.themeId = 0;
  sysConfig.waveEnabled = prefs.getBool("waveOn", true);  // ON por defecto
  prefs.end();
}

// ============================================================================
// PERSISTENCIA NVS: PROGRAMAS, COMPONENTES Y FUNCIONES
// ============================================================================
// Usa un namespace "cpdata" separado para no interferir con "codeplay" ni "joycal"
// Estructura: clave "progN" = bytes del programa N, "compCnt" + "compN" = componentes
//             "funcN" = funcion N, "progCnt" = cantidad de programas

#define NVS_DATA_MAGIC 0xC0DE  // Magic number para validar datos

void saveAllData() {
  Preferences dataPrefs;
  dataPrefs.begin("cpdata", false);
  
  // Guardar contadores
  dataPrefs.putUChar("progCnt", programCount);
  dataPrefs.putUChar("compCnt", compCount);
  dataPrefs.putUShort("magic", NVS_DATA_MAGIC);
  
  // Guardar programas (solo los que tienen bloques)
  for(uint8_t i = 0; i < programCount; i++) {
    char key[8];
    snprintf(key, 8, "prog%d", i);
    dataPrefs.putBytes(key, &programs[i], sizeof(Program));
  }
  
  // Guardar componentes
  for(uint8_t i = 0; i < compCount; i++) {
    char key[8];
    snprintf(key, 8, "comp%d", i);
    dataPrefs.putBytes(key, &components[i], sizeof(Component));
  }
  
  // Guardar funciones del usuario
  for(uint8_t i = 0; i < MAX_FUNCTIONS; i++) {
    if(userFunctions[i].defined) {
      char key[8];
      snprintf(key, 8, "func%d", i);
      dataPrefs.putBytes(key, &userFunctions[i], sizeof(UserFunction));
    }
  }
  
  dataPrefs.end();
}

bool loadAllData() {
  Preferences dataPrefs;
  dataPrefs.begin("cpdata", true);  // Solo lectura
  
  uint16_t magic = dataPrefs.getUShort("magic", 0);
  if(magic != NVS_DATA_MAGIC) {
    dataPrefs.end();
    return false;  // No hay datos guardados
  }
  
  uint8_t savedProgCount = dataPrefs.getUChar("progCnt", 0);
  uint8_t savedCompCount = dataPrefs.getUChar("compCnt", 0);
  
  // Cargar componentes primero (los programas referencian indices)
  if(savedCompCount > 0 && savedCompCount <= MAX_COMPONENTS) {
    compCount = savedCompCount;
    for(uint8_t i = 0; i < compCount; i++) {
      char key[8];
      snprintf(key, 8, "comp%d", i);
      size_t len = dataPrefs.getBytes(key, &components[i], sizeof(Component));
      if(len != sizeof(Component)) {
        // Dato corrupto, resetear
        components[i].type = COMP_NONE;
        components[i].enabled = false;
      }
    }
  }
  
  // Cargar programas
  if(savedProgCount > 0 && savedProgCount <= MAX_PROGRAMS) {
    programCount = savedProgCount;
    for(uint8_t i = 0; i < programCount; i++) {
      char key[8];
      snprintf(key, 8, "prog%d", i);
      size_t len = dataPrefs.getBytes(key, &programs[i], sizeof(Program));
      if(len != sizeof(Program)) {
        memset(&programs[i], 0, sizeof(Program));
        snprintf(programs[i].name, MAX_PROG_NAME, "Prog %d", i + 1);
        programs[i].loopStartBlock = -1;
      }
    }
  }
  
  // Cargar funciones
  for(uint8_t i = 0; i < MAX_FUNCTIONS; i++) {
    char key[8];
    snprintf(key, 8, "func%d", i);
    size_t len = dataPrefs.getBytes(key, &userFunctions[i], sizeof(UserFunction));
    if(len != sizeof(UserFunction)) {
      userFunctions[i].defined = false;
      userFunctions[i].blockCount = 0;
      snprintf(userFunctions[i].name, MAX_FUNC_NAME, "Func %d", i + 1);
    }
  }
  
  dataPrefs.end();
  return true;
}

void clearAllData() {
  Preferences dataPrefs;
  dataPrefs.begin("cpdata", false);
  dataPrefs.clear();
  dataPrefs.end();
}

// ============================================================================
// SECCION 14: FUNCIONES DE PINES
// ============================================================================

bool isPinUsed(uint8_t checkPin) {
  for(uint8_t i = 0; i < compCount; i++) {
    for(uint8_t p = 0; p < components[i].pinCount; p++) {
      if(components[i].pins[p] >= 0 && components[i].pins[p] == checkPin) return true;
    }
  }
  return false;
}

uint8_t countFreePins() {
  uint8_t count = 0;
  for(uint8_t i = 0; i < MAX_PINS; i++) {
    if(!isPinUsed(i)) count++;
  }
  return count;
}

const uint8_t* getRecommendedPins(ComponentType type, uint8_t &count) {
  if(isInputComponent(type)) {
    count = PINS_INPUT_COUNT;
    return PINS_INPUT;
  } else {
    count = PINS_OUTPUT_COUNT;
    return PINS_OUTPUT;
  }
}

uint8_t countFreePinsForType(ComponentType type) {
  uint8_t count;
  const uint8_t* pins = getRecommendedPins(type, count);
  if(!pins) return countFreePins();
  
  uint8_t freeCount = 0;
  for(uint8_t i = 0; i < count; i++) {
    if(!isPinUsed(pins[i])) freeCount++;
  }
  return freeCount;
}

int8_t findNextFreePinForType(int8_t startIdx, int8_t dir, ComponentType type) {
  uint8_t count;
  const uint8_t* recPins = getRecommendedPins(type, count);
  if(!recPins || count == 0) return -1;
  
  int8_t currentPos = -1;
  for(uint8_t i = 0; i < count; i++) {
    if(recPins[i] == startIdx) { currentPos = i; break; }
  }
  if(currentPos < 0) currentPos = (dir > 0) ? -1 : count;
  
  for(uint8_t i = 0; i < count; i++) {
    currentPos += dir;
    if(currentPos >= (int8_t)count) currentPos = 0;
    if(currentPos < 0) currentPos = count - 1;
    if(!isPinUsed(recPins[currentPos])) return recPins[currentPos];
  }
  return -1;
}

// ============================================================================
// SECCION 15: FUNCIONES DE PROGRAMA
// ============================================================================

Program& currentProgram() { 
  return programs[currentProgramIdx]; 
}

void initVariables() {
  for(int i = 0; i < MAX_VARIABLES; i++) {
    userVars[i].value = 0;
    userVars[i].used = false;
  }
}

void initTimers() {
  for(int i = 0; i < MAX_TIMERS; i++) {
    userTimers[i].startTime = 0;
    userTimers[i].duration = 0;
    userTimers[i].running = false;
    userTimers[i].finished = false;
  }
}

void initFunctions() {
  for(int i = 0; i < MAX_FUNCTIONS; i++) {
    snprintf(userFunctions[i].name, MAX_FUNC_NAME, "Func %d", i + 1);
    userFunctions[i].blockCount = 0;
    userFunctions[i].defined = false;
  }
}

void startTimer(uint8_t idx, uint16_t duration) {
  if(idx < MAX_TIMERS) {
    userTimers[idx].startTime = millis();
    userTimers[idx].duration = duration;
    userTimers[idx].running = true;
    userTimers[idx].finished = false;
  }
}

void stopTimer(uint8_t idx) {
  if(idx < MAX_TIMERS) {
    userTimers[idx].running = false;
  }
}

void updateTimers() {
  for(int i = 0; i < MAX_TIMERS; i++) {
    if(userTimers[i].running) {
      if(millis() - userTimers[i].startTime >= userTimers[i].duration) {
        userTimers[i].finished = true;
        userTimers[i].running = false;
      }
    }
  }
}

bool isTimerFinished(uint8_t idx) {
  if(idx < MAX_TIMERS) {
    bool finished = userTimers[idx].finished;
    userTimers[idx].finished = false;
    return finished;
  }
  return false;
}

// ============================================================================
// SECCION 16: DETECCION DE FLANCOS
// ============================================================================

void updateButtonStates() {
  for(uint8_t i = 0; i < compCount; i++) {
    if(components[i].type == COMP_BUTTON) {
      components[i].lastState = components[i].currentState;
      components[i].currentState = digitalRead(PIN_MAP[components[i].pinIdx].gpio) == LOW;
    }
  }
}

bool checkButtonEvent(uint8_t compIdx, EventType evt) {
  if(compIdx >= compCount) return false;
  Component &c = components[compIdx];
  if(c.type != COMP_BUTTON) return false;
  
  switch(evt) {
    case EVT_PRESSED:  return (c.currentState && !c.lastState);
    case EVT_RELEASED: return (!c.currentState && c.lastState);
    case EVT_CHANGED:  return (c.currentState != c.lastState);
    default: return false;
  }
}

// ============================================================================
// SECCION 17: ENTRADA (JOYSTICK Y BOTONES)
// ============================================================================

// ============================================================================
// VARIABLES DEL FILTRO - SISTEMA JOYSTICK PROFESIONAL v2.0
// ============================================================================
float emaX = 0.0f;
float emaY = 0.0f;
bool emaInitialized = false;

// Ultima lectura valida (para anti-spike)
int16_t lastValidRawX = 2048;
int16_t lastValidRawY = 2048;

// Dead zones dinamicas calculadas durante calibracion
int16_t dynamicDeadX = 200;  // = JOY_DEADZONE_MIN_X
int16_t dynamicDeadY = 300;  // = JOY_DEADZONE_MIN_Y

// ============================================================================
// calibrateJoystick() - Calibracion profesional con analisis de ruido
// Se ejecuta al inicio. Bloqueante con barra de progreso.
// ============================================================================
void calibrateJoystick() {
  tft.fillScreen(COL_BG);
  tft.setTextSize(2);
  tft.setTextColor(COL_WARNING);
  tft.setCursor(30, 80);
  tft.print("CALIBRANDO...");
  tft.setTextSize(1);
  tft.setTextColor(COL_TEXT_SEC);
  tft.setCursor(30, 115);
  tft.print("No tocar el joystick");
  tft.drawRoundRect(30, 145, 260, 16, 4, COL_LINE);
  
  // Esperar estabilizacion del ADC
  delay(400);
  
  // Descartar 30 lecturas basura (el ADC ESP32 necesita "calentar")
  for(uint8_t i = 0; i < 30; i++) {
    analogRead(JOY_X);
    analogRead(JOY_Y);
    delay(3);
  }
  
  // Leer 128 muestras con oversampling para calcular centro y ruido
  const uint8_t SAMPLES = 128;
  int32_t sumX = 0, sumY = 0;
  int16_t samplesX[128], samplesY[128];
  
  for(uint8_t i = 0; i < SAMPLES; i++) {
    // Cada muestra es promedio de JOY_HW_SAMPLES lecturas
    int32_t subSumX = 0, subSumY = 0;
    for(uint8_t s = 0; s < JOY_HW_SAMPLES; s++) {
      subSumX += analogRead(JOY_X);
      subSumY += analogRead(JOY_Y);
    }
    samplesX[i] = subSumX / JOY_HW_SAMPLES;
    samplesY[i] = subSumY / JOY_HW_SAMPLES;
    sumX += samplesX[i];
    sumY += samplesY[i];
    delay(3);
    
    if(i % 8 == 0) {
      int16_t barW = map(i, 0, SAMPLES - 1, 0, 256);
      tft.fillRoundRect(32, 147, barW, 12, 3, COL_ACCENT);
    }
  }
  
  // Centro = promedio de todas las muestras
  joyCenterX = sumX / SAMPLES;
  joyCenterY = sumY / SAMPLES;
  
  // Calcular desviacion maxima (pico de ruido)
  int16_t maxDevX = 0, maxDevY = 0;
  for(uint8_t i = 0; i < SAMPLES; i++) {
    int16_t devX = abs(samplesX[i] - joyCenterX);
    int16_t devY = abs(samplesY[i] - joyCenterY);
    if(devX > maxDevX) maxDevX = devX;
    if(devY > maxDevY) maxDevY = devY;
  }
  
  // Dead zone = (ruido pico * 4) + margen generoso
  // Factor 4x (no 3x): preferimos estabilidad total sobre sensibilidad
  dynamicDeadX = max(JOY_DEADZONE_MIN_X, (int16_t)(maxDevX * 4 + 60));
  dynamicDeadY = max(JOY_DEADZONE_MIN_Y, (int16_t)(maxDevY * 4 + 80));
  
  // Inicializar filtro EMA y anti-spike con el centro
  emaX = (float)joyCenterX;
  emaY = (float)joyCenterY;
  lastValidRawX = joyCenterX;
  lastValidRawY = joyCenterY;
  emaInitialized = true;
  
  // Aplicar al sistema de calibracion persistente
  joyCal.centerX = joyCenterX;
  joyCal.centerY = joyCenterY;
  
  // Reset del estado del D-Pad
  dpad.current = DPAD_NONE;
  dpad.previous = DPAD_NONE;
  dpad.triggered = false;
  dpad.held = false;
  dpad.centeredX = true;
  dpad.centeredY = true;
  dpad.holdStart = 0;
  dpad.lastRepeat = 0;
  
  // Mostrar resultados brevemente
  tft.fillRoundRect(32, 147, 256, 12, 3, COL_SUCCESS);
  tft.setTextColor(COL_SUCCESS);
  tft.setCursor(30, 175);
  tft.print("Centro: ");
  tft.print(joyCenterX);
  tft.print(", ");
  tft.print(joyCenterY);
  tft.setCursor(30, 190);
  tft.print("Ruido X:");
  tft.print(maxDevX);
  tft.print(" Y:");
  tft.print(maxDevY);
  tft.print(" -> DZ:");
  tft.print(dynamicDeadX);
  tft.print("/");
  tft.print(dynamicDeadY);
  
  delay(400);
}

// ============================================================================
// readInputs() - SISTEMA PROFESIONAL ANTI-DRIFT v2.0
//
// Pipeline de 10 pasos:
// 1. Oversampling hardware (16 muestras)
// 2. Anti-spike (rechaza cambios bruscos imposibles)
// 3. Filtro EMA agresivo (suavizado)
// 4. Mapeo de ejes segun calibracion
// 5. Auto-recalibracion suave del centro
// 6. Dead zone amplia
// 7. Escalado de ejes
// 8. Threshold de activacion
// 9. Bloqueo total de diagonales
// 10. Maquina de estados D-Pad con return-to-center obligatorio
// ============================================================================
void readInputs() {

  // === PASO 1: OVERSAMPLING HARDWARE (16 muestras = reduccion de ruido 4x) ===
  int32_t sumX = 0, sumY = 0;
  for(uint8_t s = 0; s < JOY_HW_SAMPLES; s++) {
    sumX += analogRead(JOY_X);
    sumY += analogRead(JOY_Y);
  }
  int16_t rawX = sumX / JOY_HW_SAMPLES;
  int16_t rawY = sumY / JOY_HW_SAMPLES;
  
  // === PASO 2: ANTI-SPIKE (rechazar cambios fisicamente imposibles) ===
  // Si el cambio en un frame supera JOY_MAX_DELTA_FRAME, es un spike electrico.
  // Ignorar la lectura y mantener la anterior.
  if(emaInitialized) {
    if(abs(rawX - lastValidRawX) > JOY_MAX_DELTA_FRAME) rawX = lastValidRawX;
    if(abs(rawY - lastValidRawY) > JOY_MAX_DELTA_FRAME) rawY = lastValidRawY;
  }
  lastValidRawX = rawX;
  lastValidRawY = rawY;
  
  // === PASO 3: FILTRO EMA AGRESIVO (alpha=0.20 = mucho suavizado) ===
  if(!emaInitialized) {
    emaX = (float)rawX;
    emaY = (float)rawY;
    emaInitialized = true;
  }
  emaX = JOY_EMA_ALPHA * (float)rawX + (1.0f - JOY_EMA_ALPHA) * emaX;
  emaY = JOY_EMA_ALPHA * (float)rawY + (1.0f - JOY_EMA_ALPHA) * emaY;
  
  int16_t filteredX = (int16_t)emaX;
  int16_t filteredY = (int16_t)emaY;
  
  // === PASO 4: MAPEO DE EJES SEGUN CALIBRACION ===
  int16_t logicalRawX = (joyCal.axisX == 0) ? filteredX : filteredY;
  int16_t logicalRawY = (joyCal.axisY == 0) ? filteredX : filteredY;
  int16_t logicalCenterX = (joyCal.axisX == 0) ? joyCenterX : joyCenterY;
  int16_t logicalCenterY = (joyCal.axisY == 0) ? joyCenterX : joyCenterY;
  
  int16_t deltaX = logicalRawX - logicalCenterX;
  int16_t deltaY = logicalRawY - logicalCenterY;
  
  if(joyCal.invertX) deltaX = -deltaX;
  if(joyCal.invertY) deltaY = -deltaY;
  
  // === PASO 5: AUTO-RECALIBRACION SUAVE DEL CENTRO ===
  // Trabaja sobre ejes FISICOS para evitar confusiones con mapeo logico.
  // Solo corrige si el joystick esta quieto por MUCHOS ciclos (conservador).
  int16_t rawDriftX = abs(filteredX - joyCenterX);
  int16_t rawDriftY = abs(filteredY - joyCenterY);
  
  if(rawDriftX < JOY_AUTOCAL_ZONE && rawDriftY < JOY_AUTOCAL_ZONE) {
    autocalQuietCycles++;
    if(autocalQuietCycles >= JOY_AUTOCAL_CYCLES) {
      joyCenterX += (int16_t)((float)(filteredX - joyCenterX) * JOY_AUTOCAL_RATE);
      joyCenterY += (int16_t)((float)(filteredY - joyCenterY) * JOY_AUTOCAL_RATE);
      
      // Recalcular deltas con centro corregido
      logicalCenterX = (joyCal.axisX == 0) ? joyCenterX : joyCenterY;
      logicalCenterY = (joyCal.axisY == 0) ? joyCenterX : joyCenterY;
      deltaX = logicalRawX - logicalCenterX;
      deltaY = logicalRawY - logicalCenterY;
      if(joyCal.invertX) deltaX = -deltaX;
      if(joyCal.invertY) deltaY = -deltaY;
    }
  } else {
    autocalQuietCycles = 0;
  }
  
  // === PASO 6: DEAD ZONE AMPLIA ===
  int16_t effectiveDeadX = max(dynamicDeadX, JOY_DEADZONE_MIN_X);
  int16_t effectiveDeadY = max(dynamicDeadY, JOY_DEADZONE_MIN_Y);
  
  // Guardar delta pre-deadzone para detectar return-to-center
  int16_t rawAbsDX = abs(deltaX);
  int16_t rawAbsDY = abs(deltaY);
  
  if(rawAbsDX < effectiveDeadX) deltaX = 0;
  if(rawAbsDY < effectiveDeadY) deltaY = 0;
  
  // === PASO 7: ESCALADO DEL EJE X ===
  if(deltaX != 0) {
    int32_t scaledX = (int32_t)deltaX * JOY_SENSITIVITY_X;
    deltaX = constrain(scaledX, -2000, 2000);
  }
  
  // === PASO 8: THRESHOLD DE ACTIVACION (segunda barrera) ===
  int16_t absDX = abs(deltaX);
  int16_t absDY = abs(deltaY);
  
  if(absDX < JOY_THRESHOLD_X) { deltaX = 0; absDX = 0; }
  if(absDY < JOY_THRESHOLD_Y) { deltaY = 0; absDY = 0; }
  
  // === PASO 9: BLOQUEO TOTAL DE DIAGONALES ===
  // Solo el eje dominante pasa. Sin excepciones.
  if(absDX > 0 && absDY > 0) {
    if(absDY >= absDX) {
      deltaX = 0; absDX = 0;
    } else {
      deltaY = 0; absDY = 0;
    }
  }
  
  // Almacenar valores procesados
  input.joyX = deltaX;
  input.joyY = deltaY;
  
  // === PASO 10: MAQUINA DE ESTADOS D-PAD CON RETURN-TO-CENTER ===
  dpad.previous = dpad.current;
  DPadDir newDir = DPAD_NONE;
  
  if(deltaY < 0)       newDir = DPAD_UP;
  else if(deltaY > 0)  newDir = DPAD_DOWN;
  else if(deltaX < 0)  newDir = DPAD_LEFT;
  else if(deltaX > 0)  newDir = DPAD_RIGHT;
  
  // Return-to-center POR EJE INDEPENDIENTE
  // Cada eje se marca como "centrado" cuando vuelve a la dead zone.
  // Esto evita que el drift en un eje bloquee el otro.
  int16_t centerZoneX = max(JOY_CENTER_RETURN_X, effectiveDeadX);
  int16_t centerZoneY = max(JOY_CENTER_RETURN_Y, effectiveDeadY);
  
  if(rawAbsDX < centerZoneX) dpad.centeredX = true;
  if(rawAbsDY < centerZoneY) dpad.centeredY = true;
  
  // Determinar si la direccion actual tiene permiso basado en su eje
  bool axisAllowed = false;
  if(newDir == DPAD_LEFT || newDir == DPAD_RIGHT) axisAllowed = dpad.centeredX;
  else if(newDir == DPAD_UP || newDir == DPAD_DOWN) axisAllowed = dpad.centeredY;
  
  // --- DETECCION DE EVENTOS ---
  dpad.triggered = false;
  unsigned long now = millis();
  
  if(newDir != DPAD_NONE) {
    bool isNewDirection = (newDir != dpad.current);
    bool isFromIdle = (dpad.current == DPAD_NONE);
    
    if((isFromIdle || isNewDirection) && axisAllowed) {
      // PRIMER MOVIMIENTO: solo si el eje correspondiente volvio al centro
      dpad.triggered = true;
      dpad.holdStart = now;
      dpad.lastRepeat = now;
      // Marcar solo el eje usado como "no centrado"
      if(newDir == DPAD_LEFT || newDir == DPAD_RIGHT) dpad.centeredX = false;
      else dpad.centeredY = false;
    } else if(dpad.held && newDir == dpad.current) {
      // REPEAT: misma direccion sostenida (tipo teclado)
      // Solo si ya pasamos el initial delay
      if(now - dpad.holdStart > (unsigned long)joyCal.initialDelay) {
        uint16_t baseRate;
        switch(newDir) {
          case DPAD_UP:    baseRate = joyCal.repeatUp;    break;
          case DPAD_DOWN:  baseRate = joyCal.repeatDown;  break;
          case DPAD_LEFT:  baseRate = joyCal.repeatLeft;  break;
          case DPAD_RIGHT: baseRate = joyCal.repeatRight; break;
          default:         baseRate = INPUT_DELAY_EDIT;    break;
        }
        
        // Rampa de aceleracion: slow -> fast segun tiempo sostenido
        unsigned long holdTime = now - dpad.holdStart - (unsigned long)joyCal.initialDelay;
        uint16_t repeatRate;
        if(holdTime >= JOY_ACCEL_RAMP_MS) {
          repeatRate = JOY_REPEAT_FAST;
        } else {
          uint32_t factor = (holdTime * 1000UL) / JOY_ACCEL_RAMP_MS;
          repeatRate = baseRate - (uint16_t)(((uint32_t)(baseRate - JOY_REPEAT_FAST) * factor) / 1000UL);
        }
        
        if(now - dpad.lastRepeat > repeatRate) {
          dpad.triggered = true;
          dpad.lastRepeat = now;
        }
      }
    }
    dpad.held = true;
  } else {
    // REPOSO
    dpad.held = false;
    dpad.holdStart = 0;
  }
  
  dpad.current = newDir;
  
  // === PASO 11: BOTONES ===
  input.btnA = (digitalRead(BTN_A) == LOW);
  input.btnB = (digitalRead(BTN_B) == LOW);
  input.joyBtn = (digitalRead(JOY_BTN) == LOW);
}

// Obtener direccion actual del D-Pad (solo si hay evento disparado)
int8_t getDPadX() {
  if(!dpad.triggered) return 0;
  if(dpad.current == DPAD_LEFT) return -1;
  if(dpad.current == DPAD_RIGHT) return 1;
  return 0;
}

int8_t getDPadY() {
  if(!dpad.triggered) return 0;
  if(dpad.current == DPAD_UP) return -1;
  if(dpad.current == DPAD_DOWN) return 1;
  return 0;
}

// El D-Pad ya maneja el debounce internamente
// Esta funcion ahora solo se usa para botones
bool canProcessInput() {
  return true;  // El D-Pad maneja sus propios eventos
}

void markInputProcessed() {
  input.lastInputTime = millis();
}

// Para botones que necesitan debounce separado
bool canProcessButton() {
  return (millis() - input.lastInputTime) >= INPUT_DELAY_NAV;
}

// Direccion del joystick usando D-Pad digital (-1, 0, 1)
// Solo retorna valor cuando hay un evento disparado (no continuo)
int8_t getJoyDirX() { return getDPadX(); }
int8_t getJoyDirY() { return getDPadY(); }

// ============================================================================
// SECCION 17B: MAQUINA DE ESTADOS DEL BOTON A
// ============================================================================

// Actualizar el estado del boton A (llamar cada frame)
void updateButtonA() {
  unsigned long now = millis();
  bool pressed = input.btnA;
  
  // Resetear accion pendiente cada frame
  btnACtrl.actionConsumed = false;
  
  switch(btnACtrl.state) {
    
    case BTN_IDLE:
      if(pressed) {
        // Transicion: IDLE -> PRESSED
        btnACtrl.state = BTN_PRESSED;
        btnACtrl.pressStart = now;
        btnACtrl.pendingAction = BTN_ACTION_NONE;
        btnACtrl.longPressProgress = 0;
      }
      break;
      
    case BTN_PRESSED:
      if(!pressed) {
        // Solto el boton - determinar tipo de pulsacion
        unsigned long holdTime = now - btnACtrl.pressStart;
        
        if(holdTime >= BTN_DEBOUNCE_TIME && holdTime <= BTN_SHORT_PRESS_MAX) {
          // Pulsacion corta valida
          btnACtrl.pendingAction = BTN_ACTION_SHORT;
          btnACtrl.state = BTN_ACTION_EXECUTED;
          btnACtrl.releaseTime = now;
        } else {
          // Demasiado corto (bounce) o en zona intermedia - ignorar
          btnACtrl.state = BTN_IDLE;
        }
      } else {
        // Sigue presionado - verificar si entramos en zona de long press
        unsigned long holdTime = now - btnACtrl.pressStart;
        
        if(holdTime > BTN_SHORT_PRESS_MAX && btnACtrl.canDelete) {
          // Entrar en modo progreso de long press
          btnACtrl.state = BTN_LONG_PRESS_PROGRESS;
        }
      }
      break;
      
    case BTN_LONG_PRESS_PROGRESS:
      if(!pressed) {
        // Solto antes de completar - CANCELAR
        btnACtrl.state = BTN_IDLE;
        btnACtrl.longPressProgress = 0;
        btnACtrl.pendingAction = BTN_ACTION_NONE;
        // Feedback de cancelacion (se puede agregar sonido)
      } else {
        // Calcular progreso
        unsigned long holdTime = now - btnACtrl.pressStart;
        unsigned long progressTime = holdTime - BTN_SHORT_PRESS_MAX;
        unsigned long totalTime = BTN_LONG_PRESS_TIME - BTN_SHORT_PRESS_MAX;
        
        btnACtrl.longPressProgress = constrain(progressTime * 100 / totalTime, 0, 100);
        
        // Verificar si se completo
        if(holdTime >= BTN_LONG_PRESS_TIME) {
          btnACtrl.state = BTN_LONG_PRESS_TRIGGERED;
          btnACtrl.pendingAction = BTN_ACTION_LONG;
          btnACtrl.longPressProgress = 100;
        }
      }
      break;
      
    case BTN_LONG_PRESS_TRIGGERED:
      // Esperando que suelte el boton
      if(!pressed) {
        btnACtrl.state = BTN_ACTION_EXECUTED;
        btnACtrl.releaseTime = now;
      }
      break;
      
    case BTN_ACTION_EXECUTED:
      // Entrar en cooldown
      btnACtrl.cooldownEnd = now + BTN_COOLDOWN_TIME;
      btnACtrl.state = BTN_COOLDOWN;
      break;
      
    case BTN_COOLDOWN:
      if(now >= btnACtrl.cooldownEnd && !pressed) {
        // Cooldown terminado y boton suelto - volver a IDLE
        btnACtrl.state = BTN_IDLE;
        btnACtrl.pendingAction = BTN_ACTION_NONE;
        btnACtrl.longPressProgress = 0;
      }
      break;
  }
  
  // Sincronizar con variables legacy para compatibilidad
  btnAHoldStart = btnACtrl.pressStart;
  btnAWasHeld = (btnACtrl.state == BTN_LONG_PRESS_TRIGGERED || 
                 (btnACtrl.state == BTN_COOLDOWN && btnACtrl.pendingAction == BTN_ACTION_LONG));
}

// Verificar si hay una pulsacion corta pendiente (consume la accion)
bool btnAShortPress() {
  if(btnACtrl.pendingAction == BTN_ACTION_SHORT && !btnACtrl.actionConsumed) {
    btnACtrl.actionConsumed = true;
    btnACtrl.pendingAction = BTN_ACTION_NONE;
    return true;
  }
  return false;
}

// Verificar si hay una pulsacion larga pendiente (consume la accion)
bool btnALongPress() {
  if(btnACtrl.pendingAction == BTN_ACTION_LONG && !btnACtrl.actionConsumed) {
    btnACtrl.actionConsumed = true;
    btnACtrl.pendingAction = BTN_ACTION_NONE;
    return true;
  }
  return false;
}

// Verificar si se esta en progreso de long press (para mostrar barra)
bool btnAInLongPressProgress() {
  return btnACtrl.state == BTN_LONG_PRESS_PROGRESS;
}

// Obtener progreso del long press (0-100)
uint8_t btnALongPressProgress() {
  return btnACtrl.longPressProgress;
}

// Establecer si el contexto actual permite borrado
void btnASetDeleteContext(bool canDelete) {
  btnACtrl.canDelete = canDelete;
}

// Verificar si el boton esta en estado seguro (no hay accion en progreso)
bool btnAIsSafe() {
  return btnACtrl.state == BTN_IDLE || btnACtrl.state == BTN_COOLDOWN;
}

// Cancelar cualquier accion en progreso
void btnACancelAction() {
  if(btnACtrl.state == BTN_LONG_PRESS_PROGRESS) {
    btnACtrl.state = BTN_IDLE;
    btnACtrl.longPressProgress = 0;
    btnACtrl.pendingAction = BTN_ACTION_NONE;
  }
}

// ============================================================================
// SECCION 18: NAVEGACION CON LOOP
// ============================================================================

int8_t navigateMenu(int8_t current, int8_t joyDir, int8_t maxIdx) {
  if(joyDir > 0) return (current >= maxIdx) ? 0 : current + 1;
  else if(joyDir < 0) return (current <= 0) ? maxIdx : current - 1;
  return current;
}

int16_t navigateValue(int16_t current, int8_t joyDir, int16_t minVal, int16_t maxVal, int16_t step) {
  return constrain(current + (joyDir > 0 ? step : -step), minVal, maxVal);
}

// ============================================================================
// SECCION 19: BATERIA Y SENSORES
// ============================================================================

void updateBattery() {
  if(millis() - lastBatteryTime > 5000) {
    lastBatteryTime = millis();
    int raw = analogRead(BATTERY_PIN);
    float voltage = (raw / 4095.0) * 3.3 * 2;
    batteryPct = map(constrain(voltage * 100, 320, 420), 320, 420, 0, 100);
  }
}

void updateSensors() {
  static unsigned long lastUpdate = 0;
  if(millis() - lastUpdate < 500) return;
  lastUpdate = millis();
  
  // Actualizar estados de botones
  for(int i = 0; i < compCount; i++) {
    if(components[i].type == COMP_BUTTON && components[i].enabled) {
      components[i].lastState = components[i].currentState;
      components[i].currentState = digitalRead(PIN_MAP[components[i].pinIdx].gpio) == LOW;
    }
  }
  
  // Actualizar temporizadores
  updateTimers();
}

// ============================================================================
// SECCION 19B: WAVE BACKGROUND - OCEANO FLUIDO MULTICAPA
// 3 capas de olas organicas con movimiento continuo.
// Tabla de ola con forma real (cresta aguda, valle redondeado) de 256 entradas.
// 100% aritmetica de enteros en el loop (zero float en draw/update).
// Fase entera con punto fijo <<8. Columnas de 2px. Clipping por safe zone.
// ============================================================================

// --- Tabla de forma de ola: 256 entradas, rango -128..+127 ---
// Calculada en initWave() con cresta empinada y valle suave (no seno puro).
int8_t waveTab[256];

// --- Configuracion de 3 capas (enteros puros) ---
//            Capa 0 (fondo)    Capa 1 (principal)  Capa 2 (espuma)
const int16_t W_BASE[3]  = {  140,  165,  198 };   // Y base
const int16_t W_AMP1[3]  = {   10,   25,   10 };   // Amplitud onda principal
const int16_t W_AMP2[3]  = {    4,   10,    5 };   // Amplitud 2da armonica
const int16_t W_AMP3[3]  = {    0,    4,    2 };   // Amplitud 3ra armonica (detalle)
// Frecuencia espacial: incremento de angulo (0-255) por pixel X
// Valor = (256 * freq_en_radianes / 2PI) ~= num ondas en 256px
const int16_t W_FRQ1[3]  = {    3,    2,    4 };   // ~3 ondas en 320px, ~2, ~4
const int16_t W_FRQ2[3]  = {    5,    4,    7 };   // 2da armonica
const int16_t W_FRQ3[3]  = {    0,    7,   11 };   // 3ra armonica
// Velocidad: incremento de fase (punto fijo <<8) por frame
// Valores mas altos = movimiento mas rapido. 256 = 1 pixel de fase por frame.
const int16_t W_SPD[3]   = {  180,  320,  480 };   // lento, medio, rapido

const uint8_t WAVE_COL_W  = 2;
const uint8_t WAVE_COLS   = SCREEN_W / WAVE_COL_W;  // 160
const uint16_t WAVE_FRAME_MS = 40;  // 25 FPS: fluido y suave

// Safe zone
uint8_t waveSafeY1 = 0;
uint8_t waveSafeY2 = 240;

// Estado (todo enteros, zero float en runtime)
int32_t wavePhase[3] = {0, 0, 0};  // Fase punto fijo <<8
unsigned long waveLastUpdate = 0;
bool waveInitialized = false;
uint8_t wavePrevTop[SCREEN_W / 2];  // 160 cols

struct WaveTheme {
  uint16_t fill[3];
  uint16_t crest[3];
  uint16_t glint;
  uint16_t foam;
};

bool isWaveScreen() {
  switch(currentState) {
    case STATE_MENU:
    case STATE_PROGRAMMER:
    case STATE_CONFIG:
    case STATE_TEST_MENU:
      return true;
    default:
      return false;
  }
}

void initWave() {
  // Crear tabla con forma de ola real:
  // Cresta empinada (pico agudo arriba) + valle suave (redondeado abajo)
  // Usa sin() elevado a potencia para asimetria
  for(int i = 0; i < 256; i++) {
    float t = i * 6.2832f / 256.0f;
    float s = sin(t);
    // Hacer la cresta mas aguda: comprimir la parte positiva
    float shaped;
    if(s >= 0) {
      shaped = pow(s, 0.6f);    // Cresta: mas ancha y alta
    } else {
      shaped = -pow(-s, 1.5f);  // Valle: mas estrecho y suave
    }
    waveTab[i] = (int8_t)constrain((int)(shaped * 127.0f), -128, 127);
  }
  wavePhase[0] = 0; wavePhase[1] = 0; wavePhase[2] = 0;
  waveLastUpdate = millis();
  waveInitialized = false;
  for(int i = 0; i < WAVE_COLS; i++) wavePrevTop[i] = SCREEN_H;
}

void resetWave() { waveInitialized = false; }

void setWaveSafeZone(uint8_t y1, uint8_t y2) {
  waveSafeY1 = y1; waveSafeY2 = y2;
}

// Lookup rapido: angulo 0..255 -> -128..127
static inline int8_t wLUT(int a) { return waveTab[a & 255]; }

// Calcula Y de la capa L en pixel X. 100% enteros.
static inline int wY(int L, int xpx) {
  int ph = (int)(wavePhase[L] >> 8);  // Fase entera (parte alta del punto fijo)
  int a1 = (xpx * W_FRQ1[L] + ph) & 255;
  int a2 = (xpx * W_FRQ2[L] + ph + ph / 3) & 255;
  int a3 = (xpx * W_FRQ3[L] + ph + ph / 2) & 255;
  return W_BASE[L]
    + (wLUT(a1) * W_AMP1[L]) / 127
    + (wLUT(a2) * W_AMP2[L]) / 127
    + (wLUT(a3) * W_AMP3[L]) / 127;
}

WaveTheme getWaveTheme() {
  WaveTheme t;
  switch(sysConfig.themeId) {
    case 0: // Oscuro: naranjas
      t.fill[0]=0x1080; t.fill[1]=0x4A00; t.fill[2]=0x6B00;
      t.crest[0]=0x2100; t.crest[1]=0x9C40; t.crest[2]=0xAB00;
      t.glint=0xFE40; t.foam=0xCCA0; break;
    case 1: // Claro
      t.fill[0]=0xC618; t.fill[1]=0xDEDB; t.fill[2]=0xE73C;
      t.crest[0]=0xBDF7; t.crest[1]=0xAD55; t.crest[2]=0xD69A;
      t.glint=0xFFFF; t.foam=0xF79E; break;
    case 2: // Invertido
      t.fill[0]=0xA200; t.fill[1]=0xC300; t.fill[2]=0xD380;
      t.crest[0]=0x9200; t.crest[1]=0x7180; t.crest[2]=0xB260;
      t.glint=0xFE80; t.foam=0xE400; break;
    case 3: // Pink: tonos purpura/claret
      t.fill[0]=0x2084; t.fill[1]=0x4087; t.fill[2]=0x50A8;
      t.crest[0]=0x6048; t.crest[1]=0x8048; t.crest[2]=0xA068;
      t.glint=0xC068; t.foam=0xF81F; break;
    default:
      t.fill[0]=0x1080; t.fill[1]=0x4A00; t.fill[2]=0x6B00;
      t.crest[0]=0x2100; t.crest[1]=0x9C40; t.crest[2]=0xAB00;
      t.glint=0xFE40; t.foam=0xCCA0; break;
  }
  return t;
}

// Avanza la fase de las 3 capas. Basado en millis(), sin delay.
void updateWave() {
  if(!sysConfig.waveEnabled || !isWaveScreen()) return;
  unsigned long now = millis();
  if(now - waveLastUpdate < WAVE_FRAME_MS) return;
  waveLastUpdate = now;
  for(int L = 0; L < 3; L++) {
    wavePhase[L] += W_SPD[L];
    if(wavePhase[L] > 65536) wavePhase[L] -= 65536; // 256<<8 wrap
  }
}

// --- Dibuja una columna COMPLETA (para drawWaveFull, sin clipping) ---
void drawWaveColFull(int col, WaveTheme &t) {
  int x = col * WAVE_COL_W;
  int yArr[3];
  for(int L = 0; L < 3; L++) yArr[L] = wY(L, x);
  
  for(int L = 0; L < 3; L++) {
    int y = yArr[L];
    if(y >= SCREEN_H) continue;
    tft.fillRect(x, y, WAVE_COL_W, SCREEN_H - y, t.fill[L]);
    tft.drawFastHLine(x, y, WAVE_COL_W, t.crest[L]);
    if(y+1 < SCREEN_H) tft.drawFastHLine(x, y+1, WAVE_COL_W, t.crest[L]);
  }
  // Espuma y reflejo en capa 1
  int y1 = yArr[1];
  if(col > 0) {
    int yPrev = wY(1, (col-1)*WAVE_COL_W);
    if(y1 < yPrev - 1 && y1 < W_BASE[1]) {
      tft.drawPixel(x, y1, t.foam);
      tft.drawPixel(x+1, y1, t.foam);
      if((col & 3) == 0) {
        tft.drawPixel(x, y1-1, t.glint);
        tft.drawPixel(x+1, y1-1, t.glint);
      }
    }
  }
  int yTop = yArr[0];
  for(int L=1; L<3; L++) if(yArr[L]<yTop) yTop=yArr[L];
  wavePrevTop[col] = (uint8_t)max(0, yTop);
}

// Dibuja ola completa como fondo (llamar ANTES de la UI)
void drawWaveFull() {
  if(!sysConfig.waveEnabled) return;
  WaveTheme t = getWaveTheme();
  for(int i = 0; i < WAVE_COLS; i++) drawWaveColFull(i, t);
  waveInitialized = true;
}

// --- Clipping helpers ---
static void wClipRect(int x, int y, int w, int h, uint16_t c) {
  int ye = y + h;
  if(y < waveSafeY1 && ye > y) {
    int ce = (ye < waveSafeY1) ? ye : waveSafeY1;
    tft.fillRect(x, y, w, ce - y, c);
  }
  if(ye > waveSafeY2) {
    int cs = (y > waveSafeY2) ? y : waveSafeY2;
    tft.fillRect(x, cs, w, ye - cs, c);
  }
}
static void wClipHL(int x, int y, int w, uint16_t c) {
  if(y < waveSafeY1 || y >= waveSafeY2) tft.drawFastHLine(x, y, w, c);
}
static void wClipPx(int x, int y, uint16_t c) {
  if(y < waveSafeY1 || y >= waveSafeY2) tft.drawPixel(x, y, c);
}

// Animacion continua: repinta ola clipeada al safe zone.
// Se llama CADA frame desde el loop. Solo toca pixeles fuera de la zona de menu.
void drawWave() {
  if(!sysConfig.waveEnabled || !isWaveScreen()) return;
  
  WaveTheme t = getWaveTheme();
  
  for(int i = 0; i < WAVE_COLS; i++) {
    int x = i * WAVE_COL_W;
    int yArr[3];
    for(int L = 0; L < 3; L++) yArr[L] = wY(L, x);
    
    int yTop = yArr[0];
    for(int L=1; L<3; L++) if(yArr[L]<yTop) yTop=yArr[L];
    
    // Borrar franja que ya no esta cubierta
    uint8_t prev = wavePrevTop[i];
    if(waveInitialized && prev < yTop)
      wClipRect(x, prev, WAVE_COL_W, yTop - prev, COL_BG);
    
    // Pintar 3 capas clipeadas
    for(int L = 0; L < 3; L++) {
      int y = yArr[L];
      if(y >= SCREEN_H) continue;
      wClipRect(x, y, WAVE_COL_W, SCREEN_H - y, t.fill[L]);
      wClipHL(x, y, WAVE_COL_W, t.crest[L]);
      if(y+1 < SCREEN_H) wClipHL(x, y+1, WAVE_COL_W, t.crest[L]);
    }
    
    // Espuma y reflejo
    int y1 = yArr[1];
    if(i > 0) {
      int yPrev = wY(1, (i-1)*WAVE_COL_W);
      if(y1 < yPrev - 1 && y1 < W_BASE[1]) {
        wClipPx(x, y1, t.foam);
        wClipPx(x+1, y1, t.foam);
        if((i & 3) == 0) {
          wClipPx(x, y1-1, t.glint);
          wClipPx(x+1, y1-1, t.glint);
        }
      }
    }
    
    wavePrevTop[i] = (uint8_t)max(0, yTop);
  }
  waveInitialized = true;
}

// ============================================================================
// SECCION 20: UI - BARRA DE ESTADO
// ============================================================================

void drawStatusBar() {
  tft.fillRect(0, 0, SCREEN_W, 18, COL_BG);
  
  tft.setTextSize(1);
  tft.setTextColor(COL_TEXT_SEC);
  tft.setCursor(5, 5);
  tft.print("CODE&PLAY");
  
  tft.drawFastHLine(75, 9, 165, COL_LINE);
  
  if(uiMode == UI_EDIT) {
    tft.fillRoundRect(245, 2, 30, 14, 3, COL_EDIT);
    tft.setTextColor(COL_BG);
    tft.setCursor(250, 5);
    tft.print("EDIT");
  }
  
  int batX = SCREEN_W - 40;
  tft.drawRect(batX + 15, 4, 20, 10, COL_TEXT_SEC);
  tft.fillRect(batX + 35, 6, 2, 6, COL_TEXT_SEC);
  
  int batW = map(batteryPct, 0, 100, 0, 18);
  uint16_t batCol = (batteryPct > 50) ? COL_SUCCESS : ((batteryPct > 20) ? COL_ACCENT : COL_DANGER);
  tft.fillRect(batX + 16, 5, batW, 8, batCol);
  
  tft.setTextColor(COL_TEXT_SEC);
  tft.setCursor(batX - 5, 5);
  tft.print(batteryPct);
  tft.print("%");
  
  tft.drawFastHLine(0, 17, SCREEN_W, COL_LINE);
}

// ============================================================================
// SECCION 20B: UI - FUNCIONES HELPER (CODIGO LIMPIO)
// ============================================================================

// Limpia pantalla y dibuja barra de estado (inicio comun de pantallas)
void initScreen() {
  tft.fillScreen(COL_BG);
  drawStatusBar();
}

// Limpia pantalla con color oscuro y dibuja barra de estado
void initScreenDark() {
  tft.fillScreen(COL_BG_DARK);
  drawStatusBar();
}

// Dibuja titulo de pantalla con formato estandar
void drawTitle(const char* title, int y = 25) {
  tft.setTextSize(2);
  tft.setTextColor(COL_TEXT);
  tft.setCursor(10, y);
  tft.print(title);
}

// Dibuja subtitulo o descripcion
void drawSubtitle(const char* text, int y) {
  tft.setTextSize(1);
  tft.setTextColor(COL_TEXT_SEC);
  tft.setCursor(10, y);
  tft.print(text);
}

// Dibuja item de menu generico con seleccion
void drawMenuItem(int x, int y, int w, int h, const char* text, bool selected, uint16_t color = COL_PANEL) {
  uint16_t bgCol = selected ? COL_ACCENT : color;
  uint16_t txtCol = selected ? COL_BG_DARK : COL_TEXT;
  
  tft.fillRoundRect(x, y, w, h, 4, bgCol);
  if(selected) {
    tft.drawRoundRect(x, y, w, h, 4, COL_TEXT);
  }
  
  tft.setTextSize(1);
  tft.setTextColor(txtCol);
  int textY = y + (h - 8) / 2;
  tft.setCursor(x + 8, textY);
  tft.print(text);
}

// Dibuja item de menu con icono de componente
void drawMenuItemWithIcon(int x, int y, int w, int h, const char* text, bool selected, ComponentType compType) {
  uint16_t bgCol = selected ? COL_ACCENT : COL_PANEL;
  uint16_t txtCol = selected ? COL_BG_DARK : COL_TEXT;
  
  tft.fillRoundRect(x, y, w, h, 4, bgCol);
  if(selected) {
    tft.drawRoundRect(x, y, w, h, 4, COL_TEXT);
  }
  
  drawIcon(x + 2, y + (h - 16) / 2, compType, selected);
  
  tft.setTextSize(1);
  tft.setTextColor(txtCol);
  int textY = y + (h - 8) / 2;
  tft.setCursor(x + 24, textY);
  tft.print(text);
}

// Dibuja campo editable con valor
void drawEditField(int x, int y, int w, const char* label, const char* value, bool selected, bool editing) {
  uint16_t bgCol = editing ? COL_EDIT : (selected ? COL_ACCENT : COL_PANEL);
  uint16_t txtCol = (selected || editing) ? COL_BG_DARK : COL_TEXT;
  
  tft.fillRoundRect(x, y, w, 24, 4, bgCol);
  if(selected && !editing) {
    tft.drawRoundRect(x, y, w, 24, 4, COL_TEXT);
  }
  
  tft.setTextSize(1);
  tft.setTextColor(txtCol);
  tft.setCursor(x + 5, y + 4);
  tft.print(label);
  
  tft.setCursor(x + 5, y + 14);
  tft.print(value);
}

// Dibuja campo editable con valor numerico
void drawEditFieldNum(int x, int y, int w, const char* label, int value, bool selected, bool editing) {
  char buf[16];
  snprintf(buf, sizeof(buf), "%d", value);
  drawEditField(x, y, w, label, buf, selected, editing);
}

// Dibuja barra de pie de pantalla con instrucciones
void drawFooter(const char* leftText, const char* rightText) {
  int footerY = SCREEN_H - 20;
  tft.fillRect(0, footerY, SCREEN_W, 20, COL_BG_DARK);
  tft.drawFastHLine(0, footerY, SCREEN_W, COL_LINE);
  
  tft.setTextSize(1);
  tft.setTextColor(COL_TEXT_SEC);
  
  if(leftText && leftText[0]) {
    tft.setCursor(5, footerY + 6);
    tft.print(leftText);
  }
  
  if(rightText && rightText[0]) {
    int len = strlen(rightText) * 6;
    tft.setCursor(SCREEN_W - len - 5, footerY + 6);
    tft.print(rightText);
  }
}

// Dibuja panel con borde
void drawPanel(int x, int y, int w, int h, uint16_t bgColor = COL_PANEL) {
  tft.fillRoundRect(x, y, w, h, 4, bgColor);
  tft.drawRoundRect(x, y, w, h, 4, COL_LINE);
}

// Dibuja confirmacion si/no
void drawConfirmDialog(const char* title, const char* message, bool yesSelected) {
  // Fondo semi-oscuro
  tft.fillRect(40, 70, 240, 100, COL_BG_DARK);
  tft.drawRect(40, 70, 240, 100, COL_ACCENT);
  
  // Titulo
  tft.setTextSize(1);
  tft.setTextColor(COL_ACCENT);
  tft.setCursor(50, 80);
  tft.print(title);
  
  // Mensaje
  tft.setTextColor(COL_TEXT);
  tft.setCursor(50, 100);
  tft.print(message);
  
  // Botones
  drawMenuItem(60, 130, 80, 25, "CANCELAR", !yesSelected, COL_PANEL);
  drawMenuItem(180, 130, 80, 25, "CONFIRMAR", yesSelected, COL_DANGER);
}

// ============================================================================
// SECCION 21: UI - ICONOS
// ============================================================================

// Icono de componente - Tamano estandar 20x16 - Estilo industrial/tecnico
void drawIcon(int x, int y, ComponentType type, bool inverted) {
  uint16_t fg = inverted ? COL_BG : COMP_COLORS[type];
  uint16_t dim = inverted ? COL_BG_DARK : COL_LINE;
  
  switch(type) {
    case COMP_LED:
      // LED estilo diodo - simbolo electronico profesional
      tft.drawTriangle(x + 6, y + 3, x + 6, y + 13, x + 14, y + 8, fg);
      tft.drawLine(x + 14, y + 3, x + 14, y + 13, fg);
      // Flechas de emision de luz
      tft.drawLine(x + 11, y + 2, x + 15, y, fg);
      tft.drawLine(x + 13, y + 4, x + 17, y + 2, fg);
      // Patas del componente
      tft.drawLine(x + 3, y + 8, x + 6, y + 8, dim);
      tft.drawLine(x + 14, y + 8, x + 17, y + 8, dim);
      break;
      
    case COMP_BUTTON:
      // Pulsador tactico con relieve - vista superior
      tft.drawRoundRect(x + 2, y + 2, 16, 12, 2, fg);
      tft.fillRoundRect(x + 5, y + 4, 10, 8, 1, fg);
      // Detalle central (boton)
      tft.fillCircle(x + 10, y + 8, 2, inverted ? fg : COL_BG);
      // Pines de conexion
      tft.fillRect(x + 4, y + 1, 2, 2, dim);
      tft.fillRect(x + 14, y + 1, 2, 2, dim);
      tft.fillRect(x + 4, y + 13, 2, 2, dim);
      tft.fillRect(x + 14, y + 13, 2, 2, dim);
      break;
      
    case COMP_HUMIDITY:
      // Sensor DHT estilizado - chip con gota
      tft.drawRoundRect(x + 3, y + 1, 14, 14, 2, fg);
      // Gota de agua interior
      tft.fillCircle(x + 10, y + 10, 3, fg);
      tft.fillTriangle(x + 10, y + 4, x + 7, y + 10, x + 13, y + 10, fg);
      // Pines inferiores
      tft.drawLine(x + 5, y + 15, x + 5, y + 16, dim);
      tft.drawLine(x + 10, y + 15, x + 10, y + 16, dim);
      tft.drawLine(x + 15, y + 15, x + 15, y + 16, dim);
      break;
      
    case COMP_BUZZER:
      // Buzzer con ondas de sonido - profesional
      tft.fillRoundRect(x + 2, y + 4, 8, 8, 1, fg);
      tft.fillTriangle(x + 10, y + 3, x + 10, y + 13, x + 14, y + 8, fg);
      // Ondas de sonido (3 arcos)
      tft.drawCircle(x + 15, y + 8, 2, fg);
      tft.drawCircle(x + 15, y + 8, 4, dim);
      tft.drawCircle(x + 15, y + 8, 6, dim);
      break;
      
    case COMP_MOTOR:
      // Motor DC con engranaje - estilo tecnico
      tft.drawCircle(x + 10, y + 8, 7, fg);
      tft.drawCircle(x + 10, y + 8, 5, fg);
      // Engranaje interno (6 dientes)
      for(int i = 0; i < 6; i++) {
        float angle = i * 60 * 0.0174533;
        int x1 = x + 10 + cos(angle) * 3;
        int y1 = y + 8 + sin(angle) * 3;
        int x2 = x + 10 + cos(angle) * 6;
        int y2 = y + 8 + sin(angle) * 6;
        tft.drawLine(x1, y1, x2, y2, fg);
      }
      tft.fillCircle(x + 10, y + 8, 2, fg);
      // Eje de salida
      tft.fillRect(x + 10, y, 2, 3, dim);
      break;
      
    case COMP_SERVO:
      // Servo con brazo - vista lateral profesional
      tft.fillRoundRect(x + 2, y + 5, 12, 8, 1, fg);
      tft.drawRoundRect(x + 2, y + 5, 12, 8, 1, fg);
      // Eje y brazo
      tft.fillCircle(x + 11, y + 9, 2, inverted ? fg : COL_BG);
      tft.drawLine(x + 11, y + 9, x + 18, y + 5, fg);
      tft.fillCircle(x + 18, y + 5, 1, fg);
      // Cables
      tft.drawLine(x + 4, y + 13, x + 4, y + 15, dim);
      tft.drawLine(x + 7, y + 13, x + 7, y + 15, COL_DANGER);
      tft.drawLine(x + 10, y + 13, x + 10, y + 15, COL_SUCCESS);
      break;
      
    case COMP_ULTRASONIC:
      // Sensor ultrasonico HC-SR04 - dos transductores + ondas
      tft.fillCircle(x + 5, y + 8, 4, fg);
      tft.fillCircle(x + 15, y + 8, 4, fg);
      // Placas de conexion
      tft.drawRect(x + 1, y + 4, 18, 8, fg);
      // Ondas ultrasonicas
      tft.drawLine(x + 5, y + 2, x + 5, y + 1, dim);
      tft.drawLine(x + 15, y + 2, x + 15, y + 1, dim);
      tft.drawLine(x + 3, y + 1, x + 7, y + 1, dim);
      tft.drawLine(x + 13, y + 1, x + 17, y + 1, dim);
      break;
      
    case COMP_PIR:
      // Sensor PIR - domo fresnel profesional
      // Domo superior
      tft.fillCircle(x + 10, y + 6, 5, fg);
      tft.fillRect(x + 5, y + 6, 10, 6, fg);
      // Base del sensor
      tft.fillRoundRect(x + 3, y + 10, 14, 5, 1, dim);
      // Lineas de fresnel
      tft.drawLine(x + 7, y + 4, x + 7, y + 8, inverted ? fg : COL_BG);
      tft.drawLine(x + 10, y + 3, x + 10, y + 8, inverted ? fg : COL_BG);
      tft.drawLine(x + 13, y + 4, x + 13, y + 8, inverted ? fg : COL_BG);
      // Ondas de deteccion
      tft.drawLine(x + 2, y + 2, x + 5, y + 5, dim);
      tft.drawLine(x + 18, y + 2, x + 15, y + 5, dim);
      break;
      
    default: break;
  }
}

// Icono grande para selector de componentes (32x24)
void drawIconLarge(int x, int y, ComponentType type, bool selected, bool configured) {
  uint16_t fg = selected ? COMP_COLORS[type] : (configured ? COMP_COLORS[type] : COL_TEXT_DIM);
  uint16_t dim = COL_LINE;
  
  // Escalar el icono (aproximadamente 1.5x)
  int cx = x + 16;  // Centro X
  int cy = y + 12;  // Centro Y
  
  switch(type) {
    case COMP_LED:
      // LED grande - simbolo diodo
      tft.fillTriangle(cx - 8, cy - 8, cx - 8, cy + 8, cx + 6, cy, fg);
      tft.drawLine(cx + 6, cy - 8, cx + 6, cy + 8, fg);
      tft.drawLine(cx + 8, cy - 6, cx + 14, cy - 10, fg);
      tft.drawLine(cx + 10, cy - 2, cx + 16, cy - 6, fg);
      break;
      
    case COMP_BUTTON:
      tft.drawRoundRect(cx - 12, cy - 8, 24, 16, 3, fg);
      tft.fillRoundRect(cx - 8, cy - 5, 16, 10, 2, fg);
      tft.fillCircle(cx, cy, 3, selected ? COL_BG : COL_PANEL);
      break;
      
    case COMP_HUMIDITY:
      tft.drawRoundRect(cx - 10, cy - 10, 20, 20, 3, fg);
      tft.fillCircle(cx, cy + 3, 5, fg);
      tft.fillTriangle(cx, cy - 6, cx - 5, cy + 3, cx + 5, cy + 3, fg);
      break;
      
    case COMP_BUZZER:
      tft.fillRoundRect(cx - 10, cy - 6, 12, 12, 2, fg);
      tft.fillTriangle(cx + 2, cy - 8, cx + 2, cy + 8, cx + 10, cy, fg);
      for(int i = 1; i <= 3; i++) {
        tft.drawCircle(cx + 12, cy, i * 3, i == 1 ? fg : dim);
      }
      break;
      
    case COMP_MOTOR:
      tft.drawCircle(cx, cy, 10, fg);
      tft.drawCircle(cx, cy, 7, fg);
      for(int i = 0; i < 6; i++) {
        float angle = i * 60 * 0.0174533;
        tft.drawLine(cx + cos(angle) * 4, cy + sin(angle) * 4,
                     cx + cos(angle) * 9, cy + sin(angle) * 9, fg);
      }
      tft.fillCircle(cx, cy, 3, fg);
      break;
      
    case COMP_SERVO:
      tft.fillRoundRect(cx - 10, cy - 5, 16, 12, 2, fg);
      tft.fillCircle(cx + 3, cy + 1, 3, selected ? COL_BG : COL_PANEL);
      tft.drawLine(cx + 3, cy + 1, cx + 14, cy - 5, fg);
      tft.fillCircle(cx + 14, cy - 5, 2, fg);
      break;
      
    case COMP_ULTRASONIC:
      tft.drawRect(cx - 14, cy - 6, 28, 12, fg);
      tft.fillCircle(cx - 7, cy, 5, fg);
      tft.fillCircle(cx + 7, cy, 5, fg);
      tft.drawLine(cx - 7, cy - 8, cx - 7, cy - 10, dim);
      tft.drawLine(cx + 7, cy - 8, cx + 7, cy - 10, dim);
      break;
      
    case COMP_PIR:
      tft.fillCircle(cx, cy - 2, 8, fg);
      tft.fillRect(cx - 8, cy - 2, 16, 10, fg);
      tft.fillRoundRect(cx - 10, cy + 4, 20, 6, 2, dim);
      tft.drawLine(cx - 4, cy - 6, cx - 4, cy + 2, selected ? COL_BG : COL_PANEL);
      tft.drawLine(cx, cy - 8, cx, cy + 2, selected ? COL_BG : COL_PANEL);
      tft.drawLine(cx + 4, cy - 6, cx + 4, cy + 2, selected ? COL_BG : COL_PANEL);
      break;
      
    default: break;
  }
  
  // Indicador de estado configurado (check pequeno)
  if(configured && !selected) {
    tft.fillCircle(x + 28, y + 2, 4, COL_SUCCESS);
    tft.drawLine(x + 26, y + 2, x + 28, y + 4, COL_BG);
    tft.drawLine(x + 28, y + 4, x + 31, y, COL_BG);
  }
}

void drawBlockIcon(int x, int y, BlockType type) {
  uint16_t col = BLOCK_COLORS[type];
  tft.fillRect(x, y, 4, 12, col);
}

// ============================================================================
// SECCION 21C: MENU CALIBRACION JOYSTICK
// ============================================================================

// Icono de joystick profesional (32x32)
void drawJoystickIcon(int x, int y, uint16_t col, bool animated) {
  // Base del joystick
  tft.fillRoundRect(x + 4, y + 22, 24, 8, 3, COL_LINE);
  tft.drawRoundRect(x + 4, y + 22, 24, 8, 3, col);
  
  // Stick
  tft.drawLine(x + 16, y + 22, x + 16, y + 10, col);
  tft.fillCircle(x + 16, y + 8, 5, col);
  
  // Flechas de direccion
  if(animated) {
    uint8_t frame = (millis() / 500) % 4;
    uint16_t arrowCol = COL_ACCENT;
    
    // Solo iluminar una flecha a la vez
    tft.fillTriangle(x + 16, y, x + 12, y + 5, x + 20, y + 5,
                     frame == 0 ? arrowCol : COL_TEXT_DIM);  // Arriba
    tft.fillTriangle(x + 28, y + 14, x + 23, y + 10, x + 23, y + 18,
                     frame == 1 ? arrowCol : COL_TEXT_DIM);  // Derecha
    tft.fillTriangle(x + 16, y + 28, x + 12, y + 23, x + 20, y + 23,
                     frame == 2 ? arrowCol : COL_TEXT_DIM);  // Abajo
    tft.fillTriangle(x + 4, y + 14, x + 9, y + 10, x + 9, y + 18,
                     frame == 3 ? arrowCol : COL_TEXT_DIM);  // Izquierda
  }
}

// Menu principal de joystick
void drawJoyMenu() {
  tft.fillRect(0, 18, SCREEN_W, SCREEN_H - 18, COL_BG_DARK);
  drawStatusBar();
  
  // Header
  tft.drawFastHLine(0, 19, SCREEN_W, COL_INFO);
  
  drawJoystickIcon(10, 22, COL_INFO, true);
  
  tft.setTextSize(2);
  tft.setTextColor(COL_TEXT);
  tft.setCursor(50, 26);
  tft.print("JOYSTICK");
  
  tft.setTextSize(1);
  tft.setTextColor(COL_TEXT_SEC);
  tft.setCursor(50, 44);
  tft.print("Calibracion y ajustes de control");
  
  // Estado de calibracion
  if(joyCal.magic == JOY_CAL_MAGIC) {
    tft.fillCircle(295, 35, 5, COL_SUCCESS);
    tft.setTextColor(COL_SUCCESS);
    tft.setCursor(250, 44);
    tft.print("CALIBRADO");
  } else {
    tft.fillCircle(295, 35, 5, COL_WARNING);
    tft.setTextColor(COL_WARNING);
    tft.setCursor(240, 44);
    tft.print("SIN CALIBRAR");
  }
  
  tft.drawFastHLine(10, 58, 300, COL_INFO);
  
  // Opciones del menu
  const char* items[] = {
    "CALIBRAR EJES",
    "SENSIBILIDAD",
    "VELOCIDAD",
    "PRUEBA EN VIVO",
    "RESTAURAR DEFAULTS"
  };
  const char* descs[] = {
    "Asignar direcciones del joystick",
    "Ajustar deadzone y umbral visual",
    "Repeat rate y delay por direccion",
    "Ver respuesta en tiempo real",
    "Volver a valores de fabrica"
  };
  const uint16_t colors[] = {COL_ACCENT, 0x07FF, COL_INFO, COL_SUCCESS, COL_WARNING};
  const int menuCount = 5;
  
  for(int i = 0; i < menuCount; i++) {
    int y = 62 + i * 32;
    bool sel = (joyMenuIdx == i);
    
    // Tarjeta compacta
    if(sel) {
      tft.fillRoundRect(10, y, 300, 28, 4, COL_PANEL_LIGHT);
      tft.drawRoundRect(10, y, 300, 28, 4, colors[i]);
      tft.fillRect(10, y, 4, 28, colors[i]);  // Barra lateral color
    } else {
      tft.fillRoundRect(10, y, 300, 28, 4, COL_PANEL);
      tft.drawRoundRect(10, y, 300, 28, 4, COL_LINE);
    }
    
    // Numero
    tft.fillCircle(26, y + 14, 7, sel ? colors[i] : COL_TEXT_DIM);
    tft.setTextSize(1);
    tft.setTextColor(sel ? COL_BG : COL_TEXT);
    tft.setCursor(23, y + 11);
    tft.print(i + 1);
    
    // Texto
    tft.setTextColor(sel ? colors[i] : COL_TEXT);
    tft.setCursor(40, y + 4);
    tft.print(items[i]);
    
    tft.setTextColor(COL_TEXT_DIM);
    tft.setCursor(40, y + 16);
    tft.print(descs[i]);
    
    // Flecha si seleccionado
    if(sel) {
      tft.fillTriangle(295, y + 9, 303, y + 14, 295, y + 19, colors[i]);
    }
  }
  
  // Footer
  int footerY = SCREEN_H - 18;
  tft.fillRect(0, footerY, SCREEN_W, 18, COL_BG);
  tft.drawFastHLine(0, footerY, SCREEN_W, COL_LINE);
  tft.setTextSize(1);
  tft.setTextColor(COL_TEXT_DIM);
  tft.setCursor(30, footerY + 5);
  tft.print("JOY");
  tft.setTextColor(COL_TEXT_SEC);
  tft.print(" Nav");
  tft.setCursor(100, footerY + 5);
  tft.setTextColor(COL_ACCENT);
  tft.print("A");
  tft.setTextColor(COL_TEXT_SEC);
  tft.print(" Seleccionar");
  tft.setCursor(220, footerY + 5);
  tft.setTextColor(COL_WARNING);
  tft.print("B");
  tft.setTextColor(COL_TEXT_SEC);
  tft.print(" Volver");
}

// Pantalla de calibracion de direcciones - ELEMENTOS FIJOS (1 vez)
void drawJoyCalibrateDirStatic() {
  tft.fillRect(0, 18, SCREEN_W, SCREEN_H - 18, COL_BG_DARK);
  drawStatusBar();
  
  tft.drawFastHLine(0, 19, SCREEN_W, COL_ACCENT);
  tft.setTextSize(2);
  tft.setTextColor(COL_TEXT);
  tft.setCursor(30, 24);
  tft.print("CALIBRAR DIRECCIONES");
  tft.drawFastHLine(10, 56, 300, COL_ACCENT);
  
  // Cruz fija del joystick
  const int cx = 160, cy = 130;
  tft.drawLine(cx - 40, cy, cx + 40, cy, COL_LINE);
  tft.drawLine(cx, cy - 40, cx, cy + 40, COL_LINE);
  tft.drawCircle(cx, cy, 40, COL_LINE);
  tft.drawCircle(cx, cy, 20, COL_LINE);
  
  // Flechas de direccion decorativas
  tft.setTextSize(1);
  tft.setTextColor(COL_TEXT_DIM);
  tft.setCursor(cx - 6, cy - 48);
  tft.print("ARR");
  tft.setCursor(cx - 6, cy + 44);
  tft.print("ABJ");
  tft.setCursor(cx - 52, cy - 3);
  tft.print("IZQ");
  tft.setCursor(cx + 44, cy - 3);
  tft.print("DER");
  
  // Labels de pasos base
  tft.setTextColor(COL_TEXT_DIM);
  tft.setCursor(10, 225);
  tft.print("RAW X:       Y:       CX:       CY:");
  
  // Resetear tracking
  joyCalDirPrevStep = 255;
  joyCalDirPrevCapturing = false;
  joyCalDirPrevDotX = -1;
  joyCalDirPrevDotY = -1;
}

// Pantalla de calibracion de direcciones - ACTUALIZACION PARCIAL
void drawJoyCalibrateDir() {
  const char* dirNames[] = {"ARRIBA", "ABAJO", "IZQUIERDA", "DERECHA"};
  const uint16_t dirColors[] = {COL_SUCCESS, COL_DANGER, COL_INFO, COL_WARNING};
  
  int16_t rawX = analogRead(JOY_X);
  int16_t rawY = analogRead(JOY_Y);
  
  const int cx = 160, cy = 130;
  
  // --- PUNTO DEL JOYSTICK (borrado parcial) ---
  if(joyCalDirPrevDotX >= 0) {
    tft.fillCircle(joyCalDirPrevDotX, joyCalDirPrevDotY, 7, COL_BG_DARK);
    if(abs(joyCalDirPrevDotY - cy) < 7)
      tft.drawLine(joyCalDirPrevDotX - 7, cy, joyCalDirPrevDotX + 7, cy, COL_LINE);
    if(abs(joyCalDirPrevDotX - cx) < 7)
      tft.drawLine(cx, joyCalDirPrevDotY - 7, cx, joyCalDirPrevDotY + 7, COL_LINE);
  }
  int dotX = cx + map(rawX - joyCenterX, -2048, 2048, -35, 35);
  int dotY = cy + map(rawY - joyCenterY, -2048, 2048, -35, 35);
  dotX = constrain(dotX, cx - 38, cx + 38);
  dotY = constrain(dotY, cy - 38, cy + 38);
  
  // Color del punto segun magnitud
  int16_t mag = max(abs(rawX - joyCenterX), abs(rawY - joyCenterY));
  uint16_t dotCol = (mag > 400) ? COL_SUCCESS : ((mag > 200) ? COL_WARNING : COL_ACCENT);
  tft.fillCircle(dotX, dotY, 5, dotCol);
  tft.drawCircle(dotX, dotY, 5, COL_TEXT);
  joyCalDirPrevDotX = dotX;
  joyCalDirPrevDotY = dotY;
  
  // --- INSTRUCCIONES (solo redibujar si cambiaron) ---
  bool stepChanged = (joyCalStep != joyCalDirPrevStep || joyCalCapturing != joyCalDirPrevCapturing);
  
  if(stepChanged) {
    // Borrar zona de instrucciones
    tft.fillRect(10, 58, 300, 35, COL_BG_DARK);
    
    if(joyCalStep < 4) {
      tft.setTextSize(1);
      tft.setTextColor(dirColors[joyCalStep]);
      tft.setCursor(30, 60);
      tft.print("Paso ");
      tft.print(joyCalStep + 1);
      tft.print("/4: Mueve el joystick hacia ");
      tft.setTextColor(COL_TEXT);
      tft.print(dirNames[joyCalStep]);
      
      if(!joyCalCapturing) {
        // Animacion pulsante para llamar la atencion
        uint8_t pulse = (millis() / 400) % 2;
        tft.setTextColor(pulse ? COL_ACCENT : COL_TEXT_SEC);
        tft.setCursor(30, 75);
        tft.print("> Mueve y presiona A para capturar");
      } else {
        tft.fillRoundRect(30, 73, 260, 14, 3, COL_SUCCESS);
        tft.setTextColor(COL_BG);
        tft.setCursor(55, 76);
        tft.print("CAPTURADO! Presiona A para siguiente");
      }
    } else {
      tft.setTextColor(COL_SUCCESS);
      tft.setCursor(70, 65);
      tft.setTextSize(2);
      tft.print("CALIBRACION LISTA");
      tft.setTextSize(1);
      tft.setTextColor(COL_TEXT);
      tft.setCursor(40, 80);
      tft.print("A = Guardar     B = Cancelar");
    }
    
    // Redibujar tarjetas de pasos
    tft.fillRect(10, 173, 310, 48, COL_BG_DARK);
    for(int i = 0; i < 4; i++) {
      int bx = 20 + i * 75;
      int by = 175;
      bool done = (i < joyCalStep);
      bool current = (i == joyCalStep);
      bool captured = (current && joyCalCapturing);
      
      uint16_t bgCol = done ? COL_PANEL_LIGHT : (current ? COL_PANEL_LIGHT : COL_PANEL);
      tft.fillRoundRect(bx, by, 70, 40, 4, bgCol);
      uint16_t borderCol = done ? COL_SUCCESS : (current ? dirColors[i] : COL_LINE);
      tft.drawRoundRect(bx, by, 70, 40, 4, borderCol);
      
      // Barra de progreso dentro de la tarjeta si es la actual
      if(current && !done) {
        tft.fillRect(bx + 2, by + 35, 66, 3, COL_BG);
        int progW = captured ? 66 : 0;
        tft.fillRect(bx + 2, by + 35, progW, 3, dirColors[i]);
      }
      
      // Checkmark si completado
      if(done) {
        tft.fillCircle(bx + 58, by + 8, 6, COL_SUCCESS);
        tft.setTextColor(COL_BG);
        tft.setCursor(bx + 55, by + 5);
        tft.print("OK");
      }
      
      tft.setTextSize(1);
      tft.setTextColor(done ? COL_SUCCESS : (current ? dirColors[i] : COL_TEXT_DIM));
      tft.setCursor(bx + 5, by + 8);
      tft.print(dirNames[i]);
      
      tft.setTextColor(captured ? COL_SUCCESS : COL_TEXT_DIM);
      tft.setCursor(bx + 5, by + 22);
      tft.print(done ? "Listo" : (captured ? "OK!" : "---"));
    }
    
    joyCalDirPrevStep = joyCalStep;
    joyCalDirPrevCapturing = joyCalCapturing;
  }
  
  // --- ANIMACION PULSANTE (solo si esperando captura, sin borrar todo) ---
  if(joyCalStep < 4 && !joyCalCapturing && !stepChanged) {
    uint8_t pulse = (millis() / 400) % 2;
    tft.fillRect(30, 73, 260, 14, COL_BG_DARK);
    tft.setTextSize(1);
    tft.setTextColor(pulse ? COL_ACCENT : COL_TEXT_SEC);
    tft.setCursor(30, 75);
    tft.print("> Mueve y presiona A para capturar");
  }
  
  // --- VALORES RAW (solo numeros, borrado parcial) ---
  tft.fillRect(52, 223, 268, 10, COL_BG_DARK);
  tft.setTextSize(1);
  tft.setTextColor(COL_TEXT_DIM);
  tft.setCursor(52, 225);
  tft.print(rawX);
  tft.setCursor(120, 225);
  tft.print(rawY);
  tft.setCursor(195, 225);
  tft.print(joyCenterX);
  tft.setCursor(270, 225);
  tft.print(joyCenterY);
}

// Pantalla de ajuste de velocidad
void drawJoyAdjustSpeed() {
  tft.fillRect(0, 18, SCREEN_W, SCREEN_H - 18, COL_BG_DARK);
  drawStatusBar();
  
  tft.drawFastHLine(0, 19, SCREEN_W, COL_INFO);
  tft.setTextSize(2);
  tft.setTextColor(COL_TEXT);
  tft.setCursor(40, 24);
  tft.print("AJUSTAR VELOCIDAD");
  
  tft.drawFastHLine(10, 46, 300, COL_INFO);
  
  const char* fields[] = {
    "Umbral activacion",
    "Deadzone Arriba",
    "Deadzone Abajo",
    "Deadzone Izquierda",
    "Deadzone Derecha",
    "Repeat Arriba",
    "Repeat Abajo",
    "Repeat Izquierda",
    "Repeat Derecha",
    "Delay inicial"
  };
  
  int16_t* values[] = {
    &joyCalTemp.threshold,
    &joyCalTemp.deadzoneUp,
    &joyCalTemp.deadzoneDown,
    &joyCalTemp.deadzoneLeft,
    &joyCalTemp.deadzoneRight,
    &joyCalTemp.repeatUp,
    &joyCalTemp.repeatDown,
    &joyCalTemp.repeatLeft,
    &joyCalTemp.repeatRight,
    &joyCalTemp.initialDelay
  };
  
  const int fieldCount = 10;
  const int maxVisible = 6;
  int scrollOffset = 0;
  if(joyAdjustField >= maxVisible) scrollOffset = joyAdjustField - maxVisible + 1;
  
  for(int vi = 0; vi < maxVisible && (vi + scrollOffset) < fieldCount; vi++) {
    int i = vi + scrollOffset;
    int y = 52 + vi * 28;
    bool sel = (joyAdjustField == i);
    bool editing = (sel && inEditMode);
    
    uint16_t bgCol = editing ? COL_EDIT : (sel ? COL_PANEL_LIGHT : COL_PANEL);
    tft.fillRoundRect(10, y, 300, 24, 4, bgCol);
    
    if(sel) {
      tft.drawRoundRect(10, y, 300, 24, 4, editing ? COL_EDIT : COL_INFO);
    } else {
      tft.drawRoundRect(10, y, 300, 24, 4, COL_LINE);
    }
    
    // Nombre del campo
    tft.setTextSize(1);
    tft.setTextColor(sel ? COL_INFO : COL_TEXT);
    tft.setCursor(18, y + 8);
    tft.print(fields[i]);
    
    // Valor
    tft.setTextColor(editing ? COL_BG : COL_TEXT);
    tft.setCursor(220, y + 8);
    tft.print(*values[i]);
    
    // Unidad
    tft.setTextColor(COL_TEXT_DIM);
    if(i >= 5) tft.print("ms");
    
    // Flechas si seleccionado y editando
    if(editing) {
      tft.fillTriangle(205, y + 12, 210, y + 7, 215, y + 12, COL_TEXT);
      tft.fillTriangle(285, y + 12, 290, y + 17, 295, y + 12, COL_TEXT);
    }
  }
  
  // Scrollbar
  if(fieldCount > maxVisible) {
    int sbH = maxVisible * 28;
    int thumbH = sbH * maxVisible / fieldCount;
    int thumbY = 52 + (sbH - thumbH) * scrollOffset / (fieldCount - maxVisible);
    tft.drawRect(312, 52, 4, sbH, COL_LINE);
    tft.fillRect(312, thumbY, 4, thumbH, COL_INFO);
  }
  
  // Footer
  tft.drawFastHLine(10, 222, 300, COL_LINE);
  tft.setTextSize(1);
  tft.setTextColor(COL_TEXT_DIM);
  tft.setCursor(15, 228);
  if(inEditMode) {
    tft.setTextColor(COL_EDIT);
    tft.print("EDITANDO");
    tft.setTextColor(COL_TEXT_SEC);
    tft.print(" IZQ/DER cambiar valor  A confirmar");
  } else {
    tft.print("ARR/ABJ Nav  A Editar  B Volver");
  }
}

// Pantalla de prueba en vivo - REDIBUJADO PARCIAL (sin parpadeo)
void drawJoyTestLiveStatic() {
  // Solo se llama 1 vez al entrar - dibuja elementos fijos
  tft.fillRect(0, 18, SCREEN_W, SCREEN_H - 18, COL_BG_DARK);
  drawStatusBar();
  
  tft.drawFastHLine(0, 19, SCREEN_W, COL_SUCCESS);
  tft.setTextSize(2);
  tft.setTextColor(COL_TEXT);
  tft.setCursor(50, 24);
  tft.print("PRUEBA EN VIVO");
  tft.drawFastHLine(10, 44, 300, COL_SUCCESS);
  
  // Cruz fija
  const int cx = 100, cy = 130, radius = 60;
  tft.drawCircle(cx, cy, radius, COL_LINE);
  tft.drawCircle(cx, cy, radius / 2, COL_LINE);
  tft.drawLine(cx - radius, cy, cx + radius, cy, COL_LINE);
  tft.drawLine(cx, cy - radius, cx, cy + radius, COL_LINE);
  
  // Labels fijos del panel derecho
  int barX = 190;
  tft.setTextSize(1);
  tft.setTextColor(COL_TEXT_SEC);
  tft.setCursor(barX, 55);
  tft.print("EJE X:");
  tft.setCursor(barX, 90);
  tft.print("EJE Y:");
  
  // Config fija - mostrar configuracion de ejes
  tft.setTextColor(COL_TEXT_DIM);
  tft.setCursor(barX, 212);
  tft.print("LogX:raw");
  tft.print(joyCal.axisX == 0 ? "X" : "Y");
  tft.print(joyCal.invertX ? " INV" : "");
  tft.print(" LogY:raw");
  tft.print(joyCal.axisY == 0 ? "X" : "Y");
  tft.print(joyCal.invertY ? " INV" : "");
  
  // Footer fijo
  tft.setTextColor(COL_TEXT_SEC);
  tft.setCursor(50, 230);
  tft.print("Mueve el joystick.  B para volver.");
  
  // Caja de direccion fija (borde)
  tft.drawRoundRect(barX, 125, 110, 30, 4, COL_LINE);
}

void drawJoyTestLive() {
  // Usar los valores ya procesados por readInputs() (con EMA + dead zone + threshold)
  // Esto garantiza que la pantalla de diagnostico muestra EXACTAMENTE lo que el sistema ve
  int16_t dX = input.joyX;
  int16_t dY = input.joyY;
  int16_t absDX = abs(dX);
  int16_t absDY = abs(dY);
  
  // Lectura raw para mostrar en diagnostico
  int16_t rawX = analogRead(JOY_X);
  int16_t rawY = analogRead(JOY_Y);
  
  const int cx = 100, cy = 130, radius = 60;
  int barX = 190, barW = 100, barH = 12;
  
  // --- BORRAR punto anterior (restaurar fondo) ---
  if(prevDotX >= 0) {
    tft.fillCircle(prevDotX, prevDotY, 8, COL_BG_DARK);
    // Redibujar las lineas de la cruz que el punto pudo haber tapado
    if(abs(prevDotY - cy) < 8) tft.drawLine(prevDotX - 8, cy, prevDotX + 8, cy, COL_LINE);
    if(abs(prevDotX - cx) < 8) tft.drawLine(cx, prevDotY - 8, cx, prevDotY + 8, COL_LINE);
  }
  
  // --- DIBUJAR nuevo punto ---
  int dotX = cx + map(dX, -2048, 2048, -radius + 5, radius - 5);
  int dotY = cy + map(dY, -2048, 2048, -radius + 5, radius - 5);
  dotX = constrain(dotX, cx - radius + 3, cx + radius - 3);
  dotY = constrain(dotY, cy - radius + 3, cy + radius - 3);
  
  // Linea sutil desde centro al punto
  tft.drawLine(cx, cy, dotX, dotY, COL_ACCENT_DIM);
  // Borra la linea anterior si el punto se movio
  if(prevDotX >= 0 && (prevDotX != dotX || prevDotY != dotY)) {
    // Redibujar cruz sobre la linea anterior
    tft.drawLine(cx - radius, cy, cx + radius, cy, COL_LINE);
    tft.drawLine(cx, cy - radius, cx, cy + radius, COL_LINE);
    tft.drawLine(cx, cy, dotX, dotY, COL_ACCENT_DIM);
  }
  
  tft.fillCircle(dotX, dotY, 5, COL_ACCENT);
  tft.drawCircle(dotX, dotY, 5, COL_TEXT);
  
  prevDotX = dotX;
  prevDotY = dotY;
  
  // --- LABELS DIRECCION (usar dpad.current del sistema real) ---
  bool up = (dpad.current == DPAD_UP);
  bool dn = (dpad.current == DPAD_DOWN);
  bool lt = (dpad.current == DPAD_LEFT);
  bool rt = (dpad.current == DPAD_RIGHT);
  DPadDir curDir = dpad.current;
  if(up) curDir = DPAD_UP;
  else if(dn) curDir = DPAD_DOWN;
  else if(lt) curDir = DPAD_LEFT;
  else if(rt) curDir = DPAD_RIGHT;
  
  if(curDir != prevDetectedDir) {
    tft.setTextSize(1);
    tft.fillRect(cx - 9, cy - radius - 14, 24, 10, COL_BG_DARK);
    tft.setTextColor(up ? COL_SUCCESS : COL_TEXT_DIM);
    tft.setCursor(cx - 6, cy - radius - 12);
    tft.print("ARR");
    
    tft.fillRect(cx - 9, cy + radius + 3, 24, 10, COL_BG_DARK);
    tft.setTextColor(dn ? COL_SUCCESS : COL_TEXT_DIM);
    tft.setCursor(cx - 6, cy + radius + 5);
    tft.print("ABJ");
    
    tft.fillRect(cx - radius - 20, cy - 5, 24, 10, COL_BG_DARK);
    tft.setTextColor(lt ? COL_SUCCESS : COL_TEXT_DIM);
    tft.setCursor(cx - radius - 18, cy - 3);
    tft.print("IZQ");
    
    tft.fillRect(cx + radius + 3, cy - 5, 24, 10, COL_BG_DARK);
    tft.setTextColor(rt ? COL_SUCCESS : COL_TEXT_DIM);
    tft.setCursor(cx + radius + 5, cy - 3);
    tft.print("DER");
    
    // Direccion grande (redibujar caja)
    tft.fillRoundRect(barX + 1, 126, 108, 28, 3, COL_PANEL);
    tft.setTextSize(2);
    tft.setCursor(barX + 10, 130);
    if(up)       { tft.setTextColor(COL_SUCCESS); tft.print("ARRIBA"); }
    else if(dn)  { tft.setTextColor(COL_DANGER);  tft.print("ABAJO"); }
    else if(lt)  { tft.setTextColor(COL_INFO);    tft.print("IZQUI."); }
    else if(rt)  { tft.setTextColor(COL_WARNING); tft.print("DERECHA"); }
    else         { tft.setTextColor(COL_TEXT_DIM); tft.print("CENTRO"); }
    
    prevDetectedDir = curDir;
  }
  
  // --- BARRAS (siempre redibujar, son rapidas) ---
  // Valor X numerico
  tft.fillRect(barX + 40, 53, 60, 10, COL_BG_DARK);
  tft.setTextSize(1);
  tft.setTextColor(COL_TEXT);
  tft.setCursor(barX + 42, 55);
  tft.print(dX);
  
  // Barra X
  tft.fillRoundRect(barX, 67, barW, barH, 2, COL_PANEL);
  if(absDX > 0) {
    int xBar = map(absDX, 0, 2048, 0, barW);
    tft.fillRoundRect(barX, 67, xBar, barH, 2, dX < 0 ? COL_INFO : COL_WARNING);
  }
  
  // Valor Y numerico
  tft.fillRect(barX + 40, 88, 60, 10, COL_BG_DARK);
  tft.setTextColor(COL_TEXT);
  tft.setCursor(barX + 42, 90);
  tft.print(dY);
  
  // Barra Y
  tft.fillRoundRect(barX, 102, barW, barH, 2, COL_PANEL);
  if(absDY > 0) {
    int yBar = map(absDY, 0, 2048, 0, barW);
    tft.fillRoundRect(barX, 102, yBar, barH, 2, dY < 0 ? COL_SUCCESS : COL_DANGER);
  }
  
  // --- DIAGNOSTICO VISUAL COMPLETO ---
  tft.fillRect(barX, 158, 120, 55, COL_BG_DARK);
  tft.setTextColor(COL_TEXT_DIM);
  tft.setTextSize(1);
  
  // RAW
  tft.setCursor(barX, 160);
  tft.print("RAW:");
  tft.print(rawX);
  tft.print(",");
  tft.print(rawY);
  
  // Centro
  tft.setCursor(barX, 172);
  tft.print("CTR:");
  tft.print(joyCenterX);
  tft.print(",");
  tft.print(joyCenterY);
  
  // Dead zones dinamicas
  tft.setCursor(barX, 184);
  tft.print("DZ:");
  tft.print(dynamicDeadX);
  tft.print("/");
  tft.print(dynamicDeadY);
  
  // Evento detectado
  tft.setCursor(barX, 196);
  tft.setTextColor(dpad.triggered ? COL_SUCCESS : COL_TEXT_DIM);
  tft.print("EVT:");
  tft.print(dpad.triggered ? "SI" : "NO");
  tft.setTextColor(COL_TEXT_DIM);
  tft.print(" H:");
  tft.print(dpad.held ? "1" : "0");
  
  prevDX = dX;
  prevDY = dY;
}

// ============================================================================
// SECCION 21D: PANTALLA DE SENSIBILIDAD INTERACTIVA
// ============================================================================

// Elementos fijos (se dibuja 1 vez)
void drawJoySensitivityStatic() {
  tft.fillRect(0, 18, SCREEN_W, SCREEN_H - 18, COL_BG_DARK);
  drawStatusBar();
  
  tft.drawFastHLine(0, 19, SCREEN_W, 0x07FF);  // Cyan
  tft.setTextSize(2);
  tft.setTextColor(COL_TEXT);
  tft.setCursor(20, 24);
  tft.print("SENSIBILIDAD");
  tft.drawFastHLine(10, 44, 300, 0x07FF);
  
  // --- Panel izquierdo: Visualizador del joystick ---
  // Marco del visualizador
  tft.drawRoundRect(8, 48, 145, 145, 4, COL_LINE);
  
  // Cruz central
  const int cx = 80, cy = 120;
  const int r = 60;
  tft.drawLine(cx - r, cy, cx + r, cy, COL_LINE);
  tft.drawLine(cx, cy - r, cx, cy + r, COL_LINE);
  tft.drawCircle(cx, cy, r, COL_LINE);
  
  // --- Panel derecho: Info fija ---
  tft.setTextSize(1);
  tft.setTextColor(COL_TEXT_SEC);
  tft.setCursor(165, 50);
  tft.print("MODO:");
  
  tft.setCursor(165, 100);
  tft.print("RAW X:");
  tft.setCursor(165, 112);
  tft.print("RAW Y:");
  tft.setCursor(165, 128);
  tft.print("DELTA:");
  
  // Barras fijas
  tft.setCursor(165, 148);
  tft.print("Barra X:");
  tft.drawRoundRect(165, 158, 145, 10, 2, COL_LINE);
  tft.setCursor(165, 172);
  tft.print("Barra Y:");
  tft.drawRoundRect(165, 182, 145, 10, 2, COL_LINE);
  
  // Footer
  tft.drawFastHLine(0, 222, SCREEN_W, COL_LINE);
  tft.setTextSize(1);
  tft.setTextColor(COL_TEXT_DIM);
  tft.setCursor(10, 226);
  tft.print("IZQ/DER Ajustar");
  tft.setCursor(120, 226);
  tft.print("A Modo sig.");
  tft.setCursor(215, 226);
  tft.print("B Guardar+Salir");
  
  // Reset tracking
  joySensPrevBarX = -1;
  joySensPrevBarY = -1;
  joySensPrevRawX = -1;
  joySensPrevRawY = -1;
  joySensPrevMode = 255;
  joySensPrevDetected = false;
}

// Actualizacion parcial (cada frame, sin parpadeo)
void drawJoySensitivityDynamic() {
  const int cx = 80, cy = 120, r = 60;
  int16_t rawX = analogRead(JOY_X);
  int16_t rawY = analogRead(JOY_Y);
  
  // Aplicar filtro EMA igual que readInputs
  float tempEmaX = JOY_EMA_ALPHA * (float)rawX + (1.0f - JOY_EMA_ALPHA) * emaX;
  float tempEmaY = JOY_EMA_ALPHA * (float)rawY + (1.0f - JOY_EMA_ALPHA) * emaY;
  int16_t fX = (int16_t)tempEmaX;
  int16_t fY = (int16_t)tempEmaY;
  
  // Mapeo logico
  int16_t logX = (joyCal.axisX == 0) ? fX : fY;
  int16_t logY = (joyCal.axisY == 0) ? fX : fY;
  int16_t logCX = (joyCal.axisX == 0) ? joyCenterX : joyCenterY;
  int16_t logCY = (joyCal.axisY == 0) ? joyCenterX : joyCenterY;
  int16_t dX = logX - logCX;
  int16_t dY = logY - logCY;
  if(joyCal.invertX) dX = -dX;
  if(joyCal.invertY) dY = -dY;
  
  // Escalado X
  if(dX != 0) dX = constrain((int32_t)dX * 3, -2000, 2000);
  
  int16_t absDX = abs(dX);
  int16_t absDY = abs(dY);
  
  // Deadzone y threshold actuales (lo que el usuario esta ajustando)
  bool pastDZ_X = (absDX >= joySensTempDZ);
  bool pastDZ_Y = (absDY >= joySensTempDZ);
  bool pastTH_X = (absDX >= joySensTempTH);
  bool pastTH_Y = (absDY >= joySensTempTH);
  bool detected = pastTH_X || pastTH_Y;
  
  // --- PUNTO DEL JOYSTICK (borrado parcial) ---
  if(joySensPrevBarX >= 0) {
    tft.fillCircle(joySensPrevBarX, joySensPrevBarY, 7, COL_BG_DARK);
    if(abs(joySensPrevBarY - cy) < 7)
      tft.drawLine(joySensPrevBarX - 7, cy, joySensPrevBarX + 7, cy, COL_LINE);
    if(abs(joySensPrevBarX - cx) < 7)
      tft.drawLine(cx, joySensPrevBarY - 7, cx, joySensPrevBarY + 7, COL_LINE);
  }
  
  int dotX = cx + map(dX, -2000, 2000, -(r-5), r-5);
  int dotY = cy + map(dY, -2000, 2000, -(r-5), r-5);
  dotX = constrain(dotX, cx - r + 3, cx + r - 3);
  dotY = constrain(dotY, cy - r + 3, cy + r - 3);
  
  // Dibujar anillos de deadzone y threshold dentro del circulo
  int dzRadius = map(joySensTempDZ, 0, 2000, 0, r);
  int thRadius = map(joySensTempTH, 0, 2000, 0, r);
  
  // Borrar anillos anteriores
  tft.drawCircle(cx, cy, map(joySensPrevRawX >= 0 ? joySensTempDZ : 0, 0, 2000, 0, r), COL_BG_DARK);
  tft.drawCircle(cx, cy, map(joySensPrevRawX >= 0 ? joySensTempTH : 0, 0, 2000, 0, r), COL_BG_DARK);
  
  // Redibujar cruz
  tft.drawLine(cx - r, cy, cx + r, cy, COL_LINE);
  tft.drawLine(cx, cy - r, cx, cy + r, COL_LINE);
  
  // Dibujar anillos con colores segun modo
  uint16_t dzCol = (joySensMode == 0) ? COL_WARNING : COL_TEXT_DIM;
  uint16_t thCol = (joySensMode == 1) ? 0x07FF : COL_TEXT_DIM;
  if(dzRadius > 2 && dzRadius < r) tft.drawCircle(cx, cy, dzRadius, dzCol);
  if(thRadius > 2 && thRadius < r) tft.drawCircle(cx, cy, thRadius, thCol);
  
  // Color del punto segun deteccion
  uint16_t ptCol = detected ? COL_SUCCESS : (pastDZ_X || pastDZ_Y ? COL_WARNING : COL_DANGER);
  tft.fillCircle(dotX, dotY, 5, ptCol);
  tft.drawCircle(dotX, dotY, 5, COL_TEXT);
  joySensPrevBarX = dotX;
  joySensPrevBarY = dotY;
  
  // --- MODO ACTUAL (solo si cambio) ---
  if(joySensMode != joySensPrevMode) {
    tft.fillRect(165, 58, 150, 38, COL_BG_DARK);
    tft.setTextSize(2);
    if(joySensMode == 0) {
      tft.setTextColor(COL_WARNING);
      tft.setCursor(165, 60);
      tft.print("DEADZONE");
      tft.setTextSize(1);
      tft.setTextColor(COL_TEXT_SEC);
      tft.setCursor(165, 80);
      tft.print("Zona muerta central");
    } else if(joySensMode == 1) {
      tft.setTextColor(0x07FF);
      tft.setCursor(165, 60);
      tft.print("THRESHOLD");
      tft.setTextSize(1);
      tft.setTextColor(COL_TEXT_SEC);
      tft.setCursor(165, 80);
      tft.print("Umbral de activacion");
    } else {
      tft.setTextColor(COL_SUCCESS);
      tft.setCursor(165, 60);
      tft.print("RESULTADO");
      tft.setTextSize(1);
      tft.setTextColor(COL_TEXT_SEC);
      tft.setCursor(165, 80);
      tft.print("Prueba el ajuste final");
    }
    joySensPrevMode = joySensMode;
  }
  
  // --- VALORES NUMERICOS (borrado parcial) ---
  tft.fillRect(210, 98, 100, 38, COL_BG_DARK);
  tft.setTextSize(1);
  tft.setTextColor(COL_TEXT);
  tft.setCursor(210, 100);
  tft.print(rawX);
  tft.setCursor(210, 112);
  tft.print(rawY);
  tft.setCursor(210, 128);
  tft.print(dX);
  tft.print(",");
  tft.print(dY);
  joySensPrevRawX = rawX;
  joySensPrevRawY = rawY;
  
  // --- BARRAS DE INTENSIDAD ---
  // Barra X
  tft.fillRect(166, 159, 143, 8, COL_PANEL);
  if(absDX > 0) {
    int bw = map(min(absDX, (int16_t)2000), 0, 2000, 0, 143);
    uint16_t bc = pastTH_X ? COL_SUCCESS : (pastDZ_X ? COL_WARNING : COL_DANGER);
    tft.fillRect(166, 159, bw, 8, bc);
  }
  // Marcador deadzone
  int dzMarkX = 166 + map(min(joySensTempDZ, (int16_t)2000), 0, 2000, 0, 143);
  tft.drawFastVLine(dzMarkX, 157, 12, COL_WARNING);
  // Marcador threshold
  int thMarkX = 166 + map(min(joySensTempTH, (int16_t)2000), 0, 2000, 0, 143);
  tft.drawFastVLine(thMarkX, 157, 12, 0x07FF);
  
  // Barra Y
  tft.fillRect(166, 183, 143, 8, COL_PANEL);
  if(absDY > 0) {
    int bw = map(min(absDY, (int16_t)2000), 0, 2000, 0, 143);
    uint16_t bc = pastTH_Y ? COL_SUCCESS : (pastDZ_Y ? COL_WARNING : COL_DANGER);
    tft.fillRect(166, 183, bw, 8, bc);
  }
  int dzMarkY = 166 + map(min(joySensTempDZ, (int16_t)2000), 0, 2000, 0, 143);
  tft.drawFastVLine(dzMarkY, 181, 12, COL_WARNING);
  int thMarkY = 166 + map(min(joySensTempTH, (int16_t)2000), 0, 2000, 0, 143);
  tft.drawFastVLine(thMarkY, 181, 12, 0x07FF);
  
  // --- INDICADOR GRANDE DE DETECCION (solo si cambio) ---
  if(detected != joySensPrevDetected) {
    tft.fillRoundRect(165, 196, 145, 22, 4, detected ? COL_SUCCESS : COL_PANEL);
    tft.drawRoundRect(165, 196, 145, 22, 4, detected ? COL_SUCCESS : COL_LINE);
    tft.setTextSize(2);
    tft.setCursor(175, 199);
    if(detected) {
      tft.setTextColor(COL_BG);
      tft.print("DETECTADO!");
    } else {
      tft.setTextColor(COL_TEXT_DIM);
      tft.print("EN REPOSO");
    }
    joySensPrevDetected = detected;
  }
  
  // --- VALOR DEL PARAMETRO ACTUAL (zona inferior izquierda) ---
  tft.fillRect(10, 196, 148, 22, COL_BG_DARK);
  tft.setTextSize(1);
  if(joySensMode == 0) {
    tft.setTextColor(COL_WARNING);
    tft.setCursor(12, 198);
    tft.print("Deadzone: ");
    tft.setTextSize(2);
    tft.print(joySensTempDZ);
  } else if(joySensMode == 1) {
    tft.setTextColor(0x07FF);
    tft.setCursor(12, 198);
    tft.print("Threshold: ");
    tft.setTextSize(2);
    tft.print(joySensTempTH);
  } else {
    tft.setTextColor(COL_SUCCESS);
    tft.setCursor(12, 198);
    tft.print("DZ:");
    tft.print(joySensTempDZ);
    tft.print(" TH:");
    tft.print(joySensTempTH);
  }
}

// ============================================================================
// SECCION 22: SPLASH SCREEN
// ============================================================================

void drawSplash() {
  tft.fillScreen(COL_BG_DARK);
  
  for(int i = 0; i < 30; i++) {
    tft.drawPixel(random(SCREEN_W), random(SCREEN_H), COL_TEXT_DIM);
  }
  
  tft.drawRoundRect(40, 50, 240, 100, 3, COL_LINE);
  
  tft.setTextSize(3);
  tft.setTextColor(COL_TEXT);
  tft.setCursor(65, 70);
  tft.print("CODE");
  
  tft.setTextColor(COL_ACCENT);
  tft.setCursor(155, 70);
  tft.print("&");
  
  tft.setTextColor(COL_TEXT);
  tft.setCursor(185, 70);
  tft.print("PLAY");
  
  tft.drawFastHLine(60, 105, 200, COL_ACCENT);
  tft.drawFastHLine(60, 106, 200, COL_ACCENT_DIM);
  
  tft.setTextSize(1);
  tft.setTextColor(COL_TEXT_SEC);
  tft.setCursor(140, 125);
  tft.print("v");
  tft.print(FIRMWARE_VERSION);
  
  tft.drawRect(90, 170, 140, 8, COL_LINE);
  
  for(int i = 0; i < 136; i++) {
    tft.fillRect(92 + i, 172, 2, 4, COL_ACCENT);
    delay(10);
  }
  
  tft.setTextColor(COL_TEXT_DIM);
  tft.setCursor(105, 200);
  tft.print("ESP32-S3 PLATFORM");
  
  playToneRaw(330, 60); delay(60);
  playToneRaw(440, 60); delay(60);
  playToneRaw(550, 80);
  
  delay(400);
}

// ============================================================================
// SECCION 23: MENU PRINCIPAL
// ============================================================================

void drawMainMenu() {
  initScreen();
  drawWaveFull();  // Ola como fondo ANTES de la UI
  setWaveSafeZone(50, 225);  // Proteger zona de items: Y=50 a Y=225
  drawTitle("MENU PRINCIPAL", 30);
  tft.setCursor(75, 30);  // Centrar titulo
  tft.drawFastHLine(75, 50, 170, COL_ACCENT);
  
  const char* items[] = {"PRUEBA COMPONENTES", "PROGRAMADOR", "CONFIGURACION", "JOYSTICK"};
  const char* desc[] = {"Probar sensores y actuadores", "Programacion visual", "Ajustes del sistema", "Calibrar y ajustar control"};
  const int menuCount = 4;
  
  for(int i = 0; i < menuCount; i++) {
    int y = 58 + i * 42;
    bool sel = (menuIdx == i);
    
    // Fondo opaco para TODOS los items (la ola queda detras)
    if(sel) {
      tft.fillTriangle(15, y + 10, 25, y + 15, 15, y + 20, COL_ACCENT);
      tft.fillRoundRect(30, y, 270, 36, 4, COL_PANEL_LIGHT);
      tft.drawRoundRect(30, y, 270, 36, 4, COL_ACCENT);
    } else {
      tft.fillRoundRect(30, y, 270, 36, 4, COL_PANEL);
      tft.drawRoundRect(30, y, 270, 36, 4, COL_LINE);
    }
    
    // Icono de joystick para la opcion 3
    if(i == 3) {
      // Icono pequeno de joystick
      uint16_t ic = sel ? COL_ACCENT : COL_TEXT_DIM;
      tft.drawCircle(42, y + 18, 8, ic);
      tft.fillCircle(42, y + 14, 3, ic);
      tft.drawLine(42, y + 14, 42, y + 10, ic);
    }
    
    tft.setTextSize(2);
    tft.setTextColor(sel ? COL_ACCENT : COL_TEXT);
    tft.setCursor(i == 3 ? 55 : 45, y + 4);
    tft.print(items[i]);
    
    tft.setTextSize(1);
    tft.setTextColor(COL_TEXT_SEC);
    tft.setCursor(i == 3 ? 55 : 45, y + 24);
    tft.print(desc[i]);
    
    // Info badge a la derecha
    tft.setTextColor(COL_TEXT_DIM);
    if(i == 0) {
      tft.setCursor(255, y + 14);
      tft.print(compCount);
      tft.print(" comp");
    } else if(i == 1) {
      tft.setCursor(255, y + 14);
      tft.print(currentProgram().blockCount);
      tft.print(" bloq");
    } else if(i == 3) {
      // Indicador de calibracion
      if(joyCal.magic == JOY_CAL_MAGIC) {
        tft.fillCircle(295, y + 18, 4, COL_SUCCESS);
      } else {
        tft.fillCircle(295, y + 18, 4, COL_WARNING);
      }
    }
  }
  
  // Footer con fondo opaco (la ola no lo tapa)
  tft.fillRect(0, 222, 320, 18, COL_BG);
  tft.drawFastHLine(20, 225, 280, COL_LINE);
  tft.setTextSize(1);
  tft.setTextColor(COL_TEXT_SEC);
  tft.setCursor(60, 230);
  tft.print("[JOYSTICK] Navegar [A] Seleccionar");
}

// ============================================================================
// SECCION 24: FUNCIONES DE INICIALIZACION
// ============================================================================

void initComponents() {
  compCount = 0;
  for(uint8_t i = 0; i < MAX_COMPONENTS; i++) {
    components[i].type = COMP_NONE;
    components[i].pinIdx = -1;
    components[i].enabled = false;
    components[i].value = 0;
    components[i].lastState = false;
    components[i].currentState = false;
  }
}

void initPrograms() {
  programCount = 1;
  strcpy(programs[0].name, "Programa 1");
  programs[0].blockCount = 0;
  programs[0].runOnce = false;
  programs[0].loopStartBlock = -1;
  currentProgramIdx = 0;
}

void initProgrammer() {
  selectedPinIdx = 0;
  selectedBlockIdx = 0;
  selectedCompType = 1;
  selectedCompIdx = 0;
  blockScroll = 0;
  menuIdx = 0;
  uiMode = UI_NAVIGATION;
  
  if(programCount == 0) initPrograms();
  
  tft.fillScreen(COL_BG);
  drawStatusBar();
  drawProgrammer();
}

// ============================================================================
// SECCION 25: PANTALLAS DEL PROGRAMADOR
// ============================================================================

void drawProgrammer() {
  tft.fillRect(0, 18, SCREEN_W, SCREEN_H - 18, COL_BG);
  drawWaveFull();
  setWaveSafeZone(40, 222);
  drawStatusBar();
  
  // Header con titulo grande (fondo opaco)
  tft.fillRect(0, 18, SCREEN_W, 24, COL_BG);
  tft.setTextSize(2);
  tft.setTextColor(COL_TEXT);
  tft.setCursor(15, 20);
  tft.print("PROGRAMADOR");
  
  tft.setTextSize(1);
  tft.setTextColor(COL_ACCENT);
  tft.setCursor(170, 26);
  tft.print(currentProgram().name);
  
  Program &prog = currentProgram();
  tft.setTextColor(COL_TEXT_SEC);
  tft.setCursor(240, 26);
  if(prog.loopStartBlock >= 0) {
    tft.setTextColor(COL_SUCCESS);
    tft.print("L@");
    tft.print(prog.loopStartBlock + 1);
  } else {
    tft.setTextColor(prog.runOnce ? COL_ACCENT : COL_SUCCESS);
    tft.print(prog.runOnce ? "[1x]" : "[LOOP]");
  }
  
  tft.drawFastHLine(15, 40, 290, COL_LINE);
  
  const char* opts[] = {"+ COMPONENTE", "DISPOSITIVOS", "BLOQUES", "PROGRAMAS", "EJECUTAR", "MODO"};
  const char* descs[] = {"Agregar hardware", "Gestionar conectados", "Editar programa", "Cargar/guardar", "Iniciar programa", "1x/Loop/Loop@"};
  
  for(int i = 0; i < 6; i++) {
    int y = 46 + i * 29;
    bool sel = (menuIdx == i);
    
    if(sel) {
      tft.fillTriangle(10, y + 9, 20, y + 14, 10, y + 19, COL_ACCENT);
      tft.fillRoundRect(24, y, 285, 27, 3, COL_PANEL_LIGHT);
      tft.drawRoundRect(24, y, 285, 27, 3, COL_ACCENT);
    } else {
      tft.fillRoundRect(24, y, 285, 27, 3, COL_PANEL);
    }
    
    // Nombre de opcion mas grande cuando seleccionada
    tft.setTextSize(sel ? 2 : 1);
    tft.setTextColor(sel ? COL_ACCENT : COL_TEXT);
    tft.setCursor(32, y + (sel ? 2 : 5));
    tft.print(opts[i]);
    
    // Descripcion solo si no seleccionada (espacio limitado)
    if(!sel) {
      tft.setTextColor(COL_TEXT_DIM);
      tft.setCursor(32, y + 16);
      tft.print(descs[i]);
    }
    
    // Indicadores de estado
    tft.setTextSize(1);
    tft.setTextColor(sel ? COL_TEXT : COL_TEXT_DIM);
    tft.setCursor(230, y + (sel ? 12 : 10));
    switch(i) {
      case 0: tft.print("["); tft.print(countFreePins()); tft.print(" pins]"); break;
      case 1: tft.print("["); tft.print(compCount); tft.print(" comp]"); break;
      case 2: tft.print("["); tft.print(prog.blockCount); tft.print("/50]"); break;
      case 3: tft.print("["); tft.print(programCount); tft.print("/5]"); break;
      case 4: 
        tft.setTextColor(prog.blockCount > 0 ? COL_SUCCESS : COL_TEXT_DIM);
        tft.print(prog.blockCount > 0 ? "[LISTO]" : "[VACIO]"); 
        break;
      case 5: 
        if(prog.loopStartBlock >= 0) { tft.setTextColor(COL_SUCCESS); tft.print("[L@"); tft.print(prog.loopStartBlock+1); tft.print("]"); }
        else { tft.setTextColor(prog.runOnce ? COL_ACCENT : COL_SUCCESS); tft.print(prog.runOnce ? "[1x]" : "[LOOP]"); }
        break;
    }
  }
  
  tft.fillRect(0, 220, 320, 20, COL_BG);
  tft.drawFastHLine(15, 222, 290, COL_LINE);
  tft.setTextSize(1);
  tft.setTextColor(COL_TEXT_DIM);
  tft.setCursor(40, 230);
  tft.print("[Arr/Abj] Nav  [A] Entrar  [B] Menu");
}

void drawCompSelector() {
  tft.fillRect(0, 18, SCREEN_W, SCREEN_H - 18, COL_BG_DARK);
  drawStatusBar();
  
  // ===== HEADER PROFESIONAL =====
  // Linea superior decorativa
  tft.drawFastHLine(0, 19, SCREEN_W, COL_ACCENT);
  
  // Titulo con icono
  tft.fillRect(10, 22, 4, 16, COL_ACCENT);  // Barra lateral decorativa
  tft.setTextSize(2);
  tft.setTextColor(COL_TEXT);
  tft.setCursor(20, 24);
  tft.print("COMPONENTES");
  
  // Subtitulo
  tft.setTextSize(1);
  tft.setTextColor(COL_TEXT_SEC);
  tft.setCursor(20, 42);
  tft.print("Selecciona un tipo de componente");
  
  // Linea separadora con gradiente simulado
  tft.drawFastHLine(10, 54, 300, COL_ACCENT);
  tft.drawFastHLine(10, 55, 200, COL_ACCENT_DIM);
  
  // ===== GRID DE TARJETAS - 4x2 =====
  const int cols = 4;
  const int cellW = 74;
  const int cellH = 62;
  const int startX = 8;
  const int startY = 60;
  const int gap = 4;
  
  for(int i = 1; i <= 8; i++) {
    int col = (i - 1) % cols;
    int row = (i - 1) / cols;
    int x = startX + col * (cellW + gap);
    int y = startY + row * (cellH + gap);
    bool sel = (selectedCompType == i);
    int freePins = countFreePinsForType((ComponentType)i);
    bool available = (freePins > 0);
    
    // ===== TARJETA BASE =====
    uint16_t cardBg = sel ? COL_PANEL_LIGHT : COL_PANEL;
    uint16_t borderCol = sel ? COMP_COLORS[i] : (available ? COL_LINE : COL_BG_DARK);
    
    // Fondo de tarjeta con sombra sutil (solo si seleccionada)
    if(sel) {
      tft.fillRoundRect(x + 2, y + 2, cellW, cellH, 5, COL_BG);  // Sombra
    }
    
    // Tarjeta principal
    tft.fillRoundRect(x, y, cellW, cellH, 5, cardBg);
    
    // Borde - doble si seleccionado
    tft.drawRoundRect(x, y, cellW, cellH, 5, borderCol);
    if(sel) {
      tft.drawRoundRect(x - 1, y - 1, cellW + 2, cellH + 2, 6, COMP_COLORS[i]);
      // Halo exterior sutil
      tft.drawRoundRect(x - 2, y - 2, cellW + 4, cellH + 4, 7, COL_ACCENT_DIM);
    }
    
    // ===== CONTENIDO DE TARJETA =====
    
    // Header de tarjeta con color de componente
    uint16_t headerCol = sel ? COMP_COLORS[i] : (available ? COL_LINE : COL_BG);
    tft.fillRect(x + 1, y + 1, cellW - 2, 3, headerCol);
    
    // Icono grande centrado
    int iconX = x + (cellW - 32) / 2;
    int iconY = y + 6;
    drawIconLarge(iconX, iconY, (ComponentType)i, sel, false);
    
    // Nombre del componente
    tft.setTextSize(1);
    tft.setTextColor(sel ? COMP_COLORS[i] : (available ? COL_TEXT : COL_TEXT_DIM));
    
    // Centrar texto
    int nameLen = strlen(COMP_NAMES[i]) * 6;
    int nameX = x + (cellW - nameLen) / 2;
    tft.setCursor(nameX, y + 38);
    tft.print(COMP_NAMES[i]);
    
    // Pines disponibles con indicador visual
    tft.setTextColor(available ? (sel ? COL_SUCCESS : COL_TEXT_SEC) : COL_DANGER);
    tft.setCursor(x + 5, y + 50);
    if(available) {
      tft.fillCircle(x + 8, y + 53, 2, COL_SUCCESS);
      tft.setCursor(x + 14, y + 50);
      tft.print(freePins);
      tft.print(" pin");
    } else {
      tft.fillCircle(x + 8, y + 53, 2, COL_DANGER);
      tft.setCursor(x + 14, y + 50);
      tft.print("No disp");
    }
  }
  
  // ===== PANEL INFERIOR DE DESCRIPCION =====
  int panelY = startY + 2 * (cellH + gap) + 4;
  
  // Fondo del panel
  tft.fillRoundRect(8, panelY, 304, 38, 4, COL_PANEL);
  tft.drawRoundRect(8, panelY, 304, 38, 4, COMP_COLORS[selectedCompType]);
  
  // Icono pequeno del componente seleccionado
  drawIcon(14, panelY + 4, (ComponentType)selectedCompType, false);
  
  // Nombre del componente
  tft.setTextSize(1);
  tft.setTextColor(COMP_COLORS[selectedCompType]);
  tft.setCursor(40, panelY + 5);
  tft.print(COMP_NAMES[selectedCompType]);
  
  // Descripcion
  tft.setTextColor(COL_TEXT);
  tft.setCursor(40, panelY + 18);
  tft.print(COMP_DESCRIPTIONS[selectedCompType]);
  
  // Tipo de funcion
  tft.setTextColor(COL_TEXT_DIM);
  tft.setCursor(40, panelY + 28);
  switch(selectedCompType) {
    case 1: tft.print("Salida Digital ON/OFF"); break;
    case 2: tft.print("Entrada Digital"); break;
    case 3: tft.print("Sensor Temperatura/Humedad"); break;
    case 4: tft.print("Salida de Audio"); break;
    case 5: tft.print("Salida PWM Variable"); break;
    case 6: tft.print("Control de Posicion"); break;
    case 7: tft.print("Sensor de Distancia"); break;
    case 8: tft.print("Sensor de Movimiento"); break;
  }
  
  // ===== FOOTER CON CONTROLES =====
  int footerY = SCREEN_H - 18;
  tft.fillRect(0, footerY, SCREEN_W, 18, COL_BG);
  tft.drawFastHLine(0, footerY, SCREEN_W, COL_LINE);
  
  tft.setTextSize(1);
  tft.setTextColor(COL_TEXT_DIM);
  tft.setCursor(10, footerY + 5);
  tft.print("JOYSTICK");
  tft.setTextColor(COL_TEXT_SEC);
  tft.print(" Navegar");
  
  tft.setTextColor(COL_ACCENT);
  tft.setCursor(130, footerY + 5);
  tft.print("A");
  tft.setTextColor(COL_TEXT_SEC);
  tft.print(" Seleccionar");
  
  tft.setTextColor(COL_DANGER);
  tft.setCursor(230, footerY + 5);
  tft.print("B");
  tft.setTextColor(COL_TEXT_SEC);
  tft.print(" Volver");
}

void drawPinAssignment() {
  tft.fillRect(0, 18, SCREEN_W, SCREEN_H - 18, COL_BG);
  drawStatusBar();
  
  ComponentType compType = (ComponentType)selectedCompType;
  
  tft.setTextSize(1);
  tft.setTextColor(COL_TEXT);
  tft.setCursor(15, 25);
  tft.print("ASIGNAR PIN: ");
  tft.setTextColor(COMP_COLORS[selectedCompType]);
  tft.print(COMP_NAMES[selectedCompType]);
  
  drawIcon(280, 20, compType, false);
  
  tft.drawFastHLine(15, 38, 290, COL_ACCENT);
  
  tft.setTextSize(1);
  tft.setTextColor(COL_TEXT_SEC);
  tft.setCursor(15, 45);
  tft.print("Pines recomendados:");
  
  uint8_t recCount;
  const uint8_t* recPins = getRecommendedPins(compType, recCount);
  
  int gridX = 15;
  int gridY = 58;
  int cellW = 48;
  int cellH = 22;
  int cols = 6;
  
  for(int i = 0; i < recCount && i < 18; i++) {
    int col = i % cols;
    int row = i / cols;
    int x = gridX + col * cellW;
    int y = gridY + row * cellH;
    
    uint8_t currentPin = recPins[i];
    bool sel = (currentPin == selectedPinIdx);
    bool used = isPinUsed(currentPin);
    
    uint16_t bg, fg;
    if(used) {
      bg = COL_PANEL; 
      fg = COL_TEXT_DIM;
    } else if(sel) {
      bg = COMP_COLORS[selectedCompType]; 
      fg = COL_BG;
    } else {
      bg = COL_PANEL_LIGHT; 
      fg = COL_TEXT;
    }
    
    tft.fillRoundRect(x, y, cellW - 4, cellH - 3, 3, bg);
    if(sel && !used) {
      tft.drawRoundRect(x - 1, y - 1, cellW - 2, cellH - 1, 4, COL_TEXT);
    }
    
    tft.setTextSize(1);
    tft.setTextColor(fg);
    tft.setCursor(x + 8, y + 4);
    tft.print(PIN_MAP[currentPin].name);
    
    tft.setTextColor(used ? COL_DANGER : (sel ? COL_BG : COL_TEXT_SEC));
    tft.setCursor(x + 4, y + 13);
    tft.print(used ? "USADO" : "LIBRE");
  }
  
  tft.fillRoundRect(15, gridY + 3 * cellH + 5, 290, 50, 3, COL_PANEL);
  tft.drawRoundRect(15, gridY + 3 * cellH + 5, 290, 50, 3, COL_LINE);
  
  int infoY = gridY + 3 * cellH + 5;
  tft.setTextSize(1);
  tft.setCursor(25, infoY + 10);
  
  if(isPinUsed(selectedPinIdx)) {
    tft.setTextColor(COL_DANGER);
    tft.print("! Este pin ya esta asignado");
  } else {
    tft.setTextColor(COL_TEXT);
    tft.print("Pin seleccionado: ");
    tft.setTextColor(COMP_COLORS[selectedCompType]);
    tft.setTextSize(2);
    tft.print(PIN_MAP[selectedPinIdx].name);
    
    tft.setTextSize(1);
    tft.setTextColor(COL_TEXT_SEC);
    tft.setCursor(25, infoY + 30);
    tft.print("GPIO ");
    tft.print(PIN_MAP[selectedPinIdx].gpio);
    tft.print(" - Listo para ");
    tft.print(COMP_NAMES[selectedCompType]);
  }
  
  tft.setTextColor(COL_TEXT_DIM);
  tft.setCursor(40, 225);
  tft.print("[JOY] Navegar [A] Confirmar [B] Cancelar");
}

// ============================================================================
// PANTALLA CONFIGURACION MULTI-PIN POR SENAL
// ============================================================================
void drawMultiPinAssignment() {
  tft.fillRect(0, 18, SCREEN_W, SCREEN_H - 18, COL_BG_DARK);
  drawStatusBar();
  
  ComponentType compType = (ComponentType)selectedCompType;
  uint8_t pinCount = getCompPinCount(compType);
  const ComponentDef& compDef = COMP_DEFINITIONS[compType];
  
  // ===== HEADER =====
  tft.drawFastHLine(0, 19, SCREEN_W, COMP_COLORS[compType]);
  
  // Icono del componente
  drawIconLarge(10, 22, compType, true, false);
  
  // Titulo
  tft.setTextSize(2);
  tft.setTextColor(COL_TEXT);
  tft.setCursor(50, 24);
  tft.print("CONFIGURAR PINES");
  
  // Subtitulo con nombre del componente
  tft.setTextSize(1);
  tft.setTextColor(COMP_COLORS[compType]);
  tft.setCursor(50, 42);
  tft.print(COMP_NAMES[compType]);
  tft.setTextColor(COL_TEXT_SEC);
  tft.print(" - ");
  tft.print(pinCount);
  tft.print(" pines de senal");
  
  tft.drawFastHLine(10, 56, 300, COMP_COLORS[compType]);
  tft.drawFastHLine(10, 57, 200, COL_ACCENT_DIM);
  
  // ===== LISTA DE SENALES =====
  const int startY = 62;
  const int rowH = 38;
  
  for(int i = 0; i < pinCount; i++) {
    const SignalPin* sp = getSignalPin(compType, i);
    if(!sp) continue;
    
    int y = startY + i * rowH;
    bool sel = (currentSignalIdx == i);
    bool assigned = (tempPins[i] >= 0);
    
    // Tarjeta de senal
    uint16_t cardBg = sel ? COL_PANEL_LIGHT : COL_PANEL;
    
    // Sombra si seleccionado
    if(sel) {
      tft.fillRoundRect(12, y + 2, 296, rowH - 4, 4, COL_BG);
    }
    
    // Fondo de tarjeta
    tft.fillRoundRect(10, y, 300, rowH - 4, 4, cardBg);
    
    // Borde izquierdo de color segun tipo de senal
    uint16_t sigColor = (sp->type == SIG_DIGITAL_OUT || sp->type == SIG_PWM_OUT) ? COL_SUCCESS : COL_INFO;
    tft.fillRoundRect(10, y, 5, rowH - 4, 2, sigColor);
    
    // Borde de seleccion
    if(sel) {
      tft.drawRoundRect(10, y, 300, rowH - 4, 4, COMP_COLORS[compType]);
      tft.drawRoundRect(9, y - 1, 302, rowH - 2, 5, COL_ACCENT_DIM);
    } else {
      tft.drawRoundRect(10, y, 300, rowH - 4, 4, COL_LINE);
    }
    
    // Numero de senal
    tft.fillCircle(28, y + (rowH - 4) / 2, 8, sel ? COMP_COLORS[compType] : COL_TEXT_DIM);
    tft.setTextSize(1);
    tft.setTextColor(sel ? COL_BG : COL_TEXT);
    tft.setCursor(25, y + (rowH - 4) / 2 - 3);
    tft.print(i + 1);
    
    // Nombre de la senal
    tft.setTextSize(1);
    tft.setTextColor(sel ? COMP_COLORS[compType] : COL_TEXT);
    tft.setCursor(45, y + 6);
    tft.print(sp->name);
    
    // Tipo de senal (badge)
    tft.fillRoundRect(45, y + 18, 35, 12, 2, sigColor);
    tft.setTextColor(COL_BG);
    tft.setCursor(48, y + 20);
    tft.print(SIGNAL_TYPE_NAMES[sp->type]);
    
    // Flecha de asignacion
    tft.setTextColor(COL_TEXT_DIM);
    tft.setCursor(95, y + 12);
    tft.print("->");
    
    // Pin asignado (o "SIN ASIGNAR")
    if(assigned) {
      // Caja del pin asignado
      uint16_t pinBoxColor = sel ? COMP_COLORS[compType] : COL_ACCENT;
      tft.fillRoundRect(115, y + 4, 80, 26, 4, pinBoxColor);
      
      // Nombre del pin
      tft.setTextSize(2);
      tft.setTextColor(COL_BG);
      int pinNameLen = strlen(PIN_MAP[tempPins[i]].name) * 12;
      tft.setCursor(115 + (80 - pinNameLen) / 2, y + 8);
      tft.print(PIN_MAP[tempPins[i]].name);
      
      // GPIO pequeno
      tft.setTextSize(1);
      tft.setTextColor(sel ? COL_BG_DARK : COL_PANEL);
      tft.setCursor(155, y + 22);
      tft.print("GPIO");
      tft.print(PIN_MAP[tempPins[i]].gpio);
    } else {
      // No asignado
      tft.fillRoundRect(115, y + 4, 80, 26, 4, COL_DANGER);
      tft.setTextSize(1);
      tft.setTextColor(COL_BG);
      tft.setCursor(120, y + 12);
      tft.print("SIN ASIGNAR");
    }
    
    // Indicadores de navegacion (solo si seleccionado)
    if(sel) {
      // Flechas izq/der para cambiar pin
      tft.fillTriangle(205, y + 17, 212, y + 12, 212, y + 22, COL_TEXT);
      tft.fillTriangle(295, y + 17, 288, y + 12, 288, y + 22, COL_TEXT);
      
      // Texto de navegacion
      tft.setTextSize(1);
      tft.setTextColor(COL_TEXT_SEC);
      tft.setCursor(218, y + 8);
      tft.print("< Cambiar >");
      
// Pines disponibles
        int availCount = countAvailablePinsForSignal(sp->type, -1, tempPins, pinCount);
        tft.setTextColor(availCount > 1 ? COL_SUCCESS : COL_WARNING);
        tft.setCursor(218, y + 20);
      tft.print(availCount);
      tft.print(" disponibles");
    }
  }
  
  // ===== PANEL RESUMEN =====
  int panelY = startY + pinCount * rowH + 5;
  
  // Verificar asignacion completa
  allPinsAssigned = true;
  for(int i = 0; i < pinCount; i++) {
    if(tempPins[i] < 0) {
      allPinsAssigned = false;
      break;
    }
  }
  
  tft.fillRoundRect(10, panelY, 300, 35, 4, allPinsAssigned ? COL_PANEL : COL_BG_DARK);
  tft.drawRoundRect(10, panelY, 300, 35, 4, allPinsAssigned ? COL_SUCCESS : COL_WARNING);
  
  tft.setTextSize(1);
  if(allPinsAssigned) {
    tft.setTextColor(COL_SUCCESS);
    tft.setCursor(20, panelY + 8);
    tft.print("CONFIGURACION COMPLETA");
    
    tft.setTextColor(COL_TEXT);
    tft.setCursor(20, panelY + 20);
    tft.print("Presiona [A] para crear el componente");
  } else {
    tft.setTextColor(COL_WARNING);
    tft.setCursor(20, panelY + 8);
    tft.print("CONFIGURACION INCOMPLETA");
    
    tft.setTextColor(COL_TEXT_SEC);
    tft.setCursor(20, panelY + 20);
    tft.print("Asigna todos los pines de senal");
  }
  
  // ===== FOOTER =====
  int footerY = SCREEN_H - 18;
  tft.fillRect(0, footerY, SCREEN_W, 18, COL_BG);
  tft.drawFastHLine(0, footerY, SCREEN_W, COL_LINE);
  
  tft.setTextSize(1);
  
  tft.setCursor(10, footerY + 5);
  tft.setTextColor(COL_TEXT_DIM);
  tft.print("ARR/ABJ");
  tft.setTextColor(COL_TEXT_SEC);
  tft.print(" Senal");
  
  tft.setCursor(90, footerY + 5);
  tft.setTextColor(COL_TEXT_DIM);
  tft.print("IZQ/DER");
  tft.setTextColor(COL_TEXT_SEC);
  tft.print(" Pin");
  
  if(allPinsAssigned) {
    tft.setCursor(180, footerY + 5);
    tft.setTextColor(COL_SUCCESS);
    tft.print("A");
    tft.setTextColor(COL_TEXT_SEC);
    tft.print(" Crear");
  }
  
  tft.setCursor(250, footerY + 5);
  tft.setTextColor(COL_WARNING);
  tft.print("B");
  tft.setTextColor(COL_TEXT_SEC);
  tft.print(" Cancelar");
}

void drawCompManager() {
  tft.fillRect(0, 18, SCREEN_W, SCREEN_H - 18, COL_BG_DARK);
  drawStatusBar();
  
  // ===== HEADER PROFESIONAL =====
  tft.drawFastHLine(0, 19, SCREEN_W, COL_ACCENT);
  
  // Titulo con icono decorativo
  tft.fillRect(10, 22, 4, 16, COL_SUCCESS);
  tft.setTextSize(2);
  tft.setTextColor(COL_TEXT);
  tft.setCursor(20, 24);
  tft.print("MIS DISPOSITIVOS");
  
  // Contador con badge
  tft.fillRoundRect(260, 22, 50, 18, 3, COL_PANEL);
  tft.drawRoundRect(260, 22, 50, 18, 3, compCount > 0 ? COL_SUCCESS : COL_LINE);
  tft.setTextSize(1);
  tft.setTextColor(compCount > 0 ? COL_SUCCESS : COL_TEXT_DIM);
  tft.setCursor(270, 28);
  tft.print(compCount);
  tft.print("/");
  tft.print(MAX_COMPONENTS);
  
  tft.drawFastHLine(10, 44, 300, COL_ACCENT);
  tft.drawFastHLine(10, 45, 200, COL_ACCENT_DIM);
  
  if(compCount == 0) {
    // ===== ESTADO VACIO - PROFESIONAL =====
    tft.fillRoundRect(40, 80, 240, 80, 6, COL_PANEL);
    tft.drawRoundRect(40, 80, 240, 80, 6, COL_LINE);
    
    // Icono grande de "vacio"
    tft.drawCircle(160, 105, 15, COL_TEXT_DIM);
    tft.drawLine(150, 110, 170, 110, COL_TEXT_DIM);
    tft.drawLine(155, 115, 165, 115, COL_TEXT_DIM);
    
    tft.setTextSize(1);
    tft.setTextColor(COL_TEXT_SEC);
    tft.setCursor(95, 130);
    tft.print("Sin dispositivos configurados");
    
    tft.setTextColor(COL_ACCENT);
    tft.setCursor(65, 145);
    tft.print("Usa [+ COMPONENTE] para agregar uno");
    
  } else {
    // ===== LISTA DE COMPONENTES - TARJETAS =====
    const int cardH = 34;
    const int startY = 50;
    const int maxVisible = 5;
    
    for(int i = 0; i < compCount && i < maxVisible; i++) {
      Component &c = components[i];
      int y = startY + i * (cardH + 3);
      bool sel = (selectedCompIdx == i);
      
      // ===== TARJETA DE COMPONENTE =====
      uint16_t cardBg = sel ? COL_PANEL_LIGHT : COL_PANEL;
      
      // Sombra si seleccionado
      if(sel) {
        tft.fillRoundRect(12, y + 2, 296, cardH, 4, COL_BG);
      }
      
      // Tarjeta principal
      tft.fillRoundRect(10, y, 300, cardH, 4, cardBg);
      
      // Borde izquierdo de color del componente
      tft.fillRoundRect(10, y, 5, cardH, 2, COMP_COLORS[c.type]);
      
      // Borde de seleccion
      if(sel) {
        tft.drawRoundRect(10, y, 300, cardH, 4, COMP_COLORS[c.type]);
        tft.drawRoundRect(9, y - 1, 302, cardH + 2, 5, COL_ACCENT_DIM);
      } else {
        tft.drawRoundRect(10, y, 300, cardH, 4, COL_LINE);
      }
      
      // Icono del componente
      drawIcon(20, y + 8, c.type, false);
      
      // Nombre del componente
      tft.setTextSize(1);
      tft.setTextColor(sel ? COMP_COLORS[c.type] : COL_TEXT);
      tft.setCursor(50, y + 6);
      tft.print(COMP_NAMES[c.type]);
      
      // Pin asignado con badge
      tft.fillRoundRect(50, y + 18, 45, 12, 2, COL_BG_DARK);
      tft.setTextColor(COL_ACCENT);
      tft.setCursor(53, y + 20);
      tft.print("PIN:");
      tft.setTextColor(COL_TEXT);
      tft.print(PIN_MAP[c.pinIdx].name);
      
      // Estado (ACTIVO/INACTIVO) con indicador visual
      int statusX = 140;
      if(c.enabled) {
        tft.fillCircle(statusX, y + 17, 4, COL_SUCCESS);
        tft.setTextColor(COL_SUCCESS);
        tft.setCursor(statusX + 8, y + 13);
        tft.print("ACTIVO");
      } else {
        tft.drawCircle(statusX, y + 17, 4, COL_TEXT_DIM);
        tft.setTextColor(COL_TEXT_DIM);
        tft.setCursor(statusX + 8, y + 13);
        tft.print("INACTIVO");
      }
      
      // Acciones disponibles (solo en seleccionado)
      if(sel) {
        // Boton cambiar pin
        tft.fillRoundRect(215, y + 3, 40, 12, 2, COL_INFO);
        tft.setTextColor(COL_BG);
        tft.setCursor(220, y + 5);
        tft.print("[->]");
        
        // Barra de progreso de eliminacion usando nueva API
        if(btnAInLongPressProgress()) {
          // Barra de progreso de eliminacion
          int progressW = map(btnALongPressProgress(), 0, 100, 0, 88);
          tft.fillRoundRect(215, y + 18, 90, 12, 2, COL_BG_DARK);
          tft.fillRoundRect(215, y + 18, progressW, 12, 2, COL_DANGER);
          tft.drawRoundRect(215, y + 18, 90, 12, 2, COL_DANGER);
          
          // Texto de progreso con porcentaje
          tft.setTextColor(COL_TEXT);
          tft.setCursor(225, y + 20);
          tft.print("BORRAR ");
          tft.print(btnALongPressProgress());
          tft.print("%");
        } else {
          // Indicador de eliminacion (estado normal)
          tft.fillRoundRect(260, y + 3, 45, 12, 2, COL_DANGER);
          tft.setTextColor(COL_BG);
          tft.setCursor(262, y + 5);
          tft.print("A 3s");
        }
      }
    }
    
    // Indicador de scroll si hay mas de 5
    if(compCount > maxVisible) {
      tft.setTextSize(1);
      tft.setTextColor(COL_TEXT_DIM);
      tft.setCursor(140, startY + maxVisible * (cardH + 3));
      tft.print("... y ");
      tft.print(compCount - maxVisible);
      tft.print(" mas");
    }
  }
  
  // ===== FOOTER PROFESIONAL =====
  int footerY = SCREEN_H - 22;
  tft.fillRect(0, footerY, SCREEN_W, 22, COL_BG);
  tft.drawFastHLine(0, footerY, SCREEN_W, COL_LINE);
  
  tft.setTextSize(1);
  
  // Controles en formato de badges
  tft.setCursor(10, footerY + 4);
  tft.setTextColor(COL_TEXT_DIM);
  tft.print("JOY");
  tft.setTextColor(COL_TEXT_SEC);
  tft.print(" Nav");
  
  tft.setCursor(70, footerY + 4);
  tft.setTextColor(COL_ACCENT);
  tft.print("A");
  tft.setTextColor(COL_TEXT_SEC);
  tft.print(" Toggle");
  
  tft.setCursor(140, footerY + 4);
  tft.setTextColor(COL_INFO);
  tft.print("->");
  tft.setTextColor(COL_TEXT_SEC);
  tft.print(" Pin");
  
  tft.setCursor(200, footerY + 4);
  tft.setTextColor(COL_DANGER);
  tft.print("A 3s");
  tft.setTextColor(COL_TEXT_SEC);
  tft.print(" Borrar");
  
  tft.setCursor(275, footerY + 4);
  tft.setTextColor(COL_WARNING);
  tft.print("B");
  tft.setTextColor(COL_TEXT_SEC);
  tft.print(" Menu");
}

void drawChangePinScreen() {
  tft.fillRect(0, 18, SCREEN_W, SCREEN_H - 18, COL_BG);
  drawStatusBar();
  
  Component &c = components[selectedCompIdx];
  
  tft.setTextSize(2);
  tft.setTextColor(COL_WARNING);
  tft.setCursor(15, 22);
  tft.print("CAMBIAR PIN");
  
  tft.setTextSize(1);
  tft.setTextColor(COL_TEXT_SEC);
  tft.setCursor(180, 28);
  tft.print(COMP_NAMES[c.type]);
  
  tft.drawFastHLine(15, 42, 290, COL_WARNING);
  
  // Mostrar pin actual
  tft.setTextSize(1);
  tft.setTextColor(COL_TEXT_DIM);
  tft.setCursor(15, 52);
  tft.print("Pin actual: ");
  tft.setTextColor(COL_ACCENT);
  tft.print(PIN_MAP[c.pinIdx].name);
  tft.print(" (GPIO ");
  tft.print(PIN_MAP[c.pinIdx].gpio);
  tft.print(")");
  
  // Lista de pines disponibles
  tft.setTextSize(1);
  tft.setTextColor(COL_TEXT);
  tft.setCursor(15, 70);
  tft.print("Seleccionar nuevo pin:");
  
  int startIdx = (selectedPinIdx > 4) ? selectedPinIdx - 4 : 0;
  int endIdx = startIdx + 8;
  if(endIdx > MAX_PINS) endIdx = MAX_PINS;
  
  for(int i = startIdx; i < endIdx; i++) {
    int y = 85 + (i - startIdx) * 16;
    bool sel = (selectedPinIdx == i);
    bool used = isPinUsed(i) && i != c.pinIdx;
    bool current = (i == c.pinIdx);
    
    if(sel) {
      tft.fillRoundRect(15, y - 1, 290, 15, 2, COL_PANEL_LIGHT);
    }
    
    tft.setTextColor(current ? COL_SUCCESS : (used ? COL_DANGER : (sel ? COL_WARNING : COL_TEXT)));
    tft.setCursor(20, y);
    tft.print(sel ? "> " : "  ");
    tft.print(PIN_MAP[i].name);
    tft.print(" (GPIO ");
    tft.print(PIN_MAP[i].gpio);
    tft.print(")");
    
    if(current) {
      tft.setTextColor(COL_SUCCESS);
      tft.print(" [ACTUAL]");
    } else if(used) {
      tft.setTextColor(COL_DANGER);
      tft.print(" [USADO]");
    }
  }
  
  tft.drawFastHLine(15, 215, 290, COL_LINE);
  tft.setTextSize(1);
  tft.setTextColor(COL_TEXT_DIM);
  tft.setCursor(30, 225);
  tft.print("[Arr/Abj] Seleccionar  [A] Confirmar  [B] Cancelar");
}

void drawBlockEditor() {
  tft.fillRect(0, 18, SCREEN_W, SCREEN_H - 18, COL_BG);
  drawStatusBar();
  
  Program &prog = currentProgram();
  
  // Titulo mas grande
  tft.setTextSize(2);
  tft.setTextColor(COL_TEXT);
  tft.setCursor(15, 22);
  tft.print("BLOQUES");
  
  tft.setTextSize(1);
  tft.setTextColor(COL_TEXT_SEC);
  tft.setCursor(130, 28);
  tft.print(prog.blockCount);
  tft.print("/50");
  
  if(prog.loopStartBlock >= 0) {
    tft.setTextColor(COL_SUCCESS);
    tft.setCursor(180, 28);
    tft.print("LOOP@");
    tft.print(prog.loopStartBlock + 1);
  }
  
  tft.drawFastHLine(15, 42, 290, COL_ACCENT);
  
  if(prog.blockCount == 0) {
    tft.setTextSize(2);
    tft.setTextColor(COL_TEXT_DIM);
    tft.setCursor(50, 90);
    tft.print("Programa vacio");
    tft.setTextSize(1);
    tft.setCursor(30, 120);
    tft.print("Presiona [->] para agregar un bloque");
  } else {
    int maxVisible = 5;  // Menos bloques visibles para texto mas grande
    int startIdx = blockScroll;
    
    for(int i = 0; i < maxVisible && (startIdx + i) < prog.blockCount; i++) {
      int idx = startIdx + i;
      ProgramBlock &block = prog.blocks[idx];
      int y = 48 + i * 32;  // Mas espacio entre bloques
      bool sel = (selectedBlockIdx == idx);
      
      if(sel) {
        tft.fillRoundRect(15, y, 290, 30, 3, COL_PANEL_LIGHT);
        tft.drawRoundRect(15, y, 290, 30, 3, BLOCK_COLORS[block.type]);
      }
      
      if(idx == prog.loopStartBlock) {
        tft.fillRect(12, y, 4, 30, COL_SUCCESS);
      }
      
      // Numero de bloque
      tft.setTextSize(1);
      tft.setTextColor(sel ? COL_ACCENT : COL_TEXT_DIM);
      tft.setCursor(20, y + 10);
      if(idx < 9) tft.print("0");
      tft.print(idx + 1);
      
      // Lineas de indentacion
      for(int j = 0; j < block.indent && j < 3; j++) {
        tft.drawFastVLine(40 + j * 10, y + 3, 24, COL_LINE);
      }
      
      // Icono del bloque
      drawBlockIcon(48 + block.indent * 10, y + 8, block.type);
      
      // Nombre del bloque (fuente mas grande)
      tft.setTextSize(1);
      tft.setTextColor(sel ? BLOCK_COLORS[block.type] : COL_TEXT);
      tft.setCursor(60 + block.indent * 10, y + 4);
      tft.print(BLOCK_NAMES[block.type]);
      
      // Detalle del bloque
      tft.setTextColor(sel ? COL_TEXT : COL_TEXT_SEC);
      tft.setCursor(60 + block.indent * 10, y + 16);
      
      switch(block.type) {
        case BLOCK_ACTION:
          if(block.componentIdx < compCount) {
            tft.print(COMP_NAMES[components[block.componentIdx].type]);
            tft.print(" -> ");
            if(components[block.componentIdx].type == COMP_SERVO) {
              tft.print(block.action);
              tft.print(" grados");
            } else if(block.action > 2) {
              tft.print("PWM:");
              tft.print(block.action);
            } else {
              tft.print(block.action == 2 ? "TOGGLE" : (block.action ? "ON" : "OFF"));
            }
          }
          break;
        case BLOCK_WAIT:
          tft.print(block.value);
          tft.print(" ms");
          break;
        case BLOCK_IF:
          if(block.sensorCompIdx < compCount) {
            tft.print(COMP_NAMES[components[block.sensorCompIdx].type]);
            tft.print(".");
            tft.print(VAL_NAMES[block.sensorVal]);
            tft.print(" ");
            tft.print(OP_SYMBOLS[block.op]);
            tft.print(" ");
            tft.print(block.value);
          }
          break;
        case BLOCK_REPEAT:
          if(block.repeatCount == 0) tft.print("INFINITO");
          else { tft.print(block.repeatCount); tft.print(" veces"); }
          break;
        case BLOCK_GROUP:
          tft.print(block.groupActionCount);
          tft.print(" acciones");
          break;
        case BLOCK_VAR_SET:
          tft.print("V");
          tft.print(block.varIndex + 1);
          tft.print(" = ");
          tft.print(block.varValue);
          break;
        case BLOCK_EVENT:
          if(block.componentIdx < compCount) {
            tft.print(COMP_NAMES[components[block.componentIdx].type]);
            tft.print(" ");
            tft.print(EVENT_NAMES[block.eventType]);
          }
          break;
        case BLOCK_TIMER:
          tft.print("T");
          tft.print(block.timerIndex + 1);
          tft.print(block.timerAction ? " INICIAR " : " PARAR ");
          tft.print(block.value);
          tft.print("ms");
          break;
        case BLOCK_ANALOG_WRITE:
          if(block.componentIdx < compCount) {
            tft.print(components[block.componentIdx].name);
            tft.print(" PWM:");
            tft.print(block.pwmValue);
          }
          break;
        case BLOCK_ANALOG_READ:
          tft.print(PIN_MAP[block.analogReadPin].name);
          tft.print(" -> V");
          tft.print(block.targetVarIndex + 1);
          break;
        case BLOCK_FUNC_DEF:
          tft.print("F");
          tft.print(block.funcIndex + 1);
          tft.print(": ");
          tft.print(userFunctions[block.funcIndex].name);
          break;
        case BLOCK_FUNC_CALL:
          tft.print("Llamar F");
          tft.print(block.funcIndex + 1);
          if(userFunctions[block.funcIndex].defined) {
            tft.print(" (");
            tft.print(userFunctions[block.funcIndex].blockCount);
            tft.print("blk)");
          }
          break;
        default: break;
      }
      
      if(sel) {
        // Mostrar progreso de long press usando nueva API
        if(btnAInLongPressProgress()) {
          int progressW = map(btnALongPressProgress(), 0, 100, 0, 30);
          tft.fillRect(275, y + 10, progressW, 10, COL_DANGER);
          tft.drawRect(275, y + 10, 30, 10, COL_DANGER);
        } else {
          tft.fillTriangle(300, y + 8, 306, y + 12, 300, y + 16, COL_ACCENT);
        }
      }
    }
    
    if(prog.blockCount > maxVisible) {
      int scrollH = 150;
      int calcThumbH = scrollH * maxVisible / prog.blockCount;
      int thumbH = (calcThumbH > 20) ? calcThumbH : 20;
      int divisor = prog.blockCount - maxVisible;
      if(divisor < 1) divisor = 1;
      int thumbY = 45 + (scrollH - thumbH) * blockScroll / divisor;
      
      tft.drawRect(308, 45, 4, scrollH, COL_LINE);
      tft.fillRect(308, thumbY, 4, thumbH, COL_ACCENT);
    }
  }
  
  tft.drawFastHLine(15, 210, 290, COL_LINE);
  tft.setTextSize(1);
  tft.setTextColor(COL_TEXT_DIM);
  tft.setCursor(15, 218);
  tft.print("[A] Editar [A 3seg] Eliminar [->] Agregar");
  tft.setCursor(15, 228);
  tft.print("[ARR/ABJ] Navegar [B] Volver");
}

void drawBlockEditScreen() {
  tft.fillRect(0, 18, SCREEN_W, SCREEN_H - 18, COL_BG);
  drawStatusBar();
  
  Program &prog = currentProgram();
  if(selectedBlockIdx >= prog.blockCount) return;
  
  ProgramBlock &block = prog.blocks[selectedBlockIdx];
  
  // Titulo
  tft.setTextSize(1);
  tft.setTextColor(BLOCK_COLORS[block.type]);
  tft.setCursor(15, 25);
  tft.print("EDITAR: ");
  tft.print(BLOCK_NAMES[block.type]);
  
  tft.setTextColor(COL_TEXT_DIM);
  tft.setCursor(200, 25);
  tft.print("Bloque #");
  tft.print(selectedBlockIdx + 1);
  
  tft.drawFastHLine(15, 38, 290, BLOCK_COLORS[block.type]);
  
  // Descripcion del bloque
  tft.setTextSize(1);
  tft.setTextColor(COL_TEXT_SEC);
  tft.setCursor(15, 45);
  tft.print(BLOCK_DESCRIPTIONS[block.type]);
  
  int fieldY = 60;
  
  switch(block.type) {
    case BLOCK_ACTION: {
      // Campo: Componente
      bool sel0 = (editField == 0);
      bool edit0 = (sel0 && inEditMode);
      tft.fillRoundRect(15, fieldY, 290, 35, 3, edit0 ? COL_EDIT : (sel0 ? COL_PANEL_LIGHT : COL_PANEL));
      if(sel0) tft.drawRoundRect(15, fieldY, 290, 35, 3, edit0 ? COL_EDIT : COL_ACCENT);
      
      tft.setTextSize(1);
      tft.setTextColor(edit0 ? COL_BG : (sel0 ? COL_ACCENT : COL_TEXT_SEC));
      tft.setCursor(25, fieldY + 5);
      tft.print("Componente:");
      if(edit0) tft.print(" [EDITANDO <->]");
      
      tft.setTextColor(edit0 ? COL_BG : COL_TEXT);
      tft.setCursor(25, fieldY + 20);
      if(block.componentIdx < compCount) {
        tft.print("< ");
        tft.print(COMP_NAMES[components[block.componentIdx].type]);
        tft.print(" (");
        tft.print(PIN_MAP[components[block.componentIdx].pinIdx].name);
        tft.print(") >");
      } else {
        tft.print("Sin componentes");
      }
      
      fieldY += 42;
      
      // Campo: Accion
      bool sel1 = (editField == 1);
      bool edit1 = (sel1 && inEditMode);
      tft.fillRoundRect(15, fieldY, 290, 35, 3, edit1 ? COL_EDIT : (sel1 ? COL_PANEL_LIGHT : COL_PANEL));
      if(sel1) tft.drawRoundRect(15, fieldY, 290, 35, 3, edit1 ? COL_EDIT : COL_ACCENT);
      
      tft.setTextSize(1);
      tft.setTextColor(edit1 ? COL_BG : (sel1 ? COL_ACCENT : COL_TEXT_SEC));
      tft.setCursor(25, fieldY + 5);
      tft.print("Accion:");
      if(edit1) tft.print(" [EDITANDO <->]");
      
      tft.setTextColor(edit1 ? COL_BG : COL_TEXT);
      tft.setCursor(25, fieldY + 20);
      tft.print("< ");
      
      if(block.componentIdx < compCount) {
        ComponentType cType = components[block.componentIdx].type;
        if(cType == COMP_SERVO) {
          tft.print(block.action);
          tft.print(" grados");
        } else if(cType == COMP_MOTOR && block.action > 2) {
          tft.print("PWM: ");
          tft.print(block.action);
        } else {
          tft.print(block.action == 2 ? "TOGGLE" : (block.action == 1 ? "ENCENDER" : "APAGAR"));
        }
      }
      tft.print(" >");
      break;
    }
    
    case BLOCK_WAIT: {
      bool sel0 = (editField == 0);
      bool edit0 = (sel0 && inEditMode);
      tft.fillRoundRect(15, fieldY, 290, 50, 3, edit0 ? COL_EDIT : (sel0 ? COL_PANEL_LIGHT : COL_PANEL));
      if(sel0) tft.drawRoundRect(15, fieldY, 290, 50, 3, edit0 ? COL_EDIT : COL_ACCENT);
      
      tft.setTextSize(1);
      tft.setTextColor(edit0 ? COL_BG : (sel0 ? COL_ACCENT : COL_TEXT_SEC));
      tft.setCursor(25, fieldY + 5);
      tft.print("Duracion:");
      if(edit0) tft.print(" [EDITANDO <->]");
      
      tft.setTextSize(2);
      tft.setTextColor(edit0 ? COL_BG : COL_TEXT);
      tft.setCursor(25, fieldY + 25);
      tft.print("< ");
      tft.print(block.value);
      tft.print(" ms >");
      break;
    }
    
    case BLOCK_IF: {
      // Campo: Sensor
      bool sel0 = (editField == 0);
      bool edit0 = (sel0 && inEditMode);
      tft.fillRoundRect(15, fieldY, 145, 28, 3, edit0 ? COL_EDIT : (sel0 ? COL_PANEL_LIGHT : COL_PANEL));
      if(sel0) tft.drawRoundRect(15, fieldY, 145, 28, 3, edit0 ? COL_EDIT : COL_ACCENT);
      
      tft.setTextSize(1);
      tft.setTextColor(edit0 ? COL_BG : COL_TEXT_SEC);
      tft.setCursor(20, fieldY + 3);
      tft.print("Sensor");
      tft.setTextColor(edit0 ? COL_BG : COL_TEXT);
      tft.setCursor(20, fieldY + 15);
      if(block.sensorCompIdx < compCount) {
        tft.print("< ");
        tft.print(COMP_NAMES[components[block.sensorCompIdx].type]);
        tft.print(" >");
      }
      
      // Campo: Valor del sensor
      bool sel1 = (editField == 1);
      bool edit1 = (sel1 && inEditMode);
      tft.fillRoundRect(165, fieldY, 140, 28, 3, edit1 ? COL_EDIT : (sel1 ? COL_PANEL_LIGHT : COL_PANEL));
      if(sel1) tft.drawRoundRect(165, fieldY, 140, 28, 3, edit1 ? COL_EDIT : COL_ACCENT);
      
      tft.setTextColor(edit1 ? COL_BG : COL_TEXT_SEC);
      tft.setCursor(170, fieldY + 3);
      tft.print("Valor");
      tft.setTextColor(edit1 ? COL_BG : COL_TEXT);
      tft.setCursor(170, fieldY + 15);
      tft.print("< ");
      tft.print(VAL_NAMES[block.sensorVal]);
      tft.print(" >");
      
      fieldY += 35;
      
      // Campo: Operador
      bool sel2 = (editField == 2);
      bool edit2 = (sel2 && inEditMode);
      tft.fillRoundRect(15, fieldY, 100, 28, 3, edit2 ? COL_EDIT : (sel2 ? COL_PANEL_LIGHT : COL_PANEL));
      if(sel2) tft.drawRoundRect(15, fieldY, 100, 28, 3, edit2 ? COL_EDIT : COL_ACCENT);
      
      tft.setTextColor(edit2 ? COL_BG : COL_TEXT_SEC);
      tft.setCursor(20, fieldY + 3);
      tft.print("Operador");
      tft.setTextColor(edit2 ? COL_BG : COL_TEXT);
      tft.setCursor(20, fieldY + 15);
      tft.print("< ");
      tft.print(OP_SYMBOLS[block.op]);
      tft.print(" >");
      
      // Campo: Valor comparacion
      bool sel3 = (editField == 3);
      bool edit3 = (sel3 && inEditMode);
      tft.fillRoundRect(120, fieldY, 90, 28, 3, edit3 ? COL_EDIT : (sel3 ? COL_PANEL_LIGHT : COL_PANEL));
      if(sel3) tft.drawRoundRect(120, fieldY, 90, 28, 3, edit3 ? COL_EDIT : COL_ACCENT);
      
      tft.setTextColor(edit3 ? COL_BG : COL_TEXT_SEC);
      tft.setCursor(125, fieldY + 3);
      tft.print("Comparar");
      tft.setTextColor(edit3 ? COL_BG : COL_TEXT);
      tft.setCursor(125, fieldY + 15);
      tft.print("< ");
      tft.print(block.value);
      tft.print(" >");
      
      // Campo: Logica AND/OR
      bool sel4 = (editField == 4);
      bool edit4 = (sel4 && inEditMode);
      tft.fillRoundRect(215, fieldY, 90, 28, 3, edit4 ? COL_EDIT : (sel4 ? COL_PANEL_LIGHT : COL_PANEL));
      if(sel4) tft.drawRoundRect(215, fieldY, 90, 28, 3, edit4 ? COL_EDIT : COL_ACCENT);
      
      tft.setTextColor(edit4 ? COL_BG : COL_TEXT_SEC);
      tft.setCursor(220, fieldY + 3);
      tft.print("Logica");
      tft.setTextColor(edit4 ? COL_BG : (block.logicOp != LOGIC_NONE ? COL_SUCCESS : COL_TEXT));
      tft.setCursor(220, fieldY + 15);
      tft.print("< ");
      tft.print(block.logicOp == LOGIC_NONE ? "SIMPLE" : LOGIC_NAMES[block.logicOp]);
      tft.print(" >");
      break;
    }
    
    case BLOCK_REPEAT: {
      bool sel0 = (editField == 0);
      bool edit0 = (sel0 && inEditMode);
      tft.fillRoundRect(15, fieldY, 290, 50, 3, edit0 ? COL_EDIT : (sel0 ? COL_PANEL_LIGHT : COL_PANEL));
      if(sel0) tft.drawRoundRect(15, fieldY, 290, 50, 3, edit0 ? COL_EDIT : COL_ACCENT);
      
      tft.setTextSize(1);
      tft.setTextColor(edit0 ? COL_BG : (sel0 ? COL_ACCENT : COL_TEXT_SEC));
      tft.setCursor(25, fieldY + 5);
      tft.print("Repeticiones (0 = infinito):");
      if(edit0) tft.print(" [EDITANDO]");
      
      tft.setTextSize(2);
      tft.setTextColor(edit0 ? COL_BG : COL_TEXT);
      tft.setCursor(25, fieldY + 25);
      tft.print("< ");
      if(block.repeatCount == 0) tft.print("INFINITO");
      else { tft.print(block.repeatCount); tft.print(" veces"); }
      tft.print(" >");
      break;
    }
    
    case BLOCK_EVENT: {
      // Campo: Componente (boton)
      bool sel0 = (editField == 0);
      bool edit0 = (sel0 && inEditMode);
      tft.fillRoundRect(15, fieldY, 290, 35, 3, edit0 ? COL_EDIT : (sel0 ? COL_PANEL_LIGHT : COL_PANEL));
      if(sel0) tft.drawRoundRect(15, fieldY, 290, 35, 3, edit0 ? COL_EDIT : COL_ACCENT);
      
      tft.setTextSize(1);
      tft.setTextColor(edit0 ? COL_BG : COL_TEXT_SEC);
      tft.setCursor(20, fieldY + 5);
      tft.print("Pulsador:");
      if(edit0 && inEditMode) tft.print(" [EDITANDO <->]");
      tft.setTextColor(edit0 ? COL_BG : COL_TEXT);
      tft.setCursor(20, fieldY + 18);
      tft.print("< ");
      if(block.componentIdx < compCount) {
        tft.print(COMP_NAMES[components[block.componentIdx].type]);
        tft.print(" (");
        tft.print(PIN_MAP[components[block.componentIdx].pinIdx].name);
        tft.print(")");
      }
      tft.print(" >");
      
      fieldY += 42;
      
      // Campo: Tipo de evento
      bool sel1 = (editField == 1);
      bool edit1 = (sel1 && inEditMode);
      tft.fillRoundRect(15, fieldY, 290, 35, 3, edit1 ? COL_EDIT : (sel1 ? COL_PANEL_LIGHT : COL_PANEL));
      if(sel1) tft.drawRoundRect(15, fieldY, 290, 35, 3, edit1 ? COL_EDIT : COL_ACCENT);
      
      tft.setTextColor(edit1 ? COL_BG : COL_TEXT_SEC);
      tft.setCursor(20, fieldY + 5);
      tft.print("Tipo de evento:");
      if(edit1 && inEditMode) tft.print(" [EDITANDO <->]");
      tft.setTextColor(edit1 ? COL_BG : COL_TEXT);
      tft.setCursor(20, fieldY + 18);
      tft.print("< ");
      tft.print(EVENT_NAMES[block.eventType]);
      tft.print(" >");
      break;
    }
    
    case BLOCK_VAR_SET: {
      // Campo: Variable
      bool sel0 = (editField == 0);
      bool edit0 = (sel0 && inEditMode);
      tft.fillRoundRect(15, fieldY, 145, 35, 3, edit0 ? COL_EDIT : (sel0 ? COL_PANEL_LIGHT : COL_PANEL));
      if(sel0) tft.drawRoundRect(15, fieldY, 145, 35, 3, edit0 ? COL_EDIT : COL_ACCENT);
      
      tft.setTextSize(1);
      tft.setTextColor(edit0 ? COL_BG : COL_TEXT_SEC);
      tft.setCursor(20, fieldY + 5);
      tft.print("Variable:");
      tft.setTextColor(edit0 ? COL_BG : COL_TEXT);
      tft.setCursor(20, fieldY + 18);
      tft.print("< V");
      tft.print(block.varIndex + 1);
      tft.print(" >");
      
      // Campo: Valor
      bool sel1 = (editField == 1);
      bool edit1 = (sel1 && inEditMode);
      tft.fillRoundRect(165, fieldY, 140, 35, 3, edit1 ? COL_EDIT : (sel1 ? COL_PANEL_LIGHT : COL_PANEL));
      if(sel1) tft.drawRoundRect(165, fieldY, 140, 35, 3, edit1 ? COL_EDIT : COL_ACCENT);
      
      tft.setTextColor(edit1 ? COL_BG : COL_TEXT_SEC);
      tft.setCursor(170, fieldY + 5);
      tft.print("Valor:");
      tft.setTextColor(edit1 ? COL_BG : COL_TEXT);
      tft.setCursor(170, fieldY + 18);
      tft.print("< ");
      tft.print(block.varValue);
      tft.print(" >");
      break;
    }
    
    case BLOCK_TIMER: {
      // Campo: Timer
      bool sel0 = (editField == 0);
      bool edit0 = (sel0 && inEditMode);
      tft.fillRoundRect(15, fieldY, 145, 35, 3, edit0 ? COL_EDIT : (sel0 ? COL_PANEL_LIGHT : COL_PANEL));
      if(sel0) tft.drawRoundRect(15, fieldY, 145, 35, 3, edit0 ? COL_EDIT : COL_ACCENT);
      
      tft.setTextSize(1);
      tft.setTextColor(edit0 ? COL_BG : COL_TEXT_SEC);
      tft.setCursor(20, fieldY + 5);
      tft.print("Temporizador:");
      tft.setTextColor(edit0 ? COL_BG : COL_TEXT);
      tft.setCursor(20, fieldY + 18);
      tft.print("< T");
      tft.print(block.timerIndex + 1);
      tft.print(" >");
      
      // Campo: Accion
      bool sel1 = (editField == 1);
      bool edit1 = (sel1 && inEditMode);
      tft.fillRoundRect(165, fieldY, 140, 35, 3, edit1 ? COL_EDIT : (sel1 ? COL_PANEL_LIGHT : COL_PANEL));
      if(sel1) tft.drawRoundRect(165, fieldY, 140, 35, 3, edit1 ? COL_EDIT : COL_ACCENT);
      
      tft.setTextColor(edit1 ? COL_BG : COL_TEXT_SEC);
      tft.setCursor(170, fieldY + 5);
      tft.print("Accion:");
      tft.setTextColor(edit1 ? COL_BG : COL_TEXT);
      tft.setCursor(170, fieldY + 18);
      tft.print("< ");
      tft.print(block.timerAction ? "INICIAR" : "DETENER");
      tft.print(" >");
      
      fieldY += 42;
      
      // Campo: Duracion (solo si es INICIAR)
      if(block.timerAction) {
        bool sel2 = (editField == 2);
        bool edit2 = (sel2 && inEditMode);
        tft.fillRoundRect(15, fieldY, 290, 35, 3, edit2 ? COL_EDIT : (sel2 ? COL_PANEL_LIGHT : COL_PANEL));
        if(sel2) tft.drawRoundRect(15, fieldY, 290, 35, 3, edit2 ? COL_EDIT : COL_ACCENT);
        
        tft.setTextColor(edit2 ? COL_BG : COL_TEXT_SEC);
        tft.setCursor(20, fieldY + 5);
        tft.print("Duracion:");
        if(edit2) tft.print(" [EDITANDO <->]");
        tft.setTextColor(edit2 ? COL_BG : COL_TEXT);
        tft.setCursor(20, fieldY + 18);
        tft.print("< ");
        tft.print(block.value);
        tft.print(" ms >");
      }
      break;
    }
    
    case BLOCK_GROUP: {
      tft.fillRoundRect(15, fieldY, 290, 20, 3, COL_WARNING);
      tft.setTextSize(1);
      tft.setTextColor(COL_BG);
      tft.setCursor(20, fieldY + 6);
      tft.print("ACCIONES SIMULTANEAS: ");
      tft.print(block.groupActionCount);
      tft.print("/");
      tft.print(MAX_GROUP_ACTIONS);
      
      fieldY += 28;
      
      for(int i = 0; i < MAX_GROUP_ACTIONS; i++) {
        bool sel = (editField == i);
        bool edit = (sel && inEditMode);
        bool active = (i < block.groupActionCount) && block.groupActions[i].active;
        
        tft.fillRoundRect(15, fieldY + i * 32, 290, 28, 3, edit ? COL_EDIT : (sel ? COL_PANEL_LIGHT : COL_PANEL));
        if(sel) tft.drawRoundRect(15, fieldY + i * 32, 290, 28, 3, edit ? COL_EDIT : COL_ACCENT);
        
        tft.setTextSize(1);
        tft.setTextColor(edit ? COL_BG : (sel ? COL_ACCENT : COL_TEXT_SEC));
        tft.setCursor(20, fieldY + i * 32 + 3);
        tft.print("Slot ");
        tft.print(i + 1);
        tft.print(":");
        
        tft.setCursor(20, fieldY + i * 32 + 15);
        if(active && block.groupActions[i].componentIdx < compCount) {
          tft.setTextColor(edit ? COL_BG : COMP_COLORS[components[block.groupActions[i].componentIdx].type]);
          tft.print("< ");
          tft.print(COMP_NAMES[components[block.groupActions[i].componentIdx].type]);
          tft.print(" -> ");
          uint8_t act = block.groupActions[i].action;
          tft.print(act == 2 ? "TOGGLE" : (act ? "ON" : "OFF"));
          tft.print(" >");
        } else {
          tft.setTextColor(edit ? COL_BG : COL_TEXT_DIM);
          tft.print("< Vacio - seleccionar >");
        }
      }
      break;
    }
    
    case BLOCK_ANALOG_WRITE: {
      // Campo: Componente (salida PWM)
      bool sel0 = (editField == 0);
      bool edit0 = (sel0 && inEditMode);
      tft.fillRoundRect(15, fieldY, 290, 35, 3, edit0 ? COL_EDIT : (sel0 ? COL_PANEL_LIGHT : COL_PANEL));
      if(sel0) tft.drawRoundRect(15, fieldY, 290, 35, 3, edit0 ? COL_EDIT : COL_ACCENT);
      
      tft.setTextSize(1);
      tft.setTextColor(edit0 ? COL_BG : COL_TEXT_SEC);
      tft.setCursor(25, fieldY + 5);
      tft.print("Componente:");
      if(edit0) tft.print(" [EDITANDO <->]");
      tft.setTextColor(edit0 ? COL_BG : COL_TEXT);
      tft.setCursor(25, fieldY + 20);
      if(block.componentIdx < compCount) {
        tft.print("< ");
        tft.print(components[block.componentIdx].name);
        tft.print(" (");
        tft.print(PIN_MAP[components[block.componentIdx].pinIdx].name);
        tft.print(") >");
      }
      
      fieldY += 42;
      
      // Campo: Valor PWM 0-255
      bool sel1 = (editField == 1);
      bool edit1 = (sel1 && inEditMode);
      tft.fillRoundRect(15, fieldY, 290, 50, 3, edit1 ? COL_EDIT : (sel1 ? COL_PANEL_LIGHT : COL_PANEL));
      if(sel1) tft.drawRoundRect(15, fieldY, 290, 50, 3, edit1 ? COL_EDIT : COL_ACCENT);
      
      tft.setTextSize(1);
      tft.setTextColor(edit1 ? COL_BG : COL_TEXT_SEC);
      tft.setCursor(25, fieldY + 5);
      tft.print("Valor PWM (0-255):");
      if(edit1) tft.print(" [EDITANDO <->]");
      
      tft.setTextSize(2);
      tft.setTextColor(edit1 ? COL_BG : COL_TEXT);
      tft.setCursor(25, fieldY + 25);
      tft.print("< ");
      tft.print(block.pwmValue);
      tft.print(" >");
      
      // Barra visual de intensidad
      int barW = map(block.pwmValue, 0, 255, 0, 200);
      tft.fillRoundRect(25, fieldY + 45, 200, 4, 1, COL_PANEL);
      tft.fillRoundRect(25, fieldY + 45, barW, 4, 1, COL_BLOCK_AWRITE);
      break;
    }
    
    case BLOCK_ANALOG_READ: {
      // Campo: Pin analogico
      bool sel0 = (editField == 0);
      bool edit0 = (sel0 && inEditMode);
      tft.fillRoundRect(15, fieldY, 290, 35, 3, edit0 ? COL_EDIT : (sel0 ? COL_PANEL_LIGHT : COL_PANEL));
      if(sel0) tft.drawRoundRect(15, fieldY, 290, 35, 3, edit0 ? COL_EDIT : COL_ACCENT);
      
      tft.setTextSize(1);
      tft.setTextColor(edit0 ? COL_BG : COL_TEXT_SEC);
      tft.setCursor(25, fieldY + 5);
      tft.print("Pin analogico:");
      if(edit0) tft.print(" [EDITANDO <->]");
      tft.setTextColor(edit0 ? COL_BG : COL_TEXT);
      tft.setCursor(25, fieldY + 20);
      tft.print("< ");
      tft.print(PIN_MAP[block.analogReadPin].name);
      tft.print(" (GPIO ");
      tft.print(PIN_MAP[block.analogReadPin].gpio);
      tft.print(") ");
      tft.print(PIN_MAP[block.analogReadPin].isAnalog ? "[ADC]" : "[DIG]");
      tft.print(" >");
      
      fieldY += 42;
      
      // Campo: Variable destino
      bool sel1 = (editField == 1);
      bool edit1 = (sel1 && inEditMode);
      tft.fillRoundRect(15, fieldY, 290, 35, 3, edit1 ? COL_EDIT : (sel1 ? COL_PANEL_LIGHT : COL_PANEL));
      if(sel1) tft.drawRoundRect(15, fieldY, 290, 35, 3, edit1 ? COL_EDIT : COL_ACCENT);
      
      tft.setTextSize(1);
      tft.setTextColor(edit1 ? COL_BG : COL_TEXT_SEC);
      tft.setCursor(25, fieldY + 5);
      tft.print("Variable destino:");
      if(edit1) tft.print(" [EDITANDO <->]");
      tft.setTextColor(edit1 ? COL_BG : COL_TEXT);
      tft.setCursor(25, fieldY + 20);
      tft.print("< V");
      tft.print(block.targetVarIndex + 1);
      tft.print(" (actual: ");
      tft.print(userVars[block.targetVarIndex].value);
      tft.print(") >");
      break;
    }
    
    case BLOCK_FUNC_DEF: {
      // Campo: Indice de funcion
      bool sel0 = (editField == 0);
      bool edit0 = (sel0 && inEditMode);
      tft.fillRoundRect(15, fieldY, 290, 35, 3, edit0 ? COL_EDIT : (sel0 ? COL_PANEL_LIGHT : COL_PANEL));
      if(sel0) tft.drawRoundRect(15, fieldY, 290, 35, 3, edit0 ? COL_EDIT : COL_ACCENT);
      
      tft.setTextSize(1);
      tft.setTextColor(edit0 ? COL_BG : COL_TEXT_SEC);
      tft.setCursor(25, fieldY + 5);
      tft.print("Funcion:");
      if(edit0) tft.print(" [EDITANDO <->]");
      tft.setTextColor(edit0 ? COL_BG : COL_TEXT);
      tft.setCursor(25, fieldY + 20);
      tft.print("< F");
      tft.print(block.funcIndex + 1);
      tft.print(": ");
      tft.print(userFunctions[block.funcIndex].name);
      tft.print(" >");
      
      fieldY += 42;
      
      // Info: bloques definidos
      tft.fillRoundRect(15, fieldY, 290, 40, 3, COL_PANEL);
      tft.setTextSize(1);
      tft.setTextColor(COL_TEXT_SEC);
      tft.setCursor(25, fieldY + 5);
      tft.print("Los bloques DESPUES de este DEF y");
      tft.setCursor(25, fieldY + 17);
      tft.print("ANTES del siguiente DEF se asignan a F");
      tft.print(block.funcIndex + 1);
      tft.setCursor(25, fieldY + 29);
      tft.setTextColor(COL_BLOCK_FUNC);
      tft.print("Estado: ");
      tft.print(userFunctions[block.funcIndex].defined ? "DEFINIDA" : "VACIA");
      break;
    }
    
    case BLOCK_FUNC_CALL: {
      // Campo: Funcion a llamar
      bool sel0 = (editField == 0);
      bool edit0 = (sel0 && inEditMode);
      tft.fillRoundRect(15, fieldY, 290, 35, 3, edit0 ? COL_EDIT : (sel0 ? COL_PANEL_LIGHT : COL_PANEL));
      if(sel0) tft.drawRoundRect(15, fieldY, 290, 35, 3, edit0 ? COL_EDIT : COL_ACCENT);
      
      tft.setTextSize(1);
      tft.setTextColor(edit0 ? COL_BG : COL_TEXT_SEC);
      tft.setCursor(25, fieldY + 5);
      tft.print("Llamar funcion:");
      if(edit0) tft.print(" [EDITANDO <->]");
      tft.setTextColor(edit0 ? COL_BG : COL_TEXT);
      tft.setCursor(25, fieldY + 20);
      tft.print("< F");
      tft.print(block.funcIndex + 1);
      tft.print(": ");
      tft.print(userFunctions[block.funcIndex].name);
      tft.print(" >");
      
      fieldY += 42;
      
      // Info de la funcion
      tft.fillRoundRect(15, fieldY, 290, 35, 3, COL_PANEL);
      tft.setTextSize(1);
      if(userFunctions[block.funcIndex].defined) {
        tft.setTextColor(COL_SUCCESS);
        tft.setCursor(25, fieldY + 8);
        tft.print("Contiene ");
        tft.print(userFunctions[block.funcIndex].blockCount);
        tft.print(" bloques - LISTA");
      } else {
        tft.setTextColor(COL_DANGER);
        tft.setCursor(25, fieldY + 8);
        tft.print("NO DEFINIDA - Agrega DEF FUNCION primero");
      }
      tft.setTextColor(COL_TEXT_DIM);
      tft.setCursor(25, fieldY + 22);
      tft.print("Se ejecutara toda la secuencia F");
      tft.print(block.funcIndex + 1);
      break;
    }
    
    default:
      tft.setTextColor(COL_TEXT_DIM);
      tft.setCursor(60, 100);
      tft.print("Este bloque no tiene parametros editables");
      break;
  }
  
  // Instrucciones
  tft.drawFastHLine(15, 210, 290, COL_LINE);
  tft.setTextSize(1);
  if(inEditMode) {
    tft.setTextColor(COL_EDIT);
    tft.setCursor(20, 218);
    tft.print("MODO EDICION: [<->] Cambiar valor");
    tft.setCursor(20, 228);
    tft.print("[A] Confirmar  [B] Cancelar");
  } else {
    tft.setTextColor(COL_TEXT_DIM);
    tft.setCursor(20, 218);
    tft.print("[Arriba/Abajo] Seleccionar campo");
    tft.setCursor(20, 228);
    tft.print("[A] Editar valor  [B] Volver");
  }
}

void drawAddBlockMenu() {
  tft.fillRoundRect(30, 30, 260, 195, 5, COL_PANEL);
  tft.drawRoundRect(30, 30, 260, 195, 5, COL_ACCENT);
  
  tft.setTextSize(1);
  tft.setTextColor(COL_TEXT);
  tft.setCursor(100, 38);
  tft.print("AGREGAR BLOQUE");
  
  tft.drawFastHLine(40, 50, 240, COL_LINE);
  
  const BlockType menuBlockTypes[] = {
    BLOCK_ACTION, BLOCK_ANALOG_WRITE, BLOCK_GROUP, BLOCK_WAIT, 
    BLOCK_IF, BLOCK_ELSE, BLOCK_ENDIF,
    BLOCK_REPEAT, BLOCK_ENDREPEAT, BLOCK_LOOP_START, 
    BLOCK_VAR_SET, BLOCK_ANALOG_READ, BLOCK_EVENT, BLOCK_TIMER,
    BLOCK_FUNC_DEF, BLOCK_FUNC_CALL
  };
  const int menuCount = 16;
  
  const char* shortDescs[] = {
    "ON/OFF/TOG", "PWM 0-255", "Simultaneo", "Pausar",
    "Condicion", "Si no...", "Cierra SI",
    "Bucle", "Cierra REP", "Marca loop",
    "V1-V5", "Sensor->Var", "Flanco", "T1-T3",
    "Definir", "Ejecutar"
  };
  
  int maxVisible = 8;
  static int menuScroll = 0;
  
  int currentIdx = 0;
  for(int i = 0; i < menuCount; i++) {
    if(menuBlockTypes[i] == addBlockType) { currentIdx = i; break; }
  }
  
  if(currentIdx < menuScroll) menuScroll = currentIdx;
  if(currentIdx >= menuScroll + maxVisible) menuScroll = currentIdx - maxVisible + 1;
  
  for(int i = 0; i < maxVisible && (menuScroll + i) < menuCount; i++) {
    int idx = menuScroll + i;
    int y = 55 + i * 18;
    bool sel = (menuBlockTypes[idx] == addBlockType);
    
    if(sel) {
      tft.fillRoundRect(40, y, 240, 16, 2, BLOCK_COLORS[menuBlockTypes[idx]]);
      tft.setTextColor(COL_BG);
    } else {
      tft.setTextColor(BLOCK_COLORS[menuBlockTypes[idx]]);
    }
    
    drawBlockIcon(45, y + 2, menuBlockTypes[idx]);
    
    tft.setCursor(55, y + 4);
    tft.print(BLOCK_NAMES[menuBlockTypes[idx]]);
    
    tft.setTextColor(sel ? COL_BG : COL_TEXT_DIM);
    tft.setCursor(140, y + 4);
    tft.print(shortDescs[idx]);
  }
  
  tft.setTextColor(COL_TEXT_DIM);
  tft.setCursor(60, 215);
  tft.print("[A] Agregar [B] Cancelar");
}

void drawDeleteConfirmation() {
  tft.fillRoundRect(60, 80, 200, 80, 5, COL_PANEL);
  tft.drawRoundRect(60, 80, 200, 80, 5, COL_DANGER);
  
  tft.setTextSize(1);
  tft.setTextColor(COL_DANGER);
  tft.setCursor(100, 90);
  tft.print("ELIMINAR BLOQUE?");
  
  tft.setTextColor(COL_TEXT_SEC);
  tft.setCursor(80, 108);
  tft.print("Bloque #");
  tft.print(blockToDelete + 1);
  tft.print(": ");
  tft.print(BLOCK_NAMES[currentProgram().blocks[blockToDelete].type]);
  
  tft.fillRoundRect(75, 130, 80, 22, 3, confirmDelete ? COL_DANGER : COL_PANEL_LIGHT);
  tft.drawRoundRect(75, 130, 80, 22, 3, COL_DANGER);
  tft.setTextColor(confirmDelete ? COL_TEXT : COL_DANGER);
  tft.setCursor(95, 137);
  tft.print("ELIMINAR");
  
  tft.fillRoundRect(165, 130, 80, 22, 3, !confirmDelete ? COL_PANEL_LIGHT : COL_PANEL);
  tft.drawRoundRect(165, 130, 80, 22, 3, COL_LINE);
  tft.setTextColor(!confirmDelete ? COL_TEXT : COL_TEXT_DIM);
  tft.setCursor(180, 137);
  tft.print("CANCELAR");
}

void drawProgramManager() {
  tft.fillRect(0, 18, SCREEN_W, SCREEN_H - 18, COL_BG);
  drawStatusBar();
  
  tft.setTextSize(1);
  tft.setTextColor(COL_TEXT);
  tft.setCursor(15, 25);
  tft.print("GESTOR DE PROGRAMAS");
  
  tft.setTextColor(COL_TEXT_SEC);
  tft.setCursor(200, 25);
  tft.print(programCount);
  tft.print("/");
  tft.print(MAX_PROGRAMS);
  
  tft.drawFastHLine(15, 38, 290, COL_ACCENT);
  
  for(int i = 0; i < MAX_PROGRAMS; i++) {
    int y = 50 + i * 35;
    bool sel = (menuIdx == i);
    bool exists = (i < programCount);
    bool current = (i == currentProgramIdx);
    
    if(exists) {
      tft.fillRoundRect(20, y, 280, 30, 3, sel ? COL_PANEL_LIGHT : COL_PANEL);
      tft.drawRoundRect(20, y, 280, 30, 3, sel ? COL_ACCENT : COL_LINE);
      
      if(current) {
        tft.fillCircle(35, y + 15, 5, COL_SUCCESS);
      }
      
      tft.setTextSize(1);
      tft.setTextColor(sel ? COL_ACCENT : COL_TEXT);
      tft.setCursor(50, y + 5);
      tft.print(programs[i].name);
      
      tft.setTextColor(COL_TEXT_SEC);
      tft.setCursor(50, y + 18);
      tft.print(programs[i].blockCount);
      tft.print(" bloques");
      
      if(sel && !current && programCount > 1) {
        tft.setTextColor(COL_DANGER);
        tft.setCursor(250, y + 12);
        tft.print("[->]DEL");
      }
    } else {
      tft.drawRoundRect(20, y, 280, 30, 3, sel ? COL_ACCENT : COL_LINE);
      tft.setTextSize(1);
      tft.setTextColor(sel ? COL_ACCENT : COL_TEXT_DIM);
      tft.setCursor(120, y + 12);
      tft.print("+ Nuevo programa");
    }
  }
  
  tft.drawFastHLine(15, 220, 290, COL_LINE);
  tft.setTextSize(1);
  tft.setTextColor(COL_TEXT_DIM);
  tft.setCursor(40, 228);
  tft.print("[JOY] Nav [A] Cargar [->] Eliminar [B] Volver");
}

// ============================================================================
// SECCION 26: CONFIGURACION
// ============================================================================

void drawConfigMenu() {
  initScreen();
  drawWaveFull();
  setWaveSafeZone(48, 215);
  drawTitle("CONFIGURACION", 28);
  tft.setCursor(50, 28);  // Centrar titulo
  tft.drawFastHLine(50, 48, 220, COL_ACCENT);
  
  const char* items[] = {"AUDIO", "INTERFAZ", "INFO SISTEMA", "MANTENIMIENTO"};
  const char* descs[] = {"Volumen y buzzer", "Tema visual", "Version y memoria", "Reiniciar dispositivo"};
  
  for(int i = 0; i < 4; i++) {
    int y = 60 + i * 40;
    bool sel = (configMenuIdx == i);
    
    if(sel) {
      tft.fillTriangle(15, y + 10, 23, y + 14, 15, y + 18, COL_ACCENT);
      tft.fillRoundRect(28, y, 280, 35, 3, COL_PANEL_LIGHT);
    } else {
      tft.fillRoundRect(28, y, 280, 35, 3, COL_PANEL);
      tft.drawRoundRect(28, y, 280, 35, 3, COL_LINE);
    }
    
    tft.setTextSize(1);
    tft.setTextColor(sel ? COL_ACCENT : COL_TEXT);
    tft.setCursor(40, y + 6);
    tft.print(items[i]);
    
    tft.setTextColor(COL_TEXT_SEC);
    tft.setCursor(40, y + 20);
    tft.print(descs[i]);
    
    tft.setTextColor(COL_TEXT_DIM);
    tft.setCursor(240, y + 12);
    switch(i) {
      case 0: tft.print(sysConfig.volume); tft.print("%"); break;
      case 1: {
        const char* tNames[] = {"OSCURO", "CLARO", "INVERTIDO", "PINK"};
        tft.print(tNames[sysConfig.themeId]);
        break;
      }
      case 2: tft.print("v"); tft.print(FIRMWARE_VERSION); break;
      case 3: tft.print("BOOT"); break;
    }
  }
  
  tft.fillRect(0, 212, 320, 28, COL_BG);
  tft.drawFastHLine(15, 215, 290, COL_LINE);
  tft.setTextSize(1);
  tft.setTextColor(COL_TEXT_DIM);
  tft.setCursor(50, 225);
  tft.print("[JOY] Nav [A] Entrar [B] Volver");
}

void drawAudioConfig() {
  initScreen();
  drawTitle("AUDIO", 28);
  tft.setCursor(120, 28);  // Centrar
  tft.drawFastHLine(120, 48, 80, COL_ACCENT);
  
  bool selVol = (editField == 0);
  bool editVol = (selVol && uiMode == UI_EDIT);
  
  tft.fillRoundRect(30, 70, 260, 60, 5, editVol ? COL_EDIT : (selVol ? COL_PANEL_LIGHT : COL_PANEL));
  if(selVol) tft.drawRoundRect(30, 70, 260, 60, 5, editVol ? COL_EDIT : COL_ACCENT);
  
  tft.setTextSize(1);
  tft.setTextColor(editVol ? COL_BG : (selVol ? COL_ACCENT : COL_TEXT));
  tft.setCursor(45, 80);
  tft.print("VOLUMEN");
  if(editVol) tft.print(" [EDITANDO]");
  
  tft.drawRect(45, 100, 200, 16, editVol ? COL_BG : COL_LINE);
  int volW = map(sysConfig.volume, 0, 100, 0, 196);
  tft.fillRect(47, 102, volW, 12, editVol ? COL_BG : COL_ACCENT);
  
  tft.setTextSize(2);
  tft.setTextColor(editVol ? COL_BG : (selVol ? COL_ACCENT : COL_TEXT));
  tft.setCursor(255, 98);
  tft.print(sysConfig.volume);
  
  bool selBuz = (editField == 1);
  bool editBuz = (selBuz && uiMode == UI_EDIT);
  
  tft.fillRoundRect(30, 145, 260, 50, 5, editBuz ? COL_EDIT : (selBuz ? COL_PANEL_LIGHT : COL_PANEL));
  if(selBuz) tft.drawRoundRect(30, 145, 260, 50, 5, editBuz ? COL_EDIT : COL_ACCENT);
  
  tft.setTextSize(1);
  tft.setTextColor(editBuz ? COL_BG : (selBuz ? COL_ACCENT : COL_TEXT));
  tft.setCursor(45, 155);
  tft.print("BUZZER");
  if(editBuz) tft.print(" [EDITANDO]");
  
  int toggleX = 200, toggleY = 160;
  tft.fillRoundRect(toggleX, toggleY, 50, 22, 11, sysConfig.buzzerEnabled ? COL_SUCCESS : COL_PANEL);
  tft.drawRoundRect(toggleX, toggleY, 50, 22, 11, sysConfig.buzzerEnabled ? COL_SUCCESS : COL_LINE);
  int circleX = sysConfig.buzzerEnabled ? toggleX + 36 : toggleX + 14;
  tft.fillCircle(circleX, toggleY + 11, 8, COL_TEXT);
  
  tft.setTextSize(1);
  tft.setTextColor(sysConfig.buzzerEnabled ? COL_SUCCESS : COL_TEXT_DIM);
  tft.setCursor(260, 168);
  tft.print(sysConfig.buzzerEnabled ? "ON" : "OFF");
  
  tft.drawFastHLine(15, 215, 290, COL_LINE);
  tft.setTextColor(COL_TEXT_DIM);
  tft.setCursor(20, 225);
  if(uiMode == UI_EDIT) tft.print("[ARR/ABJ] Ajustar valor [B] Salir edicion");
  else tft.print("[ARR/ABJ] Opcion [A] Editar [B] Guardar/Volver");
}

// editField layout para INTERFAZ:
// 0,1,2 = seleccion de tema (fila superior, IZQ/DER)
// 3     = toggle fondo animado (fila inferior)
// ARR/ABJ cambia entre filas, IZQ/DER navega dentro de la fila

void drawInterfaceConfig() {
  initScreen();
  drawTitle("INTERFAZ", 28);
  tft.setCursor(100, 28);
  tft.drawFastHLine(100, 48, 120, COL_ACCENT);
  
  // --- SECCION 1: Tema visual ---
  bool inThemeRow = (editField <= 3);
  tft.setTextSize(1);
  tft.setTextColor(inThemeRow ? COL_TEXT : COL_TEXT_SEC);
  tft.setCursor(75, 62);
  tft.print("Tema visual");
  
  const int cardW = 65, cardH = 60, cardY = 75, gap = 6;
  const int startX = (320 - (4 * cardW + 3 * gap)) / 2;
  
  for(int i = 0; i < 4; i++) {
    int x = startX + i * (cardW + gap);
    bool sel = (editField == i);
    bool active = (sysConfig.themeId == i);
    
    tft.fillRoundRect(x, cardY, cardW, cardH, 4, sel ? COL_PANEL_LIGHT : COL_PANEL);
    if(sel) tft.drawRoundRect(x, cardY, cardW, cardH, 4, COL_ACCENT);
    if(active) tft.fillCircle(x + cardW - 10, cardY + 7, 4, COL_SUCCESS);
    
    int px = x + 8, py = cardY + 8, pw = cardW - 16, ph = 22;
    
    if(i == 0) {
      tft.fillRect(px, py, pw, ph, 0x0841);
      tft.drawRect(px, py, pw, ph, 0x2945);
      tft.fillRect(px + 3, py + 3, 14, 4, 0xFB40);
      tft.fillRect(px + 3, py + 10, pw - 6, 3, 0x6B4D);
      tft.fillRect(px + 3, py + 16, pw - 12, 3, 0x39E7);
    } else if(i == 1) {
      tft.fillRect(px, py, pw, ph, 0xFFFF);
      tft.drawRect(px, py, pw, ph, 0xC618);
      tft.fillRect(px + 3, py + 3, 14, 4, 0xFB40);
      tft.fillRect(px + 3, py + 10, pw - 6, 3, 0x632C);
      tft.fillRect(px + 3, py + 16, pw - 12, 3, 0x9CD3);
    } else if(i == 2) {
      tft.fillRect(px, py, pw, ph, COL_INV_BG);
      tft.drawRect(px, py, pw, ph, COL_INV_BG_DARK);
      tft.fillRect(px + 3, py + 3, 14, 4, COL_INV_TEXT);
      tft.fillRect(px + 3, py + 10, pw - 6, 3, COL_INV_TEXT_SEC);
      tft.fillRect(px + 3, py + 16, pw - 12, 3, COL_INV_TEXT_DIM);
    } else {
      // PINK preview: fondo purpura oscuro, acento claret, texto blanco
      tft.fillRect(px, py, pw, ph, COL_PINK_BG);
      tft.drawRect(px, py, pw, ph, COL_PINK_PANEL);
      tft.fillRect(px + 3, py + 3, 14, 4, COL_PINK_ACCENT);
      tft.fillRect(px + 3, py + 10, pw - 6, 3, COL_PINK_TEXT_SEC);
      tft.fillRect(px + 3, py + 16, pw - 12, 3, COL_PINK_TEXT_DIM);
    }
    
    const char* names[] = {"OSCURO", "CLARO", "INVERT.", "PINK"};
    tft.setTextSize(1);
    tft.setTextColor(sel ? COL_ACCENT : COL_TEXT);
    int tw = strlen(names[i]) * 6;
    tft.setCursor(x + (cardW - tw) / 2, cardY + cardH - 12);
    tft.print(names[i]);
  }
  
  // --- SECCION 2: Fondo Animado ON/OFF ---
  bool selWave = (editField == 4);
  int waveY = cardY + cardH + 12;
  
  tft.fillRoundRect(25, waveY, 270, 32, 4, selWave ? COL_PANEL_LIGHT : COL_PANEL);
  if(selWave) tft.drawRoundRect(25, waveY, 270, 32, 4, COL_ACCENT);
  
  tft.setTextSize(1);
  tft.setTextColor(selWave ? COL_ACCENT : COL_TEXT);
  tft.setCursor(35, waveY + 11);
  tft.print("Fondo Animado");
  
  // Toggle visual ON/OFF
  int toggleX = 230, toggleY2 = waveY + 8;
  int toggleW = 40, toggleH = 16;
  if(sysConfig.waveEnabled) {
    tft.fillRoundRect(toggleX, toggleY2, toggleW, toggleH, 8, COL_SUCCESS);
    tft.fillCircle(toggleX + toggleW - 8, toggleY2 + 8, 6, 0xFFFF);
  } else {
    tft.fillRoundRect(toggleX, toggleY2, toggleW, toggleH, 8, COL_TEXT_DIM);
    tft.fillCircle(toggleX + 8, toggleY2 + 8, 6, 0xFFFF);
  }
  
  tft.setTextSize(1);
  tft.setTextColor(sysConfig.waveEnabled ? COL_SUCCESS : COL_TEXT_DIM);
  tft.setCursor(toggleX + toggleW + 5, waveY + 11);
  tft.print(sysConfig.waveEnabled ? "ON" : "OFF");
  
  // --- Footer ---
  tft.drawFastHLine(15, 215, 290, COL_LINE);
  tft.setTextColor(COL_TEXT_DIM);
  tft.setCursor(25, 225);
  if(inThemeRow) {
    tft.print("[IZQ/DER] Tema [ABJ] Ola [A] Aplicar");
  } else {
    tft.print("[ARR] Temas [A] Toggle ON/OFF [B] Volver");
  }
}

void drawSystemInfo() {
  initScreen();
  drawTitle("INFO SISTEMA", 28);
  tft.setCursor(70, 28);  // Centrar
  tft.drawFastHLine(70, 48, 180, COL_ACCENT);
  
  tft.drawRoundRect(25, 60, 270, 145, 5, COL_LINE);
  tft.fillRoundRect(26, 61, 268, 143, 5, COL_PANEL);
  
  int y = 75, labelX = 40, valueX = 170;
  
  tft.setTextSize(1);
  tft.setTextColor(COL_TEXT_SEC);
  tft.setCursor(labelX, y);
  tft.print("Version Firmware:");
  tft.setTextColor(COL_ACCENT);
  tft.setCursor(valueX, y);
  tft.print(FIRMWARE_VERSION);
  
  y += 22;
  tft.drawFastHLine(35, y - 5, 250, COL_LINE);
  tft.setTextColor(COL_TEXT_SEC);
  tft.setCursor(labelX, y);
  tft.print("Dispositivo:");
  tft.setTextColor(COL_TEXT);
  tft.setCursor(valueX, y);
  tft.print(DEVICE_NAME);
  
  y += 22;
  tft.drawFastHLine(35, y - 5, 250, COL_LINE);
  tft.setTextColor(COL_TEXT_SEC);
  tft.setCursor(labelX, y);
  tft.print("RAM Libre:");
  tft.setTextColor(COL_SUCCESS);
  tft.setCursor(valueX, y);
  tft.print(ESP.getFreeHeap() / 1024);
  tft.print(" KB");
  
  y += 22;
  tft.drawFastHLine(35, y - 5, 250, COL_LINE);
  tft.setTextColor(COL_TEXT_SEC);
  tft.setCursor(labelX, y);
  tft.print("Flash Total:");
  tft.setTextColor(COL_TEXT);
  tft.setCursor(valueX, y);
  tft.print(ESP.getFlashChipSize() / 1024 / 1024);
  tft.print(" MB");
  
  y += 22;
  tft.drawFastHLine(35, y - 5, 250, COL_LINE);
  tft.setTextColor(COL_TEXT_SEC);
  tft.setCursor(labelX, y);
  tft.print("CPU:");
  tft.setTextColor(COL_TEXT);
  tft.setCursor(valueX, y);
  tft.print("ESP32-S3 @ ");
  tft.print(ESP.getCpuFreqMHz());
  tft.print("MHz");
  
  tft.drawFastHLine(15, 215, 290, COL_LINE);
  tft.setTextColor(COL_TEXT_DIM);
  tft.setCursor(120, 225);
  tft.print("[B] Volver");
}

void drawMaintenanceScreen() {
  initScreen();
  drawTitle("MANTENIMIENTO", 28);
  tft.setCursor(60, 28);  // Centrar
  tft.drawFastHLine(60, 48, 200, COL_ACCENT);
  
  tft.fillRoundRect(30, 70, 260, 50, 5, COL_DANGER);
  tft.setTextSize(1);
  tft.setTextColor(COL_TEXT);
  tft.setCursor(50, 85);
  tft.print("! Esta accion reiniciara el dispositivo");
  tft.setCursor(50, 100);
  tft.print("  en modo de programacion (bootloader)");
  
  bool sel = (editField == 0);
  tft.fillRoundRect(80, 140, 160, 50, 5, sel ? COL_ACCENT : COL_PANEL);
  tft.drawRoundRect(80, 140, 160, 50, 5, COL_ACCENT);
  
  tft.setTextSize(2);
  tft.setTextColor(sel ? COL_BG : COL_ACCENT);
  tft.setCursor(95, 155);
  tft.print("REINICIAR");
  
  tft.setTextSize(1);
  tft.setTextColor(COL_TEXT_SEC);
  tft.setCursor(90, 200);
  tft.print("El dispositivo entrara en modo BOOT");
  
  tft.drawFastHLine(15, 215, 290, COL_LINE);
  tft.setTextColor(COL_TEXT_DIM);
  tft.setCursor(60, 225);
  tft.print("[A] Confirmar reinicio [B] Cancelar");
}

void enterBootloaderMode() {
  tft.fillScreen(COL_BG_DARK);
  tft.setTextSize(2);
  tft.setTextColor(COL_ACCENT);
  tft.setCursor(60, 100);
  tft.print("REINICIANDO...");
  
  tft.setTextSize(1);
  tft.setTextColor(COL_TEXT_SEC);
  tft.setCursor(50, 140);
  tft.print("Entrando en modo bootloader");
  
  delay(1000);
  ESP.restart();
}

// ============================================================================
// SECCION 27: PRUEBA DE COMPONENTES
// ============================================================================

int8_t testPinDHT = -1;
int8_t testPinTrig = -1;
int8_t testPinEcho = -1;
int8_t testPinPIR = -1;

void drawTestMenu() {
  initScreen();
  drawWaveFull();
  setWaveSafeZone(48, 225);
  drawTitle("PRUEBA COMPONENTES", 28);
  tft.setCursor(40, 28);  // Centrar
  tft.drawFastHLine(40, 48, 240, COL_ACCENT);
  
  const char* opts[] = {"ACOPLE DHT+ULTRA", "SENSOR DHT11", "ULTRASONICO", "PIR HC-SR501", "MOTORES", "LEDS", "CONTROL MANUAL"};
  const char* descs[] = {"Placa integrada", "Temperatura/Humedad", "Distancia cm", "Movimiento", "Probar velocidad", "Probar ON/OFF", "Joystick controla"};
  
  for(int i = 0; i < 7; i++) {
    int y = 55 + i * 24;
    bool sel = (testMenuIdx == i);
    
    if(sel) {
      tft.fillTriangle(12, y + 6, 20, y + 10, 12, y + 14, COL_ACCENT);
      tft.fillRoundRect(24, y, 285, 21, 2, COL_PANEL_LIGHT);
    } else {
      tft.fillRoundRect(24, y, 285, 21, 2, COL_PANEL);
    }
    
    tft.setTextSize(1);
    tft.setTextColor(sel ? COL_ACCENT : COL_TEXT);
    tft.setCursor(30, y + 3);
    tft.print(opts[i]);
    
    tft.setTextColor(COL_TEXT_DIM);
    tft.setCursor(30, y + 12);
    tft.print(descs[i]);
    
    tft.setCursor(230, y + 7);
    if(i == 0) {
      tft.setTextColor(COL_SUCCESS);
      tft.print("[FIJO]");
    } else if(i == 6) {
      tft.setTextColor(compCount > 0 ? COL_SUCCESS : COL_TEXT_DIM);
      tft.print("[");
      tft.print(compCount);
      tft.print(" comp]");
    } else {
      tft.setTextColor(COL_TEXT_SEC);
      tft.print("[CONFIG]");
    }
  }
  
  tft.fillRect(0, 222, 320, 18, COL_BG);
  tft.drawFastHLine(15, 225, 290, COL_LINE);
  tft.setTextSize(1);
  tft.setTextColor(COL_TEXT_DIM);
  tft.setCursor(40, 230);
  tft.print("[JOY] Nav [A] Entrar [B] Volver");
}

void initTestAcople() {
  pinMode(ULTRASONIC_TRIG, OUTPUT);
  pinMode(ULTRASONIC_ECHO, INPUT);
  markFullRedraw();
}

void updateTestAcople() {
  static unsigned long lastRead = 0;
  if(millis() - lastRead > 100) {
    lastRead = millis();
    digitalWrite(ULTRASONIC_TRIG, LOW);
    delayMicroseconds(2);
    digitalWrite(ULTRASONIC_TRIG, HIGH);
    delayMicroseconds(10);
    digitalWrite(ULTRASONIC_TRIG, LOW);
    long duration = pulseIn(ULTRASONIC_ECHO, HIGH, 30000);
    sensors.distance = (duration * 0.0343) / 2.0;
    if(sensors.distance < 2 || sensors.distance > 400) sensors.distance = 0;
  }
}

void drawTestAcople() {
  // --- CAPA ESTATICA: solo al entrar ---
  if(render.fullRedraw) {
    tft.fillScreen(COL_BG);
    drawStatusBar();
    
    tft.setTextSize(1);
    tft.setTextColor(COL_ACCENT);
    tft.setCursor(60, 25);
    tft.print("ACOPLE DHT + ULTRASONICO");
    
    tft.drawFastHLine(60, 38, 200, COL_LINE);
    
    tft.drawRoundRect(20, 50, 280, 80, 3, COL_LINE);
    tft.fillRoundRect(21, 51, 278, 20, 3, COL_PANEL);
    
    tft.setTextSize(1);
    tft.setTextColor(COL_INFO);
    tft.setCursor(30, 57);
    tft.print("ULTRASONICO (TRIG:A1 ECHO:A2)");
    
    tft.drawRect(30, 120, 260, 6, COL_LINE);
    
    tft.drawRoundRect(20, 145, 280, 60, 3, COL_PANEL);
    tft.setTextSize(1);
    tft.setTextColor(COL_TEXT_SEC);
    tft.setCursor(30, 155);
    tft.print("Esta prueba usa la placa 'Acople DHT'");
    tft.setCursor(30, 170);
    tft.print("con pines fijos: TRIG=A1(19) ECHO=A2(20)");
    tft.setCursor(30, 185);
    tft.setTextColor(COL_TEXT_DIM);
    tft.print("Para otros pines, usa el menu ULTRASONICO");
    
    tft.setTextColor(COL_TEXT_DIM);
    tft.setCursor(120, 225);
    tft.print("[B] Volver");
    
    render.fullRedraw = false;
    render.prevDistance = -1;  // Forzar primer dibujado de valor
  }
  
  // --- CAPA DINAMICA: solo si el valor cambio ---
  if((int)sensors.distance != (int)render.prevDistance) {
    render.prevDistance = sensors.distance;
    
    // Borrar solo el area del valor grande
    clearArea(22, 75, 276, 42);
    
    tft.setTextSize(4);
    if(sensors.distance > 0) {
      uint16_t col = (sensors.distance < 30) ? COL_DANGER : ((sensors.distance < 80) ? COL_ACCENT : COL_SUCCESS);
      tft.setTextColor(col);
      tft.setCursor(80, 85);
      tft.print((int)sensors.distance);
      tft.setTextSize(2);
      tft.print(" cm");
    } else {
      tft.setTextColor(COL_TEXT_DIM);
      tft.setCursor(120, 85);
      tft.print("---");
    }
    
    // Borrar y redibujar barra
    clearArea(32, 122, 256, 2);
    if(sensors.distance > 0) {
      int barW = map(constrain(sensors.distance, 0, 400), 0, 400, 0, 256);
      uint16_t col = (sensors.distance < 30) ? COL_DANGER : ((sensors.distance < 80) ? COL_ACCENT : COL_SUCCESS);
      tft.fillRect(32, 122, barW, 2, col);
    }
  }
}

void initTestDHT() {
  markFullRedraw();
  testPinDHT = -1;
  for(int i = 0; i < compCount; i++) {
    if(components[i].type == COMP_HUMIDITY) {
      testPinDHT = components[i].pinIdx;
      break;
    }
  }
}

void drawTestDHT() {
  static unsigned long lastUpdate = 0;
  
  if(millis() - lastUpdate < 500) return;  // DHT solo lee cada 2s, refrescar cada 500ms
  lastUpdate = millis();
  
  // --- CAPA ESTATICA ---
  if(render.fullRedraw) {
    tft.fillScreen(COL_BG);
    drawStatusBar();
    
    tft.setTextSize(2);
    tft.setTextColor(COL_TEXT);
    tft.setCursor(80, 28);
    tft.print("SENSOR DHT11");
    tft.drawFastHLine(80, 48, 160, COL_ACCENT);
    
    if(testPinDHT < 0) {
      tft.fillRoundRect(40, 80, 240, 80, 5, COL_PANEL);
      tft.setTextSize(1);
      tft.setTextColor(COL_WARNING);
      tft.setCursor(60, 100);
      tft.print("No hay sensor DHT configurado");
      tft.setTextColor(COL_TEXT_SEC);
      tft.setCursor(50, 120);
      tft.print("Agrega un sensor HUMEDAD desde");
      tft.setCursor(50, 135);
      tft.print("PROGRAMADOR > + COMPONENTE");
    } else {
      // Panel de temperatura
      tft.fillRoundRect(20, 60, 130, 100, 5, COL_PANEL);
      tft.drawRoundRect(20, 60, 130, 100, 5, COL_DANGER);
      
      // Termometro estatico (estructura)
      int baseY = 130;
      tft.fillCircle(50, baseY, 12, COL_PANEL_LIGHT);
      tft.fillRect(46, baseY - 55, 8, 55, COL_PANEL_LIGHT);
      for(int i = 0; i < 5; i++) {
        int y = baseY - 10 - i * 10;
        tft.drawFastHLine(56, y, 5, COL_TEXT_DIM);
      }
      
      tft.setTextSize(1);
      tft.setTextColor(COL_TEXT_SEC);
      tft.setCursor(70, 115);
      tft.print("TEMPERATURA");
      
      // Panel de humedad
      tft.fillRoundRect(170, 60, 130, 100, 5, COL_PANEL);
      tft.drawRoundRect(170, 60, 130, 100, 5, COL_INFO);
      
      tft.setTextSize(1);
      tft.setTextColor(COL_TEXT_SEC);
      tft.setCursor(220, 115);
      tft.print("HUMEDAD");
      
      // Barra de estado
      tft.fillRoundRect(20, 170, 280, 30, 5, COL_PANEL);
      tft.setTextSize(1);
      tft.setTextColor(COL_SUCCESS);
      tft.setCursor(30, 180);
      tft.print("SENSOR ACTIVO - Pin: ");
      tft.print(PIN_MAP[testPinDHT].name);
      
      tft.drawFastHLine(20, 215, 280, COL_LINE);
      tft.setTextColor(COL_TEXT_DIM);
      tft.setCursor(100, 225);
      tft.print("[B] Volver al menu");
    }
    
    render.fullRedraw = false;
    render.prevTemperature = -999;
    render.prevHumidity = -999;
  }
  
  if(testPinDHT < 0) return;
  
  // --- CAPA DINAMICA: solo valores que cambian ---
  bool tempChanged = ((int)sensors.temperature != (int)render.prevTemperature);
  bool humChanged = ((int)sensors.humidity != (int)render.prevHumidity);
  
  if(tempChanged) {
    render.prevTemperature = sensors.temperature;
    int baseY = 130;
    int mercuryHeight = map(constrain(sensors.temperature, 0, 50), 0, 50, 5, 50);
    
    // Redibujar mercurio del termometro
    tft.fillCircle(50, baseY, 8, COL_DANGER);
    tft.fillRect(48, baseY - 55, 4, 55, COL_PANEL_LIGHT);  // Limpiar tubo
    tft.fillRect(48, baseY - mercuryHeight, 4, mercuryHeight, COL_DANGER);
    
    // Redibujar valor temperatura
    clearArea(70, 80, 75, 30, COL_PANEL);
    tft.setTextSize(3);
    tft.setTextColor(COL_TEXT);
    tft.setCursor(70, 85);
    tft.print((int)sensors.temperature);
    tft.setTextSize(2);
    tft.print("C");
  }
  
  if(humChanged) {
    render.prevHumidity = sensors.humidity;
    
    // Redibujar valor humedad
    clearArea(220, 80, 75, 30, COL_PANEL);
    tft.setTextSize(3);
    tft.setTextColor(COL_TEXT);
    tft.setCursor(220, 85);
    tft.print((int)sensors.humidity);
    tft.setTextSize(2);
    tft.print("%");
  }
  
  // Icono de gota animada (redibujar en area pequena)
  static int dropY = 0;
  clearArea(190, 70, 25, 50, COL_PANEL);
  dropY = (dropY + 2) % 40;
  int dropPosY = 75 + dropY;
  tft.fillCircle(200, dropPosY, 6, COL_INFO);
  tft.fillTriangle(200, dropPosY - 10, 194, dropPosY, 206, dropPosY, COL_INFO);
  
  // Indicador parpadeante (area minima)
  clearArea(285, 180, 12, 12, COL_PANEL);
  if((millis() / 500) % 2 == 0) {
    tft.fillCircle(290, 185, 5, COL_SUCCESS);
  }
}

void initTestUltrasonic() {
  markFullRedraw();
  testPinTrig = -1;
  testPinEcho = -1;
  for(int i = 0; i < compCount; i++) {
    if(components[i].type == COMP_ULTRASONIC) {
      testPinTrig = components[i].pinIdx;
      testPinEcho = components[i].pinIdx2;
      break;
    }
  }
  // Si no hay ultrasonico configurado, usar pines por defecto
  if(testPinTrig < 0) {
    testPinTrig = 1;  // A1
    testPinEcho = 0;  // A2
  }
}

void drawTestUltrasonic() {
  static unsigned long lastUpdate = 0;
  static int radarAngle = 0;
  
  if(millis() - lastUpdate < 50) return;
  lastUpdate = millis();
  
  updateTestAcople();
  
  int centerX = 160;
  int centerY = 140;
  int maxRadius = 80;
  
  // --- CAPA ESTATICA ---
  if(render.fullRedraw) {
    tft.fillScreen(COL_BG);
    drawStatusBar();
    
    tft.setTextSize(2);
    tft.setTextColor(COL_TEXT);
    tft.setCursor(60, 25);
    tft.print("SENSOR ULTRASONICO");
    
    // Circulos concentricos (fijos)
    tft.drawCircle(centerX, centerY, 20, COL_LINE);
    tft.drawCircle(centerX, centerY, 40, COL_LINE);
    tft.drawCircle(centerX, centerY, 60, COL_LINE);
    tft.drawCircle(centerX, centerY, 80, COL_LINE);
    
    // Lineas de referencia (fijas)
    tft.drawFastHLine(centerX - maxRadius, centerY, maxRadius * 2, COL_LINE);
    tft.drawFastVLine(centerX, centerY - maxRadius, maxRadius * 2, COL_LINE);
    
    // Etiquetas de distancia (fijas)
    tft.setTextSize(1);
    tft.setTextColor(COL_TEXT_DIM);
    tft.setCursor(centerX + 22, centerY + 2);
    tft.print("50cm");
    tft.setCursor(centerX + 42, centerY + 2);
    tft.print("100cm");
    tft.setCursor(centerX + 62, centerY + 2);
    tft.print("150cm");
    
    // Paneles laterales (marcos fijos)
    tft.fillRoundRect(20, 55, 90, 45, 5, COL_PANEL);
    tft.setTextSize(1);
    tft.setTextColor(COL_TEXT_SEC);
    tft.setCursor(30, 60);
    tft.print("DISTANCIA");
    
    tft.fillRoundRect(210, 55, 90, 45, 5, COL_PANEL);
    tft.setTextSize(1);
    tft.setTextColor(COL_TEXT_SEC);
    tft.setCursor(220, 60);
    tft.print("ESTADO");
    
    tft.drawFastHLine(20, 225, 280, COL_LINE);
    tft.setTextSize(1);
    tft.setTextColor(COL_TEXT_DIM);
    tft.setCursor(100, 230);
    tft.print("[B] Volver al menu");
    
    render.fullRedraw = false;
    render.prevDistance = -1;
    radarAngle = 0;
  }
  
  // --- CAPA DINAMICA: radar animado ---
  // Borrar linea anterior del radar (dibujar en COL_BG)
  static int prevLineEndX = centerX, prevLineEndY = centerY;
  static int prevTrailX[5], prevTrailY[5];
  static int prevObjX = -1, prevObjY = -1;
  
  // Borrar estela anterior
  for(int i = 4; i >= 0; i--) {
    if(prevTrailX[i] != 0) {
      tft.drawLine(centerX, centerY, prevTrailX[i], prevTrailY[i], COL_BG);
    }
  }
  tft.drawLine(centerX, centerY, prevLineEndX, prevLineEndY, COL_BG);
  
  // Borrar punto objeto anterior
  if(prevObjX >= 0) {
    tft.fillCircle(prevObjX, prevObjY, 9, COL_BG);
    prevObjX = -1;
  }
  
  // Redibujar grid sobre las areas borradas
  tft.drawCircle(centerX, centerY, 20, COL_LINE);
  tft.drawCircle(centerX, centerY, 40, COL_LINE);
  tft.drawCircle(centerX, centerY, 60, COL_LINE);
  tft.drawCircle(centerX, centerY, 80, COL_LINE);
  tft.drawFastHLine(centerX - maxRadius, centerY, maxRadius * 2, COL_LINE);
  tft.drawFastVLine(centerX, centerY - maxRadius, maxRadius * 2, COL_LINE);
  
  // Dibujar nueva linea radar
  radarAngle = (radarAngle + 5) % 360;
  float radAngle = radarAngle * PI / 180.0;
  prevLineEndX = centerX + cos(radAngle) * maxRadius;
  prevLineEndY = centerY + sin(radAngle) * maxRadius;
  tft.drawLine(centerX, centerY, prevLineEndX, prevLineEndY, COL_SUCCESS);
  
  // Estela
  for(int i = 1; i < 5; i++) {
    float trailAngle = (radarAngle - i * 5) * PI / 180.0;
    prevTrailX[i] = centerX + cos(trailAngle) * maxRadius;
    prevTrailY[i] = centerY + sin(trailAngle) * maxRadius;
    uint16_t trailColor = (i == 1) ? COL_SUCCESS : COL_PANEL_LIGHT;
    tft.drawLine(centerX, centerY, prevTrailX[i], prevTrailY[i], trailColor);
  }
  
  // Punto del objeto detectado
  if(sensors.distance > 0 && sensors.distance < 200) {
    int objRadius = map(sensors.distance, 0, 200, 5, maxRadius);
    prevObjX = centerX + cos(radAngle) * objRadius;
    prevObjY = centerY + sin(radAngle) * objRadius;
    tft.fillCircle(prevObjX, prevObjY, 5, COL_DANGER);
    tft.drawCircle(prevObjX, prevObjY, 8, COL_DANGER);
  }
  
  // --- CAPA DINAMICA: valores de distancia (solo si cambio) ---
  if((int)sensors.distance != (int)render.prevDistance) {
    render.prevDistance = sensors.distance;
    
    // Actualizar valor distancia
    clearArea(30, 72, 70, 22, COL_PANEL);
    tft.setTextSize(2);
    tft.setTextColor(COL_ACCENT);
    tft.setCursor(30, 75);
    if(sensors.distance > 0 && sensors.distance < 400) {
      tft.print((int)sensors.distance);
      tft.print("cm");
    } else {
      tft.print("---");
    }
    
    // Actualizar estado
    clearArea(220, 72, 70, 22, COL_PANEL);
    tft.setCursor(220, 78);
    if(sensors.distance < 20) {
      tft.setTextColor(COL_DANGER);
      tft.print("MUY CERCA!");
    } else if(sensors.distance < 50) {
      tft.setTextColor(COL_WARNING);
      tft.print("CERCA");
    } else if(sensors.distance < 150) {
      tft.setTextColor(COL_SUCCESS);
      tft.print("NORMAL");
    } else {
      tft.setTextColor(COL_INFO);
      tft.print("LEJOS");
    }
  }
}

void initTestPIR() {
  markFullRedraw();
  testPinPIR = -1;
  pirDetected = false;
  for(int i = 0; i < compCount; i++) {
    if(components[i].type == COMP_PIR) {
      testPinPIR = components[i].pinIdx;
      break;
    }
  }
}

void drawTestPIR() {
  static unsigned long lastUpdate = 0;
  static int waveOffset = 0;
  static bool prevPirDrawn = false;
  
  if(millis() - lastUpdate < 100) return;
  lastUpdate = millis();
  
  // Leer sensor PIR
  bool movement = false;
  if(testPinPIR >= 0) {
    movement = digitalRead(PIN_MAP[testPinPIR].gpio) == HIGH;
  }
  
  if(movement && !pirDetected) {
    pirDetected = true;
    pirDetectTime = millis();
    sndWarning();
  }
  
  if(pirDetected && millis() - pirDetectTime > 3000) {
    pirDetected = false;
  }
  
  int centerX = 160;
  int centerY = 130;
  
  // --- CAPA ESTATICA ---
  if(render.fullRedraw) {
    tft.fillScreen(COL_BG);
    drawStatusBar();
    
    tft.setTextSize(2);
    tft.setTextColor(COL_TEXT);
    tft.setCursor(70, 25);
    tft.print("SENSOR PIR");
    
    if(testPinPIR < 0) {
      tft.fillRoundRect(40, 80, 240, 80, 5, COL_PANEL);
      tft.setTextSize(1);
      tft.setTextColor(COL_WARNING);
      tft.setCursor(55, 100);
      tft.print("No hay sensor PIR configurado");
      tft.setTextColor(COL_TEXT_SEC);
      tft.setCursor(50, 120);
      tft.print("Agrega un sensor PIR desde");
      tft.setCursor(50, 135);
      tft.print("PROGRAMADOR > + COMPONENTE");
    }
    
    tft.drawFastHLine(20, 230, 280, COL_LINE);
    tft.setTextSize(1);
    tft.setTextColor(COL_TEXT_DIM);
    tft.setCursor(100, 235);
    tft.print("[B] Volver al menu");
    
    render.fullRedraw = false;
    prevPirDrawn = !pirDetected;  // Forzar redibujado del estado
  }
  
  if(testPinPIR < 0) return;
  
  // --- CAPA DINAMICA: solo si el estado cambio o hay animacion activa ---
  if(pirDetected != prevPirDrawn || pirDetected) {
    prevPirDrawn = pirDetected;
    
    // Borrar area de deteccion
    clearArea(centerX - 85, centerY - 85, 170, 170);
    
    if(pirDetected) {
      waveOffset = (waveOffset + 10) % 60;
      
      for(int i = 0; i < 3; i++) {
        int radius = 30 + i * 25 + waveOffset / 3;
        uint16_t waveColor = (i == 0) ? COL_DANGER : ((i == 1) ? COL_WARNING : COL_ACCENT);
        
        for(int angle = -60; angle <= 60; angle += 5) {
          float rad = angle * PI / 180.0;
          int x1 = centerX + cos(rad) * radius;
          int y1 = centerY - sin(rad) * radius;
          int x2 = centerX + cos(rad) * (radius + 3);
          int y2 = centerY - sin(rad) * (radius + 3);
          tft.drawLine(x1, y1, x2, y2, waveColor);
        }
      }
      
      tft.fillCircle(centerX, centerY - 30, 15, COL_DANGER);
      tft.fillRoundRect(centerX - 20, centerY - 10, 40, 50, 5, COL_DANGER);
    } else {
      tft.drawCircle(centerX, centerY, 60, COL_PANEL_LIGHT);
      tft.drawCircle(centerX, centerY, 40, COL_PANEL_LIGHT);
      tft.drawCircle(centerX, centerY, 20, COL_PANEL_LIGHT);
      
      tft.fillRoundRect(centerX - 15, centerY - 10, 30, 20, 5, COL_INFO);
      tft.fillCircle(centerX, centerY, 5, COL_BG);
    }
    
    // Panel de estado
    clearArea(20, 190, 280, 35);
    tft.fillRoundRect(20, 190, 280, 35, 5, pirDetected ? COL_DANGER : COL_PANEL);
    tft.setTextSize(2);
    if(pirDetected) {
      tft.setTextColor(COL_TEXT);
      tft.setCursor(50, 200);
      tft.print("MOVIMIENTO DETECTADO!");
    } else {
      tft.setTextColor(COL_TEXT_SEC);
      tft.setCursor(80, 200);
      tft.print("Esperando...");
    }
  }
  
  // Indicador parpadeante (area minima)
  clearArea(22, 199, 18, 18, pirDetected ? COL_DANGER : COL_PANEL);
  if(pirDetected && (millis() / 200) % 2 == 0) {
    tft.fillCircle(30, 207, 8, COL_DANGER);
  } else {
    tft.drawCircle(30, 207, 8, COL_TEXT_DIM);
  }
}

void initTestMotors() {
  markFullRedraw();
  testMotorIdx = 0;
  motorDirection = 0;
  motorRunning = false;
  motorDuration = 2000;
  
  for(int i = 0; i < compCount; i++) {
    if(components[i].type == COMP_MOTOR) {
      testMotorIdx = i;
      break;
    }
  }
}

void drawTestMotors() {
  static int rotorAngle = 0;
  
  int motorX = 160;
  int motorY = 100;
  int motorR = 40;
  
  // --- CAPA ESTATICA ---
  if(render.fullRedraw) {
    tft.fillScreen(COL_BG);
    drawStatusBar();
    
    tft.setTextSize(2);
    tft.setTextColor(COL_TEXT);
    tft.setCursor(80, 25);
    tft.print("PRUEBA MOTOR");
    
    int motorCount = 0;
    for(int i = 0; i < compCount; i++) {
      if(components[i].type == COMP_MOTOR) motorCount++;
    }
    
    if(motorCount == 0) {
      tft.fillRoundRect(40, 80, 240, 80, 5, COL_PANEL);
      tft.setTextSize(1);
      tft.setTextColor(COL_WARNING);
      tft.setCursor(60, 100);
      tft.print("No hay motores configurados");
      tft.setTextColor(COL_TEXT_SEC);
      tft.setCursor(50, 120);
      tft.print("Agrega un MOTOR desde");
      tft.setCursor(50, 135);
      tft.print("PROGRAMADOR > + COMPONENTE");
    }
    
    tft.drawFastHLine(20, 225, 280, COL_LINE);
    tft.setTextColor(COL_TEXT_DIM);
    tft.setCursor(40, 230);
    tft.print("[Izq/Der] Girar  [A] Ejecutar  [B] Volver");
    
    render.fullRedraw = false;
    render.prevMotorSpeed = 255;  // Forzar redibujado
    render.prevMotorDir = 255;
  }
  
  int motorCount = 0;
  for(int i = 0; i < compCount; i++) {
    if(components[i].type == COMP_MOTOR) motorCount++;
  }
  if(motorCount == 0) return;
  
  // --- CAPA DINAMICA: motor animado y controles ---
  bool dirChanged = (motorDirection != render.prevMotorDir);
  
  // Redibujar rotor (siempre cuando el motor gira, o si cambio algo)
  if(motorRunning || dirChanged || render.prevMotorSpeed == 255) {
    // Borrar area del motor
    clearArea(motorX - motorR - 8, motorY - motorR - 8, (motorR + 8) * 2, (motorR + 8) * 2 + 30);
    
    // Carcasa
    tft.fillCircle(motorX, motorY, motorR + 5, COL_PANEL);
    tft.drawCircle(motorX, motorY, motorR + 5, COL_TEXT_DIM);
    
    // Rotor
    if(motorRunning) {
      rotorAngle += (motorDirection * 15);
      if(rotorAngle >= 360) rotorAngle -= 360;
      if(rotorAngle < 0) rotorAngle += 360;
    }
    
    uint16_t rotorColor = motorRunning ? COL_SUCCESS : COL_TEXT_DIM;
    for(int i = 0; i < 4; i++) {
      float angle = (rotorAngle + i * 90) * PI / 180.0;
      int x1 = motorX + cos(angle) * 10;
      int y1 = motorY + sin(angle) * 10;
      int x2 = motorX + cos(angle) * motorR;
      int y2 = motorY + sin(angle) * motorR;
      tft.drawLine(x1, y1, x2, y2, rotorColor);
      tft.fillCircle(x2, y2, 5, rotorColor);
    }
    
    tft.fillCircle(motorX, motorY, 12, COL_PANEL_LIGHT);
    tft.drawCircle(motorX, motorY, 12, rotorColor);
    
    // Flecha de direccion
    if(motorRunning && motorDirection != 0) {
      int arrowY = motorY + motorR + 20;
      if(motorDirection > 0) {
        tft.fillTriangle(motorX + 30, arrowY, motorX + 15, arrowY - 10, motorX + 15, arrowY + 10, COL_ACCENT);
        tft.fillRect(motorX - 20, arrowY - 5, 35, 10, COL_ACCENT);
      } else {
        tft.fillTriangle(motorX - 30, arrowY, motorX - 15, arrowY - 10, motorX - 15, arrowY + 10, COL_ACCENT);
        tft.fillRect(motorX - 15, arrowY - 5, 35, 10, COL_ACCENT);
      }
    }
  }
  
  // Controles de direccion (solo si cambio)
  if(dirChanged || render.prevMotorSpeed == 255) {
    render.prevMotorDir = motorDirection;
    render.prevMotorSpeed = 0;
    
    tft.fillRoundRect(20, 160, 130, 30, 5, motorDirection == -1 ? COL_ACCENT : COL_PANEL);
    tft.setTextSize(1);
    tft.setTextColor(motorDirection == -1 ? COL_BG : COL_TEXT);
    tft.setCursor(45, 170);
    tft.print("<< IZQUIERDA");
    
    tft.fillRoundRect(170, 160, 130, 30, 5, motorDirection == 1 ? COL_ACCENT : COL_PANEL);
    tft.setTextColor(motorDirection == 1 ? COL_BG : COL_TEXT);
    tft.setCursor(200, 170);
    tft.print("DERECHA >>");
    
    // Duracion
    tft.fillRoundRect(20, 195, 280, 25, 5, COL_PANEL);
    tft.setTextColor(COL_TEXT_SEC);
    tft.setCursor(30, 203);
    tft.print("Duracion: ");
    tft.setTextColor(COL_ACCENT);
    tft.print(motorDuration);
    tft.print(" ms   [Arriba/Abajo]");
  }
}

void updateTestMotors(bool btnA) {
  bool changed = false;
  
  int8_t dy = getDPadY();
  int8_t dx = getDPadX();
  
  // Cambiar duracion con arriba/abajo
  if(dy < 0) {
    int newDur = (int)motorDuration + 500;
    if(newDur > 10000) newDur = 10000;
    motorDuration = (uint16_t)newDur;
    changed = true;
    sndNav();
  } else if(dy > 0) {
    int newDur = (int)motorDuration - 500;
    if(newDur < 500) newDur = 500;
    motorDuration = (uint16_t)newDur;
    changed = true;
    sndNav();
  }
  
  // Seleccionar direccion con izquierda/derecha
  if(dx < 0 && !motorRunning) {
    motorDirection = -1;
    changed = true;
    sndNav();
  } else if(dx > 0 && !motorRunning) {
    motorDirection = 1;
    changed = true;
    sndNav();
  }
  
  // Ejecutar motor con A
  if(btnA && motorDirection != 0 && !motorRunning) {
    motorRunning = true;
    motorStartTime = millis();
    sndConfirm();
    changed = true;
  }
  
  // Detener motor si termino duracion
  if(motorRunning && millis() - motorStartTime >= motorDuration) {
    motorRunning = false;
    motorDirection = 0;
    changed = true;
  }
  
  if(changed) {
    drawTestMotors();
  }
}

void initTestLeds() {
  markFullRedraw();
  selectedLedIdx = 0;
  
  for(int i = 0; i < MAX_COMPONENTS; i++) {
    testLedStates[i] = false;
  }
}

void drawTestLeds() {
  // --- CAPA ESTATICA ---
  if(render.fullRedraw) {
    tft.fillScreen(COL_BG);
    drawStatusBar();
    
    tft.setTextSize(2);
    tft.setTextColor(COL_TEXT);
    tft.setCursor(90, 25);
    tft.print("PRUEBA LEDS");
    
    tft.drawFastHLine(20, 210, 280, COL_LINE);
    tft.setTextSize(1);
    tft.setTextColor(COL_TEXT_DIM);
    tft.setCursor(30, 220);
    tft.print("[Izq/Der] Seleccionar  [A] Encender/Apagar");
    tft.setCursor(100, 232);
    tft.print("[B] Volver al menu");
    
    render.fullRedraw = false;
    memset(render.prevLedStates, 255, sizeof(render.prevLedStates));  // Forzar redibujado
  }
  
  // Contar LEDs configurados
  int ledCount = 0;
  int ledIndices[MAX_COMPONENTS];
  for(int i = 0; i < compCount; i++) {
    if(components[i].type == COMP_LED) {
      ledIndices[ledCount] = i;
      ledCount++;
    }
  }
  
  if(ledCount == 0) {
    tft.fillRoundRect(40, 80, 240, 80, 5, COL_PANEL);
    tft.setTextSize(1);
    tft.setTextColor(COL_WARNING);
    tft.setCursor(70, 100);
    tft.print("No hay LEDs configurados.");
    tft.setTextColor(COL_TEXT_SEC);
    tft.setCursor(50, 120);
    tft.print("Agrega LEDs en el Programador.");
  } else {
    // Dibujar LEDs en cuadricula visual
    int cols = (ledCount < 4) ? ledCount : 4;
    int startX = 160 - (cols * 40);
    int startY = 70;
    
    for(int i = 0; i < ledCount; i++) {
      int col = i % 4;
      int row = i / 4;
      int x = startX + col * 80;
      int y = startY + row * 60;
      
      bool isSelected = (i == selectedLedIdx);
      bool isOn = testLedStates[ledIndices[i]];
      
      // Codificar estado: bit0=on/off, bit1=selected
      uint8_t stateCode = (isOn ? 1 : 0) | (isSelected ? 2 : 0);
      if(render.prevLedStates[i] == stateCode) continue;
      render.prevLedStates[i] = stateCode;
      
      // Borrar area de este LED
      clearArea(x - 6, y - 6, 72, 62);
      
      // Marco de seleccion
      if(isSelected) {
        tft.drawRoundRect(x - 5, y - 5, 70, 55, 5, COL_ACCENT);
      }
      
      // LED visual con animacion
      int ledCenterX = x + 30;
      int ledCenterY = y + 15;
      
      if(isOn) {
        // LED encendido con efecto de brillo
        tft.fillCircle(ledCenterX, ledCenterY, 18, COL_SUCCESS);
        tft.fillCircle(ledCenterX, ledCenterY, 12, 0xAFE5);  // Verde claro
        tft.fillCircle(ledCenterX - 3, ledCenterY - 3, 4, 0xFFFF);  // Reflejo
        
        // Rayos de luz
        for(int r = 0; r < 8; r++) {
          float angle = r * 45 * PI / 180.0;
          int x1 = ledCenterX + cos(angle) * 20;
          int y1 = ledCenterY + sin(angle) * 20;
          int x2 = ledCenterX + cos(angle) * 25;
          int y2 = ledCenterY + sin(angle) * 25;
          tft.drawLine(x1, y1, x2, y2, COL_SUCCESS);
        }
      } else {
        // LED apagado
        tft.fillCircle(ledCenterX, ledCenterY, 15, COL_PANEL);
        tft.drawCircle(ledCenterX, ledCenterY, 15, COL_TEXT_DIM);
      }
      
      // Nombre del LED
      tft.setTextSize(1);
      tft.setTextColor(isSelected ? COL_ACCENT : COL_TEXT_SEC);
      tft.setCursor(x + 5, y + 38);
      tft.print(components[ledIndices[i]].name);
      
      // Pin
      tft.setTextColor(COL_TEXT_DIM);
      tft.setCursor(x + 5, y + 48);
      tft.print("Pin:");
      tft.print(PIN_MAP[components[ledIndices[i]].pinIdx].name);
    }
  }
  
}

void updateTestLeds(bool btnA) {
  // Contar LEDs
  int ledCount = 0;
  int ledIndices[MAX_COMPONENTS];
  for(int i = 0; i < compCount; i++) {
    if(components[i].type == COMP_LED) {
      ledIndices[ledCount] = i;
      ledCount++;
    }
  }
  
  if(ledCount == 0) return;
  
  bool changed = false;
  static bool prevBtnALed = false;
  
  int8_t dx = getDPadX();
  
  // Navegar entre LEDs
  if(dx < 0) {
    selectedLedIdx = (selectedLedIdx == 0) ? ledCount - 1 : selectedLedIdx - 1;
    changed = true;
    sndNav();
  } else if(dx > 0) {
    selectedLedIdx = (selectedLedIdx >= ledCount - 1) ? 0 : selectedLedIdx + 1;
    changed = true;
    sndNav();
  }
  
  // Toggle LED con boton A
  if(btnA && !prevBtnALed) {
    int compIdx = ledIndices[selectedLedIdx];
    testLedStates[compIdx] = !testLedStates[compIdx];
    
    // Controlar el LED fisico
    int pin = PIN_MAP[components[compIdx].pinIdx].gpio;
    pinMode(pin, OUTPUT);
    digitalWrite(pin, testLedStates[compIdx] ? HIGH : LOW);
    
    changed = true;
    sndSelect();
  }
  prevBtnALed = btnA;
  
  if(changed) {
    drawTestLeds();
  }
}

void drawManualControl() {
  // --- CAPA ESTATICA ---
  if(render.fullRedraw) {
    tft.fillScreen(COL_BG);
    drawStatusBar();
    
    tft.setTextSize(1);
    tft.setTextColor(COL_ACCENT);
    tft.setCursor(90, 25);
    tft.print("CONTROL MANUAL");
    
    tft.drawFastHLine(90, 38, 140, COL_LINE);
    
    tft.setTextColor(COL_TEXT_DIM);
    tft.setCursor(120, 225);
    tft.print("[B] Volver");
    
    render.fullRedraw = false;
    render.prevManualIdx = 255;  // Forzar redibujado
  }
  
  // Solo redibujar contenido si cambio el componente seleccionado o su estado
  bool needsContentRedraw = (manualControlIdx != render.prevManualIdx);
  if(!needsContentRedraw && compCount > 0) {
    Component &c = components[manualControlIdx];
    needsContentRedraw = (c.enabled != render.prevCompEnabled) || (c.value != render.prevCompValue);
  }
  
  if(!needsContentRedraw) return;
  
  // Guardar estado actual en cache
  render.prevManualIdx = manualControlIdx;
  if(compCount > 0) {
    render.prevCompEnabled = components[manualControlIdx].enabled;
    render.prevCompValue = components[manualControlIdx].value;
  }
  
  // Borrar solo area de contenido (entre titulo y footer)
  clearArea(0, 42, SCREEN_W, 178);
  
  if(compCount == 0) {
    tft.fillRoundRect(40, 80, 240, 80, 5, COL_PANEL);
    tft.setTextSize(1);
    tft.setTextColor(COL_WARNING);
    tft.setCursor(55, 100);
    tft.print("No hay componentes configurados");
    tft.setTextColor(COL_TEXT_SEC);
    tft.setCursor(50, 120);
    tft.print("Agrega componentes desde el");
    tft.setCursor(50, 135);
    tft.print("PROGRAMADOR > + COMPONENTE");
  } else {
    Component &c = components[manualControlIdx];
    
    tft.fillRoundRect(30, 50, 260, 80, 5, COL_PANEL_LIGHT);
    tft.drawRoundRect(30, 50, 260, 80, 5, COMP_COLORS[c.type]);
    
    drawIcon(40, 60, c.type, false);
    
    tft.setTextSize(2);
    tft.setTextColor(COMP_COLORS[c.type]);
    tft.setCursor(70, 60);
    tft.print(COMP_NAMES[c.type]);
    
    tft.setTextSize(1);
    tft.setTextColor(COL_TEXT_SEC);
    tft.setCursor(70, 82);
    tft.print("Pin: ");
    tft.print(PIN_MAP[c.pinIdx].name);
    tft.print(" (GPIO ");
    tft.print(PIN_MAP[c.pinIdx].gpio);
    tft.print(")");
    
    tft.setCursor(70, 100);
    if(c.type == COMP_LED || c.type == COMP_BUZZER) {
      tft.setTextColor(c.enabled ? COL_SUCCESS : COL_DANGER);
      tft.print("Estado: ");
      tft.print(c.enabled ? "ENCENDIDO" : "APAGADO");
    } else if(c.type == COMP_MOTOR) {
      tft.setTextColor(COL_COMP_MOTOR);
      tft.print("Velocidad: ");
      tft.print(c.value);
      tft.print("/255");
    } else if(c.type == COMP_SERVO) {
      tft.setTextColor(COL_COMP_SERVO);
      tft.print("Angulo: ");
      tft.print(c.value);
      tft.print(" grados");
    } else if(c.type == COMP_BUTTON) {
      bool state = digitalRead(PIN_MAP[c.pinIdx].gpio) == LOW;
      tft.setTextColor(state ? COL_SUCCESS : COL_TEXT_DIM);
      tft.print("Estado: ");
      tft.print(state ? "PRESIONADO" : "SUELTO");
    } else if(c.type == COMP_HUMIDITY) {
      tft.setTextColor(COL_COMP_HUMIDITY);
      tft.print("T:");
      tft.print(sensors.temperature, 1);
      tft.print("C H:");
      tft.print(sensors.humidity, 1);
      tft.print("%");
    }
    
    tft.setTextSize(1);
    tft.setTextColor(COL_TEXT_DIM);
    tft.setCursor(110, 140);
    tft.print("< ");
    tft.setTextColor(COL_TEXT);
    tft.print(manualControlIdx + 1);
    tft.print("/");
    tft.print(compCount);
    tft.setTextColor(COL_TEXT_DIM);
    tft.print(" >");
    
    tft.fillRoundRect(20, 155, 280, 55, 3, COL_PANEL);
    tft.setTextSize(1);
    tft.setTextColor(COL_TEXT_SEC);
    tft.setCursor(30, 165);
    tft.print("[IZQ/DER] Cambiar componente");
    
    tft.setCursor(30, 180);
    if(c.type == COMP_LED || c.type == COMP_BUZZER) {
      tft.print("[A] Toggle ON/OFF");
    } else if(c.type == COMP_MOTOR) {
      tft.print("[ARR/ABJ] Ajustar velocidad [A] Apagar");
    } else if(c.type == COMP_SERVO) {
      tft.print("[ARR/ABJ] Ajustar angulo");
    } else if(c.type == COMP_BUTTON || c.type == COMP_HUMIDITY) {
      tft.setTextColor(COL_TEXT_DIM);
      tft.print("(Solo lectura - sensor de entrada)");
    }
  }
  
}

// ============================================================================
// SECCION 28: EJECUCION DE PROGRAMA
// ============================================================================

void executeAction(uint8_t compIdx, uint8_t action) {
  if(compIdx >= compCount) return;
  Component &c = components[compIdx];
  int gpio = PIN_MAP[c.pinIdx].gpio;
  
  switch(c.type) {
    case COMP_LED:
    case COMP_BUZZER:
      if(action == 2) c.enabled = !c.enabled;
      else c.enabled = (action == 1);
      pinMode(gpio, OUTPUT);
      digitalWrite(gpio, c.enabled ? HIGH : LOW);
      break;
      
    case COMP_MOTOR:
      if(action == 0) { c.enabled = false; c.value = 0; }
      else if(action == 1) { c.enabled = true; c.value = 255; }
      else if(action == 2) { c.enabled = !c.enabled; c.value = c.enabled ? 255 : 0; }
      else { c.enabled = (action > 0); c.value = action; }
      analogWrite(gpio, c.value);
      break;
      
    case COMP_SERVO:
      c.value = constrain(action, 0, 180);
      c.enabled = true;
      if(!servos[compIdx].attached()) {
        servos[compIdx].attach(gpio);
      }
      servos[compIdx].write(c.value);
      break;
      
    default: break;
  }
}

bool evaluateCondition(ProgramBlock &block) {
  if(block.sensorCompIdx >= compCount) return false;
  Component &c = components[block.sensorCompIdx];
  
  int16_t sensorValue = 0;
  switch(block.sensorVal) {
    case VAL_TEMP: sensorValue = (int16_t)sensors.temperature; break;
    case VAL_HUMID: sensorValue = (int16_t)sensors.humidity; break;
    case VAL_DIST: sensorValue = (int16_t)sensors.distance; break;
    case VAL_STATE: sensorValue = c.currentState ? 1 : 0; break;
    case VAL_ANALOG: {
      int gpio = PIN_MAP[c.pinIdx].gpio;
      sensorValue = (int16_t)analogRead(gpio);
      break;
    }
    case VAL_VAR: {
      // Usar varIndex del bloque como indice de variable
      uint8_t vi = block.varIndex;
      if(vi < MAX_VARIABLES) sensorValue = userVars[vi].value;
      break;
    }
  }
  
  bool result = false;
  switch(block.op) {
    case OP_GT:  result = (sensorValue > block.value); break;
    case OP_LT:  result = (sensorValue < block.value); break;
    case OP_GTE: result = (sensorValue >= block.value); break;
    case OP_LTE: result = (sensorValue <= block.value); break;
    case OP_EQ:  result = (sensorValue == block.value); break;
    case OP_NEQ: result = (sensorValue != block.value); break;
  }
  
  // Evaluar condicion compuesta si existe
  if(block.logicOp != LOGIC_NONE) {
    bool secondResult = false;
    SecondCondition &sc = block.secondCond;
    if(sc.sensorCompIdx < compCount) {
      Component &c2 = components[sc.sensorCompIdx];
      int16_t val2 = 0;
      switch(sc.sensorVal) {
        case VAL_TEMP: val2 = (int16_t)sensors.temperature; break;
        case VAL_HUMID: val2 = (int16_t)sensors.humidity; break;
        case VAL_DIST: val2 = (int16_t)sensors.distance; break;
        case VAL_STATE: val2 = c2.currentState ? 1 : 0; break;
        case VAL_ANALOG: val2 = (int16_t)analogRead(PIN_MAP[c2.pinIdx].gpio); break;
        case VAL_VAR: {
          // Usar varIndex de la condicion principal (secondCond no tiene campo propio)
          uint8_t vi2 = block.varIndex;
          if(vi2 < MAX_VARIABLES) val2 = userVars[vi2].value;
          break;
        }
      }
      switch(sc.op) {
        case OP_GT:  secondResult = (val2 > sc.value); break;
        case OP_LT:  secondResult = (val2 < sc.value); break;
        case OP_GTE: secondResult = (val2 >= sc.value); break;
        case OP_LTE: secondResult = (val2 <= sc.value); break;
        case OP_EQ:  secondResult = (val2 == sc.value); break;
        case OP_NEQ: secondResult = (val2 != sc.value); break;
      }
    }
    
    if(block.logicOp == LOGIC_AND) result = result && secondResult;
    else if(block.logicOp == LOGIC_OR) result = result || secondResult;
  }
  
  return result;
}

void buildFunctionsFromProgram() {
  // Escanear el programa actual buscando BLOCK_FUNC_DEF
  // Los bloques despues de un FUNC_DEF (hasta el siguiente FUNC_DEF o fin) 
  // se asignan a la funcion indicada
  Program &prog = currentProgram();
  
  // Resetear funciones existentes
  for(int i = 0; i < MAX_FUNCTIONS; i++) {
    userFunctions[i].blockCount = 0;
    userFunctions[i].defined = false;
  }
  
  int currentFunc = -1;  // No estamos dentro de ninguna funcion
  
  for(int i = 0; i < prog.blockCount; i++) {
    ProgramBlock &b = prog.blocks[i];
    
    if(b.type == BLOCK_FUNC_DEF) {
      // Empezar a recopilar para esta funcion
      currentFunc = b.funcIndex;
      if(currentFunc >= MAX_FUNCTIONS) currentFunc = -1;
      continue;
    }
    
    // Si estamos dentro de una definicion, copiar el bloque
    if(currentFunc >= 0) {
      // Otro FUNC_DEF o bloques estructurales terminan la definicion
      if(b.type == BLOCK_FUNC_CALL && b.funcIndex == currentFunc) {
        // Recursion no permitida, ignorar
        continue;
      }
      
      UserFunction &fn = userFunctions[currentFunc];
      if(fn.blockCount < MAX_FUNC_BLOCKS) {
        fn.blocks[fn.blockCount] = b;
        fn.blockCount++;
        fn.defined = true;
      }
    }
  }
}

void startExecution() {
  execState.running = true;
  execState.currentBlock = 0;
  execState.blockStartTime = millis();
  execState.repeatStackPtr = 0;
  execState.skipToEndif = false;
  execState.loopCount = 0;
  execState.initialPartDone = false;
  
  // Construir funciones antes de ejecutar
  buildFunctionsFromProgram();
  
  initTimers();
  initVariables();
  
  // Inicializar pines de componentes
  for(int i = 0; i < compCount; i++) {
    int gpio = PIN_MAP[components[i].pinIdx].gpio;
    if(isInputComponent(components[i].type)) {
      pinMode(gpio, INPUT_PULLUP);
    } else if(components[i].type == COMP_SERVO) {
      servos[i].attach(gpio);
    } else {
      pinMode(gpio, OUTPUT);
    }
  }
  
  tft.fillScreen(COL_BG);
  drawStatusBar();
}

void stopExecution() {
  execState.running = false;
  runScreenInit = false;  // Reset pantalla para proxima ejecucion
  
  // Apagar todos los componentes
  for(int i = 0; i < compCount; i++) {
    Component &c = components[i];
    int gpio = PIN_MAP[c.pinIdx].gpio;
    
    if(c.type == COMP_LED || c.type == COMP_BUZZER || c.type == COMP_MOTOR) {
      c.enabled = false;
      c.value = 0;
      digitalWrite(gpio, LOW);
    }
    if(c.type == COMP_SERVO && servos[i].attached()) {
      servos[i].detach();
    }
  }
}

void executeProgram() {
  if(!execState.running) return;
  
  Program &prog = currentProgram();
  updateButtonStates();
  updateTimers();
  
  if(execState.currentBlock >= prog.blockCount) {
    if(prog.runOnce) {
      stopExecution();
      currentState = STATE_PROGRAMMER;
      drawProgrammer();
      return;
    } else {
      execState.loopCount++;
      if(prog.loopStartBlock >= 0 && !execState.initialPartDone) {
        execState.initialPartDone = true;
      }
      execState.currentBlock = (prog.loopStartBlock >= 0) ? prog.loopStartBlock : 0;
      execState.repeatStackPtr = 0;
    }
  }
  
  ProgramBlock &block = prog.blocks[execState.currentBlock];
  
  if(execState.skipToEndif) {
    if(block.type == BLOCK_ELSE && block.indent == execState.skipIndent) {
      execState.skipToEndif = false;
    } else if(block.type == BLOCK_ENDIF && block.indent <= execState.skipIndent) {
      execState.skipToEndif = false;
    }
    execState.currentBlock++;
    execState.blockStartTime = millis();
    return;
  }
  
  switch(block.type) {
    case BLOCK_ACTION:
      executeAction(block.componentIdx, block.action);
      execState.currentBlock++;
      execState.blockStartTime = millis();
      break;
      
    case BLOCK_GROUP:
      for(int i = 0; i < block.groupActionCount; i++) {
        if(block.groupActions[i].active) {
          executeAction(block.groupActions[i].componentIdx, block.groupActions[i].action);
        }
      }
      execState.currentBlock++;
      execState.blockStartTime = millis();
      break;
      
    case BLOCK_WAIT:
      if(millis() - execState.blockStartTime >= block.value) {
        execState.currentBlock++;
        execState.blockStartTime = millis();
      }
      break;
      
    case BLOCK_IF: {
      bool condition = evaluateCondition(block);
      if(condition) {
        execState.currentBlock++;
      } else {
        execState.skipToEndif = true;
        execState.skipIndent = block.indent;
        execState.currentBlock++;
      }
      execState.blockStartTime = millis();
      break;
    }
      
    case BLOCK_ELSE:
      execState.skipToEndif = true;
      execState.skipIndent = block.indent;
      execState.currentBlock++;
      execState.blockStartTime = millis();
      break;
      
    case BLOCK_ENDIF:
      execState.currentBlock++;
      execState.blockStartTime = millis();
      break;
      
    case BLOCK_REPEAT:
      if(execState.repeatStackPtr < 10) {
        execState.repeatCounters[execState.repeatStackPtr] = 
          (block.repeatCount == 0) ? 255 : block.repeatCount;
        execState.repeatStartBlocks[execState.repeatStackPtr] = execState.currentBlock;
        execState.repeatStackPtr++;
      }
      execState.currentBlock++;
      execState.blockStartTime = millis();
      break;
      
    case BLOCK_ENDREPEAT:
      if(execState.repeatStackPtr > 0) {
        uint8_t idx = execState.repeatStackPtr - 1;
        if(execState.repeatCounters[idx] == 255) {
          execState.currentBlock = execState.repeatStartBlocks[idx] + 1;
        } else {
          execState.repeatCounters[idx]--;
          if(execState.repeatCounters[idx] > 0) {
            execState.currentBlock = execState.repeatStartBlocks[idx] + 1;
          } else {
            execState.repeatStackPtr--;
            execState.currentBlock++;
          }
        }
      } else {
        execState.currentBlock++;
      }
      execState.blockStartTime = millis();
      break;
      
    case BLOCK_LOOP_START:
      execState.currentBlock++;
      execState.blockStartTime = millis();
      break;
      
    case BLOCK_VAR_SET:
      if(block.varIndex < MAX_VARIABLES) {
        userVars[block.varIndex].value = block.varValue;
        userVars[block.varIndex].used = true;
      }
      execState.currentBlock++;
      execState.blockStartTime = millis();
      break;
      
    case BLOCK_EVENT: {
      bool eventOccurred = checkButtonEvent(block.componentIdx, block.eventType);
      if(eventOccurred) {
        execState.currentBlock++;
        execState.blockStartTime = millis();
      }
      break;
    }
      
    case BLOCK_TIMER:
      if(block.timerAction) {
        startTimer(block.timerIndex, block.value);
      } else {
        stopTimer(block.timerIndex);
      }
      execState.currentBlock++;
      execState.blockStartTime = millis();
      break;
    
    case BLOCK_ANALOG_WRITE: {
      // Escribir PWM arbitrario en el pin del componente
      if(block.componentIdx < compCount) {
        Component &c = components[block.componentIdx];
        int gpio = PIN_MAP[c.pinIdx].gpio;
        c.value = block.pwmValue;
        c.enabled = (block.pwmValue > 0);
        analogWrite(gpio, block.pwmValue);
      }
      execState.currentBlock++;
      execState.blockStartTime = millis();
      break;
    }
    
    case BLOCK_ANALOG_READ: {
      // Leer pin analogico y guardar en variable
      if(block.analogReadPin < MAX_PINS && block.targetVarIndex < MAX_VARIABLES) {
        int gpio = PIN_MAP[block.analogReadPin].gpio;
        int16_t rawVal = analogRead(gpio);
        userVars[block.targetVarIndex].value = rawVal;
        userVars[block.targetVarIndex].used = true;
      }
      execState.currentBlock++;
      execState.blockStartTime = millis();
      break;
    }
    
    case BLOCK_FUNC_DEF:
      // Las definiciones de funcion se saltan en ejecucion normal
      // (solo se ejecutan cuando se llaman con BLOCK_FUNC_CALL)
      execState.currentBlock++;
      execState.blockStartTime = millis();
      break;
    
    case BLOCK_FUNC_CALL: {
      // Ejecutar todos los bloques de la funcion referenciada
      if(block.funcIndex < MAX_FUNCTIONS && userFunctions[block.funcIndex].defined) {
        UserFunction &fn = userFunctions[block.funcIndex];
        for(uint8_t fi = 0; fi < fn.blockCount; fi++) {
          ProgramBlock &fb = fn.blocks[fi];
          switch(fb.type) {
            case BLOCK_ACTION:
              executeAction(fb.componentIdx, fb.action);
              break;
            case BLOCK_ANALOG_WRITE:
              if(fb.componentIdx < compCount) {
                Component &c = components[fb.componentIdx];
                analogWrite(PIN_MAP[c.pinIdx].gpio, fb.pwmValue);
                c.value = fb.pwmValue;
                c.enabled = (fb.pwmValue > 0);
              }
              break;
            case BLOCK_WAIT:
              delay(fb.value);  // Bloqueante dentro de funcion
              break;
            case BLOCK_VAR_SET:
              if(fb.varIndex < MAX_VARIABLES) {
                userVars[fb.varIndex].value = fb.varValue;
                userVars[fb.varIndex].used = true;
              }
              break;
            default: break;
          }
        }
      }
      execState.currentBlock++;
      execState.blockStartTime = millis();
      break;
    }
      
    default:
      execState.currentBlock++;
      execState.blockStartTime = millis();
      break;
  }
}

// Variables para animacion fluida
static unsigned long runAnimTime = 0;
static uint8_t runAnimFrame = 0;

void drawRunningInit() {
  // Dibujar elementos estaticos solo una vez
  tft.fillRect(0, 18, SCREEN_W, SCREEN_H - 18, COL_BG);
  drawStatusBar();
  
  // Header con titulo grande
  tft.setTextSize(2);
  tft.setTextColor(COL_SUCCESS);
  tft.setCursor(15, 22);
  tft.print("EJECUTANDO");
  
  tft.drawFastHLine(15, 42, 290, COL_SUCCESS);
  
  // Panel de bloque actual
  tft.fillRoundRect(15, 48, 290, 55, 4, COL_PANEL);
  tft.drawRoundRect(15, 48, 290, 55, 4, COL_LINE);
  
  // Panel de componentes
  tft.fillRoundRect(15, 110, 290, 95, 4, COL_PANEL);
  tft.drawRoundRect(15, 110, 290, 95, 4, COL_LINE);
  
  tft.setTextSize(1);
  tft.setTextColor(COL_ACCENT);
  tft.setCursor(22, 115);
  tft.print("COMPONENTES ACTIVOS");
  
  // Footer
  tft.drawFastHLine(15, 212, 290, COL_LINE);
  tft.setTextColor(COL_DANGER);
  tft.setCursor(85, 222);
  tft.print("[B] DETENER PROGRAMA");
  
  runScreenInit = true;
}

void drawRunning() {
  static unsigned long lastDraw = 0;
  unsigned long now = millis();
  
  // Inicializar pantalla si es necesario
  if(!runScreenInit) {
    drawRunningInit();
  }
  
  // Actualizar solo cada 80ms para fluidez
  if(now - lastDraw < 80) return;
  lastDraw = now;
  
  Program &prog = currentProgram();
  runAnimFrame++;
  
  // === ZONA 1: Indicador de actividad (solo actualizar el circulo) ===
  tft.fillRect(275, 22, 25, 20, COL_BG);
  uint8_t pulse = (runAnimFrame % 10 < 5) ? 6 : 4;
  tft.fillCircle(285, 32, pulse, COL_SUCCESS);
  
  // Ciclo actual
  tft.fillRect(180, 22, 90, 18, COL_BG);
  tft.setTextSize(1);
  tft.setTextColor(COL_TEXT_SEC);
  tft.setCursor(180, 28);
  tft.print("Ciclo ");
  tft.setTextColor(COL_ACCENT);
  tft.print(execState.loopCount);
  
  // === ZONA 2: Bloque actual (actualizar contenido) ===
  tft.fillRect(17, 50, 286, 51, COL_PANEL);
  
  tft.setTextSize(1);
  tft.setTextColor(COL_TEXT_DIM);
  tft.setCursor(22, 53);
  tft.print("BLOQUE ");
  tft.setTextColor(COL_ACCENT);
  tft.setTextSize(2);
  tft.print(execState.currentBlock + 1);
  tft.setTextSize(1);
  tft.setTextColor(COL_TEXT_DIM);
  tft.print("/");
  tft.print(prog.blockCount);
  
  if(execState.currentBlock < prog.blockCount) {
    ProgramBlock &block = prog.blocks[execState.currentBlock];
    
    // Nombre del bloque con color
    tft.setTextSize(2);
    tft.setTextColor(BLOCK_COLORS[block.type]);
    tft.setCursor(22, 70);
    tft.print(BLOCK_NAMES[block.type]);
    
    // Barra de progreso para WAIT
    if(block.type == BLOCK_WAIT) {
      unsigned long elapsed = now - execState.blockStartTime;
      int progress = map(elapsed, 0, block.value, 0, 180);
      progress = constrain(progress, 0, 180);
      
      tft.drawRoundRect(120, 72, 180, 12, 3, COL_LINE);
      if(progress > 2) {
        tft.fillRoundRect(122, 74, progress - 2, 8, 2, COL_ACCENT);
      }
      
      // Tiempo restante
      int remaining = (block.value - elapsed) / 1000;
      if(remaining >= 0) {
        tft.setTextSize(1);
        tft.setTextColor(COL_TEXT_SEC);
        tft.setCursor(120, 88);
        tft.print(remaining);
        tft.print("s");
      }
    }
    // Icono animado para otros bloques
    else {
      int iconX = 260 + (runAnimFrame % 6 < 3 ? 0 : 2);
      drawBlockIcon(iconX, 75, block.type);
    }
  }
  
  // === ZONA 3: Estado de componentes (grid visual) ===
  tft.fillRect(17, 128, 286, 74, COL_PANEL);
  
  int col = 0, row = 0;
  for(int i = 0; i < compCount && i < 6; i++) {
    Component &c = components[i];
    int x = 22 + col * 95;
    int y = 130 + row * 35;
    
    // Fondo del componente segun estado
    uint16_t bgColor = c.enabled ? 0x0320 : COL_PANEL_LIGHT;  // Verde oscuro si activo
    tft.fillRoundRect(x, y, 90, 32, 3, bgColor);
    tft.drawRoundRect(x, y, 90, 32, 3, c.enabled ? COL_SUCCESS : COL_LINE);
    
    // Icono pequeno
    drawIcon(x + 3, y + 8, c.type, false);
    
    // Nombre y pin
    tft.setTextSize(1);
    tft.setTextColor(COMP_COLORS[c.type]);
    tft.setCursor(x + 22, y + 4);
    tft.print(PIN_MAP[c.pinIdx].name);
    
    // Estado o valor
    tft.setCursor(x + 22, y + 16);
    if(c.type == COMP_SERVO) {
      tft.setTextColor(COL_TEXT);
      tft.print(c.value);
      tft.print((char)247);  // Simbolo de grado
    } else if(c.type == COMP_MOTOR && c.value > 0) {
      tft.setTextColor(COL_TEXT);
      int pct = map(c.value, 0, 255, 0, 100);
      tft.print(pct);
      tft.print("%");
    } else {
      tft.setTextColor(c.enabled ? COL_SUCCESS : COL_TEXT_DIM);
      tft.print(c.enabled ? "ON" : "OFF");
    }
    
    col++;
    if(col >= 3) { col = 0; row++; }
  }
  
  if(compCount == 0) {
    tft.setTextColor(COL_TEXT_DIM);
    tft.setCursor(80, 155);
    tft.print("Sin componentes configurados");
  }
}

// ============================================================================
// SECCION 29: ACTUALIZACION DE ESTADOS
// ============================================================================

void updateMainMenu() {
  if(!canProcessInput()) return;
  
  bool changed = false;
  int8_t joyDir = getJoyDirY();
  
  if(joyDir != 0) {
    menuIdx = navigateMenu(menuIdx, joyDir, 3);  // 4 opciones (0-3)
    changed = true;
    sndNav();
  }
  
  if(input.btnA && !input.prevBtnA) {
    sndSelect();
    switch(menuIdx) {
      case 0:
        currentState = STATE_TEST_MENU; 
        menuIdx = 0; 
        drawTestMenu();
        break;
      case 1:
        currentState = STATE_PROGRAMMER; 
        initProgrammer();
        break;
      case 2:
        currentState = STATE_CONFIG; 
        configMenuIdx = 0; 
        drawConfigMenu();
        break;
      case 3:
        currentState = STATE_JOY_MENU;
        joyMenuIdx = 0;
        joyCalTemp = joyCal;
        joyScreenInit = false;  // Forzar dibujo al entrar
        break;
    }
    changed = true;
  }
  
  if(changed) {
    markInputProcessed();
    if(currentState == STATE_MENU) drawMainMenu();
  }
}

void updateTestMenu() {
  if(!canProcessInput()) return;
  
  bool changed = false;
  int8_t joyDir = getJoyDirY();
  
  if(joyDir != 0) {
    testMenuIdx = navigateMenu(testMenuIdx, joyDir, 6);
    changed = true;
    sndNav();
  }
  
  if(input.btnA && !input.prevBtnA) {
    sndSelect();
    switch(testMenuIdx) {
      case 0: currentState = STATE_TEST_ACOPLE; initTestAcople(); break;
      case 1: currentState = STATE_TEST_DHT; initTestDHT(); break;
      case 2: currentState = STATE_TEST_ULTRASONIC; initTestUltrasonic(); break;
      case 3: currentState = STATE_TEST_PIR; initTestPIR(); break;
      case 4: currentState = STATE_TEST_MOTORS; initTestMotors(); break;
      case 5: currentState = STATE_TEST_LEDS; initTestLeds(); break;
      case 6: currentState = STATE_MANUAL_CONTROL; manualControlIdx = 0; markFullRedraw(); drawManualControl(); break;
    }
    changed = true;
  }
  
  if(changed) {
    markInputProcessed();
    if(currentState == STATE_TEST_MENU) drawTestMenu();
  }
}

void updateManualControl() {
  if(!canProcessInput()) return;
  if(compCount == 0) return;
  
  bool changed = false;
  int8_t joyDirY = getJoyDirY();
  int8_t joyDirX = getJoyDirX();
  
  Component &c = components[manualControlIdx];
  
  if(joyDirX != 0) {
    manualControlIdx = navigateMenu(manualControlIdx, joyDirX, compCount - 1);
    changed = true;
    sndNav();
  }
  
  if(c.type == COMP_LED || c.type == COMP_BUZZER) {
    if(input.btnA && !input.prevBtnA) {
      c.enabled = !c.enabled;
      digitalWrite(PIN_MAP[c.pinIdx].gpio, c.enabled ? HIGH : LOW);
      sndSelect();
      changed = true;
    }
  } else if(c.type == COMP_MOTOR) {
    if(joyDirY != 0) {
      c.value = constrain((int)c.value - joyDirY * 25, 0, 255);
      c.enabled = (c.value > 0);
      analogWrite(PIN_MAP[c.pinIdx].gpio, c.value);
      changed = true;
      sndNav();
    }
    if(input.btnA && !input.prevBtnA) {
      c.value = 0;
      c.enabled = false;
      analogWrite(PIN_MAP[c.pinIdx].gpio, 0);
      sndCancel();
      changed = true;
    }
  } else if(c.type == COMP_SERVO) {
    if(joyDirY != 0) {
      c.value = constrain((int)c.value - joyDirY * 15, 0, 180);
      for(int i = 0; i < MAX_COMPONENTS; i++) {
        if(i == manualControlIdx && servos[i].attached()) {
          servos[i].write(c.value);
          break;
        }
      }
      changed = true;
      sndNav();
    }
  }
  
  if(changed) {
    markInputProcessed();
    drawManualControl();
  }
}

// ============================================================================
// HANDLER DE MENU JOYSTICK
// ============================================================================

void updateJoyMenu() {
  // Dibujar pantalla la primera vez
  if(!joyScreenInit) {
    drawJoyMenu();
    joyScreenInit = true;
    joyMenuEntryGuard = true;  // Activar guardia anti auto-seleccion
    return;  // No procesar input en el frame de entrada
  }
  
  // Guardia de entrada: esperar a que se suelte el boton A
  if(joyMenuEntryGuard) {
    if(!input.btnA) {
      joyMenuEntryGuard = false;  // Boton suelto, ya es seguro
    }
    return;  // No procesar nada hasta que suelte A
  }
  
  bool changed = false;
  int8_t joyDir = getJoyDirY();
  
  if(joyDir != 0) {
    joyMenuIdx = navigateMenu(joyMenuIdx, joyDir, 4);  // 5 opciones (0-4)
    changed = true;
    sndNav();
  }
  
  if(input.btnA && !input.prevBtnA) {
    sndSelect();
    switch(joyMenuIdx) {
      case 0:  // Calibrar direcciones
        currentState = STATE_JOY_CALIBRATE_DIR;
        joyCalStep = 0;
        joyCalCapturing = false;
        joyCalTemp = joyCal;
        joyScreenInit = false;
        break;
      case 1:  // Sensibilidad interactiva
        currentState = STATE_JOY_SENSITIVITY;
        joyScreenInit = false;
        break;
      case 2:  // Ajustar velocidad
        currentState = STATE_JOY_ADJUST_SPEED;
        joyAdjustField = 0;
        inEditMode = false;
        joyCalTemp = joyCal;
        joyScreenInit = false;
        break;
      case 3:  // Prueba en vivo
        currentState = STATE_JOY_TEST_LIVE;
        joyScreenInit = false;
        prevDotX = -1;
        prevDotY = -1;
        break;
      case 4:  // Restaurar defaults
        resetJoyCalibration();
        joyCal.magic = 0;
        saveJoyCalibration();
        sndWarning();
        break;
    }
    changed = true;
  }
  
  if(changed) {
    markInputProcessed();
    if(currentState == STATE_JOY_MENU) drawJoyMenu();
  }
}

void updateJoySensitivity() {
  // Dibujar elementos fijos la primera vez
  if(!joyScreenInit) {
    drawJoySensitivityStatic();
    joyScreenInit = true;
    joyMenuEntryGuard = true;
    joySensMode = 0;
    joySensTempDZ = dynamicDeadX;
    joySensTempTH = joyCal.threshold;
    joySensPrevMode = 255;
    return;
  }
  
  if(joyMenuEntryGuard) {
    if(!input.btnA) joyMenuEntryGuard = false;
    return;
  }
  
  // Controles
  int8_t joyDirX = getJoyDirX();
  
  if(joySensMode == 0) {
    // Ajustar deadzone con izq/der
    if(joyDirX != 0) {
      joySensTempDZ += joyDirX * 25;
      joySensTempDZ = constrain(joySensTempDZ, 20, 800);
      sndNav();
    }
  } else if(joySensMode == 1) {
    // Ajustar threshold con izq/der
    if(joyDirX != 0) {
      joySensTempTH += joyDirX * 25;
      joySensTempTH = constrain(joySensTempTH, 50, 1500);
      // Threshold no puede ser menor que deadzone
      if(joySensTempTH < joySensTempDZ + 25)
        joySensTempTH = joySensTempDZ + 25;
      sndNav();
    }
  }
  // Modo 2 (resultado): sin ajustes, solo prueba visual
  
  // A = siguiente modo / guardar
  if(input.btnA && !input.prevBtnA) {
    if(joySensMode < 2) {
      joySensMode++;
      sndSelect();
    } else {
      // Guardar: aplicar ambos valores al sistema
      dynamicDeadX = joySensTempDZ;
      dynamicDeadY = joySensTempDZ;  // Aplicar simetrico tambien a Y
      joyCal.threshold = joySensTempTH;
      joyCal.deadzoneUp = joySensTempDZ;
      joyCal.deadzoneDown = joySensTempDZ;
      joyCal.deadzoneLeft = joySensTempDZ;
      joyCal.deadzoneRight = joySensTempDZ;
      joyCal.magic = JOY_CAL_MAGIC;
      saveJoyCalibration();
      sndSelect();
      currentState = STATE_JOY_MENU;
      joyScreenInit = false;
      return;
    }
  }
  
  // Dibujar elementos dinamicos
  drawJoySensitivityDynamic();
}

void updateJoyCalibrateDir() {
  // Dibujar elementos fijos la primera vez
  if(!joyScreenInit) {
    drawJoyCalibrateDirStatic();
    joyScreenInit = true;
    joyMenuEntryGuard = true;
    return;
  }
  
  if(joyMenuEntryGuard) {
    if(!input.btnA) joyMenuEntryGuard = false;
    return;
  }
  
  bool changed = false;
  
  // Leer raw directamente (sin calibracion) para la captura
  int16_t rawX = analogRead(JOY_X);
  int16_t rawY = analogRead(JOY_Y);
  int16_t dRawX = rawX - joyCenterX;
  int16_t dRawY = rawY - joyCenterY;
  
  if(joyCalStep < 4) {
    if(!joyCalCapturing) {
      // Esperando que el usuario mueva el joystick y presione A
      if(input.btnA && !input.prevBtnA) {
        // Detectar que eje y signo tiene mayor valor
        if(abs(dRawX) > 400 || abs(dRawY) > 400) {
          // Determinar eje dominante
          bool useY = abs(dRawY) > abs(dRawX);
          bool negative = useY ? (dRawY < 0) : (dRawX < 0);
          
          // Guardar segun el paso
          switch(joyCalStep) {
            case 0:  // ARRIBA -> delta logico Y negativo
              joyCalTemp.axisY = useY ? 1 : 0;
              joyCalTemp.invertY = !negative;  // Si fisicamente es negativo, no invertir (arriba es negativo)
              break;
            case 1:  // ABAJO -> verificar consistencia con arriba
              // Solo valida la direccion opuesta a arriba
              break;
            case 2:  // IZQUIERDA -> delta logico X negativo
              joyCalTemp.axisX = useY ? 1 : 0;
              joyCalTemp.invertX = !negative;
              break;
            case 3:  // DERECHA -> verificar consistencia
              break;
          }
          
          joyCalCapturing = true;
          joyCalCaptureTime = millis();
          sndSelect();
          changed = true;
        } else {
          // Joystick en centro, mostrar aviso
          sndCancel();
        }
      }
    } else {
      // Ya capturo, presionar A para siguiente paso
      if(input.btnA && !input.prevBtnA) {
        joyCalStep++;
        joyCalCapturing = false;
        sndSelect();
        changed = true;
        
        if(joyCalStep >= 4) {
          // Calibracion completa, copiar centro actual
          joyCalTemp.centerX = joyCenterX;
          joyCalTemp.centerY = joyCenterY;
        }
      }
    }
  } else {
    // Paso final: guardar o cancelar
    if(input.btnA && !input.prevBtnA) {
      // Guardar calibracion
      joyCalTemp.magic = JOY_CAL_MAGIC;
      joyCal = joyCalTemp;
      saveJoyCalibration();
      sndSelect();
      
      currentState = STATE_JOY_MENU;
      changed = true;
    }
  }
  
  // Redibujado parcial (solo elementos que cambian)
  drawJoyCalibrateDir();
  
  if(changed) {
    markInputProcessed();
  }
}

void updateJoyAdjustSpeed() {
  // Dibujar pantalla la primera vez
  if(!joyScreenInit) {
    drawJoyAdjustSpeed();
    joyScreenInit = true;
    joyMenuEntryGuard = true;
    return;
  }
  
  // Guardia: esperar que se suelte A
  if(joyMenuEntryGuard) {
    if(!input.btnA) joyMenuEntryGuard = false;
    return;
  }
  
  bool changed = false;
  int8_t joyDirY = getJoyDirY();
  int8_t joyDirX = getJoyDirX();
  
  const int fieldCount = 10;
  
  int16_t* values[] = {
    &joyCalTemp.threshold,
    &joyCalTemp.deadzoneUp,
    &joyCalTemp.deadzoneDown,
    &joyCalTemp.deadzoneLeft,
    &joyCalTemp.deadzoneRight,
    &joyCalTemp.repeatUp,
    &joyCalTemp.repeatDown,
    &joyCalTemp.repeatLeft,
    &joyCalTemp.repeatRight,
    &joyCalTemp.initialDelay
  };
  
  const int16_t mins[] = {100, 50, 50, 50, 50, 20, 20, 20, 20, 50};
  const int16_t maxs[] = {1500, 1000, 1000, 1000, 1000, 500, 500, 500, 500, 500};
  const int16_t steps[] = {50, 25, 25, 25, 25, 10, 10, 10, 10, 10};
  
  if(!inEditMode) {
    // Navegacion entre campos (solo vertical)
    if(joyDirY != 0) {
      joyAdjustField = navigateMenu(joyAdjustField, joyDirY, fieldCount - 1);
      changed = true;
      sndNav();
    }
    
    // Entrar en modo edicion con A
    if(input.btnA && !input.prevBtnA) {
      inEditMode = true;
      sndSelect();
      changed = true;
    }
  } else {
    // Modo edicion: solo horizontal cambia valor
    if(joyDirX != 0) {
      int16_t step = steps[joyAdjustField];
      *values[joyAdjustField] += joyDirX * step;
      *values[joyAdjustField] = constrain(*values[joyAdjustField], 
                                          mins[joyAdjustField], 
                                          maxs[joyAdjustField]);
      changed = true;
      sndNav();
    }
    
    // Confirmar edicion con A
    if(input.btnA && !input.prevBtnA) {
      inEditMode = false;
      sndSelect();
      changed = true;
    }
  }
  
  if(changed) {
    markInputProcessed();
    drawJoyAdjustSpeed();
  }
}

void updateJoyTestLive() {
  // Dibujar elementos fijos la primera vez
  if(!joyScreenInit) {
    drawJoyTestLiveStatic();
    joyScreenInit = true;
    prevDotX = -1;
    prevDotY = -1;
    prevDetectedDir = DPAD_NONE;
  }
  // Actualizar solo elementos dinamicos (sin parpadeo)
  drawJoyTestLive();
}

void updateConfig() {
  if(!canProcessInput()) return;
  
  bool changed = false;
  int8_t joyDirY = getJoyDirY();
  int8_t joyDirX = getJoyDirX();
  
  switch(currentState) {
    case STATE_CONFIG:
      if(joyDirY != 0) {
        configMenuIdx = navigateMenu(configMenuIdx, joyDirY, 3);
        changed = true;
        sndNav();
      }
      if(input.btnA && !input.prevBtnA) {
        sndSelect();
        editField = 0;
        uiMode = UI_NAVIGATION;
        switch(configMenuIdx) {
          case 0: currentState = STATE_CONFIG_AUDIO; break;
          case 1: currentState = STATE_CONFIG_INTERFACE; break;
          case 2: currentState = STATE_CONFIG_SYSINFO; break;
          case 3: currentState = STATE_CONFIG_MAINTENANCE; break;
        }
        changed = true;
      }
      break;
      
    case STATE_CONFIG_AUDIO:
      if(uiMode == UI_NAVIGATION) {
        if(joyDirY != 0) {
          editField = navigateMenu(editField, joyDirY, 1);
          changed = true;
          sndNav();
        }
        if(input.btnA && !input.prevBtnA) {
          uiMode = UI_EDIT;
          sndEditIn();
          changed = true;
        }
      } else {
        if(editField == 0 && joyDirY != 0) {
          sysConfig.volume = navigateValue(sysConfig.volume, -joyDirY, 0, 100, 5);
          playToneRaw(440, 20);
          changed = true;
        } else if(editField == 1 && (joyDirY != 0 || joyDirX != 0)) {
          sysConfig.buzzerEnabled = !sysConfig.buzzerEnabled;
          if(sysConfig.buzzerEnabled) playToneRaw(550, 50);
          changed = true;
        }
      }
      break;
      
    case STATE_CONFIG_INTERFACE:
      // Navegacion vertical entre filas: 0-3=temas, 4=wave toggle
      if(joyDirY != 0) {
        if(editField <= 3 && joyDirY > 0) {
          editField = 4;  // Bajar a fila de wave
          changed = true; sndNav();
        } else if(editField == 4 && joyDirY < 0) {
          editField = sysConfig.themeId;  // Subir al tema actualmente activo
          changed = true; sndNav();
        }
      }
      // Navegacion horizontal solo en fila de temas
      if(joyDirX != 0 && editField <= 3) {
        editField = navigateMenu(editField, joyDirX, 3);  // 0-3
        changed = true;
        sndNav();
      }
      // Boton A: aplicar segun fila
      if(input.btnA && !input.prevBtnA) {
        if(editField <= 3) {
          // Aplicar tema
          sysConfig.themeId = editField;
          applyTheme();
          resetWave();  // Resetear ola para evitar artefactos con nuevos colores
        } else {
          // Toggle wave ON/OFF
          sysConfig.waveEnabled = !sysConfig.waveEnabled;
          if(!sysConfig.waveEnabled) resetWave();
          else initWave();
        }
        saveConfig();
        sndConfirm();
        changed = true;
      }
      break;
      
    case STATE_CONFIG_MAINTENANCE:
      if(input.btnA && !input.prevBtnA) enterBootloaderMode();
      break;
      
    default: break;
  }
  
  if(changed) {
    markInputProcessed();
    switch(currentState) {
      case STATE_CONFIG: drawConfigMenu(); break;
      case STATE_CONFIG_AUDIO: drawAudioConfig(); break;
      case STATE_CONFIG_INTERFACE: drawInterfaceConfig(); break;
      case STATE_CONFIG_SYSINFO: drawSystemInfo(); break;
      case STATE_CONFIG_MAINTENANCE: drawMaintenanceScreen(); break;
      default: break;
    }
  }
}

void updateProgrammer() {
  if(!canProcessInput()) return;
  
  bool changed = false;
  int8_t joyDirY = getJoyDirY();
  int8_t joyDirX = getJoyDirX();
  
  Program &prog = currentProgram();
  
  switch(currentState) {
    case STATE_PROGRAMMER: {
      if(joyDirY != 0) {
        menuIdx = navigateMenu(menuIdx, joyDirY, 5);
        changed = true;
        sndNav();
      }
      
      if(input.btnA && !input.prevBtnA) {
        sndSelect();
        switch(menuIdx) {
          case 0: currentState = STATE_PROG_COMPONENTS; selectedCompType = 1; break;
          case 1: currentState = STATE_PROG_MANAGE; selectedCompIdx = 0; break;
          case 2: currentState = STATE_PROG_BLOCKS; selectedBlockIdx = 0; blockScroll = 0; break;
          case 3: currentState = STATE_PROG_PROGRAMS; menuIdx = currentProgramIdx; break;
          case 4:
            if(prog.blockCount > 0) {
              currentState = STATE_PROG_RUN;
              startExecution();
            } else {
              sndError();
            }
            break;
          case 5:
            if(prog.loopStartBlock >= 0) {
              prog.loopStartBlock = -1;
              prog.runOnce = false;
            } else if(prog.runOnce) {
              prog.runOnce = false;
            } else {
              prog.runOnce = true;
            }
            sndNav();
            break;
        }
        changed = true;
      }
      break;
    }
    
    case STATE_PROG_COMPONENTS: {
      // Grid de 4 columnas x 2 filas (8 tipos de componentes)
      if(joyDirX != 0) {
        int newType = selectedCompType + joyDirX;
        if(newType < 1) newType = 8;
        if(newType > 8) newType = 1;
        selectedCompType = newType;
        changed = true;
        sndNav();
      }
      if(joyDirY != 0) {
        int newType = selectedCompType + (joyDirY * 4);  // 4 columnas
        if(newType < 1) newType = selectedCompType + 4;
        if(newType > 8) newType = selectedCompType - 4;
        selectedCompType = constrain(newType, 1, 8);
        changed = true;
        sndNav();
      }
      
      if(input.btnA && !input.prevBtnA) {
        if(countFreePinsForType((ComponentType)selectedCompType) > 0 && compCount < MAX_COMPONENTS) {
          currentState = STATE_PROG_ASSIGN_PIN;
          selectedPinIdx = findNextFreePinForType(-1, 1, (ComponentType)selectedCompType);
          if(selectedPinIdx < 0) selectedPinIdx = 0;
          sndSelect();
        } else {
          sndError();
        }
        changed = true;
      }
      break;
    }
    
    case STATE_PROG_ASSIGN_PIN: {
      ComponentType compType = (ComponentType)selectedCompType;
      uint8_t pinCount = getCompPinCount(compType);
      
      // Si el componente tiene mas de 1 pin, ir a pantalla multi-pin
      if(pinCount > 1) {
        // Inicializar pines temporales
        for(int i = 0; i < MAX_COMP_PINS; i++) tempPins[i] = -1;
        currentSignalIdx = 0;
        allPinsAssigned = false;
        
        // Pre-asignar primer pin disponible para cada senal
        for(int i = 0; i < pinCount; i++) {
          const SignalPin* sp = getSignalPin(compType, i);
          if(sp) {
            tempPins[i] = getFirstAvailablePin(sp->type, tempPins, i);
          }
        }
        
        currentState = STATE_PROG_ASSIGN_MULTI_PIN;
        changed = true;
        sndSelect();
        break;
      }
      
      // Componente de 1 pin - flujo normal
      if(joyDirX != 0) {
        int8_t next = findNextFreePinForType(selectedPinIdx, joyDirX, compType);
        if(next >= 0) {
          selectedPinIdx = next;
          changed = true;
          sndNav();
        }
      }
      
      if(input.btnA && !input.prevBtnA && !isPinUsed(selectedPinIdx)) {
        Component newComp;
        newComp.type = compType;
        newComp.pinCount = 1;
        newComp.pins[0] = selectedPinIdx;
        for(int i = 1; i < MAX_COMP_PINS; i++) newComp.pins[i] = -1;
        newComp.enabled = false;
        newComp.value = 0;
        newComp.lastState = false;
        newComp.currentState = false;
        snprintf(newComp.name, sizeof(newComp.name), "%s%d", COMP_NAMES[compType], compCount + 1);
        
        components[compCount] = newComp;
        compCount++;
        
        sndConfirm();
        currentState = STATE_PROGRAMMER;
        changed = true;
      }
      break;
    }
    
    // ===== CONFIGURACION MULTI-PIN POR SENAL =====
    case STATE_PROG_ASSIGN_MULTI_PIN: {
      ComponentType compType = (ComponentType)selectedCompType;
      uint8_t pinCount = getCompPinCount(compType);
      const SignalPin* currentSig = getSignalPin(compType, currentSignalIdx);
      
      // Navegacion arriba/abajo: cambiar senal seleccionada
      if(joyDirY != 0) {
        int8_t newIdx = currentSignalIdx - joyDirY;
        if(newIdx >= 0 && newIdx < pinCount) {
          currentSignalIdx = newIdx;
          changed = true;
          sndNav();
        }
      }
      
      // Navegacion izq/der: cambiar pin asignado a esta senal
      if(joyDirX != 0 && currentSig) {
        // Obtener pines ya asignados a otras senales (para excluirlos)
        int8_t excludePins[MAX_COMP_PINS];
        uint8_t excludeCount = 0;
        for(int i = 0; i < pinCount; i++) {
          if(i != currentSignalIdx && tempPins[i] >= 0) {
            excludePins[excludeCount++] = tempPins[i];
          }
        }
        
        int8_t next = getNextAvailablePin(currentSig->type, tempPins[currentSignalIdx], joyDirX, excludePins, excludeCount);
        if(next >= 0) {
          tempPins[currentSignalIdx] = next;
          changed = true;
          sndNav();
        }
      }
      
      // Verificar si todos los pines estan asignados
      allPinsAssigned = true;
      for(int i = 0; i < pinCount; i++) {
        if(tempPins[i] < 0) {
          allPinsAssigned = false;
          break;
        }
      }
      
      // Boton A: Confirmar y crear componente
      if(input.btnA && !input.prevBtnA && allPinsAssigned) {
        Component newComp;
        newComp.type = compType;
        newComp.pinCount = pinCount;
        for(int i = 0; i < MAX_COMP_PINS; i++) {
          newComp.pins[i] = (i < pinCount) ? tempPins[i] : -1;
        }
        newComp.enabled = false;
        newComp.value = 0;
        newComp.lastState = false;
        newComp.currentState = false;
        snprintf(newComp.name, sizeof(newComp.name), "%s%d", COMP_NAMES[compType], compCount + 1);
        
        components[compCount] = newComp;
        compCount++;
        
        sndConfirm();
        currentState = STATE_PROGRAMMER;
        changed = true;
      }
      
      // Boton B: Volver
      if(input.btnB && !input.prevBtnB) {
        currentState = STATE_PROG_COMPONENTS;
        sndCancel();
        changed = true;
      }
      break;
    }
    
    case STATE_PROG_MANAGE: {
      // Habilitar contexto de borrado si hay componentes
      btnASetDeleteContext(compCount > 0);
    
    // Navegacion con joystick
    if(joyDirY != 0 && compCount > 0) {
      // Cancelar long press si se mueve el joystick
      btnACancelAction();
      selectedCompIdx = navigateMenu(selectedCompIdx, joyDirY, compCount - 1);
      changed = true;
      sndNav();
    }
    
    // Derecha: Ir a cambiar pin del componente seleccionado
    if(joyDirX > 0 && compCount > 0 && btnAIsSafe()) {
      currentState = STATE_PROG_CHANGE_PIN;
      selectedPinIdx = components[selectedCompIdx].pinIdx;
      sndSelect();
      changed = true;
    }
    
    // LONG PRESS A: Eliminar componente (usando nueva API)
    if(btnALongPress() && compCount > 0) {
      // Apagar el componente si estaba encendido
      int gpio = PIN_MAP[components[selectedCompIdx].pinIdx].gpio;
      digitalWrite(gpio, LOW);
      
      // Eliminar componente
      for(int i = selectedCompIdx; i < compCount - 1; i++) {
        components[i] = components[i + 1];
      }
      compCount--;
      if(selectedCompIdx >= compCount && selectedCompIdx > 0) selectedCompIdx--;
      
      sndWarning();  // Sonido de borrado
      changed = true;
    }
    
    // SHORT PRESS A: Toggle encender/apagar componente
    if(btnAShortPress() && compCount > 0) {
      components[selectedCompIdx].enabled = !components[selectedCompIdx].enabled;
      int gpio = PIN_MAP[components[selectedCompIdx].pinIdx].gpio;
      if(components[selectedCompIdx].type == COMP_LED ||
         components[selectedCompIdx].type == COMP_BUZZER) {
        pinMode(gpio, OUTPUT);
        digitalWrite(gpio, components[selectedCompIdx].enabled ? HIGH : LOW);
      }
      sndSelect();
      changed = true;
    }
    
    // Forzar redibujado si hay progreso de long press (para barra animada)
    if(btnAInLongPressProgress()) {
      changed = true;
    }
    break;
  }
  
  case STATE_PROG_CHANGE_PIN: {
    ComponentType cType = components[selectedCompIdx].type;
    
    // Navegar entre pines con arriba/abajo
    if(joyDirY != 0) {
      int startIdx = selectedPinIdx;
      do {
        selectedPinIdx = navigateMenu(selectedPinIdx, joyDirY, MAX_PINS - 1);
      } while(isPinUsed(selectedPinIdx) && selectedPinIdx != components[selectedCompIdx].pinIdx && selectedPinIdx != startIdx);
      changed = true;
      sndNav();
    }
    
    // Confirmar cambio de pin con A
    if(input.btnA && !input.prevBtnA) {
      if(!isPinUsed(selectedPinIdx) || selectedPinIdx == components[selectedCompIdx].pinIdx) {
        components[selectedCompIdx].pinIdx = selectedPinIdx;
        sndConfirm();
        currentState = STATE_PROG_MANAGE;
        changed = true;
      } else {
        sndError();
      }
    }
    break;
  }
    
    case STATE_PROG_BLOCKS: {
      // Habilitar contexto de borrado si hay bloques
      btnASetDeleteContext(prog.blockCount > 0);
    
    // Navegacion con joystick
    if(joyDirY != 0 && prog.blockCount > 0) {
      // Cancelar long press si se mueve el joystick
      btnACancelAction();
      selectedBlockIdx = navigateMenu(selectedBlockIdx, joyDirY, prog.blockCount - 1);
      if(selectedBlockIdx < blockScroll) blockScroll = selectedBlockIdx;
      if(selectedBlockIdx >= blockScroll + 5) blockScroll = selectedBlockIdx - 4;
      changed = true;
      sndNav();
    }
      
    if(joyDirX > 0 && prog.blockCount < MAX_BLOCKS && btnAIsSafe()) {
      currentState = STATE_PROG_ADD_BLOCK;
      addBlockType = BLOCK_ACTION;
      sndSelect();
      changed = true;
    }
      
    // LONG PRESS A: Eliminar bloque (usando nueva API)
    if(btnALongPress() && prog.blockCount > 0) {
      // Eliminar bloque
      for(int i = selectedBlockIdx; i < prog.blockCount - 1; i++) {
        prog.blocks[i] = prog.blocks[i + 1];
      }
      prog.blockCount--;
      if(selectedBlockIdx >= prog.blockCount && selectedBlockIdx > 0) selectedBlockIdx--;
      if(selectedBlockIdx < blockScroll) blockScroll = selectedBlockIdx;
      
      sndWarning();  // Sonido de borrado
      changed = true;
    }
    
    // SHORT PRESS A: Editar bloque
    if(btnAShortPress() && prog.blockCount > 0) {
      currentState = STATE_PROG_EDIT_BLOCK;
      editField = 0;
      uiMode = UI_NAVIGATION;
      inEditMode = false;
      sndSelect();
      changed = true;
    }
    
    // Forzar redibujado si hay progreso de long press (para barra animada)
    if(btnAInLongPressProgress()) {
      changed = true;
    }
      
    if(input.joyBtn && !input.prevJoyBtn && prog.blockCount > 0) {
      currentState = STATE_PROG_CONFIRM_DELETE;
      blockToDelete = selectedBlockIdx;
      confirmDelete = false;
      sndWarning();
      changed = true;
      }
      break;
    }
    
  case STATE_PROG_EDIT_BLOCK: {
    ProgramBlock &block = prog.blocks[selectedBlockIdx];
    int maxFields = 0;
    
    // Determinar numero de campos segun tipo de bloque
    switch(block.type) {
      case BLOCK_ACTION: maxFields = 2; break;
      case BLOCK_WAIT: maxFields = 1; break;
      case BLOCK_IF: maxFields = 5; break;
      case BLOCK_REPEAT: maxFields = 1; break;
      case BLOCK_EVENT: maxFields = 2; break;
      case BLOCK_VAR_SET: maxFields = 2; break;
      case BLOCK_TIMER: maxFields = block.timerAction ? 3 : 2; break;
      case BLOCK_GROUP: maxFields = MAX_GROUP_ACTIONS; break;
      case BLOCK_ANALOG_WRITE: maxFields = 2; break;  // componente + pwm
      case BLOCK_ANALOG_READ: maxFields = 2; break;   // pin + variable
      case BLOCK_FUNC_DEF: maxFields = 1; break;      // funcion
      case BLOCK_FUNC_CALL: maxFields = 1; break;     // funcion
      default: maxFields = 0; break;
    }
    
    // Actualizar alias inEditMode
    inEditMode = (uiMode == UI_EDIT);
    
    // MODO NAVEGACION: moverse entre campos con arriba/abajo
    if(uiMode == UI_NAVIGATION) {
      if(joyDirY != 0 && maxFields > 0) {
        editField = navigateMenu(editField, joyDirY, maxFields - 1);
        changed = true;
        sndNav();
      }
      
      // Entrar a MODO EDICION con boton A
      if(input.btnA && !input.prevBtnA && maxFields > 0) {
        uiMode = UI_EDIT;
        inEditMode = true;
        sndEditIn();
        changed = true;
      }
    }
    // MODO EDICION: cambiar valores con izquierda/derecha
    else if(uiMode == UI_EDIT) {
      if(joyDirX != 0) {
        switch(block.type) {
          case BLOCK_ACTION:
            if(editField == 0 && compCount > 0) {
              block.componentIdx = navigateMenu(block.componentIdx, joyDirX, compCount - 1);
            } else if(editField == 1) {
              ComponentType cType = (block.componentIdx < compCount) ? components[block.componentIdx].type : COMP_NONE;
              if(cType == COMP_SERVO) {
                // Para servo: angulo 0-180
                if(joyDirX > 0) block.action = (block.action < 180) ? block.action + 5 : 180;
                else block.action = (block.action > 0) ? block.action - 5 : 0;
              } else if(cType == COMP_MOTOR) {
                // Para motor: 0=OFF, 1=ON, 2=TOGGLE, 3-255=PWM
                if(joyDirX > 0) block.action = (block.action < 255) ? block.action + 1 : 255;
                else block.action = (block.action > 0) ? block.action - 1 : 0;
              } else {
                // Para otros: 0=OFF, 1=ON, 2=TOGGLE
                block.action = navigateMenu(block.action, joyDirX, 2);
              }
            }
            break;
          case BLOCK_WAIT:
            if(joyDirX > 0) block.value = (block.value < 10000) ? block.value + 100 : 10000;
            else block.value = (block.value > 100) ? block.value - 100 : 50;
            break;
          case BLOCK_IF:
            if(editField == 0 && compCount > 0) block.sensorCompIdx = navigateMenu(block.sensorCompIdx, joyDirX, compCount - 1);
            else if(editField == 1) block.sensorVal = (SensorValue)navigateMenu(block.sensorVal, joyDirX, 5);
            else if(editField == 2) block.op = (Operator)navigateMenu(block.op, joyDirX, 5);
            else if(editField == 3) {
              if(joyDirX > 0) block.value = (block.value < 1000) ? block.value + 1 : 1000;
              else block.value = (block.value > 0) ? block.value - 1 : 0;
            }
            else if(editField == 4) block.logicOp = (LogicOp)navigateMenu(block.logicOp, joyDirX, 2);
            break;
          case BLOCK_REPEAT:
            block.repeatCount = navigateMenu(block.repeatCount, joyDirX, 100);
            break;
          case BLOCK_EVENT:
            if(editField == 0 && compCount > 0) block.componentIdx = navigateMenu(block.componentIdx, joyDirX, compCount - 1);
            else if(editField == 1) block.eventType = (EventType)navigateMenu(block.eventType, joyDirX, 2);
            break;
          case BLOCK_VAR_SET:
            if(editField == 0) block.varIndex = navigateMenu(block.varIndex, joyDirX, MAX_VARIABLES - 1);
            else if(editField == 1) {
              if(joyDirX > 0) block.varValue = (block.varValue < 1000) ? block.varValue + 1 : 1000;
              else block.varValue = (block.varValue > -1000) ? block.varValue - 1 : -1000;
            }
            break;
          case BLOCK_TIMER:
            if(editField == 0) block.timerIndex = navigateMenu(block.timerIndex, joyDirX, MAX_TIMERS - 1);
            else if(editField == 1) block.timerAction = !block.timerAction;
            else if(editField == 2 && block.timerAction) {
              if(joyDirX > 0) block.value = (block.value < 10000) ? block.value + 100 : 10000;
              else block.value = (block.value > 100) ? block.value - 100 : 100;
            }
            break;
          case BLOCK_GROUP:
            if(editField < MAX_GROUP_ACTIONS) {
              GroupAction &ga = block.groupActions[editField];
              if(!ga.active) {
                ga.active = true;
                ga.componentIdx = 0;
                ga.action = 1;
                if(editField >= block.groupActionCount) block.groupActionCount = editField + 1;
              } else if(compCount > 0) {
                ga.componentIdx = navigateMenu(ga.componentIdx, joyDirX, compCount - 1);
              }
            }
            break;
          case BLOCK_ANALOG_WRITE:
            if(editField == 0 && compCount > 0) {
              block.componentIdx = navigateMenu(block.componentIdx, joyDirX, compCount - 1);
            } else if(editField == 1) {
              if(joyDirX > 0) block.pwmValue = (block.pwmValue < 255) ? block.pwmValue + 5 : 255;
              else block.pwmValue = (block.pwmValue > 0) ? block.pwmValue - 5 : 0;
            }
            break;
          case BLOCK_ANALOG_READ:
            if(editField == 0) {
              // Solo navegar pines analogicos
              uint8_t nextPin = block.analogReadPin;
              do {
                nextPin = navigateMenu(nextPin, joyDirX, MAX_PINS - 1);
              } while(!PIN_MAP[nextPin].isAnalog && nextPin != block.analogReadPin);
              block.analogReadPin = nextPin;
            } else if(editField == 1) {
              block.targetVarIndex = navigateMenu(block.targetVarIndex, joyDirX, MAX_VARIABLES - 1);
            }
            break;
          case BLOCK_FUNC_DEF:
            if(editField == 0) block.funcIndex = navigateMenu(block.funcIndex, joyDirX, MAX_FUNCTIONS - 1);
            break;
          case BLOCK_FUNC_CALL:
            if(editField == 0) block.funcIndex = navigateMenu(block.funcIndex, joyDirX, MAX_FUNCTIONS - 1);
            break;
          default: break;
        }
        changed = true;
        sndNav();
      }
      
      // Con arriba/abajo en MODO EDICION: para algunos campos cambia el valor tambien
      if(joyDirY != 0) {
        // Para BLOCK_GROUP: cambiar la accion (ON/OFF/TOGGLE) con arriba/abajo
        if(block.type == BLOCK_GROUP && editField < MAX_GROUP_ACTIONS) {
          GroupAction &ga = block.groupActions[editField];
          if(ga.active) {
            ga.action = navigateMenu(ga.action, joyDirY, 2);
            changed = true;
            sndNav();
          }
        }
      }
      
      // Confirmar con A o salir con B
      if(input.btnA && !input.prevBtnA) {
        uiMode = UI_NAVIGATION;
        inEditMode = false;
        sndEditOut();
        changed = true;
      }
    }
    break;
  }
  
    case STATE_PROG_CONFIRM_DELETE: {
      if(joyDirX != 0) {
        confirmDelete = !confirmDelete;
        sndNav();
        changed = true;
      }
      
      if(input.btnA && !input.prevBtnA) {
        if(confirmDelete) {
          for(int i = blockToDelete; i < prog.blockCount - 1; i++) {
            prog.blocks[i] = prog.blocks[i + 1];
          }
          prog.blockCount--;
          
          if(prog.loopStartBlock >= 0) {
            if(blockToDelete < prog.loopStartBlock) {
              prog.loopStartBlock--;
            } else if(blockToDelete == prog.loopStartBlock) {
              prog.loopStartBlock = -1;
            }
          }
          
          if(selectedBlockIdx >= prog.blockCount && selectedBlockIdx > 0) selectedBlockIdx--;
          sndConfirm();
        } else {
          sndCancel();
        }
        currentState = STATE_PROG_BLOCKS;
        changed = true;
      }
      break;
    }
    
    case STATE_PROG_ADD_BLOCK: {
      const BlockType menuBlockTypes[] = {
        BLOCK_ACTION, BLOCK_ANALOG_WRITE, BLOCK_GROUP, BLOCK_WAIT, 
        BLOCK_IF, BLOCK_ELSE, BLOCK_ENDIF,
        BLOCK_REPEAT, BLOCK_ENDREPEAT, BLOCK_LOOP_START, 
        BLOCK_VAR_SET, BLOCK_ANALOG_READ, BLOCK_EVENT, BLOCK_TIMER,
        BLOCK_FUNC_DEF, BLOCK_FUNC_CALL
      };
      const int menuCount = 16;
      
      int currentIdx = 0;
      for(int i = 0; i < menuCount; i++) {
        if(menuBlockTypes[i] == addBlockType) { currentIdx = i; break; }
      }
      
      if(joyDirY != 0) {
        currentIdx = navigateMenu(currentIdx, joyDirY, menuCount - 1);
        addBlockType = menuBlockTypes[currentIdx];
        changed = true;
        sndNav();
      }
      
      if(input.btnA && !input.prevBtnA) {
        ProgramBlock newBlock;
        memset(&newBlock, 0, sizeof(ProgramBlock));
        newBlock.type = addBlockType;
        newBlock.componentIdx = 0;
        newBlock.action = 1;
        newBlock.value = 1000;
        newBlock.op = OP_GT;
        newBlock.sensorCompIdx = 0;
        newBlock.sensorVal = VAL_TEMP;
        newBlock.repeatCount = 3;
        newBlock.logicOp = LOGIC_NONE;
        newBlock.varIndex = 0;
        newBlock.varValue = 0;
        newBlock.eventType = EVT_PRESSED;
        newBlock.timerIndex = 0;
        newBlock.timerAction = true;
        newBlock.groupActionCount = 0;
        newBlock.pwmValue = 128;
        newBlock.analogReadPin = 0;
        newBlock.targetVarIndex = 0;
        newBlock.funcIndex = 0;
        
        uint8_t indent = 0;
        for(int i = 0; i < prog.blockCount; i++) {
          if(prog.blocks[i].type == BLOCK_IF || prog.blocks[i].type == BLOCK_REPEAT) indent++;
          if(prog.blocks[i].type == BLOCK_ENDIF || prog.blocks[i].type == BLOCK_ENDREPEAT) indent--;
        }
        if(addBlockType == BLOCK_ENDIF || addBlockType == BLOCK_ENDREPEAT || addBlockType == BLOCK_ELSE) {
          if(indent > 0) indent--;
        }
        newBlock.indent = indent;
        
        prog.blocks[prog.blockCount] = newBlock;
        prog.blockCount++;
        selectedBlockIdx = prog.blockCount - 1;
        
        if(addBlockType == BLOCK_LOOP_START) {
          int existingLoopStart = -1;
          for(int i = 0; i < prog.blockCount - 1; i++) {
            if(prog.blocks[i].type == BLOCK_LOOP_START) {
              existingLoopStart = i;
              break;
            }
          }
          if(existingLoopStart >= 0) {
            prog.blockCount--;
            sndError();
          } else {
            prog.loopStartBlock = prog.blockCount - 1;
            sndConfirm();
          }
        } else {
          sndConfirm();
        }
        
        currentState = STATE_PROG_BLOCKS;
        changed = true;
      }
      break;
    }
    
    case STATE_PROG_PROGRAMS: {
      if(joyDirY != 0) {
        menuIdx = navigateMenu(menuIdx, joyDirY, MAX_PROGRAMS - 1);
        changed = true;
        sndNav();
      }
      
      if(input.btnA && !input.prevBtnA) {
        if(menuIdx < programCount) {
          currentProgramIdx = menuIdx;
          sndConfirm();
          currentState = STATE_PROGRAMMER;
        } else if(programCount < MAX_PROGRAMS) {
          snprintf(programs[programCount].name, MAX_PROG_NAME, "Programa %d", programCount + 1);
          programs[programCount].blockCount = 0;
          programs[programCount].runOnce = false;
          programs[programCount].loopStartBlock = -1;
          currentProgramIdx = programCount;
          programCount++;
          sndConfirm();
          currentState = STATE_PROGRAMMER;
        }
        changed = true;
      }
      
      if(joyDirX > 0 && menuIdx < programCount && programCount > 1) {
        for(int i = menuIdx; i < programCount - 1; i++) {
          programs[i] = programs[i + 1];
        }
        programCount--;
        if(currentProgramIdx >= programCount) currentProgramIdx = programCount - 1;
        if(menuIdx >= programCount) menuIdx--;
        sndCancel();
        changed = true;
      }
      break;
    }
    
    default: break;
  }
  
  if(changed) {
    markInputProcessed();
    
    switch(currentState) {
      case STATE_PROGRAMMER: drawProgrammer(); break;
      case STATE_PROG_COMPONENTS: drawCompSelector(); break;
      case STATE_PROG_ASSIGN_PIN: drawPinAssignment(); break;
      case STATE_PROG_ASSIGN_MULTI_PIN: drawMultiPinAssignment(); break;
      case STATE_PROG_MANAGE: drawCompManager(); break;
      case STATE_PROG_CHANGE_PIN: drawChangePinScreen(); break;
      case STATE_PROG_BLOCKS: drawBlockEditor(); break;
      case STATE_PROG_ADD_BLOCK: drawBlockEditor(); drawAddBlockMenu(); break;
      case STATE_PROG_EDIT_BLOCK: drawBlockEditScreen(); break;
      case STATE_PROG_PROGRAMS: drawProgramManager(); break;
      case STATE_PROG_CONFIRM_DELETE: drawBlockEditor(); drawDeleteConfirmation(); break;
      default: break;
    }
  }
}

// ============================================================================
// SECCION 30: MANEJO DEL BOTON B (VOLVER)
// ============================================================================

void handleButtonB() {
  if(!input.btnB || input.prevBtnB) return;
  
  if(uiMode == UI_EDIT) {
    uiMode = UI_NAVIGATION;
    inEditMode = false;
    sndEditOut();
    switch(currentState) {
      case STATE_CONFIG_AUDIO: drawAudioConfig(); break;
      case STATE_CONFIG_INTERFACE: drawInterfaceConfig(); break;
      case STATE_PROG_EDIT_BLOCK: drawBlockEditScreen(); break;
      default: break;
    }
    return;
  }
  
  sndCancel();
  resetWave();  // Resetear ola al cambiar de pantalla
  
  switch(currentState) {
    case STATE_PROGRAMMER:
      saveAllData();  // Auto-guardar al salir del programador
      currentState = STATE_MENU;
      menuIdx = 0;
      drawMainMenu();
      break;
    case STATE_CONFIG:
      currentState = STATE_MENU;
      menuIdx = 0;
      drawMainMenu();
      break;
      
    case STATE_TEST_MENU:
      currentState = STATE_MENU;
      menuIdx = 0;
      drawMainMenu();
      break;
      
    case STATE_TEST_ACOPLE:
    case STATE_TEST_DHT:
    case STATE_TEST_ULTRASONIC:
    case STATE_TEST_PIR:
    case STATE_TEST_MOTORS:
    case STATE_TEST_LEDS:
    case STATE_MANUAL_CONTROL:
      currentState = STATE_TEST_MENU;
      testMenuIdx = 0;
      drawTestMenu();
      break;
      
    case STATE_CONFIG_AUDIO:
      saveConfig();
      currentState = STATE_CONFIG;
      configMenuIdx = 0;
      drawConfigMenu();
      break;
      
    case STATE_CONFIG_INTERFACE:
    case STATE_CONFIG_SYSINFO:
    case STATE_CONFIG_MAINTENANCE:
      currentState = STATE_CONFIG;
      drawConfigMenu();
      break;
    
    case STATE_JOY_MENU:
      currentState = STATE_MENU;
      menuIdx = 3;
      joyScreenInit = false;
      drawMainMenu();
      break;
    
    case STATE_JOY_CALIBRATE_DIR:
    case STATE_JOY_TEST_LIVE:
      // Cancelar sin guardar
      currentState = STATE_JOY_MENU;
      joyScreenInit = false;
      sndCancel();
      break;
    
    case STATE_JOY_SENSITIVITY:
      // B en sensibilidad = guardar y salir (como dice el footer)
      dynamicDeadX = joySensTempDZ;
      dynamicDeadY = joySensTempDZ;
      joyCal.threshold = joySensTempTH;
      joyCal.deadzoneUp = joySensTempDZ;
      joyCal.deadzoneDown = joySensTempDZ;
      joyCal.deadzoneLeft = joySensTempDZ;
      joyCal.deadzoneRight = joySensTempDZ;
      joyCal.magic = JOY_CAL_MAGIC;
      saveJoyCalibration();
      currentState = STATE_JOY_MENU;
      joyScreenInit = false;
      sndSelect();
      break;
    
    case STATE_JOY_ADJUST_SPEED:
      if(inEditMode) {
        // Salir de edicion sin aplicar (restaurar valor previo)
        inEditMode = false;
        sndCancel();
      } else {
        // Guardar cambios y volver
        joyCal = joyCalTemp;
        joyCal.magic = JOY_CAL_MAGIC;
        saveJoyCalibration();
        currentState = STATE_JOY_MENU;
        joyScreenInit = false;  // Forzar redibujo del menu
        sndSelect();
      }
      break;
      
    case STATE_PROG_COMPONENTS:
    case STATE_PROG_MANAGE:
    case STATE_PROG_BLOCKS:
    case STATE_PROG_PROGRAMS:
      saveAllData();  // Auto-guardar al volver del editor
      currentState = STATE_PROGRAMMER;
      menuIdx = 0;
      drawProgrammer();
      break;
    
    case STATE_PROG_CHANGE_PIN:
      currentState = STATE_PROG_MANAGE;
      drawCompManager();
      break;
    
    case STATE_PROG_ASSIGN_PIN:
      currentState = STATE_PROG_COMPONENTS;
      drawCompSelector();
      break;
      
    case STATE_PROG_ADD_BLOCK:
    case STATE_PROG_EDIT_BLOCK:
    case STATE_PROG_CONFIRM_DELETE:
      currentState = STATE_PROG_BLOCKS;
      uiMode = UI_NAVIGATION;
      drawBlockEditor();
      break;
      
    case STATE_PROG_RUN:
      stopExecution();
      currentState = STATE_PROGRAMMER;
      drawProgrammer();
      break;
      
    default: break;
  }
}

// ============================================================================
// SECCION 31: SETUP
// ============================================================================

void setup() {
  Serial.begin(115200);
  
  // Apagar LED RGB integrado del ESP32-S3
  neopixelWrite(ESP32_RGB_LED, 0, 0, 0);
  
  // Configurar pines
  pinMode(TFT_LED, OUTPUT);
  digitalWrite(TFT_LED, HIGH);
  
  pinMode(JOY_X, INPUT);
  pinMode(JOY_Y, INPUT);
  pinMode(JOY_BTN, INPUT_PULLUP);
  
  pinMode(BTN_A, INPUT_PULLUP);
  pinMode(BTN_B, INPUT_PULLUP);
  
  pinMode(BUZZER, OUTPUT);
  pinMode(BATTERY_PIN, INPUT);
  
  // Inicializar SPI y pantalla
  SPI.begin(TFT_SCK, TFT_MISO, TFT_MOSI);
  delay(100);
  
  tft.begin();
  tft.setRotation(3);
  tft.fillScreen(COL_BG);
  
  // Calibracion REAL y BLOQUEANTE del joystick (100 muestras + dead zone dinamica)
  calibrateJoystick();
  
  // Cargar configuracion
  loadConfig();
  applyTheme();  // Aplicar tema guardado INMEDIATAMENTE al iniciar
  initWave();    // Inicializar modulo de ola decorativa
  
  // Cargar calibracion de joystick (ejes, inversiones, velocidades)
  loadJoyCalibration();
  
  // SIEMPRE sobreescribir centros con la calibracion en vivo
  joyCal.centerX = joyCenterX;
  joyCal.centerY = joyCenterY;
  
  // Las dead zones dinamicas calculadas en calibrateJoystick() ya estan activas
  // y son usadas directamente en readInputs()
  
  // Inicializar datos (defaults)
  initComponents();
  initPrograms();
  initVariables();
  initTimers();
  initFunctions();
  
  // Intentar cargar datos guardados (programas, componentes, funciones)
  // Si hay datos validos en NVS, sobreescribe los defaults
  loadAllData();
  
  execState.running = false;
  uiMode = UI_NAVIGATION;
  
  // Mostrar splash
  currentState = STATE_SPLASH;
  drawSplash();
}

// ============================================================================
// SECCION 32: LOOP PRINCIPAL
// ============================================================================

void loop() {
  // Leer entradas
  readInputs();
  
  // Actualizar maquina de estados del boton A
  updateButtonA();
  
  // Actualizar bateria y sensores
  updateBattery();
  updateSensors();
  
  // Manejar boton B (volver)
  handleButtonB();
  
  // Despues del splash, ir al menu
  if(currentState == STATE_SPLASH) {
    currentState = STATE_MENU;
    resetWave();
    drawMainMenu();
  }
  
  // Actualizar segun estado actual
  switch(currentState) {
    case STATE_MENU:
      updateMainMenu();
      break;
      
    case STATE_TEST_MENU:
      updateTestMenu();
      break;
      
    case STATE_TEST_ACOPLE:
      updateTestAcople();
      drawTestAcople();
      break;
      
    case STATE_TEST_DHT:
      drawTestDHT();
      break;
      
    case STATE_TEST_ULTRASONIC:
      drawTestUltrasonic();
      break;
      
    case STATE_TEST_PIR:
      drawTestPIR();
      break;
      
    case STATE_TEST_MOTORS:
      updateTestMotors(input.btnA);
      drawTestMotors();
      break;
      
    case STATE_TEST_LEDS:
      updateTestLeds(input.btnA);
      break;
      
    case STATE_MANUAL_CONTROL:
      updateManualControl();
      break;
      
    case STATE_CONFIG:
    case STATE_CONFIG_AUDIO:
    case STATE_CONFIG_INTERFACE:
    case STATE_CONFIG_SYSINFO:
    case STATE_CONFIG_MAINTENANCE:
      updateConfig();
      break;
    
    case STATE_JOY_MENU:
      updateJoyMenu();
      break;
    case STATE_JOY_CALIBRATE_DIR:
      updateJoyCalibrateDir();
      break;
    case STATE_JOY_ADJUST_SPEED:
      updateJoyAdjustSpeed();
      break;
    case STATE_JOY_TEST_LIVE:
      updateJoyTestLive();
      break;
    case STATE_JOY_SENSITIVITY:
      updateJoySensitivity();
      break;
      
    case STATE_PROGRAMMER:
    case STATE_PROG_COMPONENTS:
    case STATE_PROG_ASSIGN_PIN:
    case STATE_PROG_ASSIGN_MULTI_PIN:
    case STATE_PROG_MANAGE:
    case STATE_PROG_CHANGE_PIN:
    case STATE_PROG_BLOCKS:
    case STATE_PROG_ADD_BLOCK:
    case STATE_PROG_EDIT_BLOCK:
    case STATE_PROG_PROGRAMS:
    case STATE_PROG_CONFIRM_DELETE:
      updateProgrammer();
      break;
      
    case STATE_PROG_RUN:
      executeProgram();
      if(execState.running) drawRunning();
      break;
      
    default: break;
  }
  
  // Actualizar y dibujar ola decorativa (solo en pantallas permitidas)
  updateWave();
  drawWave();
  
  // Guardar estado de botones para deteccion de flancos
  input.prevBtnA = input.btnA;
  input.prevBtnB = input.btnB;
  input.prevJoyBtn = input.joyBtn;
  
  delay(16);  // ~60 FPS
}
