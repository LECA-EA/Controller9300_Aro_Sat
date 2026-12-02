// ============================================================================
// CONTROLLER 9300 ARO/SAT - NODO ESCLAVO V.1.0.16
// FreeRTOS + AES-256-GCM + Watchdog Autónomo 2.5s + 4 Motores NW-GM5840-42
// + 8 Encoders (4 PCNT + 4 ISR IRAM) + 2x MCP23017 + 2x BNO085
// + INA228 + ADS1115 RF + TCA9555 (8 relés RF) + GPS NEO-6M + Clima AHT20/BMP280
// + Spline Cúbico 10 Bandas + Modo degradado
// Autor: EA2EBK
// Fecha: Noviembre 2026
// ============================================================================
// CAMBIOS v1.0.16
// --------------
//  · AUTOTUNE REESCRITO con búsqueda dorada + alternancia C1/C2:
//      - Comprobación de RF real antes de empezar (5 lecturas, >0.1 W).
//      - Coarse scan de C1 (11 puntos × 500 cuentas) para localizar la zona
//        unimodal.
//      - Búsqueda dorada de C1 (±500 cuentas del mínimo coarse, extensible si
//        el mínimo cae en el borde).
//      - Búsqueda dorada de C2 (±250 cuentas).
//      - Alternancia C1↔C2 hasta 3 pasadas con criterio de mejora relativa.
//      - Mediana de 5 muestras por punto (robusto al ruido del ADS1115).
//      - Estabilización de 150 ms tras cada movimiento (AGC del rig).
//      - Criterio de parada triple: ROE < 1.05 / mejora < 0.5 % / 3 alternancias.
//      - Tiempo típico: 25-40 s (vs 60-180 s del barrido ciego anterior).
//  · tipoAlimentacion: se mantiene en la trama A por compatibilidad de
//    protocolo, pero YA NO SE USA en la lógica. Siempre se envía 0 porque
//    toda la energía pasa por el BMS híbrido y se mide en un único INA228.
//  · Sin cambios en el protocolo UDP (PayloadComando sigue en 43 B,
//    PayloadTramaA en 102 B). Maestro y Esclavo deben flashearse juntos.
// ============================================================================

#include <Arduino.h>
#include <WiFi.h>
#include <WiFiUdp.h>
#include <WebServer.h>
#include <DNSServer.h>
#include <Wire.h>
#include <LittleFS.h>
#include <Preferences.h>
#include <Adafruit_ADS1X15.h>
#include <Adafruit_BNO08x.h>
#include <Adafruit_AHTX0.h>
#include <Adafruit_BMP280.h>
#include <TinyGPSPlus.h>
#include <INA228.h>                 // La librería de Rob Tillaart
#include <esp_wifi.h>
#include <esp_random.h>
#include <esp_task_wdt.h>
#include "mbedtls/gcm.h"
#include "driver/pcnt.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/queue.h"
#include "freertos/semphr.h"

#include "Protocolo9300.h"

// ============================================================================
// PINES (ESCLAVO ESP32-S3 N16R8)
// ============================================================================
#define PIN_I2C1_SDA       8
#define PIN_I2C1_SCL       9
#define PIN_I2C2_SDA       15
#define PIN_I2C2_SCL       16

#define PIN_MOTOR_STEP     4
#define PIN_MCP_INT        6
#define PIN_RESET_FISICO   7

#define PIN_C1_MOT_A       12
#define PIN_C1_MOT_B       13
#define PIN_C2_MOT_A       14
#define PIN_C2_MOT_B       21
#define PIN_C1_EJE_A       38
#define PIN_C1_EJE_B       39
#define PIN_C2_EJE_A       40
#define PIN_C2_EJE_B       41

#define PIN_M4_MOT_A       1
#define PIN_M4_MOT_B       2
#define PIN_M4_EJE_A       10
#define PIN_M4_EJE_B       11
#define PIN_M3_MOT_A       5
#define PIN_M3_MOT_B       42
#define PIN_M3_EJE_A       47
#define PIN_M3_EJE_B       48

#define PIN_GPS_RX         17
#define PIN_GPS_TX         18

// ============================================================================
// CONSTANTES LOCALES
// ============================================================================
#define TIMEOUT_WATCHDOG_ESCLAVO_MS   2500
#define TIMEOUT_RESET_FABRICA_MS      5000
#define PERIODO_TAREA_MOTORES_MS      10
#define PERIODO_TAREA_SENSORES_MS     100
#define PERIODO_TAREA_GPS_MS          200
#define PERIODO_TAREA_UDP_MS          5
#define PERIODO_TAREA_FC_MS           20
#define PERIODO_ENVIO_TELEMETRIA_MS   250

#define MCP1_ADDR        0x20
#define MCP2_ADDR        0x21
#define MCP_IODIRA       0x00
#define MCP_IODIRB       0x01
#define MCP_GPINTENB     0x05
#define MCP_INTCONB      0x09
#define MCP_IOCON        0x0A
#define MCP_GPPUB        0x0D
#define MCP_GPIOA        0x12
#define MCP_GPIOB        0x13

#define TCA9555_INPUT0   0x00
#define TCA9555_OUTPUT0  0x02
#define TCA9555_CONFIG0  0x06
#define TCA9555_CONFIG1  0x07

#define STEP_PULSO_US_DEFECTO  1000
#define STEP_PULSO_US_MIN      400
#define STEP_PULSO_US_MAX      3000
#define WDT_TIMEOUT_S          10

// ============================================================================
// CONSTANTES DEL AUTOTUNE DORADO (v1.1.2)
// ============================================================================
// Coarse scan: localiza la zona unimodal de C1 antes de la búsqueda dorada.
// 11 puntos × 500 cuentas = ±2500 cuentas alrededor de la posición actual.
#define AT_COARSE_PASO_C1            500
#define AT_COARSE_PUNTOS_C1          11
// Búsqueda dorada: reduce el intervalo en un factor φ ≈ 1.618 por iteración.
// 15 iteraciones reducen 1000 cuentas a ~5 cuentas (suficiente para el encoder).
#define AT_DORADA_ITER_MAX           15
#define AT_DORADA_TOL_CUENTAS        5
#define AT_PHI                       1.6180339887f
// Mediana de 5 muestras separadas 20 ms para mitigar el ruido del ADS1115.
#define AT_MEDIDAS_POR_PUNTO         5
#define AT_ESPERA_ESTABILIZACION_MS  150
#define AT_ESPERA_ENTRE_MEDIDAS_MS   20
// Criterios de parada del autotune:
//   - ROE < AT_ROE_EXITO: éxito, terminar.
//   - mejora relativa entre alternancias < AT_ROE_PARADA_REL: convergencia.
//   - AT_ALTERNANCIAS_MAX pasadas completas: límite duro.
#define AT_ROE_EXITO                 1.05f
#define AT_ROE_PARADA_REL            0.005f
#define AT_ALTERNANCIAS_MAX          3
// Umbral de RF mínima para considerar que hay emisión real (W).
#define AT_POTENCIA_MIN_W            0.1f
#define AT_POTENCIA_LECTURAS         5

// ============================================================================
// OBJETOS DE PERIFÉRICOS
// ============================================================================
TwoWire I2C_Sensores   = TwoWire(0);
TwoWire I2C_Expansores = TwoWire(1);

Adafruit_ADS1115 adsRF;
INA228           ina228(I2C_ADDR_INA228, &I2C_Sensores);
Adafruit_BNO08x  bnoAz(-1);
Adafruit_BNO08x  bnoEl(-1);
Adafruit_AHTX0   aht20;
Adafruit_BMP280  bmp280(&I2C_Sensores);
TinyGPSPlus      gps;

DNSServer     dnsServer;
WebServer     server(PUERTO_WEB_DEFECTO);
WiFiUDP       udp;
Preferences   prefs;

// ============================================================================
// SEGURIDAD
// ============================================================================
unsigned char claveAES[32];
uint32_t      hashClaveCRC32 = 0;
uint32_t      ultimoNonceAceptado = 0;

int      puertoActivo = PUERTO_UDP_DEFECTO;
bool     modoConfiguracionAP = false;

volatile unsigned long ultimoPaqueteValidoMs = 0;
volatile bool          watchdogActivo = false;

IPAddress ipMaestro(0, 0, 0, 0);
uint16_t  puertoMaestro = 0;

// ============================================================================
// MOTORES Y ENCODERS — CONFIGURACIÓN POR MOTOR/ENCODER
// ============================================================================
MotorConfig   motorCfg[4];
EncoderConfig encoderCfg[8];

volatile int64_t posMotC1 = 0, posEjeC1 = 0;
volatile int64_t posMotC2 = 0, posEjeC2 = 0;
volatile int64_t posMotM3 = 0, posEjeM3 = 0;
volatile int64_t posMotM4 = 0, posEjeM4 = 0;

volatile uint8_t  estadoMotorActual = MOTOR_IDLE;
volatile uint32_t flagsSistema = 0;
volatile bool     abortarMovimiento = false;

int64_t targetPosC1 = 0, targetPosC2 = 0, targetPosM3 = 0, targetPosM4 = 0;

uint64_t frecuenciaActual = CAT_FREQ_DEFECTO_HZ;

// ============================================================================
// ACCESO ATÓMICO A POSICIONES int64 (ISR <-> tareas)
// ============================================================================
// portMUX_TYPE + portENTER_CRITICAL es correcto en dual-core: enmascara
// interrupciones en TODOS los núcleos, no solo en el actual.
static portMUX_TYPE muxPosiciones = portMUX_INITIALIZER_UNLOCKED;

static inline int64_t leerPos(volatile int64_t* p) {
    portENTER_CRITICAL(&muxPosiciones);
    int64_t v = *p;
    portEXIT_CRITICAL(&muxPosiciones);
    return v;
}
static inline void escribirPos(volatile int64_t* p, int64_t v) {
    portENTER_CRITICAL(&muxPosiciones);
    *p = v;
    portEXIT_CRITICAL(&muxPosiciones);
}
static inline void sumarPos(volatile int64_t* p, int64_t d) {
    portENTER_CRITICAL(&muxPosiciones);
    *p += d;
    portEXIT_CRITICAL(&muxPosiciones);
}

static inline volatile int64_t* punteroPosEje(uint8_t motorId) {
    switch (motorId) {
        case 1: return &posEjeC1;
        case 2: return &posEjeC2;
        case 3: return &posEjeM3;
        case 4: return &posEjeM4;
        default: return nullptr;
    }
}

// Índice del encoder de EJE en encoderCfg[] (0..7)
// 0=MotC1 1=MotC2 2=EjeC1 3=EjeC2 4=MotM4 5=EjeM4 6=MotM3 7=EjeM3
static inline uint8_t indiceEncoderEje(uint8_t motorId) {
    switch (motorId) {
        case 1: return 2;
        case 2: return 3;
        case 3: return 7;
        case 4: return 5;
        default: return 0;
    }
}

static inline int64_t pulsosPorVueltaSalida(uint8_t idx) {
    if (idx > 3) return 0;
    int64_t pasos = (int64_t)motorCfg[idx].pasosPorVueltaMotor;
    int64_t micro = (int64_t)motorCfg[idx].micropasos;
    int64_t ratio = (int64_t)motorCfg[idx].ratio;
    if (pasos <= 0 || micro <= 0 || ratio <= 0) return 0;
    return pasos * micro * ratio;
}

static inline uint32_t cuentasPorVueltaEje(uint8_t idxEnc) {
    float ppr   = (float)encoderCfg[idxEnc].ppr;
    float ratio = encoderCfg[idxEnc].ratioDisco;
    if (ppr <= 0.0f) return 0;
    if (ratio <= 0.0f) ratio = 1.0f;
    float factor = (idxEnc == 2 || idxEnc == 3) ? CUENTAS_POR_PULSO_PCNT
                                                : CUENTAS_POR_PULSO_ISR;
    float total = ppr * factor * ratio;
    if (total > 4000000000.0f) total = 4000000000.0f;
    return (uint32_t)(total + 0.5f);
}

// ============================================================================
// SENSORES Y TELEMETRÍA
// ============================================================================
float azimutActual = 0.0f, elevacionActual = 0.0f;
float roeFiltrada = 1.0f, potenciaDirectaW = 0.0f;
float voltBat = 24.0f, ampBat = 0.0f;
float inaVoltajeBus = 0.0f, inaCorriente = 0.0f, inaPotencia = 0.0f, inaTemp = 0.0f;
bool  inaValido = false;
float tempAmb = 0.0f, humAmb = 0.0f, presAmb = 1013.0f;
// Obsoleto desde v1.1.2 (BMS híbrido + INA228 único). Se mantiene en la
// trama A por compatibilidad de protocolo pero siempre vale 0.
uint8_t tipoAlimentacion = 0;
float factorVoltajeK = FACTOR_VOLTAJE_K_DEFECTO;
uint8_t perfilCalActivo = 0;

bool bnoAzOk = false, bnoElOk = false;
bool adsRfOk = false, inaOk = false;
bool climaOk = false, gpsOk = false;
bool tca9555Ok = false;

// ============================================================================
// ANTENAS, BANDAS Y RELÉS
// ============================================================================
Antena  antenas[MAX_ANTENAS];
uint8_t antenaActiva = 0;
uint8_t bandaActiva  = 7;
uint8_t modoAntenaActivo = MODO_ARO_HF;

uint8_t releMapAntena[MAX_ANTENAS];
uint8_t releEstadoActual = 0;

// ============================================================================
// MODO DEGRADADO
// ============================================================================
bool modoDegradado = false;
bool motorHabilitado[4] = {true, true, true, true};
bool encoderHabilitado[8] = {true, true, true, true, true, true, true, true};
bool fcHabilitado[4] = {true, true, true, true};

// ============================================================================
// SEMÁFOROS Y COLAS
// ============================================================================
SemaphoreHandle_t mutexI2C1;
SemaphoreHandle_t mutexI2C2;
SemaphoreHandle_t mutexEstado;
SemaphoreHandle_t mutexCal;      // protege matrizCal[][]
QueueHandle_t     colaComandos;

// ============================================================================
// PROTOTIPOS DE FUNCIONES
// ============================================================================

void     mcpWriteReg(uint8_t addr, uint8_t reg, uint8_t val);
uint8_t  mcpReadReg(uint8_t addr, uint8_t reg);
void     inicializarMCP23017();
void     deshabilitarTodosMotores();
void     seleccionarMotorYDireccion(uint8_t motorId, bool dirPositiva);
void     aplicarMascaraMotores(uint8_t motores);

void     tca9555WriteReg(uint8_t reg, uint8_t val);
uint8_t  tca9555ReadReg(uint8_t reg);
bool     inicializarTCA9555();
void     tca9555EscribirRele(uint8_t mascara);
uint8_t  tca9555LeerRele();

void     IRAM_ATTR isrEncMotM4();
void     IRAM_ATTR isrEncEjeM4();
void     IRAM_ATTR isrEncMotM3();
void     IRAM_ATTR isrEncEjeM3();
void     configPcntUnit(pcnt_unit_t unit, int pinA, int pinB);
void     inicializarLos8Encoders();
void     volcarContadoresPCNT();

void     generarPasoMotor(uint8_t motorId, int64_t pulsos, uint16_t usPulso);
void     moverMotorHacia(uint8_t motorId, int64_t target);
void     detenerMotores();

void     iniciarWatchdogEnlace();
void     resetearWatchdogEnlace();
bool     watchdogDisparado();

void     inicializarSensoresI2C();
void     leerSensoresI2C();
void     leerINA228();
void     leerADS1115RF();
void     leerBNO085();
void     leerClima();
void     leerGPS();

void     inicializarTablaPorDefecto();
void     guardarPerfilLittleFS(uint8_t idPerfil);
void     cargarPerfilLittleFS(uint8_t idPerfil);
int64_t  interpolarSplineCubico(int b, uint64_t freqHz, bool esC1);
void     actualizarPuntoEnTabla(uint64_t freqHz, int64_t c1, int64_t c2);
int      identificarBanda(uint64_t freqHz);

void     ejecutarCalibracionBrujula();
void     ejecutarAutotune();
void     ejecutarHoming();
void     ejecutarGuardar();

uint32_t calcularCRC32(const uint8_t* datos, size_t len);
bool     descifrarPaqueteGCM(const uint8_t* in, size_t len, uint8_t* out);
void     enviarTramaA();
void     enviarTramaB();
void     enviarTramaUDP(uint8_t idTrama, const uint8_t* payload, size_t len);
void     procesarComando(const PayloadComando& cmd);
void     enviarConfigMotores();
void     enviarConfigEncoders();
void     enviarTramaReleMap();
void     enviarTramaConfigAck(uint8_t comando, uint8_t estado, uint16_t detalle);
void     enviarTramaCalibracion(uint8_t banda, uint8_t punto);

void     tareaComunicacionUDP(void* pvParameters);
void     tareaComandos(void* pvParameters);
void     tareaMotores(void* pvParameters);
void     tareaSensores(void* pvParameters);
void     tareaGPS(void* pvParameters);
void     tareaFinalesCarrera(void* pvParameters);

void     hexStringToBytes(const String& hex, uint8_t* out, size_t len);
void     cargarConfiguracionNVS();
void     guardarConfiguracionNVS();
void     inicializarAntenasPorDefecto();
void     cargarAntenasNVS();
void     guardarAntenasNVS();
void     aplicarAntenaActiva(uint8_t idAntena);
void     aplicarBandaActiva(uint8_t idxBanda);

void     inicializarReleMapPorDefecto();
void     cargarReleMapNVS();
void     guardarReleMapNVS();
void     aplicarReleDeAntena(uint8_t idAntena);

void     inicializarMotorCfgPorDefecto();
void     cargarMotorCfgNVS();
void     guardarMotorCfgNVS();
void     inicializarEncoderCfgPorDefecto();
void     cargarEncoderCfgNVS();
void     guardarEncoderCfgNVS();

void     detectarFallos();
void     actualizarModoDegradado();
bool     motorDisponible(uint8_t motorId);
bool     encoderDisponible(uint8_t idEncoder);

void     procesarConfigMotor(const PayloadComando& cmd);
void     procesarConfigEncoder(const PayloadComando& cmd);
void     procesarNombreAntena(const PayloadComando& cmd);
void     procesarConfigRed(const PayloadComando& cmd);
void     procesarClaveAES(const PayloadComando& cmd);
void     procesarCalibracionPunto(const PayloadComando& cmd);
void     procesarReleMap(const PayloadComando& cmd);

// ============================================================================
// MCP23017, TCA9555, CONTROL DE MOTORES, ENCODERS Y WATCHDOG
// ============================================================================

void mcpWriteReg(uint8_t addr, uint8_t reg, uint8_t val) {
    I2C_Expansores.beginTransmission(addr);
    I2C_Expansores.write(reg);
    I2C_Expansores.write(val);
    I2C_Expansores.endTransmission();
}

uint8_t mcpReadReg(uint8_t addr, uint8_t reg) {
    I2C_Expansores.beginTransmission(addr);
    I2C_Expansores.write(reg);
    I2C_Expansores.endTransmission(false);
    I2C_Expansores.requestFrom(addr, (uint8_t)1);
    return I2C_Expansores.available() ? I2C_Expansores.read() : 0xFF;
}

void inicializarMCP23017() {
    xSemaphoreTake(mutexI2C2, portMAX_DELAY);
    uint8_t addrs[2] = { MCP1_ADDR, MCP2_ADDR };
    for (int i = 0; i < 2; i++) {
        mcpWriteReg(addrs[i], MCP_IOCON, 0x44);
        mcpWriteReg(addrs[i], MCP_IODIRA, 0x00);
        mcpWriteReg(addrs[i], MCP_GPIOA, 0x07);
        mcpWriteReg(addrs[i], MCP_IODIRB, 0xFF);
        mcpWriteReg(addrs[i], MCP_GPPUB, 0xFF);
        mcpWriteReg(addrs[i], MCP_INTCONB, 0x00);
        mcpWriteReg(addrs[i], MCP_GPINTENB, 0xFF);
    }
    mcpWriteReg(MCP2_ADDR, MCP_GPIOA, 0x01);
    xSemaphoreGive(mutexI2C2);
}

void tca9555WriteReg(uint8_t reg, uint8_t val) {
    I2C_Expansores.beginTransmission(I2C_ADDR_TCA9555);
    I2C_Expansores.write(reg);
    I2C_Expansores.write(val);
    I2C_Expansores.endTransmission();
}

uint8_t tca9555ReadReg(uint8_t reg) {
    I2C_Expansores.beginTransmission(I2C_ADDR_TCA9555);
    I2C_Expansores.write(reg);
    I2C_Expansores.endTransmission(false);
    I2C_Expansores.requestFrom((uint8_t)I2C_ADDR_TCA9555, (uint8_t)1);
    return I2C_Expansores.available() ? I2C_Expansores.read() : 0xFF;
}

bool inicializarTCA9555() {
    xSemaphoreTake(mutexI2C2, portMAX_DELAY);
    I2C_Expansores.beginTransmission(I2C_ADDR_TCA9555);
    if (I2C_Expansores.endTransmission() != 0) {
        xSemaphoreGive(mutexI2C2);
        tca9555Ok = false;
        Serial.println("TCA9555 ERROR: no responde en 0x22");
        return false;
    }
    tca9555WriteReg(TCA9555_CONFIG0, 0x00);
    tca9555WriteReg(TCA9555_CONFIG1, 0xFF);
    tca9555WriteReg(TCA9555_OUTPUT0, 0x00);
    tca9555Ok = true;
    xSemaphoreGive(mutexI2C2);
    Serial.println("TCA9555 OK: 8 relés RF inicializados");
    return true;
}

void tca9555EscribirRele(uint8_t mascara) {
    if (!tca9555Ok) return;
    xSemaphoreTake(mutexI2C2, portMAX_DELAY);
    tca9555WriteReg(TCA9555_OUTPUT0, mascara);
    xSemaphoreGive(mutexI2C2);
}

uint8_t tca9555LeerRele() {
    if (!tca9555Ok) return 0;
    xSemaphoreTake(mutexI2C2, portMAX_DELAY);
    uint8_t estado = tca9555ReadReg(TCA9555_OUTPUT0);
    xSemaphoreGive(mutexI2C2);
    return estado;
}

void deshabilitarTodosMotores() {
    digitalWrite(PIN_MOTOR_STEP, LOW);
    xSemaphoreTake(mutexI2C2, portMAX_DELAY);
    uint8_t portA1 = mcpReadReg(MCP1_ADDR, MCP_GPIOA);
    portA1 |= 0x07;
    mcpWriteReg(MCP1_ADDR, MCP_GPIOA, portA1);
    uint8_t portA2 = mcpReadReg(MCP2_ADDR, MCP_GPIOA);
    portA2 |= 0x01;
    mcpWriteReg(MCP2_ADDR, MCP_GPIOA, portA2);
    xSemaphoreGive(mutexI2C2);
}

void seleccionarMotorYDireccion(uint8_t motorId, bool dirPositiva) {
    if (!motorDisponible(motorId)) return;
    xSemaphoreTake(mutexI2C2, portMAX_DELAY);
    uint8_t portA1 = mcpReadReg(MCP1_ADDR, MCP_GPIOA);
    uint8_t portA2 = mcpReadReg(MCP2_ADDR, MCP_GPIOA);
    portA1 |= 0x07;
    portA2 |= 0x01;
    bool invertir = motorCfg[motorId - 1].invertirDireccion;
    bool dirFinal = dirPositiva ^ invertir;
    if (motorId == 1) {
        portA1 &= ~(1 << 0);
        if (dirFinal) portA1 |= (1 << 3); else portA1 &= ~(1 << 3);
    } else if (motorId == 2) {
        portA1 &= ~(1 << 1);
        if (dirFinal) portA1 |= (1 << 4); else portA1 &= ~(1 << 4);
    } else if (motorId == 3) {
        portA1 &= ~(1 << 2);
        if (dirFinal) portA1 |= (1 << 5); else portA1 &= ~(1 << 5);
    } else if (motorId == 4) {
        portA2 &= ~(1 << 0);
        if (dirFinal) portA2 |= (1 << 1); else portA2 &= ~(1 << 1);
    }
    mcpWriteReg(MCP1_ADDR, MCP_GPIOA, portA1);
    mcpWriteReg(MCP2_ADDR, MCP_GPIOA, portA2);
    xSemaphoreGive(mutexI2C2);
    delayMicroseconds(10);
}

void aplicarMascaraMotores(uint8_t motores) {
    deshabilitarTodosMotores();
    for (uint8_t i = 0; i < 4; i++) {
        motorHabilitado[i] = (motores & (1 << i)) && motorCfg[i].habilitado;
    }
    Serial.printf("Motores: C1=%d C2=%d M3=%d M4=%d\n",
                  motorHabilitado[0], motorHabilitado[1],
                  motorHabilitado[2], motorHabilitado[3]);
}

static uint16_t periodoDesdeVelocidad(uint16_t pasosPorSegundo, uint16_t porDefecto) {
    if (pasosPorSegundo == 0) return porDefecto;
    uint32_t us = 1000000UL / pasosPorSegundo;
    if (us < STEP_PULSO_US_MIN) us = STEP_PULSO_US_MIN;
    if (us > STEP_PULSO_US_MAX) us = STEP_PULSO_US_MAX;
    return (uint16_t)us;
}

void generarPasoMotor(uint8_t motorId, int64_t pulsos, uint16_t usPulso) {
    if (pulsos == 0) return;
    if (!motorDisponible(motorId)) return;
    if (usPulso < STEP_PULSO_US_MIN) usPulso = STEP_PULSO_US_MIN;
    if (usPulso > STEP_PULSO_US_MAX) usPulso = STEP_PULSO_US_MAX;

    bool dirPositiva = (pulsos > 0);
    int64_t pulsosAbs = (pulsos > 0) ? pulsos : -pulsos;

    int64_t maxPulsos = 3 * pulsosPorVueltaSalida(motorId - 1);
    if (maxPulsos > 0 && pulsosAbs > maxPulsos) {
        Serial.printf("Motor %u: movimiento recortado de %lld a %lld pulsos\n",
                      motorId, (long long)pulsosAbs, (long long)maxPulsos);
        pulsosAbs = maxPulsos;
    }
    uint32_t nPulsos = (uint32_t)pulsosAbs;

    const int64_t PASOS_RAMPA = 200;
    uint16_t usCrucero  = periodoDesdeVelocidad(motorCfg[motorId - 1].velocidadMax, usPulso);
    uint16_t usArranque = periodoDesdeVelocidad(motorCfg[motorId - 1].velocidadMin, usCrucero);
    if (usArranque < usCrucero) usArranque = usCrucero;

    int64_t rampa = (int64_t)(nPulsos / 2);
    if (rampa > PASOS_RAMPA) rampa = PASOS_RAMPA;

    seleccionarMotorYDireccion(motorId, dirPositiva);

    for (uint32_t i = 0; i < nPulsos; i++) {
        if ((i & 0xFF) == 0) {
            esp_task_wdt_reset();
            if (abortarMovimiento || watchdogDisparado()) break;
        }

        uint16_t us = usCrucero;
        if (rampa > 0) {
            int64_t k = -1;
            if ((int64_t)i < rampa)                             k = (int64_t)i;
            else if ((int64_t)i >= (int64_t)nPulsos - rampa)     k = (int64_t)nPulsos - 1 - (int64_t)i;
            if (k >= 0) {
                int32_t dif = (int32_t)usArranque - (int32_t)usCrucero;
                us = (uint16_t)((int32_t)usArranque - (dif * (int32_t)k) / (int32_t)rampa);
            }
        }

        digitalWrite(PIN_MOTOR_STEP, HIGH);
        delayMicroseconds(us / 2);
        digitalWrite(PIN_MOTOR_STEP, LOW);
        delayMicroseconds(us / 2);
    }
    digitalWrite(PIN_MOTOR_STEP, LOW);
    deshabilitarTodosMotores();
}

void moverMotorHacia(uint8_t motorId, int64_t targetCuentas) {
    if (!motorDisponible(motorId)) {
        Serial.printf("Motor %u no disponible (degradado)\n", motorId);
        return;
    }
    volatile int64_t* posPtr = punteroPosEje(motorId);
    if (!posPtr) return;

    int64_t posActual = leerPos(posPtr);
    int64_t backlash  = motorCfg[motorId - 1].backlash;
    uint16_t usPulso  = (motorId <= 2) ? 1000 : 500;

    int64_t delta = targetCuentas - posActual;
    if (llabs(delta) < 2) return;

    uint8_t  idxEnc      = indiceEncoderEje(motorId);
    bool     encoderOk   = encoderDisponible(idxEnc) && encoderHabilitado[idxEnc];
    uint32_t cuentasV    = cuentasPorVueltaEje(idxEnc);
    int64_t  pulsosV     = pulsosPorVueltaSalida(motorId - 1);
    bool     lazoCerrado = encoderOk && cuentasV > 0 && pulsosV > 0;

    int64_t deltaPulsos;
    if (lazoCerrado) {
        deltaPulsos = (delta * pulsosV) / (int64_t)cuentasV;
    } else {
        deltaPulsos = delta;
    }
    if (deltaPulsos == 0) return;
    if (delta > 0) deltaPulsos += backlash;
    else           deltaPulsos -= backlash;

    estadoMotorActual = (motorId == 1) ? MOTOR_MOVIENDO_C1 :
                        (motorId == 2) ? MOTOR_MOVIENDO_C2 :
                        (motorId == 3) ? MOTOR_MOVIENDO_M3 : MOTOR_MOVIENDO_M4;

    generarPasoMotor(motorId, deltaPulsos, usPulso);

    if (!lazoCerrado) {
        sumarPos(posPtr, delta);
    } else {
        const int64_t BANDA_MUERTA = 4;
        for (uint8_t intento = 0; intento < 2; intento++) {
            int64_t error = targetCuentas - leerPos(posPtr);
            if (llabs(error) <= BANDA_MUERTA) break;
            if (abortarMovimiento || watchdogDisparado()) break;
            int64_t corr = (error * pulsosV) / (int64_t)cuentasV;
            if (corr == 0) corr = (error > 0) ? 1 : -1;
            Serial.printf("Motor %u: error residual %lld cuentas -> correccion %lld pulsos\n",
                          motorId, (long long)error, (long long)corr);
            generarPasoMotor(motorId, corr, usPulso);
        }
    }

    estadoMotorActual = MOTOR_IDLE;
}

void detenerMotores() {
    abortarMovimiento = true;
    digitalWrite(PIN_MOTOR_STEP, LOW);
    deshabilitarTodosMotores();
    estadoMotorActual = MOTOR_IDLE;
}

void IRAM_ATTR isrEncMotM4() {
    if (!encoderHabilitado[4]) return;
    bool invertir = encoderCfg[4].invertir;
    bool b = digitalRead(PIN_M4_MOT_B);
    if (b ^ invertir) posMotM4++; else posMotM4--;
}

void IRAM_ATTR isrEncEjeM4() {
    if (!encoderHabilitado[5]) return;
    bool invertir = encoderCfg[5].invertir;
    bool b = digitalRead(PIN_M4_EJE_B);
    if (b ^ invertir) posEjeM4++; else posEjeM4--;
}

void IRAM_ATTR isrEncMotM3() {
    if (!encoderHabilitado[6]) return;
    bool invertir = encoderCfg[6].invertir;
    bool b = digitalRead(PIN_M3_MOT_B);
    if (b ^ invertir) posMotM3++; else posMotM3--;
}

void IRAM_ATTR isrEncEjeM3() {
    if (!encoderHabilitado[7]) return;
    bool invertir = encoderCfg[7].invertir;
    bool b = digitalRead(PIN_M3_EJE_B);
    if (b ^ invertir) posEjeM3++; else posEjeM3--;
}

void configPcntUnit(pcnt_unit_t unit, int pinA, int pinB) {
    pcnt_config_t cfg = {
        .pulse_gpio_num = pinA, .ctrl_gpio_num = pinB,
        .lctrl_mode = PCNT_MODE_REVERSE, .hctrl_mode = PCNT_MODE_KEEP,
        .pos_mode = PCNT_COUNT_INC, .neg_mode = PCNT_COUNT_DEC,
        .counter_h_lim = 32767, .counter_l_lim = -32768,
        .unit = unit, .channel = PCNT_CHANNEL_0
    };
    pcnt_unit_config(&cfg);
    pcnt_counter_clear(unit);
    pcnt_counter_resume(unit);
}

void inicializarLos8Encoders() {
    configPcntUnit(PCNT_UNIT_0, PIN_C1_MOT_A, PIN_C1_MOT_B);
    configPcntUnit(PCNT_UNIT_1, PIN_C2_MOT_A, PIN_C2_MOT_B);
    configPcntUnit(PCNT_UNIT_2, PIN_C1_EJE_A, PIN_C1_EJE_B);
    configPcntUnit(PCNT_UNIT_3, PIN_C2_EJE_A, PIN_C2_EJE_B);
    pinMode(PIN_M4_MOT_A, INPUT); pinMode(PIN_M4_MOT_B, INPUT);
    pinMode(PIN_M4_EJE_A, INPUT); pinMode(PIN_M4_EJE_B, INPUT);
    pinMode(PIN_M3_MOT_A, INPUT); pinMode(PIN_M3_MOT_B, INPUT);
    pinMode(PIN_M3_EJE_A, INPUT); pinMode(PIN_M3_EJE_B, INPUT);
    attachInterrupt(digitalPinToInterrupt(PIN_M4_MOT_A), isrEncMotM4, RISING);
    attachInterrupt(digitalPinToInterrupt(PIN_M4_EJE_A), isrEncEjeM4, RISING);
    attachInterrupt(digitalPinToInterrupt(PIN_M3_MOT_A), isrEncMotM3, RISING);
    attachInterrupt(digitalPinToInterrupt(PIN_M3_EJE_A), isrEncEjeM3, RISING);
}

void volcarContadoresPCNT() {
    int16_t c0, c1, c2, c3;
    pcnt_get_counter_value(PCNT_UNIT_0, &c0); pcnt_counter_clear(PCNT_UNIT_0);
    pcnt_get_counter_value(PCNT_UNIT_1, &c1); pcnt_counter_clear(PCNT_UNIT_1);
    pcnt_get_counter_value(PCNT_UNIT_2, &c2); pcnt_counter_clear(PCNT_UNIT_2);
    pcnt_get_counter_value(PCNT_UNIT_3, &c3); pcnt_counter_clear(PCNT_UNIT_3);
    if (encoderHabilitado[0]) sumarPos(&posMotC1, encoderCfg[0].invertir ? -c0 : c0);
    if (encoderHabilitado[1]) sumarPos(&posMotC2, encoderCfg[1].invertir ? -c1 : c1);
    if (encoderHabilitado[2]) sumarPos(&posEjeC1, encoderCfg[2].invertir ? -c2 : c2);
    if (encoderHabilitado[3]) sumarPos(&posEjeC2, encoderCfg[3].invertir ? -c3 : c3);
}

void iniciarWatchdogEnlace() {
    ultimoPaqueteValidoMs = millis();
    watchdogActivo = false;

    esp_task_wdt_config_t twdt_config = {
        .timeout_ms = WDT_TIMEOUT_S * 1000,
        .idle_core_mask = (1 << portNUM_PROCESSORS) - 1,
        .trigger_panic = true,
    };
    if (esp_task_wdt_init(&twdt_config) == ESP_ERR_INVALID_STATE) {
        esp_task_wdt_reconfigure(&twdt_config);
    }
}


void resetearWatchdogEnlace() {
    ultimoPaqueteValidoMs = millis();
    watchdogActivo = false;
}

bool watchdogDisparado() {
    if (watchdogActivo) return true;
    if (millis() - ultimoPaqueteValidoMs > TIMEOUT_WATCHDOG_ESCLAVO_MS) {
        watchdogActivo = true;
        return true;
    }
    return false;
}

// ============================================================================
// SENSORES I2C, SPLINE CÚBICO Y CALIBRACIÓN
// ============================================================================
struct PuntoCal {
    uint64_t frecuenciaHz;
    int64_t  pulsoC1;
    int64_t  pulsoC2;
};

PuntoCal matrizCal[NUM_BANDAS_HF][PUNTOS_POR_BANDA];

int identificarBanda(uint64_t freqHz) {
    for (int b = 0; b < NUM_BANDAS_HF; b++) {
        if (freqHz >= BANDAS_HF_ACTIVAS[b].fMin && freqHz <= BANDAS_HF_ACTIVAS[b].fMax) return b;
    }
    int mejorB = 0;
    uint64_t minDist = UINT64_MAX;
    for (int b = 0; b < NUM_BANDAS_HF; b++) {
        uint64_t centro = (BANDAS_HF_ACTIVAS[b].fMin + BANDAS_HF_ACTIVAS[b].fMax) / 2;
        uint64_t d = (freqHz > centro) ? (freqHz - centro) : (centro - freqHz);
        if (d < minDist) { minDist = d; mejorB = b; }
    }
    return mejorB;
}

void inicializarTablaPorDefecto() {
    for (int b = 0; b < NUM_BANDAS_HF; b++) {
        uint64_t paso = (BANDAS_HF_ACTIVAS[b].fMax - BANDAS_HF_ACTIVAS[b].fMin) / (PUNTOS_POR_BANDA - 1);
        if (paso == 0) paso = 1;
        for (int p = 0; p < PUNTOS_POR_BANDA; p++) {
            matrizCal[b][p].frecuenciaHz = (uint64_t)(BANDAS_HF_ACTIVAS[b].fMin + p * paso);
            matrizCal[b][p].pulsoC1 = 0;
            matrizCal[b][p].pulsoC2 = 0;
        }
    }
}

void guardarPerfilLittleFS(uint8_t idPerfil) {
    if (idPerfil >= NUM_PERFILES_CAL) idPerfil = 0;
    char ruta[24];
    snprintf(ruta, sizeof(ruta), "/perfil_%u.bin", idPerfil);
    File f = LittleFS.open(ruta, "w");
    if (f) { f.write((uint8_t*)matrizCal, sizeof(matrizCal)); f.close(); }
}

void cargarPerfilLittleFS(uint8_t idPerfil) {
    if (idPerfil >= NUM_PERFILES_CAL) idPerfil = 0;
    perfilCalActivo = idPerfil;
    char ruta[24];
    snprintf(ruta, sizeof(ruta), "/perfil_%u.bin", idPerfil);
    if (LittleFS.exists(ruta)) {
        File f = LittleFS.open(ruta, "r");
        if (f && f.size() == sizeof(matrizCal)) {
            f.read((uint8_t*)matrizCal, sizeof(matrizCal));
            f.close();
            return;
        }
        if (f) f.close();
    }
    inicializarTablaPorDefecto();
}

// Spline cúbico natural. float (no double: ESP32-S3 acelera float por HW).
// Arrays locales (no static: cada llamada tiene su propio estado, sin race).
int64_t interpolarSplineCubico(int b, uint64_t freqHz, bool esC1) {
    const int n = PUNTOS_POR_BANDA - 1;
    float x[PUNTOS_POR_BANDA], y[PUNTOS_POR_BANDA];
    float h[PUNTOS_POR_BANDA], alpha[PUNTOS_POR_BANDA];
    float l[PUNTOS_POR_BANDA], mu[PUNTOS_POR_BANDA], z[PUNTOS_POR_BANDA];
    float c[PUNTOS_POR_BANDA], b_coef[PUNTOS_POR_BANDA], d_coef[PUNTOS_POR_BANDA];

    xSemaphoreTake(mutexCal, portMAX_DELAY);
    for (int i = 0; i <= n; i++) {
        x[i] = (float)matrizCal[b][i].frecuenciaHz;
        y[i] = (float)(esC1 ? matrizCal[b][i].pulsoC1 : matrizCal[b][i].pulsoC2);
    }
    xSemaphoreGive(mutexCal);

    if (freqHz <= (uint64_t)x[0]) return (int64_t)llroundf(y[0]);
    if (freqHz >= (uint64_t)x[n]) return (int64_t)llroundf(y[n]);

    for (int i = 0; i < n; i++) { h[i] = x[i+1] - x[i]; if (h[i] <= 0.0f) h[i] = 1.0f; }
    for (int i = 1; i < n; i++) {
        alpha[i] = (3.0f/h[i])*(y[i+1]-y[i]) - (3.0f/h[i-1])*(y[i]-y[i-1]);
    }
    l[0]=1.0f; mu[0]=0.0f; z[0]=0.0f;
    for (int i = 1; i < n; i++) {
        l[i] = 2.0f*(x[i+1]-x[i-1]) - h[i-1]*mu[i-1];
        mu[i] = h[i]/l[i];
        z[i] = (alpha[i] - h[i-1]*z[i-1])/l[i];
    }
    l[n]=1.0f; z[n]=0.0f; c[n]=0.0f;
    for (int j = n-1; j >= 0; j--) {
        c[j] = z[j] - mu[j]*c[j+1];
        b_coef[j] = (y[j+1]-y[j])/h[j] - h[j]*(c[j+1]+2.0f*c[j])/3.0f;
        d_coef[j] = (c[j+1]-c[j])/(3.0f*h[j]);
    }
    int idx = 0;
    for (int i = 0; i < n; i++) { if (freqHz >= (uint64_t)x[i] && freqHz <= (uint64_t)x[i+1]) { idx = i; break; } }
    float dx = (float)freqHz - x[idx];
    float res = y[idx] + b_coef[idx]*dx + c[idx]*dx*dx + d_coef[idx]*dx*dx*dx;
    return (int64_t)llroundf(res);
}

void actualizarPuntoEnTabla(uint64_t freqHz, int64_t c1, int64_t c2) {
    int b = identificarBanda(freqHz);
    int mejorIdx = 0;
    uint64_t minDiff = UINT64_MAX;

    xSemaphoreTake(mutexCal, portMAX_DELAY);
    for (int i = 0; i < PUNTOS_POR_BANDA; i++) {
        uint64_t fi = (uint64_t)matrizCal[b][i].frecuenciaHz;
        uint64_t d = (freqHz > fi) ? (freqHz - fi) : (fi - freqHz);
        if (d < minDiff) { minDiff = d; mejorIdx = i; }
    }
    matrizCal[b][mejorIdx].pulsoC1 = c1;
    matrizCal[b][mejorIdx].pulsoC2 = c2;
    xSemaphoreGive(mutexCal);

    guardarPerfilLittleFS(perfilCalActivo);
    enviarTramaCalibracion((uint8_t)b, (uint8_t)mejorIdx);
}

void inicializarSensoresI2C() {
    xSemaphoreTake(mutexI2C1, portMAX_DELAY);
    if (adsRF.begin(I2C_ADDR_ADS_RF, &I2C_Sensores)) {
        adsRF.setGain(GAIN_TWOTHIRDS); adsRfOk = true;
    } else { flagsSistema |= FLAG_ADS_RF_ERROR; }

    if (ina228.begin()) {
        ina228.setMaxCurrentShunt(INA228_MAX_CURRENT_A, INA228_SHUNT_MOHM / 1000.0f);
        ina228.setAccumulation(0);
        ina228.setAverage(INA228_64_SAMPLES);
        ina228.setBusVoltageConversionTime(INA228_1052_us);
        ina228.setShuntVoltageConversionTime(INA228_1052_us);
        inaOk = true;
    } else { flagsSistema |= FLAG_INA228_ERROR; }

    if (bnoAz.begin_I2C(I2C_ADDR_BNO_AZ, &I2C_Sensores)) {
        bnoAz.enableReport(SH2_ROTATION_VECTOR, 50000); bnoAzOk = true;
    } else { flagsSistema |= FLAG_BNO_AZ_ERROR; }

    if (bnoEl.begin_I2C(I2C_ADDR_BNO_EL, &I2C_Sensores)) {
        bnoEl.enableReport(SH2_GAME_ROTATION_VECTOR, 50000); bnoElOk = true;
    } else { flagsSistema |= FLAG_BNO_EL_ERROR; }

    if (aht20.begin(&I2C_Sensores)) climaOk = true;

    bool bmpOk = bmp280.begin(I2C_ADDR_BMP280, BMP280_CHIPID);
    if (!bmpOk) bmpOk = bmp280.begin(0x77, BMP280_CHIPID);
    if (bmpOk) {
        bmp280.setSampling(Adafruit_BMP280::MODE_NORMAL,
                           Adafruit_BMP280::SAMPLING_X2, Adafruit_BMP280::SAMPLING_X16,
                           Adafruit_BMP280::FILTER_X16, Adafruit_BMP280::STANDBY_MS_500);
    } else { climaOk = false; flagsSistema |= FLAG_CLIMA_ERROR; }

    xSemaphoreGive(mutexI2C1);
}

void leerINA228() {
    if (!inaOk) { inaValido = false; return; }
    xSemaphoreTake(mutexI2C1, portMAX_DELAY);
    inaVoltajeBus = ina228.getBusVoltage();
    inaCorriente  = ina228.getCurrent();
    inaPotencia   = ina228.getPower();
    inaTemp       = ina228.getTemperature();
    inaValido     = true;
    xSemaphoreGive(mutexI2C1);
    voltBat = inaVoltajeBus;
    ampBat  = inaCorriente;
}

void leerADS1115RF() {
    if (!adsRfOk) return;
    xSemaphoreTake(mutexI2C1, portMAX_DELAY);
    int16_t adcRoe = adsRF.readADC_SingleEnded(0);
    int16_t adcPwr = adsRF.readADC_SingleEnded(1);
    xSemaphoreGive(mutexI2C1);
    float vRoe = adsRF.computeVolts(adcRoe);
    float roeRaw = 1.0f + vRoe * 2.0f;
    roeFiltrada = roeFiltrada * 0.9f + roeRaw * 0.1f;
    float vPwr = adsRF.computeVolts(adcPwr);
    potenciaDirectaW = vPwr * 100.0f;
}

void leerBNO085() {
    sh2_SensorValue_t sensorValue;
    if (bnoAzOk && bnoAz.getSensorEvent(&sensorValue)) {
        if (sensorValue.sensorId == SH2_ROTATION_VECTOR) {
            float qw = sensorValue.un.rotationVector.real;
            float qx = sensorValue.un.rotationVector.i;
            float qy = sensorValue.un.rotationVector.j;
            float qz = sensorValue.un.rotationVector.k;
            float yaw = atan2f(2.0f*(qw*qz + qx*qy), 1.0f - 2.0f*(qy*qy + qz*qz));
            azimutActual = fmodf(yaw * 180.0f / PI + 360.0f, 360.0f);
        }
    }
    if (bnoElOk && bnoEl.getSensorEvent(&sensorValue)) {
        if (sensorValue.sensorId == SH2_GAME_ROTATION_VECTOR) {
            float qw = sensorValue.un.rotationVector.real;
            float qx = sensorValue.un.rotationVector.i;
            float qy = sensorValue.un.rotationVector.j;
            float qz = sensorValue.un.rotationVector.k;
            float pitch = asinf(2.0f*(qw*qy - qz*qx));
            elevacionActual = pitch * 180.0f / PI;
            if (elevacionActual < 0.0f) elevacionActual += 180.0f;
        }
    }
}

void leerClima() {
    if (!climaOk) return;
    xSemaphoreTake(mutexI2C1, portMAX_DELAY);
    sensors_event_t hum, temp;
    aht20.getEvent(&hum, &temp);
    tempAmb = temp.temperature;
    humAmb  = hum.relative_humidity;
    presAmb = bmp280.readPressure() / 100.0f;
    xSemaphoreGive(mutexI2C1);
}

void leerGPS() {
    while (Serial1.available() > 0) gps.encode(Serial1.read());
    gpsOk = gps.location.isValid() && gps.location.age() < 2000;
    if (!gpsOk) flagsSistema |= FLAG_GPS_ERROR;
    else flagsSistema &= ~FLAG_GPS_ERROR;
}

void leerSensoresI2C() {
    leerINA228();
    leerADS1115RF();
    leerBNO085();
    leerClima();
    if (inaValido) flagsSistema &= ~FLAG_INA228_ERROR;
    if (climaOk) flagsSistema &= ~FLAG_CLIMA_ERROR;
}

void ejecutarCalibracionBrujula() {
    if (!bnoAzOk || !bnoElOk) return;
    if (estadoMotorActual != MOTOR_IDLE) return;
    estadoMotorActual = MOTOR_CALIBRANDO;

    int64_t cuentasRevM3 = (int64_t)cuentasPorVueltaEje(indiceEncoderEje(3));
    if (cuentasRevM3 <= 0) cuentasRevM3 = 1;
    int64_t inicioM3 = leerPos(&posEjeM3);
    moverMotorHacia(3, inicioM3 + 2 * cuentasRevM3);
    esp_task_wdt_reset();
    moverMotorHacia(3, inicioM3 - 2 * cuentasRevM3);
    esp_task_wdt_reset();
    moverMotorHacia(3, inicioM3);

    int64_t cuentasRevM4 = (int64_t)cuentasPorVueltaEje(indiceEncoderEje(4));
    if (cuentasRevM4 <= 0) cuentasRevM4 = 1;
    int64_t inicioM4 = leerPos(&posEjeM4);
    moverMotorHacia(4, inicioM4 + cuentasRevM4 / 4);
    moverMotorHacia(4, inicioM4);

    estadoMotorActual = MOTOR_IDLE;
}

// ============================================================================
// AUTOTUNE MEJORADO (búsqueda dorada + alternancia C1/C2)
// ============================================================================

// Mediana de AT_MEDIDAS_POR_PUNTO muestras de roeFiltrada, separadas
// AT_ESPERA_ENTRE_MEDIDAS_MS. Robusto a outliers del ADS1115 y a variaciones
// rápidas del AGC del rig.
static float medirRoeMediana() {
    float m[AT_MEDIDAS_POR_PUNTO];
    for (int i = 0; i < AT_MEDIDAS_POR_PUNTO; i++) {
        leerADS1115RF();
        m[i] = roeFiltrada;
        vTaskDelay(pdMS_TO_TICKS(AT_ESPERA_ENTRE_MEDIDAS_MS));
    }
    // Ordenación por inserción (N pequeño)
    for (int i = 1; i < AT_MEDIDAS_POR_PUNTO; i++) {
        float x = m[i];
        int j = i - 1;
        while (j >= 0 && m[j] > x) { m[j + 1] = m[j]; j--; }
        m[j + 1] = x;
    }
    return m[AT_MEDIDAS_POR_PUNTO / 2];
}

// Mueve el motor a la posición pedida, espera estabilización y mide ROE.
static float medirRoeEn(uint8_t motorId, int64_t posicion) {
    moverMotorHacia(motorId, posicion);
    vTaskDelay(pdMS_TO_TICKS(AT_ESPERA_ESTABILIZACION_MS));
    return medirRoeMediana();
}

// Búsqueda dorada 1D sobre [a, b] para el motor motorId.
// Devuelve la posición del mínimo encontrado.
// Modifica a y b al intervalo final (por si el llamante quiere reutilizarlo).
static int64_t buscarDorada1D(uint8_t motorId, int64_t& a, int64_t& b,
                              int maxIter, int64_t tol) {
    const float invPhi = 1.0f / AT_PHI;
    int64_t c = b - (int64_t)((float)(b - a) * invPhi);
    int64_t d = a + (int64_t)((float)(b - a) * invPhi);
    float fc = medirRoeEn(motorId, c);
    float fd = medirRoeEn(motorId, d);

    for (int i = 0; i < maxIter && (b - a) > tol; i++) {
        if (fc < fd) {
            b = d;
            d = c;
            fd = fc;
            c = b - (int64_t)((float)(b - a) * invPhi);
            fc = medirRoeEn(motorId, c);
        } else {
            a = c;
            c = d;
            fc = fd;
            d = a + (int64_t)((float)(b - a) * invPhi);
            fd = medirRoeEn(motorId, d);
        }
        if (abortarMovimiento || watchdogDisparado()) break;
        if (fc < AT_ROE_EXITO && fd < AT_ROE_EXITO) break;
    }
    return (fc < fd) ? c : d;
}

// Coarse scan de C1: devuelve la posición del mínimo y deja el motor en ella.
// Si hay empate (ruido), prefiere el punto más cercano al centro.
static int64_t coarseScanC1(int64_t centro) {
    const int n = AT_COARSE_PUNTOS_C1;
    const int mitad = n / 2;
    float mejorRoe = 1e9f;
    int64_t mejorPos = centro;
    for (int i = 0; i < n; i++) {
        int64_t pos = centro + (int64_t)(i - mitad) * AT_COARSE_PASO_C1;
        float r = medirRoeEn(1, pos);
        if (r < mejorRoe - 0.01f || (fabsf(r - mejorRoe) < 0.01f &&
                                     llabs(pos - centro) < llabs(mejorPos - centro))) {
            mejorRoe = r;
            mejorPos = pos;
        }
        if (abortarMovimiento || watchdogDisparado()) break;
    }
    moverMotorHacia(1, mejorPos);
    return mejorPos;
}

// Autotune completo (v1.1.2):
//   0. Comprobación de RF real (evita guardar puntos falsos sin emisión).
//   1. Coarse scan de C1 (11 puntos × 500 cuentas) para localizar la zona
//      unimodal. Si el mínimo cae en el borde, se extiende el intervalo.
//   2. Búsqueda dorada de C1 (±500 cuentas del mínimo coarse).
//   3. Búsqueda dorada de C2 (±250 cuentas).
//   4. Alternancia C1↔C2 hasta 3 pasadas con criterio de mejora relativa.
//   5. Guardar el mejor punto encontrado.
void ejecutarAutotune() {
    if (modoAntenaActivo != MODO_ARO_HF) return;
    if (!antenaPuedeSintonizar(antenaActiva)) return;
    if (estadoMotorActual != MOTOR_IDLE) return;

    // --- 0. Comprobación de RF real -----------------------------------------
    // Sin RF, la ROE sería plana y el autotune guardaría un punto de
    // calibración falso. Si el rig no tiene PTT por CAT ni optoacoplador, el
    // operador debe activar TX manualmente en el rig antes de pulsar AUTOTUNE.
    if (!adsRfOk) {
        Serial.println("AUTOTUNE: ADS1115 RF no disponible, abortando");
        estadoMotorActual = MOTOR_IDLE;
        return;
    }
    bool potenciaOk = false;
    for (int i = 0; i < AT_POTENCIA_LECTURAS; i++) {
        leerADS1115RF();
        if (potenciaDirectaW > AT_POTENCIA_MIN_W) { potenciaOk = true; break; }
        vTaskDelay(pdMS_TO_TICKS(200));
    }
    if (!potenciaOk) {
        Serial.println("AUTOTUNE: sin RF detectada. Activa TX manualmente en el "
                       "rig o revisa el cable/antena antes de reintentar.");
        estadoMotorActual = MOTOR_IDLE;
        return;
    }

    estadoMotorActual = MOTOR_AUTOTUNE;
    esp_task_wdt_reset();

    // --- Fase 0: posición de partida ---------------------------------------
    int64_t posCentroC1 = leerPos(&posEjeC1);
    int64_t posCentroC2 = leerPos(&posEjeC2);
    Serial.printf("AUTOTUNE: inicio C1=%lld C2=%lld ROE=%.2f\n",
                  (long long)posCentroC1, (long long)posCentroC2, roeFiltrada);

    // --- Fase 1: coarse scan de C1 -----------------------------------------
    int64_t posOptC1 = coarseScanC1(posCentroC1);
    float roeOpt = medirRoeEn(1, posOptC1);
    Serial.printf("AUTOTUNE: coarse C1 -> %lld (ROE=%.2f)\n",
                  (long long)posOptC1, roeOpt);

    // Si el mínimo coarse está en el borde del barrido, el verdadero mínimo
    // probablemente está fuera: extender el intervalo de golden 1000 cuentas
    // en la dirección del borde, por si acaso.
    int64_t deltaC1 = (int64_t)AT_COARSE_PASO_C1 * (AT_COARSE_PUNTOS_C1 / 2);
    if (posOptC1 <= posCentroC1 - deltaC1 + AT_COARSE_PASO_C1) {
        deltaC1 += 1000;
    } else if (posOptC1 >= posCentroC1 + deltaC1 - AT_COARSE_PASO_C1) {
        deltaC1 += 1000;
    }

    // --- Fase 2: búsqueda dorada de C1 -------------------------------------
    int64_t aC1 = posOptC1 - deltaC1;
    int64_t bC1 = posOptC1 + deltaC1;
    int64_t posFinalC1 = buscarDorada1D(1, aC1, bC1,
                                         AT_DORADA_ITER_MAX, AT_DORADA_TOL_CUENTAS);
    float roeC1 = medirRoeEn(1, posFinalC1);
    Serial.printf("AUTOTUNE: dorada C1 -> %lld (ROE=%.2f)\n",
                  (long long)posFinalC1, roeC1);

    // --- Fase 3-4: alternancia C1 ↔ C2 -------------------------------------
    float roeAnterior = roeC1;
    float roeActual   = roeC1;
    int64_t posFinalC2 = posCentroC2;

    for (int alt = 0; alt < AT_ALTERNANCIAS_MAX; alt++) {
        if (roeActual < AT_ROE_EXITO) {
            Serial.println("AUTOTUNE: ROE objetivo alcanzada, fin");
            break;
        }
        if (abortarMovimiento || watchdogDisparado()) break;

        // Golden C2 (±250 cuentas)
        int64_t aC2 = leerPos(&posEjeC2) - 250;
        int64_t bC2 = leerPos(&posEjeC2) + 250;
        posFinalC2 = buscarDorada1D(2, aC2, bC2,
                                    AT_DORADA_ITER_MAX, AT_DORADA_TOL_CUENTAS);
        float roeC2 = medirRoeEn(2, posFinalC2);
        Serial.printf("AUTOTUNE: alt%d dorada C2 -> %lld (ROE=%.2f)\n",
                      alt, (long long)posFinalC2, roeC2);

        // Golden C1 refinada (±200 cuentas)
        int64_t aC1b = posFinalC1 - 200;
        int64_t bC1b = posFinalC1 + 200;
        posFinalC1 = buscarDorada1D(1, aC1b, bC1b,
                                    AT_DORADA_ITER_MAX, AT_DORADA_TOL_CUENTAS);
        float roeC1b = medirRoeEn(1, posFinalC1);

        roeAnterior = roeActual;
        roeActual   = (roeC1b < roeC2) ? roeC1b : roeC2;
        float mejora = (roeAnterior - roeActual) / roeAnterior;
        Serial.printf("AUTOTUNE: alt%d C1=%lld C2=%lld ROE=%.2f (mejora %.1f%%)\n",
                      alt, (long long)posFinalC1, (long long)posFinalC2,
                      roeActual, mejora * 100.0f);

        if (mejora < AT_ROE_PARADA_REL) {
            Serial.println("AUTOTUNE: mejora < 0.5%, convergencia alcanzada");
            break;
        }
        esp_task_wdt_reset();
    }

    // --- Fase 5: dejar motores en la mejor posición y guardar --------------
    moverMotorHacia(1, posFinalC1);
    moverMotorHacia(2, posFinalC2);
    vTaskDelay(pdMS_TO_TICKS(AT_ESPERA_ESTABILIZACION_MS));

    float roeFinal = medirRoeMediana();
    Serial.printf("AUTOTUNE: FIN C1=%lld C2=%lld ROE=%.2f\n",
                  (long long)posFinalC1, (long long)posFinalC2, roeFinal);

    actualizarPuntoEnTabla(frecuenciaActual, posFinalC1, posFinalC2);
    estadoMotorActual = MOTOR_IDLE;
}

void ejecutarHoming() {
    if (estadoMotorActual != MOTOR_IDLE) return;
    estadoMotorActual = MOTOR_HOMING;
    for (uint8_t motorId = 1; motorId <= 4; motorId++) {
        if (!motorHabilitado[motorId - 1]) continue;
        for (int i = 0; i < 100; i++) {
            esp_task_wdt_reset();
            generarPasoMotor(motorId, -100, 1000);
            vTaskDelay(pdMS_TO_TICKS(50));
            xSemaphoreTake(mutexI2C2, portMAX_DELAY);
            uint8_t fc1 = mcpReadReg(MCP1_ADDR, MCP_GPIOB);
            uint8_t fc2 = mcpReadReg(MCP2_ADDR, MCP_GPIOB);
            xSemaphoreGive(mutexI2C2);
            bool fcActivo = false;
            if (motorId == 1 && (fc1 & (1 << 0))) fcActivo = true;
            if (motorId == 2 && (fc1 & (1 << 4))) fcActivo = true;
            if (motorId == 3 && (fc1 & (1 << 6))) fcActivo = true;
            if (motorId == 4 && (fc2 & (1 << 0))) fcActivo = true;
            if (fcActivo) break;
            if (abortarMovimiento || watchdogDisparado()) break;
        }
        switch (motorId) {
            case 1: escribirPos(&posEjeC1, 0); escribirPos(&posMotC1, 0); break;
            case 2: escribirPos(&posEjeC2, 0); escribirPos(&posMotC2, 0); break;
            case 3: escribirPos(&posEjeM3, 0); escribirPos(&posMotM3, 0); break;
            case 4: escribirPos(&posEjeM4, 0); escribirPos(&posMotM4, 0); break;
        }
    }
    estadoMotorActual = MOTOR_IDLE;
}

void ejecutarGuardar() {
    guardarPerfilLittleFS(perfilCalActivo);
    guardarAntenasNVS();
    guardarConfiguracionNVS();
    guardarMotorCfgNVS();
    guardarEncoderCfgNVS();
    guardarReleMapNVS();
}

// ============================================================================
// BLOQUE D - COMUNICACIONES UDP, SEGURIDAD Y TAREAS FREERTOS
// SEGURIDAD: CRC32 Y AES-256-GCM
// ============================================================================
uint32_t calcularCRC32(const uint8_t* datos, size_t len) {
    uint32_t crc = 0xFFFFFFFF;
    for (size_t i = 0; i < len; i++) {
        crc ^= datos[i];
        for (int j = 0; j < 8; j++) {
            crc = (crc & 1) ? ((crc >> 1) ^ 0xEDB88320) : (crc >> 1);
        }
    }
    return ~crc;
}

bool descifrarPaqueteGCM(const uint8_t* in, size_t len, uint8_t* out) {
    uint8_t iv[TAMANO_IV_GCM];
    memcpy(iv, in, TAMANO_IV_GCM);
    mbedtls_gcm_context gcm;
    mbedtls_gcm_init(&gcm);
    mbedtls_gcm_setkey(&gcm, MBEDTLS_CIPHER_ID_AES, claveAES, 256);
    int ret = mbedtls_gcm_auth_decrypt(&gcm, len, iv, TAMANO_IV_GCM, NULL, 0,
                                       in + TAMANO_IV_GCM + len, TAMANO_TAG_GCM,
                                       in + TAMANO_IV_GCM, out);
    mbedtls_gcm_free(&gcm);
    return (ret == 0);
}

// ============================================================================
// ENVÍO DE TELEMETRÍA Y TRAMAS AL MAESTRO
// ============================================================================
void enviarTramaUDP(uint8_t idTrama, const uint8_t* payload, size_t len) {
    if (modoConfiguracionAP) return;
    if (WiFi.status() != WL_CONNECTED) return;
    if (ipMaestro == IPAddress(0, 0, 0, 0)) return;

    uint8_t pkt[TAMANO_PAQUETE_UDP_MAX];
    uint8_t iv[TAMANO_IV_GCM];
    esp_fill_random(iv, TAMANO_IV_GCM);
    memcpy(pkt, iv, TAMANO_IV_GCM);

    mbedtls_gcm_context gcm;
    mbedtls_gcm_init(&gcm);
    mbedtls_gcm_setkey(&gcm, MBEDTLS_CIPHER_ID_AES, claveAES, 256);
    mbedtls_gcm_crypt_and_tag(&gcm, MBEDTLS_GCM_ENCRYPT, len, iv, TAMANO_IV_GCM,
                              NULL, 0, payload, pkt + TAMANO_IV_GCM,
                              TAMANO_TAG_GCM, pkt + TAMANO_IV_GCM + len);
    mbedtls_gcm_free(&gcm);

    xSemaphoreTake(mutexEstado, portMAX_DELAY);
    if (udp.beginPacket(ipMaestro, puertoMaestro)) {
        udp.write(pkt, TAMANO_IV_GCM + len + TAMANO_TAG_GCM);
        udp.endPacket();
    }
    xSemaphoreGive(mutexEstado);
}

void enviarTramaA() {
    PayloadTramaA trama;
    memset(&trama, 0, sizeof(trama));
    trama.idTrama           = TRAMA_SISTEMA_A;
    trama.estado_motor      = estadoMotorActual;
    trama.flags_sistema     = flagsSistema;
    trama.angulo_brujula    = azimutActual;
    trama.angulo_elevacion  = elevacionActual;
    trama.pos_C1_eje        = leerPos(&posEjeC1);
    trama.pos_C2_eje        = leerPos(&posEjeC2);
    trama.pos_M3_eje        = leerPos(&posEjeM3);
    trama.pos_M4_eje        = leerPos(&posEjeM4);
    trama.roe               = roeFiltrada;
    trama.potencia          = potenciaDirectaW;
    trama.ina_voltaje_bus   = inaVoltajeBus;
    trama.ina_corriente     = inaCorriente;
    trama.ina_potencia      = inaPotencia;
    trama.ina_temp          = inaTemp;
    trama.ina_valido        = inaValido ? 1 : 0;
    trama.temp              = tempAmb;
    trama.humedad           = humAmb;
    trama.presion           = presAmb;
    // v1.1.2: tipo_alimentacion obsoleto. El BMS híbrido alimenta todo el
    // sistema y el INA228 mide siempre a su salida. Se fuerza 0 para que el
    // Maestro nunca reciba un valor viejo de NVS.
    trama.tipo_alimentacion = 0;
    trama.antenaActiva      = antenaActiva;
    trama.bandaActiva       = bandaActiva;

    trama.cuentasPorVueltaC1 = cuentasPorVueltaEje(2);
    trama.cuentasPorVueltaC2 = cuentasPorVueltaEje(3);
    trama.cuentasPorVueltaM3 = cuentasPorVueltaEje(7);
    trama.cuentasPorVueltaM4 = cuentasPorVueltaEje(5);

    enviarTramaUDP(TRAMA_SISTEMA_A, (const uint8_t*)&trama, sizeof(trama));
}

void enviarTramaB() {
    PayloadTramaB trama;
    memset(&trama, 0, sizeof(trama));
    trama.idTrama         = TRAMA_GPS_B;
    trama.gps_fix_valido  = (gpsOk && gps.location.isValid()) ? 1 : 0;
    trama.sat_usados      = (uint8_t)gps.satellites.value();
    trama.sat_total       = (uint8_t)gps.satellites.value();
    trama.latitud         = gps.location.isValid() ? (float)gps.location.lat() : 0.0f;
    trama.longitud        = gps.location.isValid() ? (float)gps.location.lng() : 0.0f;
    trama.altitud         = gps.altitude.isValid() ? (float)gps.altitude.meters() : 0.0f;
    trama.hora_utc        = gps.time.isValid() ?
                            (uint32_t)(gps.time.hour()*3600 + gps.time.minute()*60 + gps.time.second()) : 0;
    enviarTramaUDP(TRAMA_GPS_B, (const uint8_t*)&trama, sizeof(trama));
}

void enviarTramaCalibracion(uint8_t banda, uint8_t punto) {
    PayloadCalibracion trama;
    trama.idTrama  = TRAMA_CALIBRACION;
    trama.banda    = banda;
    trama.punto    = punto;
    trama.reservado = 0;
    xSemaphoreTake(mutexCal, portMAX_DELAY);
    trama.pulsoC1  = matrizCal[banda][punto].pulsoC1;
    trama.pulsoC2  = matrizCal[banda][punto].pulsoC2;
    xSemaphoreGive(mutexCal);
    enviarTramaUDP(TRAMA_CALIBRACION, (const uint8_t*)&trama, sizeof(trama));
}

void enviarTramaReleMap() {
    PayloadReleMap trama;
    trama.idTrama      = TRAMA_RELE_MAP;
    trama.antenaActiva = antenaActiva;
    memcpy(trama.releMap, releMapAntena, MAX_ANTENAS);
    enviarTramaUDP(TRAMA_RELE_MAP, (const uint8_t*)&trama, sizeof(trama));
}

void enviarTramaConfigAck(uint8_t comando, uint8_t estado, uint16_t detalle) {
    PayloadConfigAck trama;
    trama.idTrama = TRAMA_CONFIG_ACK;
    trama.comando = comando;
    trama.estado  = estado;
    trama.detalle = detalle;
    enviarTramaUDP(TRAMA_CONFIG_ACK, (const uint8_t*)&trama, sizeof(trama));
}

void enviarConfigMotores() {
    PayloadMotorConfigCompleta trama;
    memset(&trama, 0, sizeof(trama));
    trama.idTrama = TRAMA_MOTOR_CONFIG;
    for (int i = 0; i < 4; i++) trama.motores[i] = motorCfg[i];
    enviarTramaUDP(TRAMA_MOTOR_CONFIG, (const uint8_t*)&trama, sizeof(trama));
}

void enviarConfigEncoders() {
    PayloadEncoderConfigCompleta trama;
    memset(&trama, 0, sizeof(trama));
    trama.idTrama = TRAMA_ENCODER_CONFIG;
    for (int i = 0; i < 8; i++) trama.encoders[i] = encoderCfg[i];
    enviarTramaUDP(TRAMA_ENCODER_CONFIG, (const uint8_t*)&trama, sizeof(trama));
}

// ============================================================================
// PROCESAMIENTO DE COMANDOS
// ============================================================================
// Convierte un ángulo de eje (grados) a la unidad nativa de posición:
// cuentas de encoder si está disponible, o pulsos de motor si no lo está.
static int64_t gradosAPosicion(float grados, uint8_t motorId) {
    uint8_t  idxEnc  = indiceEncoderEje(motorId);
    uint32_t cuentas = cuentasPorVueltaEje(idxEnc);
    bool     encOk   = encoderDisponible(idxEnc) && encoderHabilitado[idxEnc];
    if (encOk && cuentas > 0) {
        return (int64_t)((grados / 360.0f) * (float)cuentas);
    }
    int64_t pulsosV = pulsosPorVueltaSalida(motorId - 1);
    if (pulsosV <= 0) pulsosV = PULSOS_POR_VUELTA_M3_M4;
    return (int64_t)((grados / 360.0f) * (float)pulsosV);
}

void procesarComando(const PayloadComando& cmd) {
    switch (cmd.codigoComando) {
        case CMD_RESYNC:
            ultimoNonceAceptado = 1;
            resetearWatchdogEnlace();
            break;
        case CMD_HEARTBEAT:
            resetearWatchdogEnlace();
            break;
        case CMD_MOVER_M3:
            if (antenaPuedeRotar(antenaActiva)) {
                moverMotorHacia(3, gradosAPosicion(cmd.anguloAzimut, 3));
            }
            break;
        case CMD_MOVER_M4:
            if (antenaPuedeElevar(antenaActiva)) {
                moverMotorHacia(4, gradosAPosicion(cmd.anguloElevacion, 4));
            }
            break;
        case CMD_MOVER_SATELITE:
            if (antenaPuedeRotar(antenaActiva)) {
                moverMotorHacia(3, gradosAPosicion(cmd.anguloAzimut, 3));
            }
            if (antenaPuedeElevar(antenaActiva)) {
                moverMotorHacia(4, gradosAPosicion(cmd.anguloElevacion, 4));
            }
            break;
        case CMD_MOVER_C1:
            if (antenaPuedeSintonizar(antenaActiva)) {
                if (cmd.frecuencia >= CAT_FREQ_MIN_HZ && cmd.frecuencia <= CAT_FREQ_MAX_HZ)
                    frecuenciaActual = cmd.frecuencia;
                int64_t pulsosC1 = interpolarSplineCubico(
                    identificarBanda(cmd.frecuencia), cmd.frecuencia, true);
                moverMotorHacia(1, pulsosC1);
            }
            break;
        case CMD_MOVER_MANUAL:
            if (cmd.valor1 != 0 && antenaPuedeSintonizar(antenaActiva))
                moverMotorHacia(1, leerPos(&posEjeC1) + cmd.valor1);
            if (cmd.valor2 != 0 && antenaPuedeAcoplar(antenaActiva))
                moverMotorHacia(2, leerPos(&posEjeC2) + cmd.valor2);
            break;
        case CMD_STOP_ALL: detenerMotores(); break;
        case CMD_SAVE: ejecutarGuardar(); break;
        case CMD_HOMING: ejecutarHoming(); break;
        case CMD_CALIBRAR_BRUJULA: ejecutarCalibracionBrujula(); break;
        case CMD_AUTOTUNE: ejecutarAutotune(); break;
        case CMD_SET_POTENCIA: break;
        case CMD_SET_FRECUENCIA:
            if (cmd.frecuencia >= CAT_FREQ_MIN_HZ && cmd.frecuencia <= CAT_FREQ_MAX_HZ) {
                frecuenciaActual = cmd.frecuencia;
                int8_t idxB = bandaPorFrecuencia(cmd.frecuencia);
                if (idxB >= 0) {
                    bandaActiva = (uint8_t)idxB;
                    if (!bandaActivaEnAntena(antenaActiva, bandaActiva)) {
                        flagsSistema |= FLAG_BANDA_NO_COMPATIBLE;
                        detenerMotores();
                    } else {
                        flagsSistema &= ~FLAG_BANDA_NO_COMPATIBLE;
                    }
                }
            }
            break;
        case CMD_RELE_RF:
            tca9555EscribirRele(cmd.paramByte);
            releEstadoActual = cmd.paramByte;
            break;
        case CMD_SET_ANTENA:
            if (cmd.paramByte < MAX_ANTENAS) {
                aplicarAntenaActiva(cmd.paramByte);
                if (!bandaActivaEnAntena(antenaActiva, bandaActiva)) {
                    flagsSistema |= FLAG_BANDA_NO_COMPATIBLE;
                    detenerMotores();
                } else {
                    flagsSistema &= ~FLAG_BANDA_NO_COMPATIBLE;
                }
            }
            break;
        case CMD_SET_BANDA:
            if (cmd.paramByte < NUM_BANDAS_TOTALES) {
                aplicarBandaActiva(cmd.paramByte);
                if (!bandaActivaEnAntena(antenaActiva, bandaActiva)) {
                    flagsSistema |= FLAG_BANDA_NO_COMPATIBLE;
                    detenerMotores();
                } else {
                    flagsSistema &= ~FLAG_BANDA_NO_COMPATIBLE;
                }
            }
            break;
        case CMD_SET_BANDA_ANTENA:
            if (cmd.valor1 >= 0 && cmd.valor1 < MAX_ANTENAS &&
                cmd.valor2 >= 0 && cmd.valor2 < NUM_BANDAS_TOTALES) {
                setBandaEnAntena((uint8_t)cmd.valor1, (uint8_t)cmd.valor2, cmd.paramByte != 0);
                guardarAntenasNVS();
            }
            break;
        case CMD_SET_NOMBRE_ANTENA: procesarNombreAntena(cmd); break;
        case CMD_SET_MOTORES_ANTENA:
            if (cmd.valor1 >= 0 && cmd.valor1 < MAX_ANTENAS) {
                setMotoresAntena((uint8_t)cmd.valor1, (uint8_t)cmd.valor2);
                guardarAntenasNVS();
            }
            break;
        case CMD_GET_CONFIG_ANTENAS:
            enviarTramaReleMap();
            enviarConfigMotores();
            enviarConfigEncoders();
            break;
        case CMD_SET_CONFIG_RED:    procesarConfigRed(cmd); break;
        case CMD_SET_CLAVE_AES:     procesarClaveAES(cmd); break;
        case CMD_SET_CALIBRACION_PUNTO: procesarCalibracionPunto(cmd); break;
        case CMD_GET_CALIBRACION:
            for (int b = 0; b < NUM_BANDAS_HF; b++)
                for (int p = 0; p < PUNTOS_POR_BANDA; p++)
                    enviarTramaCalibracion(b, p);
            break;
        case CMD_SET_RELE_MAP:      procesarReleMap(cmd); break;
        case CMD_SET_RELE_ESTADO:
            tca9555EscribirRele(cmd.paramByte);
            releEstadoActual = cmd.paramByte;
            guardarReleMapNVS();
            break;
        case CMD_GET_RELE_MAP:      enviarTramaReleMap(); break;
        case CMD_SET_MOTOR_CONFIG:  procesarConfigMotor(cmd); break;
        case CMD_SET_ENCODER_CONFIG: procesarConfigEncoder(cmd); break;
        case CMD_GET_MOTOR_CONFIG:  enviarConfigMotores(); break;
        case CMD_GET_ENCODER_CONFIG: enviarConfigEncoders(); break;
        default:
            Serial.printf("Comando desconocido: 0x%02X\n", cmd.codigoComando);
            break;
    }
}

// ============================================================================
// TAREAS FREERTOS
// ============================================================================
void tareaComunicacionUDP(void* pvParameters) {
    esp_task_wdt_add(NULL);
    uint8_t bufIn[TAMANO_PAQUETE_UDP_MAX];
    uint8_t decOut[TAMANO_PAQUETE_UDP_MAX];
    unsigned long ultimoEnvioTelemetria = 0;
    vTaskDelay(pdMS_TO_TICKS(1000));

    for (;;) {
        esp_task_wdt_reset();
        int len = udp.parsePacket();
        if (len > (int)(TAMANO_IV_GCM + TAMANO_TAG_GCM) && len <= (int)TAMANO_PAQUETE_UDP_MAX) {
            IPAddress remota = udp.remoteIP();
            size_t payloadLen = len - TAMANO_IV_GCM - TAMANO_TAG_GCM;
            if (ipMaestro == IPAddress(0, 0, 0, 0)) {
                ipMaestro = remota;
                puertoMaestro = udp.remotePort();
                Serial.printf("Maestro detectado: %s:%u\n",
                              ipMaestro.toString().c_str(), puertoMaestro);
            }
            if (remota != ipMaestro) { udp.flush(); vTaskDelay(pdMS_TO_TICKS(5)); continue; }
            udp.read(bufIn, len);
            if (descifrarPaqueteGCM(bufIn, payloadLen, decOut)) {
                if (payloadLen == sizeof(PayloadComando)) {
                    PayloadComando cmd;
                    memcpy(&cmd, decOut, sizeof(cmd));
                    if (cmd.hashClave != hashClaveCRC32) {
                        flagsSistema |= FLAG_AES_ERROR;
                        vTaskDelay(pdMS_TO_TICKS(5));
                        continue;
                    }
                    if (cmd.codigoComando != CMD_RESYNC) {
                        if (cmd.nonce <= ultimoNonceAceptado) {
                            flagsSistema |= FLAG_NONCE_ERROR;
                            vTaskDelay(pdMS_TO_TICKS(5));
                            continue;
                        }
                    }
                    ultimoNonceAceptado = cmd.nonce;
                    resetearWatchdogEnlace();

                    // Los comandos que mueven motores pueden tardar segundos
                    // (homing, autotune, barridos). Si se ejecutaran aquí, la
                    // recepción UDP se quedaría parada y el enlace caería.
                    // RESYNC/HEARTBEAT y STOP se atienden de inmediato.
                    if (cmd.codigoComando == CMD_HEARTBEAT) {
                        // nada más: ya se ha reseteado el watchdog
                    } else if (cmd.codigoComando == CMD_RESYNC) {
                        ultimoNonceAceptado = 1;
                        xQueueReset(colaComandos);
                    } else if (cmd.codigoComando == CMD_STOP_ALL) {
                        xQueueReset(colaComandos);
                        detenerMotores();
                    } else if (xQueueSend(colaComandos, &cmd, 0) != pdTRUE) {
                        Serial.printf("Cola llena: comando 0x%02X descartado\n",
                                      cmd.codigoComando);
                    }
                }
            } else {
                flagsSistema |= FLAG_AES_ERROR;
            }
        }
        if (watchdogDisparado()) {
            if (estadoMotorActual != MOTOR_IDLE) detenerMotores();
            flagsSistema |= FLAG_WATCHDOG;
        } else {
            flagsSistema &= ~FLAG_WATCHDOG;
        }
        if (millis() - ultimoEnvioTelemetria >= PERIODO_ENVIO_TELEMETRIA_MS) {
            enviarTramaA();
            enviarTramaB();
            ultimoEnvioTelemetria = millis();
        }
        vTaskDelay(pdMS_TO_TICKS(PERIODO_TAREA_UDP_MS));
    }
}

void tareaComandos(void* pvParameters) {
    esp_task_wdt_add(NULL);
    PayloadComando cmd;
    for (;;) {
        esp_task_wdt_reset();
        if (xQueueReceive(colaComandos, &cmd, pdMS_TO_TICKS(100)) == pdTRUE) {
            abortarMovimiento = false;      // comando nuevo: sin aborto pendiente
            procesarComando(cmd);
            esp_task_wdt_reset();
        }
    }
}

void tareaMotores(void* pvParameters) {
    esp_task_wdt_add(NULL);
    for (;;) {
        esp_task_wdt_reset();
        volcarContadoresPCNT();
        if (watchdogDisparado() && estadoMotorActual != MOTOR_IDLE) detenerMotores();
        vTaskDelay(pdMS_TO_TICKS(PERIODO_TAREA_MOTORES_MS));
    }
}

void tareaSensores(void* pvParameters) {
    esp_task_wdt_add(NULL);
    for (;;) {
        esp_task_wdt_reset();
        leerSensoresI2C();
        detectarFallos();
        actualizarModoDegradado();
        vTaskDelay(pdMS_TO_TICKS(PERIODO_TAREA_SENSORES_MS));
    }
}

void tareaGPS(void* pvParameters) {
    esp_task_wdt_add(NULL);
    for (;;) {
        esp_task_wdt_reset();
        leerGPS();
        vTaskDelay(pdMS_TO_TICKS(PERIODO_TAREA_GPS_MS));
    }
}

void tareaFinalesCarrera(void* pvParameters) {
    esp_task_wdt_add(NULL);
    for (;;) {
        esp_task_wdt_reset();
        xSemaphoreTake(mutexI2C2, portMAX_DELAY);
        uint8_t fc1 = mcpReadReg(MCP1_ADDR, MCP_GPIOB);
        uint8_t fc2 = mcpReadReg(MCP2_ADDR, MCP_GPIOB);
        xSemaphoreGive(mutexI2C2);
        bool fcActivo = false;
        if (fcHabilitado[0] && (fc1 & 0x0F) != 0x0F) fcActivo = true;
        if (fcHabilitado[1] && (fc1 & 0xF0) != 0xF0) fcActivo = true;
        if (fcHabilitado[2] && (fc1 & 0x40) == 0)    fcActivo = true;
        if (fcHabilitado[3] && (fc2 & 0x0F) != 0x0F) fcActivo = true;
        if (fcActivo) {
            flagsSistema |= FLAG_FC_ACTIVO;
            if (estadoMotorActual != MOTOR_IDLE) detenerMotores();
        } else {
            flagsSistema &= ~FLAG_FC_ACTIVO;
        }
        vTaskDelay(pdMS_TO_TICKS(PERIODO_TAREA_FC_MS));
    }
}

// ============================================================================
// NVS, ANTENAS, RELÉS, SETUP Y LOOP
// ============================================================================
void hexStringToBytes(const String& hex, uint8_t* out, size_t len) {
    for (size_t i = 0; i < len; i++) {
        char buf[3] = { hex[i*2], hex[i*2+1], '\0' };
        out[i] = (uint8_t)strtoul(buf, NULL, 16);
    }
}

void inicializarAntenasPorDefecto() {
    memset(&antenas[0], 0, sizeof(Antena));
    strncpy(antenas[0].nombreCustom, "Aro HF", MAX_NOMBRE_ANTENA - 1);
    antenas[0].tipo = TIPO_ANTENA_ARO;
    antenas[0].motores = MOTOR_C1 | MOTOR_C2 | MOTOR_M3;
    antenas[0].fija = 1;
    antenas[0].bandasActivas = 0x00001FF8UL;

    memset(&antenas[1], 0, sizeof(Antena));
    strncpy(antenas[1].nombreCustom, "Dipolo", MAX_NOMBRE_ANTENA - 1);
    antenas[1].tipo = TIPO_ANTENA_DIPOLO;
    antenas[1].motores = MOTOR_M3;
    antenas[1].fija = 1;
    antenas[1].bandasActivas = (1UL<<2)|(1UL<<3)|(1UL<<5)|(1UL<<7)|(1UL<<12);

    memset(&antenas[2], 0, sizeof(Antena));
    strncpy(antenas[2].nombreCustom, "Yagi", MAX_NOMBRE_ANTENA - 1);
    antenas[2].tipo = TIPO_ANTENA_YAGI;
    antenas[2].motores = MOTOR_M3 | MOTOR_M4;
    antenas[2].fija = 1;
    // v1.1.2: con la incorporación de 1.25m (índice 16), la Yagi por defecto
    // activa todas las bandas VHF/UHF/SHF/EHF: bits 13..23.
    antenas[2].bandasActivas = 0x00FFE000UL;

    memset(&antenas[3], 0, sizeof(Antena));
    strncpy(antenas[3].nombreCustom, "Vertical", MAX_NOMBRE_ANTENA - 1);
    antenas[3].tipo = TIPO_ANTENA_VERTICAL;
    antenas[3].motores = 0;
    antenas[3].fija = 1;
    antenas[3].bandasActivas = (1UL<<3)|(1UL<<5)|(1UL<<7)|(1UL<<9)|(1UL<<12);

    for (uint8_t i = NUM_ANTENAS_FIJAS; i < MAX_ANTENAS; i++) {
        memset(&antenas[i], 0, sizeof(Antena));
        strncpy(antenas[i].nombreCustom, "Sin nombre", MAX_NOMBRE_ANTENA - 1);
        antenas[i].tipo = TIPO_ANTENA_OTRA;
        antenas[i].motores = 0;
        antenas[i].fija = 0;
        antenas[i].bandasActivas = 0;
    }
    antenaActiva = 0;
    bandaActiva = 7;
}

void cargarAntenasNVS() {
    prefs.begin("esclavo9300", true);
    size_t leido = prefs.getBytes("antenas", antenas, sizeof(antenas));
    antenaActiva = prefs.getUChar("ant_activa", 0);
    bandaActiva  = prefs.getUChar("bnd_activa", 7);
    prefs.end();
    if (antenaActiva >= MAX_ANTENAS) antenaActiva = 0;
    if (bandaActiva >= NUM_BANDAS_TOTALES) bandaActiva = 7;
    if (leido != sizeof(antenas)) { inicializarAntenasPorDefecto(); guardarAntenasNVS(); }
}

void guardarAntenasNVS() {
    prefs.begin("esclavo9300", false);
    prefs.putBytes("antenas", antenas, sizeof(antenas));
    prefs.putUChar("ant_activa", antenaActiva);
    prefs.putUChar("bnd_activa", bandaActiva);
    prefs.end();
}

void aplicarAntenaActiva(uint8_t idAntena) {
    if (idAntena >= MAX_ANTENAS) return;
    antenaActiva = idAntena;
    guardarAntenasNVS();
    if (antenas[idAntena].tipo == TIPO_ANTENA_ARO) modoAntenaActivo = MODO_ARO_HF;
    else if (antenas[idAntena].tipo == TIPO_ANTENA_YAGI) modoAntenaActivo = MODO_SATELITE_AZEL;
    else modoAntenaActivo = MODO_ARO_HF;
    aplicarMascaraMotores(antenas[idAntena].motores);
    aplicarReleDeAntena(idAntena);
}

void aplicarBandaActiva(uint8_t idxBanda) {
    if (idxBanda >= NUM_BANDAS_TOTALES) return;
    bandaActiva = idxBanda;
    if (!bandaActivaEnAntena(antenaActiva, bandaActiva)) {
        flagsSistema |= FLAG_BANDA_NO_COMPATIBLE;
        detenerMotores();
    } else {
        flagsSistema &= ~FLAG_BANDA_NO_COMPATIBLE;
    }
    guardarAntenasNVS();
}

void inicializarReleMapPorDefecto() {
    for (uint8_t i = 0; i < MAX_ANTENAS; i++) {
        releMapAntena[i] = (i < 8) ? (1 << i) : 0;
    }
    releEstadoActual = 0;
}

void cargarReleMapNVS() {
    prefs.begin("esclavo9300", true);
    size_t leido = prefs.getBytes("releMap", releMapAntena, sizeof(releMapAntena));
    releEstadoActual = prefs.getUChar("rele_estado", 0);
    prefs.end();
    if (leido != sizeof(releMapAntena)) { inicializarReleMapPorDefecto(); guardarReleMapNVS(); }
}

void guardarReleMapNVS() {
    prefs.begin("esclavo9300", false);
    prefs.putBytes("releMap", releMapAntena, sizeof(releMapAntena));
    prefs.putUChar("rele_estado", releEstadoActual);
    prefs.end();
}

void aplicarReleDeAntena(uint8_t idAntena) {
    if (idAntena >= MAX_ANTENAS) return;
    releEstadoActual = releMapAntena[idAntena];
    tca9555EscribirRele(releEstadoActual);
}

void cargarConfiguracionNVS() {
    prefs.begin("esclavo9300", true);
    String ipM = prefs.getString("master_ip", "");
    if (ipM.length() > 0) ipMaestro.fromString(ipM);
    puertoActivo = prefs.getInt("port", PUERTO_UDP_DEFECTO);
    String aesHex = prefs.getString("aes", "");
    if (aesHex.length() == 64) hexStringToBytes(aesHex, claveAES, 32);
    else memcpy_P(claveAES, CLAVE_AES_DEFECTO, 32);
    hashClaveCRC32 = calcularCRC32(claveAES, 32);
    factorVoltajeK   = prefs.getFloat("factor_k", FACTOR_VOLTAJE_K_DEFECTO);
    perfilCalActivo  = prefs.getUChar("perfil", 0);
    prefs.end();
    // v1.1.2: tipoAlimentacion es obsoleto (BMS híbrido + INA228 único).
    // Se fuerza 0 aquí para que nunca quede un valor viejo en RAM.
    tipoAlimentacion = 0;
}

void guardarConfiguracionNVS() {
    prefs.begin("esclavo9300", false);
    prefs.putString("master_ip", ipMaestro.toString());
    prefs.putInt("port", puertoActivo);
    prefs.putFloat("factor_k", factorVoltajeK);
    prefs.putUChar("perfil", perfilCalActivo);
    // v1.1.2: no se guarda "tipo_alim". Si una NVS antigua tiene la clave,
    // queda huérfana pero no se usa. En la próxima regeneración desaparece.
    prefs.end();
}

void setup() {
    Serial.begin(115200);
    delay(100);
    Serial.println("\n=== CONTROLLER 9300 ARO/SAT - ESCLAVO v" VERSION_FIRMWARE " ===");

    pinMode(PIN_MOTOR_STEP, OUTPUT);
    digitalWrite(PIN_MOTOR_STEP, LOW);
    pinMode(PIN_MCP_INT, INPUT_PULLUP);
    pinMode(PIN_RESET_FISICO, INPUT_PULLUP);

    mutexI2C1    = xSemaphoreCreateMutex();
    mutexI2C2    = xSemaphoreCreateMutex();
    mutexEstado  = xSemaphoreCreateMutex();
    mutexCal     = xSemaphoreCreateMutex();
    colaComandos = xQueueCreate(10, sizeof(PayloadComando));

    if (!mutexI2C1 || !mutexI2C2 || !mutexEstado || !mutexCal || !colaComandos) {
        Serial.println("ERROR CRÍTICO: no se pudieron crear los mutex/cola");
        while (true) { delay(1000); }
    }

    I2C_Sensores.begin(PIN_I2C1_SDA, PIN_I2C1_SCL, 400000);
    I2C_Expansores.begin(PIN_I2C2_SDA, PIN_I2C2_SCL, 400000);

    if (!LittleFS.begin(true)) Serial.println("ERROR: LittleFS no se pudo montar");
    else Serial.println("LittleFS montado");

    prefs.begin("esclavo9300", true);
    bool configurado = prefs.getBool("ok", false);
    prefs.end();

    if (!configurado) {
        Serial.println("Primera vez: inicializando valores por defecto");
        inicializarAntenasPorDefecto();
        guardarAntenasNVS();
        inicializarReleMapPorDefecto();
        guardarReleMapNVS();
        inicializarMotorCfgPorDefecto();
        guardarMotorCfgNVS();
        inicializarEncoderCfgPorDefecto();
        guardarEncoderCfgNVS();
        guardarConfiguracionNVS();
        prefs.begin("esclavo9300", false);
        prefs.putBool("ok", true);
        prefs.end();
    } else {
        cargarConfiguracionNVS();
        cargarAntenasNVS();
        cargarReleMapNVS();
        cargarMotorCfgNVS();
        cargarEncoderCfgNVS();
    }

    inicializarMCP23017();
    Serial.println("MCP23017 inicializados");
    inicializarTCA9555();
    inicializarLos8Encoders();
    Serial.println("8 encoders inicializados");

    aplicarMascaraMotores(antenas[antenaActiva].motores);

    inicializarSensoresI2C();
    Serial.printf("INA228: fondo de escala %.2f A. Umbral de sobrecorriente %.1f A%s\n",
                  (double)INA228_FONDO_ESCALA_A,
                  (double)UMBRAL_SOBRECORRIENTE_A,
                  (UMBRAL_SOBRECORRIENTE_A >= INA228_FONDO_ESCALA_A)
                      ? " (por encima del fondo de escala: no dispara; proteccion = fusibles de 9 A)"
                      : " (proteccion activa)");
    Serial1.begin(9600, SERIAL_8N1, PIN_GPS_RX, PIN_GPS_TX);
    Serial.println("GPS UART1 inicializado");
    cargarPerfilLittleFS(perfilCalActivo);
    iniciarWatchdogEnlace();

    prefs.begin("esclavo9300", true);
    String ssid = prefs.getString("ssid", "");
    String pass = prefs.getString("pass", "");
    prefs.end();

    if (ssid.length() > 0) {
        WiFi.mode(WIFI_STA);
        WiFi.setSleep(false);
        WiFi.begin(ssid.c_str(), pass.c_str());
        unsigned long tW = millis();
        while (WiFi.status() != WL_CONNECTED && millis() - tW < 15000) delay(200);
        if (WiFi.status() == WL_CONNECTED) {
            Serial.printf("WiFi STA OK. IP: %s\n", WiFi.localIP().toString().c_str());
            udp.begin(puertoActivo);
        } else {
            Serial.println("ERROR: WiFi STA no conectado");
        }
    } else {
        Serial.println("ADVERTENCIA: SSID no configurado");
    }

    xTaskCreatePinnedToCore(tareaComunicacionUDP, "UDP_ESCLAVO", 6144, NULL, 5, NULL, 1);
    xTaskCreatePinnedToCore(tareaComandos,       "COLA_CMD",    8192, NULL, 4, NULL, 1);
    xTaskCreatePinnedToCore(tareaMotores,        "MOTORES",     4096, NULL, 4, NULL, 1);
    xTaskCreatePinnedToCore(tareaFinalesCarrera, "FC_MCP",      4096, NULL, 4, NULL, 1);
    xTaskCreatePinnedToCore(tareaSensores,       "SENSORES",    6144, NULL, 3, NULL, 0);
    xTaskCreatePinnedToCore(tareaGPS,            "GPS",         4096, NULL, 2, NULL, 0);

    Serial.println("=== ESCLAVO INICIADO ===");
}

void loop() {
    static unsigned long tReset = 0;
    if (digitalRead(PIN_RESET_FISICO) == LOW) {
        if (tReset == 0) tReset = millis();
        if (millis() - tReset > TIMEOUT_RESET_FABRICA_MS) {
            prefs.begin("esclavo9300", false);
            prefs.clear();
            prefs.end();
            LittleFS.format();
            ESP.restart();
        }
    } else tReset = 0;
    vTaskDelay(pdMS_TO_TICKS(100));
}

// ============================================================================
// MODO DEGRADADO Y CONFIGURACIÓN DE MOTORES/ENCODERS
// ============================================================================

void inicializarMotorCfgPorDefecto() {
    for (int i = 0; i < 4; i++) {
        motorCfg[i].ratio = (i < 2) ? RATIO_C1_DEFECTO : RATIO_M3_DEFECTO;
        motorCfg[i].micropasos = MICROPASOS_TB6600;
        motorCfg[i].pasosPorVueltaMotor = PASOS_POR_VUELTA_MOTOR;
        motorCfg[i].backlash = (i == 0) ? BACKLASH_C1_DEFECTO :
                               (i == 1) ? BACKLASH_C2_DEFECTO :
                               (i == 2) ? BACKLASH_M3_DEFECTO : BACKLASH_M4_DEFECTO;
        motorCfg[i].velocidadMin = (i < 2) ? VELOCIDAD_C1_C2_MIN_DEFECTO : VELOCIDAD_M3_M4_MIN_DEFECTO;
        motorCfg[i].velocidadMax = (i < 2) ? VELOCIDAD_C1_C2_MAX_DEFECTO : VELOCIDAD_M3_M4_MAX_DEFECTO;
        motorCfg[i].corrienteTB6600 = CORRIENTE_TB6600_DEFECTO;
        motorCfg[i].invertirDireccion = 0;
        motorCfg[i].habilitado = 1;
    }
}

void cargarMotorCfgNVS() {
    prefs.begin("esclavo9300", true);
    size_t leido = prefs.getBytes("motorCfg", motorCfg, sizeof(motorCfg));
    prefs.end();
    if (leido != sizeof(motorCfg)) { inicializarMotorCfgPorDefecto(); guardarMotorCfgNVS(); }
}

void guardarMotorCfgNVS() {
    prefs.begin("esclavo9300", false);
    prefs.putBytes("motorCfg", motorCfg, sizeof(motorCfg));
    prefs.end();
}

void inicializarEncoderCfgPorDefecto() {
    for (int i = 0; i < 8; i++) {
        encoderCfg[i].ppr = PPR_ENCODER_DEFECTO;
        encoderCfg[i].ratioDisco = RATIO_DISCO_DEFECTO;
        encoderCfg[i].invertir = 0;
        encoderCfg[i].filtro = FILTRO_ENCODER_DEFECTO;
        encoderCfg[i].habilitado = 1;
    }
}

void cargarEncoderCfgNVS() {
    prefs.begin("esclavo9300", true);
    size_t leido = prefs.getBytes("encoderCfg", encoderCfg, sizeof(encoderCfg));
    prefs.end();
    if (leido != sizeof(encoderCfg)) { inicializarEncoderCfgPorDefecto(); guardarEncoderCfgNVS(); }
}

void guardarEncoderCfgNVS() {
    prefs.begin("esclavo9300", false);
    prefs.putBytes("encoderCfg", encoderCfg, sizeof(encoderCfg));
    prefs.end();
}

void detectarFallos() {
    if (inaOk && !inaValido) flagsSistema |= FLAG_INA228_ERROR;
    if (inaValido) flagsSistema &= ~FLAG_INA228_ERROR;

    if (!adsRfOk) flagsSistema |= FLAG_ADS_RF_ERROR;
    if (!bnoAzOk) flagsSistema |= FLAG_BNO_AZ_ERROR;
    if (!bnoElOk) flagsSistema |= FLAG_BNO_EL_ERROR;
    if (!climaOk) flagsSistema |= FLAG_CLIMA_ERROR;
    if (!gpsOk)   flagsSistema |= FLAG_GPS_ERROR;
    if (!tca9555Ok) flagsSistema |= FLAG_TCA9555_DEG;

    // Sobrecorriente sostenida -> flag + parada de emergencia
    static unsigned long tSobre = 0;
    static unsigned long tUltimoDisparo = 0;
    if (!inaValido) {
        tSobre = 0;
    } else if (inaCorriente > UMBRAL_SOBRECORRIENTE_A) {
        if (tSobre == 0) tSobre = millis();
        if (millis() - tSobre >= TIEMPO_SOBRECORRIENTE_MS) {
            if (!(flagsSistema & FLAG_SOBRECORRIENTE))
                Serial.printf("SOBRECORRIENTE %.2f A: parada de emergencia\n", inaCorriente);
            flagsSistema |= FLAG_SOBRECORRIENTE;
            tUltimoDisparo = millis();
            if (estadoMotorActual != MOTOR_IDLE) detenerMotores();
        }
    } else if (inaCorriente < UMBRAL_SOBRECORRIENTE_A * 0.85f) {
        tSobre = 0;
        bool avisoCaducado = (tUltimoDisparo == 0) ||
                             (millis() - tUltimoDisparo >= TIEMPO_MIN_AVISO_SOBRECORRIENTE_MS);
        if (avisoCaducado) {
            flagsSistema &= ~FLAG_SOBRECORRIENTE;
            tUltimoDisparo = 0;
        }
    }

    // Temperatura alta (solo aviso)
    static unsigned long tTemp = 0;
    float tControl = inaValido ? inaTemp : (climaOk ? tempAmb : -999.0f);
    if (tControl > UMBRAL_TEMP_ALTA_C) {
        if (tTemp == 0) tTemp = millis();
        if (millis() - tTemp >= TIEMPO_TEMP_ALTA_MS) {
            if (!(flagsSistema & FLAG_TEMP_ALTA))
                Serial.printf("TEMPERATURA ALTA: %.1f C\n", tControl);
            flagsSistema |= FLAG_TEMP_ALTA;
        }
    } else if (tControl < UMBRAL_TEMP_ALTA_C - 5.0f) {
        tTemp = 0;
        flagsSistema &= ~FLAG_TEMP_ALTA;
    }

    for (int i = 0; i < 4; i++) {
        if (!motorCfg[i].habilitado) flagsSistema |= (FLAG_MOTOR_C1_DEG << i);
        else flagsSistema &= ~(FLAG_MOTOR_C1_DEG << i);
    }

    // Orden de flags de encoder != orden de encoderCfg[]
    static const uint8_t desplazamientoFlagEncoder[8] = { 0, 2, 1, 3, 6, 7, 4, 5 };
    for (int i = 0; i < 8; i++) {
        encoderHabilitado[i] = (encoderCfg[i].habilitado != 0);
        uint32_t flag = FLAG_ENCODER_MOTOR_C1_DEG << desplazamientoFlagEncoder[i];
        if (!encoderCfg[i].habilitado) flagsSistema |= flag;
        else flagsSistema &= ~flag;
    }

    for (int i = 0; i < 4; i++) {
        if (!fcHabilitado[i]) flagsSistema |= (FLAG_FC_C1_DEG << i);
        else flagsSistema &= ~(FLAG_FC_C1_DEG << i);
    }

    // Fallback de BNO085 a encoders de eje
    if (!bnoAzOk) {
        uint32_t c = cuentasPorVueltaEje(indiceEncoderEje(3));
        if (c > 0) azimutActual = fmodf((float)leerPos(&posEjeM3) / (float)c * 360.0f + 360.0f, 360.0f);
    }
    if (!bnoElOk) {
        uint32_t c = cuentasPorVueltaEje(indiceEncoderEje(4));
        if (c > 0) elevacionActual = (float)leerPos(&posEjeM4) / (float)c * 360.0f;
    }
}

void actualizarModoDegradado() {
    bool deg = false;
    if (flagsSistema & FLAG_INA228_ERROR) deg = true;
    if (flagsSistema & FLAG_ADS_RF_ERROR) deg = true;
    if (flagsSistema & FLAG_BNO_AZ_ERROR) deg = true;
    if (flagsSistema & FLAG_BNO_EL_ERROR) deg = true;
    if (flagsSistema & FLAG_TCA9555_DEG)  deg = true;
    if (flagsSistema & FLAG_MOTOR_C1_DEG) deg = true;
    if (flagsSistema & FLAG_MOTOR_C2_DEG) deg = true;
    if (flagsSistema & FLAG_MOTOR_M3_DEG) deg = true;
    if (flagsSistema & FLAG_MOTOR_M4_DEG) deg = true;

    if (deg) flagsSistema |= FLAG_MODO_DEGRADADO;
    else     flagsSistema &= ~FLAG_MODO_DEGRADADO;

    modoDegradado = deg;
}

bool motorDisponible(uint8_t motorId) {
    if (motorId < 1 || motorId > 4) return false;
    if (!motorCfg[motorId - 1].habilitado) return false;
    if (!motorHabilitado[motorId - 1]) return false;
    return true;
}

bool encoderDisponible(uint8_t idEncoder) {
    if (idEncoder >= 8) return false;
    return encoderCfg[idEncoder].habilitado;
}

// ============================================================================
// PROCESAMIENTO DE CONFIGURACIÓN DESDE EL MAESTRO
// ============================================================================

void procesarConfigMotor(const PayloadComando& cmd) {
    uint8_t idMotor = (uint8_t)cmd.valor1;
    uint8_t idxParam = cmd.paramByte;
    if (idMotor < 1 || idMotor > 4) { enviarTramaConfigAck(CMD_SET_MOTOR_CONFIG, 1, 1); return; }

    switch (idxParam) {
        case 0: motorCfg[idMotor-1].ratio = (uint16_t)cmd.valor2; break;
        case 1: motorCfg[idMotor-1].micropasos = (uint8_t)cmd.valor2; break;
        case 2: motorCfg[idMotor-1].pasosPorVueltaMotor = (uint16_t)cmd.valor2; break;
        case 3: motorCfg[idMotor-1].backlash = cmd.valor2; break;
        case 4: motorCfg[idMotor-1].velocidadMin = (uint16_t)cmd.valor2; break;
        case 5: motorCfg[idMotor-1].velocidadMax = (uint16_t)cmd.valor2; break;
        case 6: motorCfg[idMotor-1].corrienteTB6600 = cmd.anguloAzimut; break;
        case 7: motorCfg[idMotor-1].invertirDireccion = (uint8_t)cmd.valor2; break;
        case 8: motorCfg[idMotor-1].habilitado = (uint8_t)cmd.valor2; break;
        default: enviarTramaConfigAck(CMD_SET_MOTOR_CONFIG, 1, 2); return;
    }
    guardarMotorCfgNVS();
    enviarTramaConfigAck(CMD_SET_MOTOR_CONFIG, 0, 0);
    enviarConfigMotores();
}

void procesarConfigEncoder(const PayloadComando& cmd) {
    uint8_t idEnc = (uint8_t)cmd.valor1;
    uint8_t idxParam = cmd.paramByte;
    if (idEnc >= 8) { enviarTramaConfigAck(CMD_SET_ENCODER_CONFIG, 1, 1); return; }

    switch (idxParam) {
        case 0: encoderCfg[idEnc].ppr = (uint16_t)cmd.valor2; break;
        case 1: encoderCfg[idEnc].ratioDisco = cmd.anguloAzimut; break;
        case 2: encoderCfg[idEnc].invertir = (uint8_t)cmd.valor2; break;
        case 3: encoderCfg[idEnc].filtro = (uint8_t)cmd.valor2; break;
        case 4: encoderCfg[idEnc].habilitado = (uint8_t)cmd.valor2; break;
        default: enviarTramaConfigAck(CMD_SET_ENCODER_CONFIG, 1, 2); return;
    }
    guardarEncoderCfgNVS();
    enviarTramaConfigAck(CMD_SET_ENCODER_CONFIG, 0, 0);
    enviarConfigEncoders();
}

static char bufferNombreAntena[MAX_ANTENAS][MAX_NOMBRE_ANTENA];
static uint8_t offsetNombreAntena[MAX_ANTENAS] = {0};

void procesarNombreAntena(const PayloadComando& cmd) {
    uint8_t idAntena = (uint8_t)cmd.valor1;
    uint8_t offset   = cmd.paramByte;
    if (idAntena >= MAX_ANTENAS) return;
    if (offset > 24 || (offset % 8) != 0) return;

    uint64_t chars = (uint64_t)cmd.valor2;
    for (int i = 0; i < 8; i++) {
        bufferNombreAntena[idAntena][offset + i] = (char)((chars >> (i * 8)) & 0xFF);
    }
    if (offset == 24) {
        bufferNombreAntena[idAntena][MAX_NOMBRE_ANTENA - 1] = '\0';
        setNombreAntena(idAntena, bufferNombreAntena[idAntena]);
        guardarAntenasNVS();
        offsetNombreAntena[idAntena] = 0;
        enviarTramaConfigAck(CMD_SET_NOMBRE_ANTENA, 0, idAntena);
    } else {
        offsetNombreAntena[idAntena] = offset + 8;
    }
}

static char bufferSSID[33] = {0};
static char bufferPASS[65] = {0};

void procesarConfigRed(const PayloadComando& cmd) {
    uint8_t campo  = (uint8_t)cmd.valor1;
    uint8_t offset = cmd.paramByte;
    if ((offset % 8) != 0 || offset > 56) {
        enviarTramaConfigAck(CMD_SET_CONFIG_RED, 1, offset);
        return;
    }

    uint64_t chars = (uint64_t)cmd.valor2;
    char trozo[8];
    for (int i = 0; i < 8; i++) trozo[i] = (char)((chars >> (i * 8)) & 0xFF);

    bool grabar = false;

    if (campo == CFG_RED_SSID) {
        if (offset > 24) { enviarTramaConfigAck(CMD_SET_CONFIG_RED, 1, offset); return; }
        if (offset == 0) memset(bufferSSID, 0, sizeof(bufferSSID));
        memcpy(bufferSSID + offset, trozo, 8);
        if (offset == 24) grabar = true;
    } else if (campo == CFG_RED_PASS) {
        if (offset == 0) memset(bufferPASS, 0, sizeof(bufferPASS));
        memcpy(bufferPASS + offset, trozo, 8);
        if (offset == 56) grabar = true;
    } else if (campo == CFG_RED_MASTER_IP || campo == CFG_RED_PORT) {
        char valor[9];
        memcpy(valor, trozo, 8);
        valor[8] = '\0';
        prefs.begin("esclavo9300", false);
        if (campo == CFG_RED_MASTER_IP) prefs.putString("master_ip", valor);
        else                            prefs.putInt("port", atoi(valor));
        prefs.end();
    } else {
        enviarTramaConfigAck(CMD_SET_CONFIG_RED, 1, campo);
        return;
    }

    if (grabar) {
        prefs.begin("esclavo9300", false);
        if (campo == CFG_RED_SSID) {
            bufferSSID[32] = '\0';
            prefs.putString("ssid", bufferSSID);
            Serial.printf("SSID configurado: \"%s\"\n", bufferSSID);
        } else {
            bufferPASS[64] = '\0';
            prefs.putString("pass", bufferPASS);
            Serial.printf("PASS configurada (%u caracteres)\n",
                          (unsigned)strlen(bufferPASS));
        }
        prefs.end();
    }
    enviarTramaConfigAck(CMD_SET_CONFIG_RED, 0, (uint16_t)((campo << 8) | offset));
}

void procesarClaveAES(const PayloadComando& cmd) {
    uint8_t offset = cmd.paramByte;
    if (offset > 24) { enviarTramaConfigAck(CMD_SET_CLAVE_AES, 1, 1); return; }
    uint64_t chars = (uint64_t)cmd.valor2;
    for (int i = 0; i < 8; i++) claveAES[offset + i] = (uint8_t)((chars >> (i * 8)) & 0xFF);
    if (offset == 24) {
        hashClaveCRC32 = calcularCRC32(claveAES, 32);
        prefs.begin("esclavo9300", false);
        String aesHex = "";
        for (int i = 0; i < 32; i++) {
            char b[3]; snprintf(b, sizeof(b), "%02x", claveAES[i]);
            aesHex += b;
        }
        prefs.putString("aes", aesHex);
        prefs.end();
        enviarTramaConfigAck(CMD_SET_CLAVE_AES, 0, 0);
    } else {
        enviarTramaConfigAck(CMD_SET_CLAVE_AES, 0, offset + 8);
    }
}

void procesarCalibracionPunto(const PayloadComando& cmd) {
    uint8_t banda = (uint8_t)((cmd.valor1 >> 8) & 0xFF);
    uint8_t punto = (uint8_t)(cmd.valor1 & 0xFF);
    if (banda >= NUM_BANDAS_HF || punto >= PUNTOS_POR_BANDA) {
        enviarTramaConfigAck(CMD_SET_CALIBRACION_PUNTO, 1, 1);
        return;
    }
    xSemaphoreTake(mutexCal, portMAX_DELAY);
    matrizCal[banda][punto].pulsoC1 = cmd.valor2;
    matrizCal[banda][punto].pulsoC2 = (int64_t)(cmd.anguloAzimut);
    xSemaphoreGive(mutexCal);
    guardarPerfilLittleFS(perfilCalActivo);
    enviarTramaConfigAck(CMD_SET_CALIBRACION_PUNTO, 0, (banda << 8) | punto);
    enviarTramaCalibracion(banda, punto);
}

void procesarReleMap(const PayloadComando& cmd) {
    uint8_t idAntena = (uint8_t)cmd.valor1;
    if (idAntena >= MAX_ANTENAS) { enviarTramaConfigAck(CMD_SET_RELE_MAP, 1, 1); return; }
    releMapAntena[idAntena] = cmd.paramByte;
    guardarReleMapNVS();
    if (idAntena == antenaActiva) {
        releEstadoActual = releMapAntena[idAntena];
        tca9555EscribirRele(releEstadoActual);
    }
    enviarTramaConfigAck(CMD_SET_RELE_MAP, 0, idAntena);
    enviarTramaReleMap();
}

// ============================================================================
// FIN DEL ESCLAVO
// ============================================================================