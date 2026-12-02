// ============================================================================
// CONTROLLER 9300 ARO/SAT - PROTOCOLO DE COMUNICACIONES Y CONSTANTES GLOBALES
// Fichero: Protocolo9300.h
// Versión: 1.0.16
// Autor: EA2EBK
// Fecha: Noviembre 2026
// ----------------------------------------------------------------------------
// CAMBIOS v1.0.16
// --------------
//  · Modos de PTT: PTT_MODO_AUTO, PTT_MODO_CAT, PTT_MODO_OPTO, PTT_MODO_AMBOS.
//    El Maestro puede emitir PTT por CAT (si el codec lo permite), por
//    optoacoplador (salida digital independiente) o por ambos.
//  · AUTOTUNE_POTENCIA_MAX_SEGURA_W = 12.0f: umbral documentado por debajo del
//    cual el autotune es seguro sin bajar potencia del rig. El firmware actual
//    usa este valor como referencia de configuración (rig QRP) y como
//    comentario del flujo de autotune; la decisión efectiva vive en el Maestro.
//  · Compatible con PayloadComando de 43 B (v1.1.0). No cambia el protocolo
//    UDP. Maestro y Esclavo deben seguir flasheándose juntos.
// ============================================================================

#ifndef PROTOCOLO_9300_H
#define PROTOCOLO_9300_H

#ifndef REGION_ITU_ACTIVA
#define REGION_ITU_ACTIVA           1
#endif

#include <Arduino.h>
#include <stdint.h>
#include <string.h>

#include "CAT_Radio.h"
#include "Antenas.h"
#include "Bandplan.h"

// ============================================================================
// VERSIÓN Y DATOS DEL PRODUCTO
// ============================================================================
#define VERSION_FIRMWARE        "1.0.16"
#define VERSION_FECHA           "Nov-2026"
#define AUTOR                   "EA2EBK"
#define PRODUCTO                "CONTROLLER 9300 ARO/SAT"

// ============================================================================
// MODOS DE ANTENA
// ============================================================================
#define MODO_ARO_HF             0
#define MODO_SATELITE_AZEL      1

// ============================================================================
// PROTOCOLOS DE ROTOR PC
// ============================================================================
#define ROTOR_AUTO              0
#define ROTOR_EASYCOMM2         1
#define ROTOR_YAESU_GS232       2
#define ROTOR_HYGAIN_DCU1       3
#define ROTOR_M2_ORION          4

// ============================================================================
// MODOS DE PTT (Maestro -> rig)
// ============================================================================
// El Maestro puede emitir PTT por dos vías:
//   - CAT: si el codec detectado soporta "TX;"/"TX1;"/"0x1C 0x00 0x01".
//   - OPTO: salida digital independiente en PIN_OPTO_PTT (GPIO 14), HIGH = TX.
// AUTO: usa CAT si el codec lo permite, si no, opto.
// AMBOS: activa las dos vías a la vez (útil si el rig tiene CAT para
// frecuencia/modo pero el PTT por CAT no funciona; o para redundancia).
#define PTT_MODO_AUTO           0
#define PTT_MODO_CAT            1
#define PTT_MODO_OPTO           2
#define PTT_MODO_AMBOS          3

// Umbral de potencia por debajo del cual el autotune es seguro sin bajar
// la potencia del rig. Es un valor de referencia; el Maestro lo usa para la
// opción "rig QRP" del portal (si el operador sabe que su rig es <=12 W,
// no se baja potencia ni se pide confirmación al autotune).
#define AUTOTUNE_POTENCIA_MAX_SEGURA_W  12.0f

// ============================================================================
// COMUNICACIONES UDP + AES-256-GCM
// ============================================================================
#define PUERTO_UDP_DEFECTO      12345
#define TAMANO_IV_GCM           12
#define TAMANO_TAG_GCM          16
#define TAMANO_PAYLOAD_MAX      256
#define TAMANO_PAQUETE_UDP_MAX  (TAMANO_IV_GCM + TAMANO_PAYLOAD_MAX + TAMANO_TAG_GCM)

// ============================================================================
// CÓDIGOS DE COMANDO (Maestro -> Esclavo)
// ============================================================================
#define CMD_RESYNC              0x01
#define CMD_HEARTBEAT           0x02

#define CMD_MOVER_M3            0x10
#define CMD_MOVER_M4            0x11
#define CMD_MOVER_SATELITE      0x12
#define CMD_MOVER_C1            0x13
#define CMD_MOVER_MANUAL        0x14

#define CMD_STOP_ALL            0x20
#define CMD_SAVE                0x21
#define CMD_HOMING              0x22
#define CMD_CALIBRAR_BRUJULA    0x23

#define CMD_AUTOTUNE            0x30
#define CMD_SET_POTENCIA        0x31
#define CMD_SET_FRECUENCIA      0x32
#define CMD_RELE_RF             0x33

#define CMD_GET_EVENTOS         0x40

#define CMD_SET_ANTENA          0x50
#define CMD_SET_BANDA           0x51
#define CMD_SET_BANDA_ANTENA    0x52
#define CMD_SET_NOMBRE_ANTENA   0x53
#define CMD_SET_MOTORES_ANTENA  0x54
#define CMD_GET_CONFIG_ANTENAS  0x55

#define CMD_SET_CONFIG_RED      0x60
#define CMD_SET_CLAVE_AES       0x61
#define CMD_SET_CALIBRACION_PUNTO 0x62
#define CMD_GET_CALIBRACION     0x63
#define CMD_SET_RELE_MAP        0x64
#define CMD_SET_RELE_ESTADO     0x65
#define CMD_GET_RELE_MAP        0x66

#define CMD_SET_MOTOR_CONFIG    0x70
#define CMD_SET_ENCODER_CONFIG  0x71
#define CMD_GET_MOTOR_CONFIG    0x72
#define CMD_GET_ENCODER_CONFIG  0x73

// ============================================================================
// IDENTIFICADORES DE TRAMA
// ============================================================================
#define TRAMA_SISTEMA_A         0xA1
#define TRAMA_GPS_B             0xB2
#define TRAMA_COMANDO           0xC3
#define TRAMA_CALIBRACION       0xC4
#define TRAMA_RELE_MAP          0xC5
#define TRAMA_CONFIG_ACK        0xC6
#define TRAMA_MOTOR_CONFIG      0xC7
#define TRAMA_ENCODER_CONFIG    0xC8

// ============================================================================
// PAYLOAD DE COMANDO (43 B, v1.1.0+)
// ============================================================================
typedef struct __attribute__((packed)) {
    uint32_t nonce;
    uint32_t hashClave;
    uint8_t  codigoComando;
    uint8_t  paramByte;
    uint8_t  modoAntena;
    uint64_t frecuencia;        // Hz, hasta 47 GHz
    int64_t  valor1;
    int64_t  valor2;
    float    anguloAzimut;
    float    anguloElevacion;
} PayloadComando;

// ============================================================================
// PAYLOAD TRAMA A (102 B)
// ============================================================================
typedef struct __attribute__((packed)) {
    uint8_t  idTrama;
    uint8_t  estado_motor;
    uint32_t flags_sistema;
    float    angulo_brujula;
    float    angulo_elevacion;
    int64_t  pos_C1_eje;
    int64_t  pos_C2_eje;
    int64_t  pos_M3_eje;
    int64_t  pos_M4_eje;
    float    roe;
    float    potencia;
    float    ina_voltaje_bus;
    float    ina_corriente;
    float    ina_potencia;
    float    ina_temp;
    uint8_t  ina_valido;
    float    temp;
    float    humedad;
    float    presion;
    uint8_t  tipo_alimentacion;   // obsoleto: siempre 0 en v1.1.2
    uint8_t  antenaActiva;
    uint8_t  bandaActiva;
    uint32_t cuentasPorVueltaC1;
    uint32_t cuentasPorVueltaC2;
    uint32_t cuentasPorVueltaM3;
    uint32_t cuentasPorVueltaM4;
} PayloadTramaA;

// ============================================================================
// OTROS PAYLOADS
// ============================================================================
typedef struct __attribute__((packed)) {
    uint8_t  idTrama;
    uint8_t  gps_fix_valido;
    uint8_t  sat_usados;
    uint8_t  sat_total;
    float    latitud;
    float    longitud;
    float    altitud;
    uint32_t hora_utc;
} PayloadTramaB;               // 20 B

typedef struct __attribute__((packed)) {
    uint8_t  idTrama;
    uint8_t  banda;
    uint8_t  punto;
    uint8_t  reservado;
    int64_t  pulsoC1;
    int64_t  pulsoC2;
} PayloadCalibracion;          // 20 B

typedef struct __attribute__((packed)) {
    uint8_t  idTrama;
    uint8_t  antenaActiva;
    uint8_t  releMap[MAX_ANTENAS];
} PayloadReleMap;              // 13 B

typedef struct __attribute__((packed)) {
    uint8_t  idTrama;
    uint8_t  comando;
    uint8_t  estado;
    uint16_t detalle;
} PayloadConfigAck;            // 5 B

typedef struct __attribute__((packed)) {
    uint8_t  idMotor;
    uint8_t  indiceParam;
    uint8_t  offset;
    uint8_t  reservado;
    float    valorFloat;
    int64_t  valorInt;
} PayloadMotorConfig;          // 16 B

typedef struct __attribute__((packed)) {
    uint8_t  idEncoder;
    uint8_t  indiceParam;
    uint8_t  offset;
    uint8_t  reservado;
    float    valorFloat;
    int64_t  valorInt;
} PayloadEncoderConfig;        // 16 B

typedef struct __attribute__((packed)) {
    uint16_t ratio;
    uint8_t  micropasos;
    uint16_t pasosPorVueltaMotor;
    int64_t  backlash;
    uint16_t velocidadMin;
    uint16_t velocidadMax;
    float    corrienteTB6600;
    uint8_t  invertirDireccion;
    uint8_t  habilitado;
} MotorConfig;                 // 23 B

typedef struct __attribute__((packed)) {
    uint8_t     idTrama;
    uint8_t     reservado[3];
    MotorConfig motores[4];
} PayloadMotorConfigCompleta;  // 96 B

typedef struct __attribute__((packed)) {
    uint16_t ppr;
    float    ratioDisco;
    uint8_t  invertir;
    uint8_t  filtro;
    uint8_t  habilitado;
} EncoderConfig;               // 9 B

typedef struct __attribute__((packed)) {
    uint8_t       idTrama;
    uint8_t       reservado[3];
    EncoderConfig encoders[8];
} PayloadEncoderConfigCompleta; // 76 B

// ============================================================================
// ESTADOS DE MOTOR
// ============================================================================
#define MOTOR_IDLE              0
#define MOTOR_MOVIENDO_C1       1
#define MOTOR_MOVIENDO_C2       2
#define MOTOR_MOVIENDO_M3       3
#define MOTOR_MOVIENDO_M4       4
#define MOTOR_HOMING            5
#define MOTOR_CALIBRANDO        6
#define MOTOR_ERROR             7
#define MOTOR_AUTOTUNE          8

// ============================================================================
// FLAGS DEL SISTEMA (uint32_t)
// ============================================================================
#define FLAG_BNO_AZ_ERROR           (1UL << 0)
#define FLAG_BNO_EL_ERROR           (1UL << 1)
#define FLAG_ADS_RF_ERROR           (1UL << 2)
#define FLAG_INA228_ERROR           (1UL << 3)
#define FLAG_CLIMA_ERROR            (1UL << 4)
#define FLAG_GPS_ERROR              (1UL << 5)
#define FLAG_FC_ACTIVO              (1UL << 6)
#define FLAG_WATCHDOG               (1UL << 7)
#define FLAG_NONCE_ERROR            (1UL << 8)
#define FLAG_AES_ERROR              (1UL << 9)
#define FLAG_SOBRECORRIENTE         (1UL << 10)
#define FLAG_TEMP_ALTA              (1UL << 11)
#define FLAG_BANDA_NO_COMPATIBLE    (1UL << 12)
#define FLAG_MODO_DEGRADADO         (1UL << 13)
#define FLAG_ENCODER_MOTOR_C1_DEG   (1UL << 14)
#define FLAG_ENCODER_EJE_C1_DEG     (1UL << 15)
#define FLAG_ENCODER_MOTOR_C2_DEG   (1UL << 16)
#define FLAG_ENCODER_EJE_C2_DEG     (1UL << 17)
#define FLAG_ENCODER_MOTOR_M3_DEG   (1UL << 18)
#define FLAG_ENCODER_EJE_M3_DEG     (1UL << 19)
#define FLAG_ENCODER_MOTOR_M4_DEG   (1UL << 20)
#define FLAG_ENCODER_EJE_M4_DEG     (1UL << 21)
#define FLAG_MOTOR_C1_DEG           (1UL << 22)
#define FLAG_MOTOR_C2_DEG           (1UL << 23)
#define FLAG_MOTOR_M3_DEG           (1UL << 24)
#define FLAG_MOTOR_M4_DEG           (1UL << 25)
#define FLAG_FC_C1_DEG              (1UL << 26)
#define FLAG_FC_C2_DEG              (1UL << 27)
#define FLAG_FC_M3_DEG              (1UL << 28)
#define FLAG_FC_M4_DEG              (1UL << 29)
#define FLAG_TCA9555_DEG            (1UL << 30)
#define FLAG_GPS_DEG                (1UL << 31)

// ============================================================================
// DIRECCIONES I2C
// ============================================================================
#define I2C_ADDR_ADS_RF         0x48
#define I2C_ADDR_INA228         0x40
#define I2C_ADDR_BNO_AZ         0x4A
#define I2C_ADDR_BNO_EL         0x4B
#define I2C_ADDR_AHT20          0x38
#define I2C_ADDR_BMP280         0x76
#define I2C_ADDR_MCP1           0x20
#define I2C_ADDR_MCP2           0x21
#define I2C_ADDR_TCA9555        0x22
#define I2C_ADDR_SC16IS752_DEFECTO  0x48
#define I2C_ADDR_SC16IS752_ALT      0x49

// ============================================================================
// PARÁMETROS MECÁNICOS
// ============================================================================
#define RATIO_C1_DEFECTO            50
#define RATIO_C2_DEFECTO            50
#define RATIO_M3_DEFECTO            17
#define RATIO_M4_DEFECTO            17

#define BACKLASH_C1_DEFECTO         45
#define BACKLASH_C2_DEFECTO         45
#define BACKLASH_M3_DEFECTO         20
#define BACKLASH_M4_DEFECTO         20

#define MICROPASOS_TB6600           16
#define PASOS_POR_VUELTA_MOTOR      200
#define PULSOS_POR_VUELTA_C1_C2     (PASOS_POR_VUELTA_MOTOR * MICROPASOS_TB6600 * RATIO_C1_DEFECTO)
#define PULSOS_POR_VUELTA_M3_M4     (PASOS_POR_VUELTA_MOTOR * MICROPASOS_TB6600 * RATIO_M3_DEFECTO)

#define CORRIENTE_TB6600_DEFECTO    1.91f
#define FACTOR_VOLTAJE_K_DEFECTO    18.857f

#define INA228_SHUNT_MOHM           15.0f
#define INA228_MAX_CURRENT_A        10.0f
#define INA228_SHUNT_VMAX_MV        150.0f
#define INA228_FONDO_ESCALA_A       (0.16384f / (INA228_SHUNT_MOHM / 1000.0f))
#define INA228_TEMP_MAX_C           125.0f
#define INA228_TEMP_MIN_C           -40.0f

#define PPR_ENCODER_DEFECTO         1000
#define RATIO_DISCO_DEFECTO         1.0f
#define FILTRO_ENCODER_DEFECTO      0

#define CUENTAS_POR_PULSO_PCNT      2
#define CUENTAS_POR_PULSO_ISR       1

// ============================================================================
// LÍMITES ANGULARES Y VELOCIDADES
// ============================================================================
#define AZIMUT_MIN_DEFECTO          0.0f
#define AZIMUT_MAX_DEFECTO          360.0f
#define ELEVACION_MIN_DEFECTO       0.0f
#define ELEVACION_MAX_DEFECTO       90.0f

#define VELOCIDAD_C1_C2_MIN_DEFECTO 333
#define VELOCIDAD_C1_C2_MAX_DEFECTO 1000
#define VELOCIDAD_M3_M4_MIN_DEFECTO 2000
#define VELOCIDAD_M3_M4_MAX_DEFECTO 2500
#define VELOCIDAD_CALIBRACION       500

// ============================================================================
// BANDAS HF
// ============================================================================
#define NUM_BANDAS_HF               10
#define PUNTOS_POR_BANDA            20
#define NUM_PERFILES_CAL            5

// ============================================================================
// UMBRALES
// ============================================================================
#define UMBRAL_SOBRECORRIENTE_A     9.0f
#define TIEMPO_SOBRECORRIENTE_MS    500
#define TIEMPO_MIN_AVISO_SOBRECORRIENTE_MS  10000
#define UMBRAL_TEMP_ALTA_C          70.0f
#define TIEMPO_TEMP_ALTA_MS         5000
#define UMBRAL_ROE_VERDE            1.5f
#define UMBRAL_ROE_AMARILLO         2.5f
#define UMBRAL_BAT_MIN_V            21.0f
#define UMBRAL_BAT_MAX_V            25.6f

// ============================================================================
// WIFI / RED
// ============================================================================
#define WIFI_SSID_DEFECTO           "CONTROLLER 9300 ARO/SAT"
#define WIFI_PASS_DEFECTO           "88888888"
#define WIFI_IP_MAESTRO             192, 168, 0, 4
#define WIFI_IP_ESCLAVO_DEFECTO     "192.168.0.5"
#define WIFI_MASCARA                255, 255, 255, 0
#define TIEMPO_ESPERA_STA_MS        15000
#define PUERTO_WEB_DEFECTO          80

#define CFG_RED_SSID                0
#define CFG_RED_PASS                1
#define CFG_RED_MASTER_IP           2
#define CFG_RED_PORT                3

#define WEB_USER_DEFECTO            "admin"
#define WEB_PASS_DEFECTO            "88888888"

// ============================================================================
// CLAVE AES POR DEFECTO
// ============================================================================
const uint8_t CLAVE_AES_DEFECTO[32] PROGMEM = {
    0x6b, 0xd8, 0x8d, 0xfc, 0x43, 0xe9, 0x67, 0x8b,
    0x01, 0x48, 0xf5, 0x7c, 0xfb, 0xdf, 0x13, 0xea,
    0x5b, 0x55, 0xda, 0xd6, 0x1e, 0x25, 0x80, 0x8d,
    0xe4, 0x76, 0xed, 0x97, 0xbc, 0x58, 0xe6, 0xb6
};

// ============================================================================
// UTILIDADES INLINE
// ============================================================================
static inline float constrainFloat(float v, float lo, float hi) {
    if (v < lo) return lo;
    if (v > hi) return hi;
    return v;
}

static inline int64_t constrainInt64(int64_t v, int64_t lo, int64_t hi) {
    if (v < lo) return lo;
    if (v > hi) return hi;
    return v;
}

// ============================================================================
// VERIFICACIONES DE COMPILACIÓN
// ============================================================================
static_assert(sizeof(PayloadComando) <= TAMANO_PAYLOAD_MAX, "PayloadComando excede TAMANO_PAYLOAD_MAX");
static_assert(sizeof(PayloadTramaA) <= TAMANO_PAYLOAD_MAX, "PayloadTramaA excede TAMANO_PAYLOAD_MAX");
static_assert(sizeof(PayloadComando) == 43, "PayloadComando debe medir 43 bytes (v1.1.x)");
static_assert(sizeof(PayloadTramaA) == 102, "PayloadTramaA debe medir 102 bytes (v1.0.7+)");
static_assert(sizeof(PayloadTramaB) == 20, "PayloadTramaB debe medir 20 bytes");
static_assert(sizeof(PayloadCalibracion) == 20, "PayloadCalibracion debe medir 20 bytes");
static_assert(sizeof(PayloadConfigAck) == 5, "PayloadConfigAck debe medir 5 bytes");
static_assert(sizeof(PayloadMotorConfig) == 16, "PayloadMotorConfig debe medir 16 bytes");
static_assert(sizeof(PayloadEncoderConfig) == 16, "PayloadEncoderConfig debe medir 16 bytes");
static_assert(sizeof(MotorConfig) == 23, "MotorConfig debe medir 23 bytes");
static_assert(sizeof(PayloadMotorConfigCompleta) == 96, "PayloadMotorConfigCompleta debe medir 96 bytes");
static_assert(sizeof(EncoderConfig) == 9, "EncoderConfig debe medir 9 bytes");
static_assert(sizeof(PayloadEncoderConfigCompleta) == 76, "PayloadEncoderConfigCompleta debe medir 76 bytes");

#endif // PROTOCOLO_9300_H