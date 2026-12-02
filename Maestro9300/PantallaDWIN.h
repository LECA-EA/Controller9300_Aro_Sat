// ============================================================================
// CONTROLLER 9300 ARO/SAT - MÓDULO PANTALLA HMI DWIN (PantallaDWIN.h)
// Fichero: PantallaDWIN.h
// Modelo: DMG80480C043_01WTC (4.3", 800x480 px horizontal, UART2 TTL 3.3V 115200)
// Versión: 1.0.16
// Autor: EA2EBK
// Fecha: Noviembre 2026
// ============================================================================
// CAMBIOS v1.0.16
// --------------
//  · Nuevo VP_TEXTO_AUTOTUNE (0x1080, 16 palabras = 32 B) para el aviso de
//    autotune: "BAJA POTENCIA RF - Pulsa AUTOTUNE de nuevo". Se usa cuando el
//    rig no tiene comando CAT de potencia y el operador debe bajar potencia
//    manualmente antes de lanzar el barrido.
//  · actualizarInterfaz() acepta un parámetro opcional
//    const char* autotuneWarn = nullptr. Si es nullptr se borra el VP; si
//    apunta a texto, se escribe en VP_TEXTO_AUTOTUNE.
//  · Se documenta el montaje horizontal de la pantalla (800x480), no 480x800.
//  · static_assert de solapes actualizados para incluir VP_TEXTO_AUTOTUNE.
// ============================================================================

#ifndef PANTALLA_DWIN_H
#define PANTALLA_DWIN_H

#include <Arduino.h>
#include "Protocolo9300.h"

// ============================================================================
// RESERVAS EN PALABRAS DE 16 BITS
// ============================================================================
#define VPW_U16               1
#define VPW_TXT_ANTENA       16
#define VPW_TXT_BANDA         8
#define VPW_TXT_DEGRADADO    20
#define VPW_TXT_ALARMA       16
#define VPW_TXT_AUTOTUNE     16
#define VPW_TXT_AZIMUT        8
#define VPW_TXT_ELEVACION     8
#define VPW_TXT_FRECUENCIA    8
#define VPW_TXT_ROE           6
#define VPW_TXT_POTENCIA      6
#define VPW_TXT_CLIMA        16
#define VPW_TXT_SATELITES     6
#define VPW_TXT_C1_M3        16
#define VPW_TXT_C2_M4        16
#define VPW_TXT_BATERIA      10
#define VPW_TXT_GPS_POS      18
#define VPW_TXT_GPS_UTC       8
#define VPW_TXT_INA           6

// ============================================================================
// DIRECCIONES VP
// ============================================================================
// Cabecera
#define VP_ICONO_TX           0x1000
#define VP_ICONO_LINK         0x1002
#define VP_ICONO_PROTOCOLO    0x1004
#define VP_ICONO_MODO         0x1006
#define VP_ICONO_ALARMA       0x1008
#define VP_ANTENA_ACTIVA      0x100A
#define VP_BANDA_ACTIVA       0x100C
#define VP_ERROR_BANDA        0x100E
#define VP_ICONO_DEGRADADO    0x1010
#define VP_TEXTO_ANTENA       0x1020
#define VP_TEXTO_BANDA        0x1030
#define VP_TEXTO_DEGRADADO    0x1040
#define VP_TEXTO_ALARMA       0x1060
#define VP_TEXTO_AUTOTUNE     0x1080

// Brújula y elevación
#define VP_AGUJA_AZIMUT       0x1100
#define VP_TEXTO_AZIMUT       0x1110
#define VP_BARRA_ELEVACION    0x1120
#define VP_TEXTO_ELEVACION    0x1130

// RF, clima, satélites
#define VP_TEXTO_FRECUENCIA   0x1200
#define VP_TEXTO_ROE          0x1210
#define VP_COLOR_ROE          0x121C
#define VP_TEXTO_POTENCIA     0x1220
#define VP_TEXTO_CLIMA        0x1230
#define VP_TEXTO_SATELITES    0x1250

// Mecánica, batería, GPS, INA228
#define VP_TEXTO_C1_M3        0x1300
#define VP_TEXTO_C2_M4        0x1320
#define VP_TEXTO_BATERIA      0x1340
#define VP_ICONO_BATERIA      0x1354
#define VP_TEXTO_GPS_POS      0x1360
#define VP_TEXTO_GPS_UTC      0x1384
#define VP_TEXTO_INA_V        0x13A0
#define VP_TEXTO_INA_A        0x13B0
#define VP_TEXTO_INA_W        0x13C0
#define VP_TEXTO_INA_TEMP     0x13D0

// ----------------------------------------------------------------------------
// Verificación de solapes en tiempo de compilación
// ----------------------------------------------------------------------------
#define VP_SIN_SOLAPE(vp, palabras, siguiente) \
    static_assert((vp) + (palabras) <= (siguiente), \
                  #vp " se solapa con " #siguiente)

VP_SIN_SOLAPE(VP_ICONO_TX,         VPW_U16,            VP_ICONO_LINK);
VP_SIN_SOLAPE(VP_ICONO_LINK,       VPW_U16,            VP_ICONO_PROTOCOLO);
VP_SIN_SOLAPE(VP_ICONO_PROTOCOLO,  VPW_U16,            VP_ICONO_MODO);
VP_SIN_SOLAPE(VP_ICONO_MODO,       VPW_U16,            VP_ICONO_ALARMA);
VP_SIN_SOLAPE(VP_ICONO_ALARMA,     VPW_U16,            VP_ANTENA_ACTIVA);
VP_SIN_SOLAPE(VP_ANTENA_ACTIVA,    VPW_U16,            VP_BANDA_ACTIVA);
VP_SIN_SOLAPE(VP_BANDA_ACTIVA,     VPW_U16,            VP_ERROR_BANDA);
VP_SIN_SOLAPE(VP_ERROR_BANDA,      VPW_U16,            VP_ICONO_DEGRADADO);
VP_SIN_SOLAPE(VP_ICONO_DEGRADADO,  VPW_U16,            VP_TEXTO_ANTENA);
VP_SIN_SOLAPE(VP_TEXTO_ANTENA,     VPW_TXT_ANTENA,     VP_TEXTO_BANDA);
VP_SIN_SOLAPE(VP_TEXTO_BANDA,      VPW_TXT_BANDA,      VP_TEXTO_DEGRADADO);
VP_SIN_SOLAPE(VP_TEXTO_DEGRADADO,  VPW_TXT_DEGRADADO,  VP_TEXTO_ALARMA);
VP_SIN_SOLAPE(VP_TEXTO_ALARMA,     VPW_TXT_ALARMA,     VP_TEXTO_AUTOTUNE);
VP_SIN_SOLAPE(VP_TEXTO_AUTOTUNE,   VPW_TXT_AUTOTUNE,   VP_AGUJA_AZIMUT);
VP_SIN_SOLAPE(VP_AGUJA_AZIMUT,     VPW_U16,            VP_TEXTO_AZIMUT);
VP_SIN_SOLAPE(VP_TEXTO_AZIMUT,     VPW_TXT_AZIMUT,     VP_BARRA_ELEVACION);
VP_SIN_SOLAPE(VP_BARRA_ELEVACION,  VPW_U16,            VP_TEXTO_ELEVACION);
VP_SIN_SOLAPE(VP_TEXTO_ELEVACION,  VPW_TXT_ELEVACION,  VP_TEXTO_FRECUENCIA);
VP_SIN_SOLAPE(VP_TEXTO_FRECUENCIA, VPW_TXT_FRECUENCIA, VP_TEXTO_ROE);
VP_SIN_SOLAPE(VP_TEXTO_ROE,        VPW_TXT_ROE,        VP_COLOR_ROE);
VP_SIN_SOLAPE(VP_COLOR_ROE,        VPW_U16,            VP_TEXTO_POTENCIA);
VP_SIN_SOLAPE(VP_TEXTO_POTENCIA,   VPW_TXT_POTENCIA,   VP_TEXTO_CLIMA);
VP_SIN_SOLAPE(VP_TEXTO_CLIMA,      VPW_TXT_CLIMA,      VP_TEXTO_SATELITES);
VP_SIN_SOLAPE(VP_TEXTO_SATELITES,  VPW_TXT_SATELITES,  VP_TEXTO_C1_M3);
VP_SIN_SOLAPE(VP_TEXTO_C1_M3,      VPW_TXT_C1_M3,      VP_TEXTO_C2_M4);
VP_SIN_SOLAPE(VP_TEXTO_C2_M4,      VPW_TXT_C2_M4,      VP_TEXTO_BATERIA);
VP_SIN_SOLAPE(VP_TEXTO_BATERIA,    VPW_TXT_BATERIA,    VP_ICONO_BATERIA);
VP_SIN_SOLAPE(VP_ICONO_BATERIA,    VPW_U16,            VP_TEXTO_GPS_POS);
VP_SIN_SOLAPE(VP_TEXTO_GPS_POS,    VPW_TXT_GPS_POS,    VP_TEXTO_GPS_UTC);
VP_SIN_SOLAPE(VP_TEXTO_GPS_UTC,    VPW_TXT_GPS_UTC,    VP_TEXTO_INA_V);
VP_SIN_SOLAPE(VP_TEXTO_INA_V,      VPW_TXT_INA,        VP_TEXTO_INA_A);
VP_SIN_SOLAPE(VP_TEXTO_INA_A,      VPW_TXT_INA,        VP_TEXTO_INA_W);
VP_SIN_SOLAPE(VP_TEXTO_INA_W,      VPW_TXT_INA,        VP_TEXTO_INA_TEMP);
static_assert(VP_TEXTO_INA_TEMP + VPW_TXT_INA <= 0x1400,
              "VP_TEXTO_INA_TEMP se sale de la zona 0x13xx");

// ============================================================================
// CLASE CONTROLADORA DWIN
// ============================================================================
class PantallaDWIN {
private:
    HardwareSerial* _serialDwin;
    bool _habilitada;

    void enviarComando(const uint8_t* frame, size_t len) {
        if (!_habilitada || !_serialDwin) return;
        _serialDwin->write(frame, len);
    }

public:
    PantallaDWIN() : _serialDwin(nullptr), _habilitada(false) {}

    void begin(HardwareSerial& serialPort, int rxPin, int txPin, long baud = 115200) {
        _serialDwin = &serialPort;
        _serialDwin->begin(baud, SERIAL_8N1, rxPin, txPin);
        _habilitada = true;
    }

    void escribirVP16(uint16_t vp, uint16_t valor) {
        uint8_t frame[8] = {
            0x5A, 0xA5, 0x05, 0x82,
            (uint8_t)(vp >> 8), (uint8_t)(vp & 0xFF),
            (uint8_t)(valor >> 8), (uint8_t)(valor & 0xFF)
        };
        enviarComando(frame, sizeof(frame));
    }

    void escribirTextoVP(uint16_t vp, const char* texto, uint8_t maxLen) {
        if (!_habilitada || !_serialDwin) return;
        uint8_t lenTexto = strlen(texto);
        if (lenTexto > maxLen) lenTexto = maxLen;

        uint8_t byteCount = 3 + maxLen;
        uint8_t header[6] = {
            0x5A, 0xA5, byteCount, 0x82,
            (uint8_t)(vp >> 8), (uint8_t)(vp & 0xFF)
        };
        _serialDwin->write(header, 6);
        _serialDwin->write((const uint8_t*)texto, lenTexto);
        for (uint8_t i = lenTexto; i < maxLen; i++) {
            _serialDwin->write((uint8_t)0x00);
        }
    }

    void cambiarPagina(uint16_t idPagina) {
        uint8_t frame[10] = {
            0x5A, 0xA5, 0x07, 0x82, 0x00, 0x84, 0x5A, 0x01,
            (uint8_t)(idPagina >> 8), (uint8_t)(idPagina & 0xFF)
        };
        enviarComando(frame, sizeof(frame));
    }

    bool leerEventoTactil(uint16_t& vpOut, uint16_t& valOut) {
        if (!_habilitada || !_serialDwin) return false;
        if (_serialDwin->available() < 9) return false;
        if (_serialDwin->read() != 0x5A) return false;
        if (_serialDwin->read() != 0xA5) return false;
        uint8_t len = _serialDwin->read();
        if (len < 6 || _serialDwin->available() < len) return false;
        uint8_t cmd = _serialDwin->read();
        uint8_t consumidos = 1;
        bool ok = false;
        if (cmd == 0x83 && _serialDwin->available() >= 5) {
            uint8_t vpH   = _serialDwin->read();
            uint8_t vpL   = _serialDwin->read();
            uint8_t words = _serialDwin->read();
            uint8_t dH    = _serialDwin->read();
            uint8_t dL    = _serialDwin->read();
            consumidos += 5;
            if (words >= 1) {
                vpOut  = ((uint16_t)vpH << 8) | vpL;
                valOut = ((uint16_t)dH << 8) | dL;
                ok = true;
            }
        }
        while (consumidos < len && _serialDwin->available() > 0) {
            _serialDwin->read();
            consumidos++;
        }
        return ok;
    }

    const char* componenteDegradado(uint32_t flags) const {
        if (flags & FLAG_MOTOR_C1_DEG)         return "Motor C1";
        if (flags & FLAG_MOTOR_C2_DEG)         return "Motor C2";
        if (flags & FLAG_MOTOR_M3_DEG)         return "Motor M3";
        if (flags & FLAG_MOTOR_M4_DEG)         return "Motor M4";
        if (flags & FLAG_ENCODER_MOTOR_C1_DEG) return "Enc Motor C1";
        if (flags & FLAG_ENCODER_EJE_C1_DEG)   return "Enc Eje C1";
        if (flags & FLAG_ENCODER_MOTOR_C2_DEG) return "Enc Motor C2";
        if (flags & FLAG_ENCODER_EJE_C2_DEG)   return "Enc Eje C2";
        if (flags & FLAG_ENCODER_MOTOR_M3_DEG) return "Enc Motor M3";
        if (flags & FLAG_ENCODER_EJE_M3_DEG)   return "Enc Eje M3";
        if (flags & FLAG_ENCODER_MOTOR_M4_DEG) return "Enc Motor M4";
        if (flags & FLAG_ENCODER_EJE_M4_DEG)   return "Enc Eje M4";
        if (flags & FLAG_FC_C1_DEG)            return "FC C1";
        if (flags & FLAG_FC_C2_DEG)            return "FC C2";
        if (flags & FLAG_FC_M3_DEG)            return "FC M3";
        if (flags & FLAG_FC_M4_DEG)            return "FC M4";
        if (flags & FLAG_TCA9555_DEG)          return "TCA9555";
        if (flags & FLAG_BNO_AZ_ERROR)         return "BNO085 Az";
        if (flags & FLAG_BNO_EL_ERROR)         return "BNO085 El";
        if (flags & FLAG_INA228_ERROR)         return "INA228";
        if (flags & FLAG_ADS_RF_ERROR)         return "ADS1115 RF";
        if (flags & FLAG_CLIMA_ERROR)          return "Clima";
        if (flags & FLAG_GPS_DEG)              return "GPS";
        return "OK";
    }

    float cuentasAGrados(int64_t posCuentas, uint32_t cuentasPorVuelta,
                         float rangoGrados) const {
        if (cuentasPorVuelta == 0) return 0.0f;
        return ((float)posCuentas / (float)cuentasPorVuelta) * rangoGrados;
    }

    // ------------------------------------------------------------------------
    // Actualización completa de la interfaz.
    // v1.1.0: freqHz es uint64_t y autotuneWarn es un aviso opcional que se
    // escribe en VP_TEXTO_AUTOTUNE. Si es nullptr, se borra el VP.
    // ------------------------------------------------------------------------
    void actualizarInterfaz(const PayloadTramaA& tramaA, const PayloadTramaB& tramaB,
                            uint64_t freqHz, bool linkOk, bool ptxTx,
                            uint8_t modoAntena, uint8_t protoActivo,
                            float azObjetivo, float elObjetivo,
                            const char* autotuneWarn = nullptr) {
        char buf[48];

        // 1. Header
        escribirVP16(VP_ICONO_TX, ptxTx ? 1 : 0);
        escribirVP16(VP_ICONO_LINK, linkOk ? 2 : 0);
        escribirVP16(VP_ICONO_PROTOCOLO, protoActivo);
        escribirVP16(VP_ICONO_MODO, modoAntena);

        // Alarma prioritaria
        uint16_t alarma = 0;
        if (tramaA.flags_sistema & FLAG_MODO_DEGRADADO)           alarma = 1;
        else if (tramaA.flags_sistema & FLAG_BANDA_NO_COMPATIBLE) alarma = 2;
        else if (tramaA.flags_sistema & FLAG_SOBRECORRIENTE)      alarma = 3;
        else if (tramaA.flags_sistema & FLAG_TEMP_ALTA)           alarma = 4;
        else if (tramaA.roe > UMBRAL_ROE_AMARILLO)                alarma = 5;
        else if (tramaA.flags_sistema & FLAG_WATCHDOG)            alarma = 6;
        escribirVP16(VP_ICONO_ALARMA, alarma);

        const char* txtAlarma = "OK";
        switch (alarma) {
            case 1: txtAlarma = "MODO DEGRADADO";             break;
            case 2: txtAlarma = "BANDA NO COMPATIBLE";        break;
            case 3: txtAlarma = "SOBRECARGA: REVISAR MOTORES"; break;
            case 4: txtAlarma = "TEMPERATURA ALTA";           break;
            case 5: txtAlarma = "ROE ALTA";                   break;
            case 6: txtAlarma = "SIN ENLACE (WATCHDOG)";      break;
            default: break;
        }
        escribirTextoVP(VP_TEXTO_ALARMA, txtAlarma, VPW_TXT_ALARMA * 2);

        // Aviso de autotune: independiente del resto de alarmas. Si el
        // Maestro no pasa nada (nullptr), se borra el VP.
        escribirTextoVP(VP_TEXTO_AUTOTUNE,
                        autotuneWarn ? autotuneWarn : "",
                        VPW_TXT_AUTOTUNE * 2);

        bool degradado = (tramaA.flags_sistema & FLAG_MODO_DEGRADADO) != 0;
        escribirVP16(VP_ICONO_DEGRADADO, degradado ? 1 : 0);
        if (degradado) {
            snprintf(buf, sizeof(buf), "DEG: %s", componenteDegradado(tramaA.flags_sistema));
        } else if (alarma != 0) {
            snprintf(buf, sizeof(buf), "%s", txtAlarma);
        } else {
            snprintf(buf, sizeof(buf), "OK");
        }
        escribirTextoVP(VP_TEXTO_DEGRADADO, buf, VPW_TXT_DEGRADADO * 2);

        // 2. Antena y banda activas
        escribirVP16(VP_ANTENA_ACTIVA, tramaA.antenaActiva);
        escribirVP16(VP_BANDA_ACTIVA, tramaA.bandaActiva);
        snprintf(buf, sizeof(buf), "%s", nombreAntena(tramaA.antenaActiva));
        escribirTextoVP(VP_TEXTO_ANTENA, buf, VPW_TXT_ANTENA * 2);
        if (tramaA.bandaActiva < NUM_BANDAS_TOTALES) {
            snprintf(buf, sizeof(buf), "%s", BANDAS_TODAS[tramaA.bandaActiva].nombre);
        } else {
            snprintf(buf, sizeof(buf), "--");
        }
        escribirTextoVP(VP_TEXTO_BANDA, buf, VPW_TXT_BANDA * 2);
        escribirVP16(VP_ERROR_BANDA,
                     (tramaA.flags_sistema & FLAG_BANDA_NO_COMPATIBLE) ? 1 : 0);

        // 3. Brújula y elevación
        uint16_t azDec = (uint16_t)(constrainFloat(tramaA.angulo_brujula, 0.0f, 360.0f) * 10.0f);
        escribirVP16(VP_AGUJA_AZIMUT, azDec);
        int grados = (int)tramaA.angulo_brujula;
        int minutos = (int)((tramaA.angulo_brujula - grados) * 60.0f);
        if (minutos < 0) minutos = 0;
        snprintf(buf, sizeof(buf), "%03d\xB0 %02d'", grados, minutos);
        escribirTextoVP(VP_TEXTO_AZIMUT, buf, VPW_TXT_AZIMUT * 2);

        uint16_t elDec = (uint16_t)(constrainFloat(tramaA.angulo_elevacion, 0.0f, 180.0f) * 10.0f);
        escribirVP16(VP_BARRA_ELEVACION, elDec);
        snprintf(buf, sizeof(buf), "EL: %.1f\xB0", tramaA.angulo_elevacion);
        escribirTextoVP(VP_TEXTO_ELEVACION, buf, VPW_TXT_ELEVACION * 2);

        // 4. Frecuencia, ROE, potencia, clima, satélites
        snprintf(buf, sizeof(buf), "%.3f MHz", freqHz / 1000000.0);
        escribirTextoVP(VP_TEXTO_FRECUENCIA, buf, VPW_TXT_FRECUENCIA * 2);

        snprintf(buf, sizeof(buf), "%.1f : 1", tramaA.roe);
        escribirTextoVP(VP_TEXTO_ROE, buf, VPW_TXT_ROE * 2);
        escribirVP16(VP_COLOR_ROE,
                     (tramaA.roe < UMBRAL_ROE_VERDE) ? 0 :
                     ((tramaA.roe <= UMBRAL_ROE_AMARILLO) ? 1 : 2));

        snprintf(buf, sizeof(buf), "%.1f W", tramaA.potencia);
        escribirTextoVP(VP_TEXTO_POTENCIA, buf, VPW_TXT_POTENCIA * 2);

        snprintf(buf, sizeof(buf), "%.1fC  %.0f%%  %.0fhPa",
                 tramaA.temp, tramaA.humedad, tramaA.presion);
        escribirTextoVP(VP_TEXTO_CLIMA, buf, VPW_TXT_CLIMA * 2);

        snprintf(buf, sizeof(buf), "SAT: %u/%u", tramaB.sat_usados, tramaB.sat_total);
        escribirTextoVP(VP_TEXTO_SATELITES, buf, VPW_TXT_SATELITES * 2);

        // 5. Zona inferior dinámica
        if (modoAntena == MODO_ARO_HF) {
            float gradosC1 = cuentasAGrados(tramaA.pos_C1_eje, tramaA.cuentasPorVueltaC1, 90.0f);
            float gradosC2 = cuentasAGrados(tramaA.pos_C2_eje, tramaA.cuentasPorVueltaC2, 90.0f);
            snprintf(buf, sizeof(buf), "C1: %lld p | %.1f\xB0", (long long)tramaA.pos_C1_eje, gradosC1);
            escribirTextoVP(VP_TEXTO_C1_M3, buf, VPW_TXT_C1_M3 * 2);
            snprintf(buf, sizeof(buf), "C2: %lld p | %.1f\xB0", (long long)tramaA.pos_C2_eje, gradosC2);
            escribirTextoVP(VP_TEXTO_C2_M4, buf, VPW_TXT_C2_M4 * 2);
        } else {
            snprintf(buf, sizeof(buf), "AZ Obj:%.1f\xB0 Real:%.1f\xB0", azObjetivo, tramaA.angulo_brujula);
            escribirTextoVP(VP_TEXTO_C1_M3, buf, VPW_TXT_C1_M3 * 2);
            snprintf(buf, sizeof(buf), "EL Obj:%.1f\xB0 Real:%.1f\xB0", elObjetivo, tramaA.angulo_elevacion);
            escribirTextoVP(VP_TEXTO_C2_M4, buf, VPW_TXT_C2_M4 * 2);
        }

        // 6. Batería / alimentación
        int pct = constrain(
            (int)((tramaA.ina_voltaje_bus - UMBRAL_BAT_MIN_V) * 100.0f /
                  (UMBRAL_BAT_MAX_V - UMBRAL_BAT_MIN_V)),
            0, 100);
        snprintf(buf, sizeof(buf), "%d%% (%.1fV)", pct, tramaA.ina_voltaje_bus);
        escribirTextoVP(VP_TEXTO_BATERIA, buf, VPW_TXT_BATERIA * 2);
        escribirVP16(VP_ICONO_BATERIA, pct / 25);

        // 7. INA228
        if (tramaA.ina_valido) {
            snprintf(buf, sizeof(buf), "%.2f V", tramaA.ina_voltaje_bus);
            escribirTextoVP(VP_TEXTO_INA_V, buf, VPW_TXT_INA * 2);
            snprintf(buf, sizeof(buf), "%.3f A", tramaA.ina_corriente);
            escribirTextoVP(VP_TEXTO_INA_A, buf, VPW_TXT_INA * 2);
            snprintf(buf, sizeof(buf), "%.2f W", tramaA.ina_potencia);
            escribirTextoVP(VP_TEXTO_INA_W, buf, VPW_TXT_INA * 2);
            snprintf(buf, sizeof(buf), "%.1f \xB0""C", tramaA.ina_temp);
            escribirTextoVP(VP_TEXTO_INA_TEMP, buf, VPW_TXT_INA * 2);
        } else {
            escribirTextoVP(VP_TEXTO_INA_V, "--", VPW_TXT_INA * 2);
            escribirTextoVP(VP_TEXTO_INA_A, "--", VPW_TXT_INA * 2);
            escribirTextoVP(VP_TEXTO_INA_W, "--", VPW_TXT_INA * 2);
            escribirTextoVP(VP_TEXTO_INA_TEMP, "--", VPW_TXT_INA * 2);
        }

        // 8. GPS
        if (tramaB.gps_fix_valido) {
            snprintf(buf, sizeof(buf), "%.4f, %.4f (%.0fm)",
                     tramaB.latitud, tramaB.longitud, tramaB.altitud);
            escribirTextoVP(VP_TEXTO_GPS_POS, buf, VPW_TXT_GPS_POS * 2);
            uint32_t segDia = tramaB.hora_utc % 86400UL;
            snprintf(buf, sizeof(buf), "%02lu:%02lu:%02lu UTC",
                     (unsigned long)(segDia / 3600),
                     (unsigned long)((segDia % 3600) / 60),
                     (unsigned long)(segDia % 60));
            escribirTextoVP(VP_TEXTO_GPS_UTC, buf, VPW_TXT_GPS_UTC * 2);
        } else {
            escribirTextoVP(VP_TEXTO_GPS_POS, "GPS: Buscando satelites...", VPW_TXT_GPS_POS * 2);
            escribirTextoVP(VP_TEXTO_GPS_UTC, "--:--:-- UTC", VPW_TXT_GPS_UTC * 2);
        }
    }
};

#endif // PANTALLA_DWIN_H
