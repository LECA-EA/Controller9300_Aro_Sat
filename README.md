# Controller9300_Aro_Sat
Controlador inhalambrico para antenas de Aro Magnético y Yagis para seguimiento satelital.

MANUAL DE USUARIO 
CONTROLLER 9300 ARO/SAT

Sistema de Control, Sintonía Automática y Seguimiento de Antenas (HF – EHF)
Autor: EA2EBK
Versión 1.0 del manual de usuario.
________________________________________
1. Puesta en Marcha Inicial y Acceso al Portal Cautivo
El sistema consta de dos unidades (Nodo Maestro en el cuarto de radio y Nodo Esclavo junto a la antena o base del rotor) que se comunican de forma inalámbrica mediante datagramas UDP cifrados con AES-256-GCM.
1.1. Primer Encendido (Modo Punto de Acceso / Portal Cautivo)
Cuando el Nodo Maestro arranca por primera vez sin credenciales de red almacenadas (o tras ejecutar una restauración de fábrica), entra automáticamente en Modo Configuración AP:
1.	El LED Verde del frontal permanece encendido fijo y el LED Azul parpadea indicando ausencia de conexión a red local.
2.	Desde un ordenador, teléfono móvil o tableta, abra el listado de redes Wi-Fi disponibles y conéctese a la red generada por el equipo:
o	SSID: CONTROLLER 9300 ARO/SAT
o	Contraseña Wi-Fi por defecto: 88888888
3.	Una vez conectado, el Portal Cautivo se abrirá automáticamente en su navegador. Si no apareciera de forma automática, abra el navegador e introduzca la dirección:
o	URL de acceso: http://192.168.0.4
Nota importante: Asegúrese de que ambos nodos (Maestro y Esclavo) tengan configurada exactamente la misma clave de cifrado AES-256 (64 caracteres hexadecimales) y el mismo puerto UDP (12345 por defecto) para que puedan establecer enlace.
________________________________________
2. Configuración desde el Portal Cautivo y la Interfaz Web
2.1. Credenciales de Red y Seguridad (Portal Cautivo / Página Principal Web)
En la página inicial de configuración deberá completar los siguientes parámetros fundamentales:
Parámetro	Descripción	Valor por Defecto
SSID Wi-Fi	Nombre de la red Wi-Fi local (router del cuarto de radio) a la que se conectarán ambos nodos.	CONTROLLER 9300 ARO/SAT
Contraseña Wi-Fi	Clave de acceso de su router Wi-Fi local.	88888888
IP Nodo Esclavo	Dirección IP fija asignada al Nodo Esclavo dentro de su red local.	192.168.0.5
Puerto UDP	Puerto de comunicaciones entre Maestro y Esclavo.	12345
Clave AES-256	Clave criptográfica de 32 bytes expresada en 64 caracteres hexadecimales (0–9, A–F).	Clave interna de fábrica
Usuario Web / API	Nombre de usuario para proteger la interfaz web y la API REST (HTTP Basic Auth).	admin
Contraseña Web / API	Contraseña de acceso al panel web del Maestro.	88888888
Procedimiento de guardado y sincronización:
1.	Pulse "Guardar y Reiniciar" en el Nodo Maestro. El Maestro se reiniciará, se conectará a su red Wi-Fi local y el LED Azul quedará encendido fijo.
2.	Repita la misma configuración de red y clave AES en el Nodo Esclavo (o conéctelo a la misma red) y, desde el panel web del Maestro (http://<IP_MAESTRO>), pulse "Enviar configuración al Esclavo" para sincronizar los parámetros de antenas, relés, motores y encoders.
________________________________________
2.2. Configuración de Antenas, Bandas y Relés RF (/api/antenas y Panel Antenas)
El sistema gestiona hasta 11 antenas (ANT 0 a ANT 10):
•	Antenas Fijas (ANT 0 a ANT 3): Tienen predefinido su tipo y asignación de motores (ANT 0: Aro HF con C1+C2+M3, ANT 1: Dipolo con M3, ANT 2: Yagi con M3+M4 y ANT 3: Vertical sin motores).
•	Antenas Personalizables (ANT 4 a ANT 10): Permiten editar libremente:
o	Nombre: Hasta 31 caracteres ASCII visibles.
o	Tipo de antena: Aro, Dipolo, Yagi, Vertical, Parabólica, Helicoidal, Dipolo con trampas u Otra.
o	Motores asignados: Selección combinable entre C1 (Sintonía), C2 (Acoplamiento), M3 (Azimut) y M4 (Elevación).
•	Bandas Activas por Antena (24 bandas ITU): Marque las bandas permitidas para cada antena (desde 2200m hasta 6mm). Si el transceptor sintoniza una frecuencia fuera de las bandas marcadas para la antena activa, el sistema activará la alarma BANDA NO COMPATIBLE y bloqueará la transmisión de Autotune para proteger los equipos.
•	Mapa de Relés RF (R1 a R8): Asigne qué relé o combinación de relés del expansor TCA9555 (0x00 a 0xFF) se activará automáticamente al seleccionar cada antena.
________________________________________
2.3. Configuración de Motores y Encoders (/api/motor y /api/encoder)
Desde la sección de mecánica del panel web puede ajustar en caliente los parámetros de los 4 motores paso a paso (C1, C2, M3, M4) y los 8 encoders incrementales:
•	Parámetros de cada Motor:
o	Ratio de reductora: Relación mecánica (50 por defecto en C1/C2; 17 por defecto en M3/M4).
o	Micropasos TB6600: División configurada en los microinterruptores del driver (16 por defecto).
o	Pasos por vuelta del motor: 200 (1,8° por paso).
o	Backlash (holgura mecánica): Pulsos de compensación al invertir el sentido de giro (45 en C1/C2; 20 en M3/M4).
o	Velocidad Mínima / Máxima: Rampa trapezoidal en pasos/segundo (333–1000 en C1/C2; 2000–2500 en M3/M4).
o	Corriente TB6600: Valor de referencia (1.91 A).
o	Invertir Dirección / Habilitado: Permite invertir el sentido lógico de giro o deshabilitar un eje (activando el aviso de modo degradado controlado).
•	Parámetros de cada Encoder (0–3 en motores y 4–7 en ejes):
o	PPR: Pulsos por revolución (1000 por defecto).
o	Ratio de disco: Factor de multiplicación mecánica (1.0 por defecto).
o	Filtro / Invertir / Habilitado: Ajuste de filtrado digital, inversión de fase A/B y activación del lazo cerrado.
________________________________________
2.4. Configuración del Transceptor CAT, Modo PTT y Perfil QRP
En la sección de radio del portal web configure la integración con su equipo:
1.	Origen de Frecuencia: Seleccione CAT para lectura automática desde el transceptor o Manual si utiliza un equipo antiguo sin puerto CAT (introduciendo la frecuencia directamente en Hz, kHz como 3573k o MHz como 14.074).
2.	Protocolo CAT y Velocidad: Seleccione AUTO (sondeo automático) o el protocolo específico de su emisora (Icom CI-V, Kenwood/Elecraft ASCII, Yaesu ASCII, Yaesu 5 bytes, Kenwood TH-F6/F7, Kenwood Legacy TS-850/450/690 o Quansheng UV-K5 F4HWN), junto con los baudios (4800 a 57600) y la dirección CI-V (0x94 por defecto).
3.	Modo de Activación de PTT (pttmode):
o	AUTO (0): Usa comandos CAT si el equipo los soporta; si no, activa automáticamente el optoacoplador aislado trasero.
o	CAT (1): Dispara el PTT exclusivamente por comandos serie CAT.
o	OPTO (2): Dispara el PTT exclusivamente mediante la salida de optoacoplador hardware.
o	AMBOS (3): Activa simultáneamente CAT y optoacoplador.
4.	Perfil QRP (<= 12 W): Active esta casilla si utiliza un transceptor QRP cuya potencia máxima no supere los 12 W. Esto permite que el ciclo de Autotune arranque directamente sin solicitar confirmación manual de reducción de potencia.
________________________________________
3. Operación y Configuración desde la Pantalla Táctil HMI DWIN
El Nodo Maestro incorpora una pantalla táctil capacitiva DWIN DMG80480C043_01WTC (4,3", 800×480 px) que permite tanto la supervisión en tiempo real como la configuración integral del controlador sin necesidad de ordenador.
________________________________________
3.1. Pantalla Principal (Page 0 — Operación en Tiempo Real)
La pantalla principal se divide en cuatro áreas funcionales:
1.	Barra Superior de Estado:
o	Modo de Operación (ARO HF / SAT AZ/EL): Indica si el controlador trabaja en modo Aro Magnético HF o seguimiento satelital Azimut/Elevación.
o	Protocolo Rotor (AUTO, EASYCOMM, GS-232B, DCU-1, M2 ORION): Muestra el protocolo activo detectado en el puerto serie de PC.
o	Antena y Banda Activa: Muestra el nombre de la antena seleccionada (ej. Aro HF) y la banda ITU detectada (ej. 20m). Si la frecuencia no corresponde a la antena seleccionada, se ilumina el aviso de banda incompatible.
o	Reloj UTC: Hora universal sincronizada automáticamente mediante el receptor GPS del Nodo Esclavo (HH:MM:SS UTC).
o	Enlace Wi-Fi y Batería: Icono de estado de conexión UDP con el Esclavo e indicador gráfico y porcentual (% y V) de la batería del sistema remoto.
o	Icono de Engranaje (Esquina Superior Derecha): Da acceso al menú de configuración protegida.
2.	Instrumentos Gráficos Centrales:
o	Esfera Azimutal (0°–360°): Muestra la orientación real de la antena mediante la aguja roja y la lectura digital en grados y minutos (000° 00').
o	Arco de Elevación (0°–90°–0°): Muestra el ángulo de elevación real mediante la aguja azul y su valor numérico inferior (EL: 0.0°).
o	Radar de Satélites GPS: Representa el estado de recepción satelital, número de satélites en uso/visibles (SAT: X/Y) y coordenadas geográficas.
3.	Panel Derecho de RF y Meteorología:
o	FREQUENCY: Frecuencia actual en MHz leída del transceptor CAT o introducida manualmente.
o	SWR (ROE): Relación de ondas estacionarias medida en transmisión, con cambio automático de color según seguridad (Verde < 1,5:1, Amarillo ≤ 2,5:1, Rojo > 2,5:1).
o	RF POWER: Potencia directa instantánea en vatios (W).
o	WEATHER: Temperatura ambiente (°C), humedad relativa (%) y presión atmosférica (hPa) medidas en el exterior.
4.	Panel Inferior de Telemetría y Botonera Táctil:
o	CAPACITOR / POSICIÓN: En modo Aro HF, muestra la posición en cuentas y grados de los condensadores C1 y C2. En modo Satélite, muestra los ángulos objetivo (Obj) y reales (Real) de Azimut y Elevación.
o	ELECTRICAL TELEMETRY: Lecturas del sensor INA228 sobre el bus de alimentación remoto (VOLTS, AMPS, WATTS y temperatura interna).
o	Botones de Acción Rápida:
	AUTOTUNE: Inicia (o confirma) el ciclo de sintonía automática en la antena de Aro HF.
	SAVE: Guarda la posición actual de C1/C2 como punto óptimo de calibración en la tabla spline de la frecuencia activa.
	HOMING: Envía los motores a su posición de origen / referencia mecánica (finales de carrera).
	CAL COMPASS: Inicia la rutina de calibración magnética del sensor inercial BNO085 de azimut.
	STOP (Rojo): Parada de emergencia inmediata de todos los motores y corte de transmisión.
________________________________________
3.2. Pantalla de Acceso (System Access) y Teclado Alfanumérico
Al pulsar el icono de engranaje en la esquina superior derecha de la pantalla principal, aparece la pantalla SYSTEM ACCESS:
1.	Introduzca el PIN o contraseña de acceso utilizando el teclado táctil completo en pantalla.
2.	El teclado dispone de tres vistas conmutables:
o	Mayúsculas (ABC): Números 1–0, letras A–Z + Ñ, signos básicos y tecla DEL (borrar).
o	Minúsculas (SHIFT): Conmuta el alfabeto a minúsculas (a–z + ñ).
o	Símbolos (SYM): Despliega caracteres especiales (#, %, *, _, -, +, =, <, >, @, !, /, ?, &, etc.) necesarios para contraseñas Wi-Fi complejas.
3.	Pulse la tecla verde ENTER para validar y entrar en los menús de configuración, o BACK (arriba a la derecha) para volver a la pantalla principal.
________________________________________
3.3. Navegación por las Pestañas de Configuración (Páginas 1 a 4)
Dentro del menú de configuración, la barra superior permite desplazarse entre 4 pestañas principales:
Pestaña 1: 1. RED / SEGURIDAD
•	Permite editar directamente en pantalla el SSID Wi-Fi, la Contraseña Wi-Fi, la IP del Nodo Esclavo, el Puerto UDP, la Clave AES-256 y las credenciales de usuario web.
•	Al pulsar cualquier campo blanco, se abre automáticamente la ventana ENTRADA DE TEXTO con el teclado completo.
•	Pulse GUARDAR Y REINICIAR para aplicar los cambios en la memoria NVS del Maestro y reiniciar el enlace.
Pestaña 2: 2. ANTENAS / BANDAS
•	Barra Superior de Selección (ACTIVAS y ANT0 a ANT10):
o	En la vista ACTIVAS, marque las casillas de las antenas que tenga instaladas físicamente en su estación (de las 11 disponibles) y pulse APLICAR.
o	Al pulsar cualquiera de los botones ANT0 a ANT10, se abre la ficha individual de esa antena:
1.	Nombre de Antena (en ANT4–ANT10): Pulse el recuadro superior para escribir un nombre personalizado mediante el teclado táctil.
2.	Selección de Bandas por Grupos ITU: Marque las casillas correspondientes a las bandas cubiertas por esa antena, organizadas en 6 bloques: MF (2200m, 630m, 160m), HF (80m a 10m + CB), VHF (6m, 4m, 2m, 1.25m), UHF (70cm, 23cm, 13cm), SHF (6cm, 3cm) y EHF (15mm, 6mm).
3.	Relés RF (R1 a R8): Pulse los interruptores verticales inferiores para activar (palanca arriba + LED verde) los relés del conmutador remoto que deben energizarse al seleccionar esa antena.
4.	Pulse GUARDAR para almacenar la configuración y sincronizarla con el Nodo Esclavo.
Pestaña 3: 3. MOTOR / ENCODER
•	Utilice los botones superiores MOTOR C1, MOTOR C2, MOTOR M3 y MOTOR M4 para seleccionar el eje que desea ajustar:
o	Panel Izquierdo (CONFIGURACIÓN MOTOR): Permite modificar Ratio, Micropasos, Pasos/Vuelta, Backlash, Velocidad Mín/Máx, Corriente TB6600, Invertir Dirección y Habilitado.
o	Panel Derecho (ENCODERS): Permite configurar de forma independiente tanto el Encoder de Motor como el Encoder de Eje (PPR, Ratio Disco, Filtro, Invertir y Habilitado).
•	Pulse APLICAR / GUARDAR para enviar los nuevos parámetros mecánicos al Nodo Esclavo en tiempo real.
Pestaña 4: 4. CAT / PTT / SIS
•	Panel Izquierdo (CONTROL CAT & PTT):
o	Seleccione el Protocolo CAT (AUTO, Icom CI-V, Kenwood, Yaesu ASCII, Yaesu Bin, etc.), Baudios, Dirección CI-V, Modo PTT (AUTO, CAT, OPTO, AMBOS), Fuente de Frecuencia (CAT o Manual) y la casilla Equipo QRP (<=12W).
o	Pulse SONDEAR CAT para forzar una autodetección inmediata del transceptor conectado.
•	Panel Derecho (ROTOR PC & SISTEMA):
o	Configure el Protocolo Rotor PC, Baudios, Azimut Máximo (360°), Elevación Máxima (90° o 180°) y el Perfil Spline activo (0–4).
o	Dispone de accesos directos para CALIBRAR BRÚJULA, HOMING, RESET FÁBRICA y APLICAR / GUARDAR.
________________________________________

4. Calibración Inicial en Campo y Sintonía Automática (Autotune)
4.1. Puesta a Cero Mecánica (HOMING) y Calibración de Brújula
Antes de operar por primera vez con las antenas conectadas:
1.	Homing de Ejes: Pulse HOMING en la pantalla principal (o en la Pestaña 4). El Nodo Esclavo desplazará suavemente los condensadores (C1, C2) y rotores (M3, M4) hasta detectar sus finales de carrera mecánicos, estableciendo el origen (0 cuentas).
2.	Calibración de Brújula (BNO085): Pulse CAL COMPASS y realice un giro completo de 360° en azimut para que el magnetómetro compense las desviaciones locales del mástil o estructura metálica.
3.	Ajuste de Backlash: Si observa una pequeña diferencia angular al invertir el sentido de giro en azimut o sintonía, incremente gradualmente el valor de Backlash en la Pestaña 3 (MOTOR / ENCODER) hasta eliminar la holgura mecánica.
________________________________________

4.2. Procedimiento de Sintonía Automática (AUTOTUNE) en Aro HF
El sistema incorpora un optimizador de búsqueda dorada en 1D con alternancia C1/C2 para llevar la ROE al mínimo en cualquier frecuencia de HF (80m a 10m + CB):
1.	Seleccione la antena ANT 0 (Aro HF) y sintonice en el transceptor la frecuencia deseada (en modo CW, RTTY, FM o portadora continua).
2.	Pulse el botón AUTOTUNE en la pantalla DWIN (o el pulsador físico AUTOTUNE del panel frontal):
o	Si el equipo tiene control de potencia por CAT: El Maestro reducirá automáticamente la potencia de emisión a nivel seguro (~5–10 W), activará la transmisión (PTT), ejecutará la búsqueda dorada en el Esclavo y, al finalizar, cortará el PTT y restaurará la potencia original del equipo.
o	Si el equipo está marcado como QRP (<= 12 W): El Maestro activará el PTT directamente sin modificar la potencia.
o	Si el equipo NO es QRP y NO dispone de control de potencia por CAT: En la barra de avisos de la pantalla aparecerá el mensaje "BAJA POTENCIA - Pulsa AUTOTUNE". Ajuste manualmente la potencia de su transceptor por debajo de 12 W y vuelva a pulsar AUTOTUNE antes de 30 segundos para confirmar el inicio.
3.	Guardado en Tabla Spline: Una vez alcanzada la ROE mínima, el Esclavo almacena automáticamente las coordenadas óptimas (pulsoC1, pulsoC2) en la tabla de calibración de la banda activa. A partir de ese momento, al mover el dial VFO dentro de esa banda, el condensador C1 seguirá la frecuencia de forma automática mediante interpolación por spline cúbico.
4.	Ajuste Fino Manual y Guardado (SAVE): Si desea retocar manualmente la sintonía mediante los pulsadores físicos C1+/C1- y C2+/C2-, pulse SAVE para fijar ese nuevo punto en la memoria permanente del perfil activo.
________________________________________

5. Diagnóstico, Modo Degradado y Restauración de Fábrica
5.1. Indicadores de Alarma y Modo Degradado
El sistema supervisa de forma continua todos los sensores y actuadores remotos. Si ocurre una incidencia, la barra superior mostrará el icono de alerta y el componente exacto afectado:
Mensaje en Pantalla	Causa Probable	Acción Recomendada
BANDA NO COMPATIBLE	La frecuencia del transceptor no está habilitada para la antena seleccionada.	Cambie de antena o active esa banda en la Pestaña 2 (ANTENAS / BANDAS).
SIN ENLACE (WATCHDOG)	Pérdida de paquetes UDP entre Maestro y Esclavo durante más de 2,5 s (Esclavo) / 10 s (Maestro).	Verifique alimentación del Esclavo, cobertura Wi-Fi, IP destino y clave AES-256.
SOBRECARGA: REVISAR MOTORES	Corriente superior a 9,0 A en el bus INA228 durante más de 500 ms.	Compruebe si algún eje o condensador está bloqueado mecánicamente.
TEMPERATURA ALTA	Temperatura interna superior a 70 °C en la unidad remota.	Detenga ciclos continuos de Autotune y permita ventilar la caja remota.
DEG: BNO085 Az / El	Fallo de lectura en el sensor inercial I2C.	El sistema entra en Modo Degradado y conmuta automáticamente la lectura angular a los encoders mecánicos de eje (M3/M4).
DEG: Motor / Enc / INA / ADS	Sensor desconectado o eje deshabilitado por el usuario.	Revise el cableado del bus I2C correspondiente o vuelva a habilitar el eje en la Pestaña 3.
________________________________________
5.2. Restauración de Valores de Fábrica (Reset Físico)
Si olvida la contraseña de acceso web, la clave Wi-Fi o desea devolver cualquiera de los nodos a su estado inicial:
•	Nodo Maestro: Mantenga pulsado el botón físico RESET (GPIO 48) durante 10 segundos seguidos. El equipo borrará toda su memoria NVS y se reiniciará levantando de nuevo el Portal Cautivo (CONTROLLER 9300 ARO/SAT, IP 192.168.0.4).
•	Nodo Esclavo: Mantenga pulsado el botón físico RESET (GPIO 7) durante 5 segundos seguidos. El equipo borrará su configuración NVS, formateará la memoria LittleFS (regenerando las tablas spline por defecto) y se reiniciará.
________________________________________
5.3. Guía Rápida de Resolución de Problemas
•	No se abre el Portal Cautivo al conectar por Wi-Fi: Asegúrese de desactivar temporalmente los datos móviles en su teléfono o abra manualmente http://192.168.0.4 en el navegador.
•	El transceptor no cambia de frecuencia en pantalla: Verifique en la Pestaña 4 (CAT / PTT / SIS) que la fuente esté en CAT, que el cable serie esté conectado con niveles TTL 3,3 V y pulse SONDEAR CAT.
•	El Autotune se detiene inmediatamente sin mover los motores: Compruebe que el transceptor emite portadora real (> 0,1 W detectados en el acoplador direccional) y que el modo PTT configurado (AUTO, CAT, OPTO o AMBOS) activa realmente la transmisión de su emisora.
________________________________________

