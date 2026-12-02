/*
  brazo_control_v2.ino — Control del brazo 2R · Servomecanismos UNAL 2026-2S

  v2 (30-nov-2026): copia de brazo_control.ino (que queda igual) con el control diseñado en diseno_control.py
  a partir de lo medido. Mismos comandos y mensajes: brazo_pc.py funciona igual con las dos.
    - Ganancias por asignación de polos (sección 13.2 del informe): hombro ωn = 10 rad/s, codo ωn = 15 rad/s,
      ζ = 1, polo del integrador en 0,3·ωn, con J y B medidas (o deducidas de las del codo para el hombro).
    - Prealimentación con lo medido: gravedad (G1A, G1B, G2B), velocidad (KV = B), fricción (VF = Coulomb)
      y NUEVA de aceleración (KA = J, comando ka).
    - Velocidad medida con el tiempo entre flancos del encoder (NUEVO): con 0,6° por cuenta en el codo, la
      diferencia de posición cada 2 ms metía saltos de ~1 V en la parte derivativa. En la simulación del
      trébol la tensión salta 4 a 7 veces menos con el mismo error. USAR_VEL_FLANCOS = 0 vuelve a lo de antes.
    - En el trébol, la velocidad de la referencia sale de diferencias centradas (suave) y da la aceleración.
    - 1-dic-2026: prealimentación con la fricción y la gravedad medidas en corridas reales, con un cambio de
      signo de la fricción más rápido (W_FRIC). Comando ff 0 | ff 1 para apagarla y comparar.
    - 1-dic-2026: con las juntas quietas el control se atascaba (hasta 7 s sin correr y con la última tensión
      puesta). Causa probable, sin confirmar: ruido en los encoders que llena la ESP32 de interrupciones. Ahora
      hay un límite de interrupciones, un vigilante en el otro núcleo que frena si el control se detiene, y el
      comando diag para confirmar la causa.

  1-dic-2026: MECANISMO VOLTEADO 180° EN ESPEJO (girado sobre un eje vertical: lo de atrás quedó adelante).
  Los ángulos se siguen midiendo mirando el tablero de frente, por eso con el mismo cableado:
    - Signos medidos de nuevo, junta por junta (ver SIGNO_ENC y SIGNO_MOTOR).
    - Los topes del hombro no se han medido: el derecho puede estar en 3° u 8,4° y el izquierdo en 171,6° o 177°.
    - El codo arranca recogido en q2 = −175° (5° entre los dos eslabones) y se abre en sentido antihorario.
    - Al encender, el eslabón 1 está vertical (q1 = 90°). home ya no mueve nada: solo declara esa postura.

  Placa:     ESP32 DevKit (ESP32-WROOM-32), core Arduino-ESP32 3.x ("ESP32 Dev Module")
  Potencia:  L298N. EN = habilitar; el PWM va por IN1/IN2 (IN3/IN4) y en el tiempo apagado el
             motor queda en corto (freno). Así la velocidad es casi proporcional al PWM.
  Motores:   2 × Namiki 22CL-3501PG (reductor 80:1, encoder A-B: ~640 cuentas por vuelta de la salida en
             el hombro, 605,4 en el codo)
  Transmisión: hombro con correa 3:1; el motor del codo va directo en el codo (sin correa, 29-nov-2026)
  Brazo:     L1 = 26,5 cm (hombro a codo), L2 = 25,0 cm (codo a la punta del lápiz)

  Para dibujar (paso 13): poner el brazo en reposo (q1 = 90°, q2 = −175°) y home → inicio (postura recogida de
  la regla de 26-2S.pdf, en q1 = 120°) → run. brazo_pc.py hace todo esto.

  Ángulos como en simulacion5.py: mirando el tablero de frente, x a la derecha, y hacia arriba,
  positivo en sentido antihorario. q1 = eslabón 1 contra la horizontal; q2 = eslabón 2 contra el 1.

  Monitor serie a 115200 con fin de línea "Nueva línea". Escribe ? para ver los comandos.
*/
#include <Arduino.h>
#include <driver/gpio.h>
#include <esp_timer.h>
#include <ctype.h>
#include <math.h>
#include <stdlib.h>
#include <string.h>

// ============================================================================
// 1. CONFIGURACIÓN: revisa cada línea antes de cargar
// ============================================================================
// Pines del L298N (quita los jumpers ENA y ENB y pon 10 kΩ de cada EN a GND)
int PIN_EN[2]   = {27, 13};  // ENA, ENB: HIGH = puente habilitado
int PIN_IN_A[2] = {26, 33};  // IN1, IN3: llevan el PWM cuando la tensión es positiva
int PIN_IN_B[2] = {25, 32};  // IN2, IN4: llevan el PWM cuando la tensión es negativa
// Encoders (4,7 kΩ de pull-up a 3,3 V en cada canal)
int PIN_ENC_A[2] = {18, 21};
int PIN_ENC_B[2] = {19, 22};
const int PIN_LED = 2;       // LED de la placa: encendido = control activo

// Detector de 12 V con un 4N30 (opcional, paso 5.5). 1 = usarlo
#define USAR_DETECTOR_12V 0
const int PIN_12V = 34;

// Signos (paso 8). También se cambian sin recargar con los comandos se y sm
// Medidos el 1-dic-2026 con el mecanismo volteado, visto de frente (antes: encoder {-1, +1}, motor {+1, +1}):
//   Encoders, a mano: hombro a la izquierda, 76 cuentas menos -> -1; codo abierto antihorario, 32 cuentas menos -> -1.
//   Motor del hombro: con +1 se escapó (pruebas/inicio_20261201_123256.csv: con u1 positiva q1 bajó de 90° a 67°
//   y la tensión llegó a 9 V) -> -1.
//   Motor del codo -> -1, confirmado con los tréboles del 1-dic (12:47 y 12:52): el codo siguió la referencia.
// Primero se comprueba el encoder a mano y después el motor con un pulso. Si después cambias el signo de un
// encoder, cambia también el de su motor: si no, el control empuja al revés y el brazo se escapa.
// Si cambias un signo, cámbialo también en brazo_pc.py (SIGNO_ENC y SIGNO_MOTOR)
int SIGNO_ENC[2]   = {-1, -1};  // girando la junta antihorario (visto de frente) el ángulo debe subir
int SIGNO_MOTOR[2] = {-1, -1};  // con tensión positiva el ángulo debe subir

// Transmisión
// Cuentas por vuelta de la salida del reductor de cada motor (hombro, codo).
// Hombro: 632, el valor de mover_hombro.ino (con él, del tope izquierdo, entonces en 171,1°, a la vertical
// fueron 427 cuentas = 81,1°, justo lo que daba el tope; prueba del 29-nov-2026). Codo: 605,4, calibrado con
// angulo_codo.ino el 30-nov-2026 (301 cuentas del poste, 1°, a estirado, 180°, medidos con el celular):
// 1,682 cuentas por grado, 0,595° por cuenta.
float CUENTAS_VUELTA_MOTOR[2] = {632.0f, 605.4f};
const float N_TRANS[2] = {3.0f, 1.0f};  // hombro 3:1 (polea 20T -> 60T), codo directo
const int ACOPLE_CODO = 0;              // 0: el motor 2 gira con el eslabón 1 · 1: el motor 2 está fijo a la base

// Parte eléctrica
float V_BUS = 10.0f;                    // tensión en el motor con PWM al 100 % (12 V menos ~2 V del L298N)
const float V_MAX = 9.0f;               // tensión máxima que puede pedir el control
const uint32_t PWM_FREQ = 20000;        // Hz (no se oye). Si el motor no arranca con PWM bajo, prueba 10000
const uint8_t PWM_BITS = 10;            // resolución: 0–1023

// Lazo de control
const uint32_t TS_US = 2000;            // periodo de muestreo: 2 ms (500 Hz)
const float TS = TS_US * 1e-6f;
const float TF_VEL = 0.010f;            // constante del filtro de la velocidad medida (s)
const uint32_t TELEMETRIA_CADA = 10;    // una línea de telemetría cada 10 muestras (50 Hz)

// Ganancias del PID en unidades de junta: V/rad, V/(rad·s) y V·s/rad. De diseno_control.py (30-nov-2026):
//   planta por junta  u = J·q̈ + B·q̇ + ...  ->  J·s³ + (B + Kd)·s² + Kp·s + Ki = J·(s + 0,3ωn)(s² + 2ωn·s + ωn²)
//   hombro: J = 0,321 V·s²/rad (con q2 = −90°), B = 2,2, ωn = 10 rad/s · codo: J = 0,106, B = 0,735, ωn = 15
//   El hombro va más lento por la elasticidad de la correa (resonancia estimada en ~45 rad/s).
float KP[2] = {51.43f, 38.16f};         // 0,90 y 0,67 V por grado
float KI[2] = {96.44f, 107.3f};
float KD[2] = {5.194f, 2.922f};
float UI_MAX = 4.0f;                    // tope del término integral (V)
// Prealimentación (feedforward): la tensión que el modelo dice que hace falta para seguir la referencia. El PID
// solo corrige lo que falte:   u = PID + KV·q̇r + VF·tanh(q̇r/W_FRIC) + KA·q̈r + gravedad(q)
// La velocidad y la aceleración salen de la referencia (no de los encoders, así no mete ruido); la gravedad usa
// los ángulos medidos y va siempre, aunque se apague el resto con ff 0.
// Fricción y gravedad identificadas el 1-dic-2026 con las dos corridas reales del trébol (n = 4, 45°, 2 cm/s;
// pruebas/trebol_..._124724 y _125238), solo en los tramos donde la junta se mueve lejos de los cambios de sentido.
// KV y KA son las del 30-nov (a 2 cm/s casi no influyen y no se pueden volver a medir con esas corridas):
//   hombro: fricción 2,10 V, G1A = 6,6 V, G1B = 1,5 V · codo: fricción 1,10 V, G2B = 2,41 V
//   Lo que el modelo no predice, en la corrida que no se usó para ajustar: hombro 1,25 -> 0,42 V, codo 1,0 -> 0,22 V.
// VF es el 85 % de la fricción medida: compensar de más es peor que de menos, y el integrador pone el resto.
// No lleva acoplamiento entre eslabones: a 10 cm/s es de 0,17 V como máximo, menos que el error de la fricción.
float KV[2] = {2.20f, 0.735f};          // V por cada rad/s de la junta (= B de velocidad terminal)
float VF[2] = {1.8f, 0.95f};            // fricción de Coulomb (V)
// Con W_FRIC chico, la fricción cambia de signo casi junto con la referencia. Con 0,05 (el valor anterior), a 2 cm/s
// (~0,1 rad/s) cambiaba muy despacio: ahí aparecían los picos de error. En reposo (q̇r = 0) esta parte vale 0.
const float W_FRIC = 0.01f;             // rad/s
float KA[2] = {0.321f, 0.106f};         // V por cada rad/s² de la junta (= J): prealimentación de aceleración
float G1A = 6.6f, G1B = 1.5f, G2B = 2.40f;  // gravedad (V): G1A·cos q1 + G1B·cos(q1+q2) y G2B·cos(q1+q2)

// Reposo y límites, en grados de junta. Valores para "codo arriba" (simulacion5.py)
// Topes del hombro: SIN MEDIR con el mecanismo volteado. Antes estaban en 8,4° y 177°; si quedaron en espejo,
// ahora están en 3° y 171,6°. Q_MIN y Q_MAX quedan al menos 6,6° antes del tope en los dos casos.
// El trébol (n 3–10, escala hasta 1,2, ±45°, codo arriba) usa q1 de 43° a 158° y q2 de −164° a −25°.
// Codo: en reposo queda a 5° de plegarse del todo (q2 = −175°) y no debe pasar de estirado (q2 = 0°).
// Al encender, el eslabón 1 está vertical y el codo recogido. La ESP32 no lo mide: supone Q_HOME_DEG.
float Q_HOME_DEG[2] = {90.0f, -175.0f};  // postura de reposo: al encender, con home y al terminar rest
// Postura de inicio para dibujar (comando inicio): eslabón 1 a 30° de la vertical en sentido antihorario, visto
// de frente (q1 = 90° + 30° = 120°), y codo recogido; desde ahí el codo se abre en sentido antihorario.
// Fija, para que el eslabón 1 no baje hacia el suelo antes de dibujar. El eje del codo queda a 22,95 cm: para
// que todo el mecanismo quede bajo la mitad del trébol (26-2S.pdf), su centro va en (20, 25) cm. Con el centro
// en y = 23 el motor del codo (1,1 cm alrededor de su eje) pasaría la mitad.
// brazo_pc.py manda esta postura con go y revisa con p que sea la misma que tiene aquí.
float Q_INICIO_DEG[2] = {120.0f, -175.0f};  // el codo no se mueve entre el reposo y el inicio
const float V_SUBIDA_DEG = 15.0f;        // velocidad pico del comando inicio (°/s): lento
float Q_MIN_DEG[2] = {15.0f, -176.0f};   // hombro: al menos 6,6° antes del tope derecho · codo: su reposo − 1°
float Q_MAX_DEG[2] = {165.0f, 0.0f};     // hombro: al menos 6,6° antes del tope izquierdo · codo: estirado; nunca pasa de ahí
// Q_MIN/Q_MAX limitan los destinos (go, rest, tabla). Mientras se mueve, para si sale de ellos más que esto:
// en el codo una cuenta es 0,59°, así que sostenerlo justo en un límite daría paros falsos sin este margen.
const float MARGEN_PARO_DEG = 1.5f;
const float V_MOV_MAX_DEG = 40.0f;       // velocidad pico de los movimientos go y rest (°/s)

const float E_MAX_DEG = 25.0f;  // si el error de seguimiento pasa de esto, se para (p. ej. signo invertido)
// Protección contra bloqueo: si pide más de V_BLOQUEO y se mueve menos de W_BLOQUEO durante T_BLOQUEO
const float V_BLOQUEO = 6.0f;   // V
const float W_BLOQUEO = 0.05f;  // rad/s
const float T_BLOQUEO = 0.6f;   // s
// Protección contra un motor al revés: el control empuja hacia la referencia con más de V_ESCAPE, pero la junta
// se aleja de ella a más de W_ESCAPE y ACELERANDO, con un error mayor que E_ESCAPE_DEG durante T_ESCAPE. Un
// sobrepaso normal no la activa, porque ahí la junta va frenando. Para antes que E_MAX_DEG.
const float V_ESCAPE = 3.0f;      // V
const float W_ESCAPE = 0.35f;     // rad/s (20 °/s)
const float E_ESCAPE_DEG = 2.0f;  // grados
const float T_ESCAPE = 0.02f;     // s

const int MAX_PTS = 2000;       // puntos de la tabla de un ciclo del trébol
const int MAX_ID = 1000;        // muestras de la prueba de identificación (2 s)
const uint32_t BAUDIOS = 115200;

// ============================================================================
// 2. ENCODERS: cuadratura ×4 por interrupciones
// ============================================================================
// Índice = (estado anterior << 2) | estado nuevo, con estado = (A << 1) | B
DRAM_ATTR static const int8_t TABLA_QEI[16] = {0, +1, -1, 0, -1, 0, 0, +1, +1, 0, 0, -1, 0, -1, +1, 0};
volatile int32_t cuentas[2] = {0, 0};
volatile uint8_t estadoEnc[2] = {0, 0};
volatile uint32_t erroresEnc[2] = {0, 0};
// v2: instante (µs) de los últimos flancos seguidos en el mismo sentido, para medir la velocidad
#define USAR_VEL_FLANCOS 1
const int N_FL = 4;
volatile uint32_t tFl[2][N_FL];
volatile uint8_t iFl[2] = {0, 0}, nFl[2] = {0, 0};
volatile int8_t dirFl[2] = {0, 0};

// Límite de interrupciones: lo normal son menos de 5 por paso de control (2 ms), incluso a la velocidad máxima. Si un
// encoder pasa de MAX_ISR_PASO (una señal que oscila o con ruido), sus interrupciones se apagan hasta el paso
// siguiente, para que el control siempre pueda correr. En cada paso también se leen los canales directamente
// (atenderEncoders): con las interrupciones apagadas, la cuenta se recupera si el encoder no avanzó más de una.
const uint16_t MAX_ISR_PASO = 40;
portMUX_TYPE muxEnc = portMUX_INITIALIZER_UNLOCKED;
volatile uint16_t nIsr[2] = {0, 0};              // interrupciones desde el último paso de control
volatile bool encPausado[2] = {false, false};    // interrupciones apagadas hasta el paso siguiente
volatile uint32_t pausasEnc[2] = {0, 0};         // veces que se apagaron (diag)
uint16_t maxIsr[2] = {0, 0};                     // máximo de interrupciones en un paso (diag)

// Siempre dentro de una sección crítica con muxEnc
static void IRAM_ATTR procesarEstado(int j) {
  uint8_t s = (uint8_t)((digitalRead(PIN_ENC_A[j]) << 1) | digitalRead(PIN_ENC_B[j]));
  int8_t d = TABLA_QEI[(estadoEnc[j] << 2) | s];
  if (d == 0 && s != estadoEnc[j]) erroresEnc[j] = erroresEnc[j] + 1;  // cambiaron A y B a la vez: ruido o un flanco perdido
  cuentas[j] = cuentas[j] + d;
  estadoEnc[j] = s;
  if (d != 0) {
    if (d != dirFl[j]) {  // cambió de sentido: se empieza de nuevo
      dirFl[j] = d;
      nFl[j] = 0;
    }
    uint8_t i = (uint8_t)((iFl[j] + 1) % N_FL);
    tFl[j][i] = (uint32_t)micros();
    iFl[j] = i;
    if (nFl[j] < N_FL) nFl[j] = nFl[j] + 1;
  }
}
static void IRAM_ATTR actualizarEncoder(int j) {
  portENTER_CRITICAL_ISR(&muxEnc);
  procesarEstado(j);
  nIsr[j] = nIsr[j] + 1;
  if (nIsr[j] >= MAX_ISR_PASO && !encPausado[j]) {
    gpio_intr_disable((gpio_num_t)PIN_ENC_A[j]);
    gpio_intr_disable((gpio_num_t)PIN_ENC_B[j]);
    encPausado[j] = true;
    pausasEnc[j] = pausasEnc[j] + 1;
  }
  portEXIT_CRITICAL_ISR(&muxEnc);
}
void atenderEncoders() {  // en cada paso de control
  for (int j = 0; j < 2; j++) {
    portENTER_CRITICAL(&muxEnc);
    procesarEstado(j);
    uint16_t n = nIsr[j];
    nIsr[j] = 0;
    bool reactivar = encPausado[j];
    encPausado[j] = false;
    portEXIT_CRITICAL(&muxEnc);
    if (n > maxIsr[j]) maxIsr[j] = n;
    if (reactivar) {
      gpio_intr_enable((gpio_num_t)PIN_ENC_A[j]);
      gpio_intr_enable((gpio_num_t)PIN_ENC_B[j]);
    }
  }
}
void IRAM_ATTR isrEncoder1() { actualizarEncoder(0); }
void IRAM_ATTR isrEncoder2() { actualizarEncoder(1); }

// ============================================================================
// 3. PUENTE H
// ============================================================================
#if ESP_ARDUINO_VERSION_MAJOR >= 3
static void pwmIniciar(int pin, int canal) { (void)canal; ledcAttach(pin, PWM_FREQ, PWM_BITS); }
static void pwmEscribir(int pin, int canal, uint32_t duty) { (void)canal; ledcWrite(pin, duty); }
#else  // core 2.x
static void pwmIniciar(int pin, int canal) { ledcSetup(canal, PWM_FREQ, PWM_BITS); ledcAttachPin(pin, canal); }
static void pwmEscribir(int pin, int canal, uint32_t duty) { (void)pin; ledcWrite(canal, duty); }
#endif
const uint32_t DUTY_MAX = (1u << PWM_BITS) - 1;

// v > 0: PWM en IN_A e IN_B en 0. v < 0: al revés. En el tiempo apagado ambos quedan en 0 (freno).
void escribirTension(int j, float v) {
  v *= SIGNO_MOTOR[j];
  float d = fabsf(v) / V_BUS;
  if (d > 1.0f) d = 1.0f;
  uint32_t duty = (uint32_t)lroundf(d * DUTY_MAX);
  if (v >= 0) {
    pwmEscribir(PIN_IN_A[j], 2 * j, duty);
    pwmEscribir(PIN_IN_B[j], 2 * j + 1, 0);
  } else {
    pwmEscribir(PIN_IN_A[j], 2 * j, 0);
    pwmEscribir(PIN_IN_B[j], 2 * j + 1, duty);
  }
}

// Vigilante: un temporizador del núcleo 0 (el control corre en el núcleo 1) revisa cada 10 ms que el control siga
// corriendo. Si lleva más de T_VIGILANTE_US sin un paso mientras aplica tensión, frena los dos motores. Sin él, el
// PWM se quedaba con la última tensión. Cuando el control vuelve, queda en PARO y no reactiva los motores.
const uint32_t T_VIGILANTE_US = 50000;
volatile uint32_t tUltimoPaso = 0;        // micros() al empezar el último paso de control
volatile bool vigilar = false;            // true mientras el control aplica tensión
volatile bool frenoVigilante = false;     // el vigilante frenó y el control aún no lo ha atendido
volatile uint32_t frenosVigilante = 0;    // veces que frenó (diag)
bool vigilanteOk = false;                 // el temporizador quedó andando (brazo_pc.py lo exige)
uint32_t pasoMaxUs = 0;                   // tiempo máximo entre dos pasos de control (diag; lo normal es 2 ms)
uint32_t pasosLentos = 0;                 // pasos que tardaron más de 10 ms en llegar (diag)

void vigilante(void *) {
  if (vigilar && (uint32_t)((uint32_t)micros() - tUltimoPaso) > T_VIGILANTE_US) {
    for (int j = 0; j < 2; j++) {  // ambas entradas en 0: motor en corto (freno)
      pwmEscribir(PIN_IN_A[j], 2 * j, 0);
      pwmEscribir(PIN_IN_B[j], 2 * j + 1, 0);
    }
    if (!frenoVigilante) {
      frenoVigilante = true;
      frenosVigilante = frenosVigilante + 1;
    }
  }
}
void iniciarVigilante() {
  esp_timer_create_args_t cfg = {};
  cfg.callback = &vigilante;
  cfg.name = "vigilante";
  esp_timer_handle_t t = NULL;
  vigilanteOk = esp_timer_create(&cfg, &t) == ESP_OK && esp_timer_start_periodic(t, 10000) == ESP_OK;
}

// ============================================================================
// 4. ÁNGULOS
// ============================================================================
// m[] son las coordenadas que mueve cada motor: m1 = q1; m2 = q2 (ACOPLE_CODO 0) o q1 + q2 (ACOPLE_CODO 1)
const float G2R = 0.017453292519943f;
const float R2G = 57.29577951308232f;
float q[2] = {0, 0}, m[2] = {0, 0}, wm[2] = {0, 0}, mPrevia[2] = {0, 0}, offsetM[2] = {0, 0};
const float TF_VEL_FL = 0.003f;  // filtro suave sobre la velocidad por flancos (s)

// Velocidad del motor j (rad/s de la junta) con el tiempo entre flancos: hasta N_FL − 1 intervalos de los
// últimos 50 ms. Si no llegan flancos, la velocidad no puede ser mayor que 1 cuenta / tiempo sin flancos.
float velocidadFlancos(int j) {
  uint32_t t[N_FL];
  uint8_t i = 0, n = 0;
  int8_t dir = 0;
  for (int intento = 0; intento < 3; intento++) {  // lectura consistente aunque llegue un flanco a la mitad
    i = iFl[j];
    n = nFl[j];
    dir = dirFl[j];
    for (int k = 0; k < N_FL; k++) t[k] = tFl[j][k];
    if (i == iFl[j] && n == nFl[j]) break;
  }
  if (n < 2) return 0.0f;
  uint32_t ahora = (uint32_t)micros();
  uint32_t tUlt = t[i];
  int usar = 1;
  for (int k = n - 1; k >= 1; k--) {
    if (tUlt - t[(i + N_FL - k) % N_FL] <= 50000u) { usar = k; break; }
  }
  float dt = (float)(tUlt - t[(i + N_FL - usar) % N_FL]) * 1e-6f;
  if (dt <= 0) return 0.0f;
  float delta = 2.0f * (float)PI / (CUENTAS_VUELTA_MOTOR[j] * N_TRANS[j]);
  float w = usar * delta / dt;
  float desde = (float)(ahora - tUlt) * 1e-6f;
  if (desde > 0.3f) return 0.0f;
  if (desde > 0 && delta / desde < w) w = delta / desde;
  return SIGNO_ENC[j] * dir * w;
}

float anguloCrudo(int j) {  // rad de la junta j según el encoder, sin offset
  return SIGNO_ENC[j] * (float)cuentas[j] * 2.0f * (float)PI / (CUENTAS_VUELTA_MOTOR[j] * N_TRANS[j]);
}
void qAm(const float qq[2], float mm[2]) {
  mm[0] = qq[0];
  mm[1] = (ACOPLE_CODO == 0) ? qq[1] : qq[0] + qq[1];
}
void calcularQ() {
  q[0] = m[0];
  q[1] = (ACOPLE_CODO == 0) ? m[1] : m[1] - m[0];
}
void leerAngulos() {
  for (int j = 0; j < 2; j++) {
    m[j] = anguloCrudo(j) + offsetM[j];
#if USAR_VEL_FLANCOS
    float wCruda = velocidadFlancos(j);
    wm[j] += (TS / (TF_VEL_FL + TS)) * (wCruda - wm[j]);
#else
    float wCruda = (m[j] - mPrevia[j]) / TS;
    wm[j] += (TS / (TF_VEL + TS)) * (wCruda - wm[j]);
#endif
    mPrevia[j] = m[j];
  }
  calcularQ();
}
void fijarAngulos(float q1, float q2) {  // rad: declara que el brazo está ahora en (q1, q2)
  float qq[2] = {q1, q2}, mm[2];
  qAm(qq, mm);
  for (int j = 0; j < 2; j++) {
    offsetM[j] = mm[j] - anguloCrudo(j);
    m[j] = mPrevia[j] = mm[j];
    wm[j] = 0;
  }
  calcularQ();
}

// ============================================================================
// 5. ESTADO DEL CONTROL
// ============================================================================
enum Modo { LIBRE, FRENO, ABIERTO, IDENT, PID, TRAYECTORIA };
const char *NOMBRE_MODO[] = {"LIBRE", "FRENO", "ABIERTO", "IDENT", "PID", "TRAYECTORIA"};
Modo modo = LIBRE;

float qr[2] = {0, 0}, wr[2] = {0, 0};  // referencia de junta (rad, rad/s)
float ar[2] = {0, 0};                  // aceleración de la referencia (rad/s²), para KA
float ui[2] = {0, 0};                  // término integral (V)
float u[2] = {0, 0};                   // tensión pedida a cada motor (V)
float uProm[2] = {0, 0};               // u filtrada (0,3 s) para leer la gravedad
float tBloqueo[2] = {0, 0};
float tEscape[2] = {0, 0}, wEscape[2] = {0, 0};
uint32_t nPaso = 0;
bool telemetria = false;
bool usarFF = true;       // prealimentación de velocidad, fricción y aceleración (comando ff). La gravedad va siempre
bool calibrado = false;   // se pone en true con z o home. Al abrir el puerto la ESP32 se puede reiniciar y soltar los
                          // motores: hasta calibrar, los ángulos son una suposición (Q_HOME_DEG)
bool bloqueado = false;   // el vigilante frenó: no se acepta ningún movimiento hasta calibrar otra vez (z o home).
                          // Así un comando que llegó durante el atasco no reactiva los motores al volver

void volcarDespuesDeParar();
void parar(const char *motivo) {  // paro por protección: freno (motores en corto)
  if (modo == IDENT) volcarDespuesDeParar();
  modo = FRENO;
  u[0] = u[1] = ui[0] = ui[1] = 0;
  Serial.printf("PARO: %s\n", motivo);
}

void gravedad(float vg[2]) {
  float c1 = cosf(q[0]), c12 = cosf(q[0] + q[1]);
  vg[0] = G1A * c1 + ((ACOPLE_CODO == 0) ? G1B * c12 : 0.0f);
  vg[1] = G2B * c12;
}

// PID por motor con prealimentación de velocidad, fricción, aceleración y gravedad; anti-windup por saturación
void lazoPID() {
  float mr[2], wmr[2], amr[2], vg[2];
  qAm(qr, mr);
  qAm(wr, wmr);
  qAm(ar, amr);
  gravedad(vg);
  for (int j = 0; j < 2; j++) {
    float e = mr[j] - m[j];
    float ff = vg[j];
    if (usarFF) ff += KV[j] * wmr[j] + VF[j] * tanhf(wmr[j] / W_FRIC) + KA[j] * amr[j];
    float uSin = KP[j] * e + ui[j] + KD[j] * (wmr[j] - wm[j]) + ff;
    float uSat = constrain(uSin, -V_MAX, V_MAX);
    bool saturado = (uSin != uSat);
    if (!saturado || ((uSin > 0) != (e > 0))) {  // integra solo si eso no empeora la saturación
      ui[j] = constrain(ui[j] + KI[j] * e * TS, -UI_MAX, UI_MAX);
    }
    u[j] = uSat;
  }
}

// Movimiento suave (polinomio de grado 5) desde la referencia actual hasta un destino
struct Movimiento {
  float q0[2], dq[2], T, t;
  bool activo;
} mov = {{0, 0}, {0, 0}, 1, 0, false};

void iniciarMovimiento(const float destino[2], float T) {
  float dmax = 0;
  for (int j = 0; j < 2; j++) {
    mov.q0[j] = qr[j];
    mov.dq[j] = destino[j] - qr[j];
    dmax = fmaxf(dmax, fabsf(mov.dq[j]));
  }
  float Tmin = 1.875f * dmax * R2G / V_MOV_MAX_DEG;  // la velocidad pico de este perfil es 1,875·Δ/T
  if (T < Tmin) T = Tmin;
  if (T < 0.5f) T = 0.5f;
  mov.T = T;
  mov.t = 0;
  mov.activo = true;
}
bool pasoMovimiento() {  // true cuando terminó
  if (!mov.activo) return true;
  mov.t += TS;
  float x = mov.t / mov.T;
  if (x > 1) x = 1;
  float s = x * x * x * (10 - 15 * x + 6 * x * x);
  float ds = 30 * x * x * (1 - x) * (1 - x) / mov.T;
  float dds = 60 * x * (1 - x) * (1 - 2 * x) / (mov.T * mov.T);
  for (int j = 0; j < 2; j++) {
    qr[j] = mov.q0[j] + mov.dq[j] * s;
    wr[j] = mov.dq[j] * ds;
    ar[j] = (x < 1) ? mov.dq[j] * dds : 0.0f;
  }
  if (x >= 1) mov.activo = false;
  return !mov.activo;
}

bool reposoPendiente = false;  // rest: al llegar a la postura de reposo, quedar en freno
bool avisarLlegada = false;    // go / inicio: avisar al terminar el movimiento (brazo_pc.py espera FIN_GO)

void entrarPID() {  // pasa a sostener la posición actual
  reposoPendiente = false;
  avisarLlegada = false;
  if (modo != PID) {
    for (int j = 0; j < 2; j++) { qr[j] = q[j]; wr[j] = 0; }
    if (modo != TRAYECTORIA) ui[0] = ui[1] = 0;
  }
  mov.activo = false;
  modo = PID;
}

// Datos de la prueba de identificación (comando id)
float idBuf[MAX_ID];
int idN = 0, idMuestras = 0, idJ = 0, idVolcado = -1;
float idV = 0;

bool dentroDeLimites(const float qq[2]) {
  for (int j = 0; j < 2; j++)
    if (qq[j] * R2G < Q_MIN_DEG[j] || qq[j] * R2G > Q_MAX_DEG[j]) return false;
  return true;
}

bool dentroDeLimitesConMargen(const float qq[2]) {
  for (int j = 0; j < 2; j++)
    if (qq[j] * R2G < Q_MIN_DEG[j] - MARGEN_PARO_DEG || qq[j] * R2G > Q_MAX_DEG[j] + MARGEN_PARO_DEG) return false;
  return true;
}

void protecciones() {
  if (!dentroDeLimitesConMargen(q)) {
    char txt[80];
    snprintf(txt, sizeof(txt), "fuera de limites (q1=%.1f, q2=%.1f grados)", q[0] * R2G, q[1] * R2G);
    parar(txt);
    return;
  }
  float mr[2];
  qAm(qr, mr);
  for (int j = 0; j < 2; j++) {
    if (modo == IDENT && j == idJ) continue;  // la junta en prueba no sigue referencia
    float e = mr[j] - m[j];
    bool seAleja = fabsf(e) * R2G > E_ESCAPE_DEG && u[j] * e > 0 && fabsf(u[j]) > V_ESCAPE && wm[j] * e < 0 &&
                   fabsf(wm[j]) > W_ESCAPE;
    if (!seAleja) {
      tEscape[j] = 0;
    } else {
      if (tEscape[j] == 0) wEscape[j] = fabsf(wm[j]);
      tEscape[j] += TS;
      if (tEscape[j] > T_ESCAPE) {
        bool acelera = fabsf(wm[j]) > wEscape[j];
        tEscape[j] = 0;
        if (acelera) {
          parar(j == 0 ? "el hombro se escapa: el motor gira al reves de lo que pide el control (revisa SIGNO_MOTOR)"
                       : "el codo se escapa: el motor gira al reves de lo que pide el control (revisa SIGNO_MOTOR)");
          return;
        }
      }
    }
  }
  for (int j = 0; j < 2; j++) {
    if (modo == IDENT && j == idJ) continue;
    if (fabsf(mr[j] - m[j]) * R2G > E_MAX_DEG) {
      parar(j == 0 ? "error del hombro > E_MAX_DEG (revisa SIGNO_MOTOR y SIGNO_ENC)"
                   : "error del codo > E_MAX_DEG (revisa SIGNO_MOTOR y SIGNO_ENC)");
      return;
    }
  }
  for (int j = 0; j < 2; j++) {
    if (fabsf(u[j]) > V_BLOQUEO && fabsf(wm[j]) < W_BLOQUEO) tBloqueo[j] += TS;
    else tBloqueo[j] = 0;
    if (tBloqueo[j] > T_BLOQUEO) {
      tBloqueo[j] = 0;
      parar(j == 0 ? "bloqueo del motor 1 (hombro)" : "bloqueo del motor 2 (codo)");
      return;
    }
  }
}

// ---------- Pulso en lazo abierto (comando v) ----------
int jAbierto = 0;
float vAbierto = 0, tAbierto = 0, durAbierto = 0, mIniAbierto[2];
int32_t cuentasIni[2];

void pasoAbierto() {
  u[jAbierto] = vAbierto;
  u[1 - jAbierto] = 0;
  tAbierto += TS;
  if (tAbierto >= durAbierto) {
    modo = FRENO;
    u[0] = u[1] = 0;
    Serial.printf("PULSO junta %d: %+.2f V %.0f ms -> cuentas E1 %+ld, E2 %+ld | angulo junta %d: %+.2f grados\n",
                  jAbierto + 1, vAbierto, durAbierto * 1000, (long)(cuentas[0] - cuentasIni[0]),
                  (long)(cuentas[1] - cuentasIni[1]), jAbierto + 1, (m[jAbierto] - mIniAbierto[jAbierto]) * R2G);
  }
}

// ---------- Prueba de identificación (comando id) ----------
void pasoIdent() {
  if (idN < idMuestras) {
    idBuf[idN++] = m[idJ];  // posición al inicio de esta muestra; la tensión se aplica justo después
    lazoPID();              // la otra junta se queda sostenida por el PID
    u[idJ] = idV;
  } else {                  // terminó: sostener donde quedó y enviar los datos poco a poco
    ui[idJ] = 0;
    qr[0] = q[0];
    qr[1] = q[1];
    wr[0] = wr[1] = 0;
    modo = PID;
    idVolcado = 0;
  }
}
void volcarDespuesDeParar() { idVolcado = 0; }
void volcarIdent() {
  if (idVolcado < 0) return;
  while (idVolcado < idN && Serial.availableForWrite() > 48) {
    Serial.printf("I,%.4f,%.6f\n", idVolcado * TS, idBuf[idVolcado]);
    idVolcado++;
  }
  if (idVolcado >= idN) {
    Serial.printf("FIN_ID,%d,%.3f\n", idJ + 1, idV);
    idVolcado = -1;
  }
}

// ---------- Trayectoria: tabla de un ciclo del trébol (comandos C y run) ----------
float tabla[2][MAX_PTS];  // rad
int nTabla = 0, puntosEsperados = 0, puntosRecibidos = 0;
float dtTabla = 0.02f;
bool tablaFuera = false;
int faseTray = 0;  // 0 aproximación, 1 ciclos, 2 terminado
double cabezal = 0, cabezalTotal = 0;
float ritmo = 0;
const float T_RAMPA = 0.5f;  // s para pasar de quieto a la velocidad del trébol (y para frenar)

void muestrearTabla(double p, float qq[2], float dq[2], float ddq[2]) {
  double Tc = (double)nTabla * dtTabla;
  double pp = fmod(p, Tc);
  if (pp < 0) pp += Tc;
  float x = (float)(pp / dtTabla);
  int i = (int)x;
  if (i >= nTabla) i = nTabla - 1;
  float f = x - i;
  int i0 = (i + nTabla - 1) % nTabla, i1 = (i + 1) % nTabla, i2 = (i + 2) % nTabla;
  for (int j = 0; j < 2; j++) {
    float a = tabla[j][i], b = tabla[j][i1];
    qq[j] = a + f * (b - a);
    // v2: velocidad por diferencias centradas en los nodos, interpolada (sin escalones), y su pendiente
    float va = (b - tabla[j][i0]) / (2 * dtTabla), vb = (tabla[j][i2] - a) / (2 * dtTabla);
    dq[j] = va + f * (vb - va);
    ddq[j] = (vb - va) / dtTabla;
  }
}

void pasoTrayectoria() {
  if (faseTray == 0) {
    if (pasoMovimiento()) {
      faseTray = 1;
      cabezal = 0;
      ritmo = 0;
    }
  } else if (faseTray == 1) {
    const float a = 1.0f / T_RAMPA;  // aceleración del "reloj" de la tabla
    double restante = cabezalTotal - cabezal;
    ritmo = fminf(ritmo + a * TS, 1.0f);
    float tope = sqrtf(2.0f * a * (float)fmax(restante, 0.0));  // frena para llegar justo al final
    if (ritmo > tope) ritmo = tope;
    cabezal += (double)ritmo * TS;
    if (cabezal >= cabezalTotal || (restante < 1e-4 && ritmo < 1e-2)) {
      cabezal = cabezalTotal;
      faseTray = 2;
    }
    float dq[2], ddq[2];
    muestrearTabla(cabezal, qr, dq, ddq);
    for (int j = 0; j < 2; j++) {
      wr[j] = (faseTray == 1) ? dq[j] * ritmo : 0.0f;
      ar[j] = (faseTray == 1) ? ddq[j] * ritmo * ritmo : 0.0f;
    }
    if (faseTray == 2) Serial.println("FIN_TRAY");
  }
  lazoPID();  // en la fase 2 se queda sosteniendo el último punto
}

void iniciarTrayectoria(int ciclos, float Tap) {
  if (nTabla < 2) {
    Serial.println("ERROR no hay tabla: primero envia C");
    return;
  }
  entrarPID();
  modo = TRAYECTORIA;
  float destino[2] = {tabla[0][0], tabla[1][0]};
  iniciarMovimiento(destino, Tap);
  faseTray = 0;
  cabezal = 0;
  ritmo = 0;
  cabezalTotal = (double)ciclos * nTabla * dtTabla;
  Serial.printf("OK run %d ciclos de %.2f s, aproximacion %.2f s\n", ciclos, nTabla * dtTabla, mov.T);
}

// ============================================================================
// 6. TELEMETRÍA Y MENSAJES
// ============================================================================
void enviarTelemetria() {
  if (Serial.availableForWrite() < 96) return;  // nunca bloquear el lazo por la telemetría
  float c = -1;
  if (modo == TRAYECTORIA && faseTray > 0) c = (float)(cabezal / ((double)nTabla * dtTabla));
  Serial.printf("D,%lu,%.3f,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f\n", (unsigned long)millis(), c, qr[0] * R2G, qr[1] * R2G,
                q[0] * R2G, q[1] * R2G, u[0], u[1]);
}

void imprimirEstado() {
  Serial.printf("modo=%s  q1=%.2f  q2=%.2f grados | ref %.2f %.2f | w %.1f %.1f grados/s\n", NOMBRE_MODO[modo],
                q[0] * R2G, q[1] * R2G, qr[0] * R2G, qr[1] * R2G, wm[0] * R2G, wm[1] * R2G);
  Serial.printf("  u=%+.2f %+.2f V  uprom=%+.2f %+.2f V  ui=%+.2f %+.2f V | cuentas %ld %ld  errores_enc %lu %lu\n",
                u[0], u[1], uProm[0], uProm[1], ui[0], ui[1], (long)cuentas[0], (long)cuentas[1],
                (unsigned long)erroresEnc[0], (unsigned long)erroresEnc[1]);
}

void imprimirParametros() {
  for (int j = 0; j < 2; j++)
    Serial.printf("junta %d: kp %.3f  ki %.3f  kd %.4f  kv %.3f  vf %.3f  ka %.3f | signo enc %+d motor %+d\n", j + 1,
                  KP[j], KI[j], KD[j], KV[j], VF[j], KA[j], SIGNO_ENC[j], SIGNO_MOTOR[j]);
  Serial.printf("g1a %.3f  g1b %.3f  g2b %.3f | vbus %.2f | cuentas/vuelta %.1f %.1f | acople codo %d\n", G1A, G1B,
                G2B, V_BUS, CUENTAS_VUELTA_MOTOR[0], CUENTAS_VUELTA_MOTOR[1], ACOPLE_CODO);
  Serial.printf("prealimentacion (ff) %s\n", usarFF ? "encendida" : "apagada (la gravedad sigue)");
  // brazo_pc.py lee esta línea para no mover el brazo con un firmware anterior, con otros signos o sin calibrar:
  // no cambies el formato
  Serial.printf("posturas: reposo %.1f %.1f inicio %.1f %.1f signos enc %+d %+d motor %+d %+d calibrado %d vigilante %d\n",
                Q_HOME_DEG[0], Q_HOME_DEG[1], Q_INICIO_DEG[0], Q_INICIO_DEG[1], SIGNO_ENC[0], SIGNO_ENC[1],
                SIGNO_MOTOR[0], SIGNO_MOTOR[1], calibrado ? 1 : 0, vigilanteOk ? 1 : 0);
}

void imprimirDiag() {
  Serial.printf("diag: pausas por ruido en encoders %lu %lu | max interrupciones por paso %u %u | paso mas largo %.1f ms "
                "(normal 2) | pasos de mas de 10 ms %lu | frenos del vigilante %lu | errores_enc %lu %lu\n",
                (unsigned long)pausasEnc[0], (unsigned long)pausasEnc[1], (unsigned)maxIsr[0], (unsigned)maxIsr[1],
                pasoMaxUs / 1000.0f, (unsigned long)pasosLentos, (unsigned long)frenosVigilante,
                (unsigned long)erroresEnc[0], (unsigned long)erroresEnc[1]);
}

void ayuda() {
  Serial.println(
      "Comandos (j = 1 hombro, 2 codo; angulos en grados):\n"
      "  ?              esta ayuda\n"
      "  e              estado: angulos, tensiones, cuentas\n"
      "  p              parametros\n"
      "  diag           ruido en los encoders, atrasos del control y frenos del vigilante desde que arranco\n"
      "  t 1 | t 0      telemetria on/off (lineas D,...)\n"
      "  s              soltar: puente deshabilitado (motores libres)\n"
      "  f              freno: motores en corto\n"
      "  v j V [ms]     pulso en lazo abierto (300 ms por defecto, max 3000)\n"
      "  id j V ms      identificacion: V fijos en la junta j, la otra sostenida (max 2000 ms)\n"
      "  z q1 q2        declarar los angulos actuales (solo en s o f)\n"
      "  home           declarar que el brazo esta en reposo (hombro 90, codo -175); no mueve nada (solo en s o f)\n"
      "  h              sostener la posicion actual (PID)\n"
      "  go q1 q2 [T]   ir con perfil suave (T en s, opcional); al terminar avisa FIN_GO\n"
      "  inicio [T]     ir despacio a la postura recogida de inicio (Q_INICIO_DEG)\n"
      "  r j delta      escalon de referencia de delta grados en la junta j\n"
      "  kp|ki|kd|kv|vf|ka j valor ganancias (ka: prealimentacion de aceleracion, v2)\n"
      "  g1a|g1b|g2b valor         gravedad (V)\n"
      "  ff 1 | ff 0    prealimentacion de velocidad, friccion y aceleracion (la gravedad va siempre); solo quieto\n"
      "  vbus valor     tension en el motor con PWM al 100 %\n"
      "  se j +1|-1     signo del encoder (solo en s o f)\n"
      "  sm j +1|-1     signo del motor\n"
      "  C n dt_ms      recibir tabla de un ciclo: luego n lineas 'q1 q2'\n"
      "  run k [Tap]    aproximacion (Tap s) y k ciclos del trebol\n"
      "  rest [T]       volver a la postura de reposo y quedar en freno");
}

// ============================================================================
// 7. COMANDOS
// ============================================================================
void recibirPunto(char *l) {
  if (isalpha((unsigned char)l[0])) {  // llegó un comando: la tabla quedó incompleta
    Serial.println("ERROR tabla incompleta: se descarta");
    puntosEsperados = 0;
    nTabla = 0;
    return;
  }
  char *fin;
  float a = strtof(l, &fin);
  if (fin == l) return;  // línea vacía o basura
  float b = strtof(fin, NULL);
  int i = puntosRecibidos++;
  tabla[0][i] = a * G2R;
  tabla[1][i] = b * G2R;
  if (a < Q_MIN_DEG[0] || a > Q_MAX_DEG[0] || b < Q_MIN_DEG[1] || b > Q_MAX_DEG[1]) tablaFuera = true;
  if (puntosRecibidos >= puntosEsperados) {
    puntosEsperados = 0;
    if (tablaFuera) {
      nTabla = 0;
      Serial.println("ERROR la tabla se sale de Q_MIN/Q_MAX: se descarta");
    } else {
      nTabla = puntosRecibidos;
      Serial.printf("OK C %d\n", nTabla);
    }
  }
}

void procesarLinea(char *l) {
  if (puntosEsperados > 0) {
    recibirPunto(l);
    if (puntosEsperados > 0 || nTabla > 0 || !isalpha((unsigned char)l[0])) return;
  }
  char *tok[6];
  int nt = 0;
  for (char *p = strtok(l, " ,\t"); p && nt < 6; p = strtok(NULL, " ,\t")) tok[nt++] = p;
  if (nt == 0) return;
  const char *c = tok[0];
  auto arg = [&](int i, float def) { return (i < nt) ? (float)atof(tok[i]) : def; };
  auto junta = [&]() {
    int j = (int)arg(1, 0) - 1;
    if (j < 0 || j > 1) Serial.println("ERROR la junta debe ser 1 o 2");
    return j;
  };
  bool quieto = (modo == LIBRE || modo == FRENO);
  if (bloqueado && (!strcmp(c, "h") || !strcmp(c, "go") || !strcmp(c, "inicio") || !strcmp(c, "rest") ||
                    !strcmp(c, "run") || !strcmp(c, "r") || !strcmp(c, "id") || !strcmp(c, "v"))) {
    Serial.println("ERROR el vigilante freno los motores: sosten el brazo, ponlo en reposo y usa s y home antes de moverlo");
    return;
  }

  if (!strcmp(c, "?")) ayuda();
  else if (!strcmp(c, "e")) imprimirEstado();
  else if (!strcmp(c, "p")) imprimirParametros();
  else if (!strcmp(c, "diag")) imprimirDiag();
  else if (!strcmp(c, "t")) telemetria = arg(1, 1) != 0;
  else if (!strcmp(c, "s")) { modo = LIBRE; mov.activo = false; u[0] = u[1] = 0; Serial.println("OK libre"); }
  else if (!strcmp(c, "f")) { modo = FRENO; mov.activo = false; u[0] = u[1] = 0; Serial.println("OK freno"); }
  else if (!strcmp(c, "v")) {
    int j = junta();
    if (j < 0) return;
    jAbierto = j;
    vAbierto = constrain(arg(2, 0), -V_MAX, V_MAX);
    durAbierto = constrain(arg(3, 300), 10, 3000) / 1000.0f;
    tAbierto = 0;
    for (int k = 0; k < 2; k++) { cuentasIni[k] = cuentas[k]; mIniAbierto[k] = m[k]; }
    mov.activo = false;
    modo = ABIERTO;
  } else if (!strcmp(c, "id")) {
    int j = junta();
    if (j < 0) return;
    idJ = j;
    idV = constrain(arg(2, 0), -V_MAX, V_MAX);
    idMuestras = constrain((int)(arg(3, 300) / (TS * 1000)), 10, MAX_ID);
    idN = 0;
    idVolcado = -1;
    entrarPID();  // referencia = posición actual (la usa la otra junta)
    modo = IDENT;
  } else if (!strcmp(c, "z")) {
    if (!quieto) { Serial.println("ERROR primero s o f"); return; }
    fijarAngulos(arg(1, Q_HOME_DEG[0]) * G2R, arg(2, Q_HOME_DEG[1]) * G2R);
    calibrado = true;
    bloqueado = false;
    Serial.printf("OK angulos q1=%.2f q2=%.2f\n", q[0] * R2G, q[1] * R2G);
  } else if (!strcmp(c, "home")) {
    if (!quieto) { Serial.println("ERROR primero s o f"); return; }
    // No mueve los motores: el reposo ya no está contra los topes (hombro vertical), el brazo se acomoda a mano
    fijarAngulos(Q_HOME_DEG[0] * G2R, Q_HOME_DEG[1] * G2R);
    calibrado = true;
    bloqueado = false;
    Serial.printf("HOME OK q1=%.2f q2=%.2f\n", q[0] * R2G, q[1] * R2G);
  } else if (!strcmp(c, "h")) {
    entrarPID();
    Serial.println("OK sosteniendo");
  } else if (!strcmp(c, "go") || !strcmp(c, "rest") || !strcmp(c, "inicio")) {
    bool rest = !strcmp(c, "rest"), ini = !strcmp(c, "inicio");
    float destino[2], T;
    if (rest || ini) {
      const float *Q = rest ? Q_HOME_DEG : Q_INICIO_DEG;
      destino[0] = Q[0] * G2R;
      destino[1] = Q[1] * G2R;
      T = arg(1, 0);
    } else {
      destino[0] = arg(1, q[0] * R2G) * G2R;
      destino[1] = arg(2, q[1] * R2G) * G2R;
      T = arg(3, 0);
    }
    if (!dentroDeLimites(destino)) { Serial.println("ERROR destino fuera de Q_MIN/Q_MAX"); return; }
    if (ini && T <= 0) {  // despacio
      float d = fmaxf(fabsf(destino[0] - q[0]), fabsf(destino[1] - q[1])) * R2G;
      T = 1.875f * d / V_SUBIDA_DEG;
    }
    entrarPID();
    iniciarMovimiento(destino, T);
    reposoPendiente = rest;
    avisarLlegada = !rest;
    Serial.printf("OK moviendo en %.2f s\n", mov.T);
  } else if (!strcmp(c, "r")) {
    int j = junta();
    if (j < 0) return;
    entrarPID();
    float delta = arg(2, 0);
    if (fabsf(delta) > 20) { Serial.println("ERROR escalon maximo 20 grados: para mas usa go"); return; }
    float nueva[2] = {qr[0], qr[1]};
    nueva[j] += delta * G2R;
    if (!dentroDeLimites(nueva)) { Serial.println("ERROR fuera de Q_MIN/Q_MAX"); return; }
    qr[j] = nueva[j];
    wr[0] = wr[1] = 0;
  } else if (!strcmp(c, "kp") || !strcmp(c, "ki") || !strcmp(c, "kd") || !strcmp(c, "kv") || !strcmp(c, "vf") ||
             !strcmp(c, "ka")) {
    int j = junta();
    if (j < 0) return;
    float v = arg(2, 0);
    if (!strcmp(c, "kp")) KP[j] = v;
    else if (!strcmp(c, "ki")) KI[j] = v;
    else if (!strcmp(c, "kd")) KD[j] = v;
    else if (!strcmp(c, "kv")) KV[j] = v;
    else if (!strcmp(c, "ka")) KA[j] = v;
    else VF[j] = v;
    imprimirParametros();
  } else if (!strcmp(c, "g1a")) { G1A = arg(1, 0); imprimirParametros(); }
  else if (!strcmp(c, "g1b")) { G1B = arg(1, 0); imprimirParametros(); }
  else if (!strcmp(c, "g2b")) { G2B = arg(1, 0); imprimirParametros(); }
  else if (!strcmp(c, "vbus")) { V_BUS = fmaxf(arg(1, V_BUS), 1.0f); imprimirParametros(); }
  else if (!strcmp(c, "ff")) {
    // Solo quieto: con la referencia en movimiento, encenderla o apagarla daría un salto de tensión. Quieto vale 0
    bool moviendose = (modo == PID && mov.activo) || (modo == TRAYECTORIA && faseTray != 2) || modo == ABIERTO ||
                      modo == IDENT;
    if (moviendose) { Serial.println("ERROR ff no se cambia mientras se mueve"); return; }
    usarFF = arg(1, 1) != 0;
    Serial.printf("OK ff %d\n", usarFF ? 1 : 0);
  }
  else if (!strcmp(c, "se") || !strcmp(c, "sm")) {
    int j = junta();
    if (j < 0) return;
    int s = (arg(2, 1) < 0) ? -1 : 1;
    if (!strcmp(c, "se")) {
      if (!quieto) { Serial.println("ERROR primero s o f"); return; }
      float q1 = q[0], q2 = q[1];
      SIGNO_ENC[j] = s;
      fijarAngulos(q1, q2);  // conserva el ángulo actual
    } else {
      SIGNO_MOTOR[j] = s;
    }
    imprimirParametros();
  } else if (!strcmp(c, "C") || !strcmp(c, "c")) {
    if (modo == TRAYECTORIA) { Serial.println("ERROR no se cambia la tabla mientras corre"); return; }
    int n = (int)arg(1, 0);
    float dt = arg(2, 0) / 1000.0f;
    if (n < 2 || n > MAX_PTS || dt < 0.001f) { Serial.printf("ERROR C: n entre 2 y %d, dt >= 1 ms\n", MAX_PTS); return; }
    nTabla = 0;
    puntosEsperados = n;
    puntosRecibidos = 0;
    dtTabla = dt;
    tablaFuera = false;
  } else if (!strcmp(c, "run")) {
    iniciarTrayectoria(max(1, (int)arg(1, 1)), arg(2, 0));
  } else {
    Serial.printf("ERROR comando desconocido: %s (escribe ?)\n", c);
  }
}

char linea[96];
int nLinea = 0;
void leerSerie() {
  while (Serial.available()) {
    char ch = (char)Serial.read();
    if (ch == '\r') continue;
    if (ch == '\n') {
      linea[nLinea] = 0;
      procesarLinea(linea);
      nLinea = 0;
    } else if (nLinea < (int)sizeof(linea) - 1) {
      linea[nLinea++] = ch;
    }
  }
}

// ============================================================================
// 8. PROGRAMA PRINCIPAL
// ============================================================================
// El vigilante frenó: PARO, y sin movimientos hasta calibrar (durante el atasco se pudieron perder cuentas)
void atenderVigilante() {
  if (!frenoVigilante) return;
  frenoVigilante = false;
  bloqueado = true;
  calibrado = false;
  parar("el control se detuvo mas de 50 ms y el vigilante freno los motores. Sosten el brazo y vuelve a calibrar (mira diag)");
}

void pasoControl() {
  uint32_t tPaso = (uint32_t)micros();
  if (tUltimoPaso != 0) {
    uint32_t d = tPaso - tUltimoPaso;
    if (d > pasoMaxUs) pasoMaxUs = d;
    if (d > 10000) pasosLentos++;
  }
  tUltimoPaso = tPaso;
  atenderVigilante();
  atenderEncoders();
  leerAngulos();
  ar[0] = ar[1] = 0;  // solo pasoMovimiento y pasoTrayectoria la ponen
  switch (modo) {
    case LIBRE:
    case FRENO: u[0] = u[1] = 0; break;
    case ABIERTO: pasoAbierto(); break;
    case IDENT: pasoIdent(); break;
    case PID: {
      bool termino = pasoMovimiento();
      if (termino && reposoPendiente) {  // llegó al reposo: hombro vertical, en freno
        reposoPendiente = false;
        modo = FRENO;
        u[0] = u[1] = 0;
        Serial.println("OK en reposo (freno). Sosten el brazo antes de soltarlo (s) o de quitar los 12 V");
        break;
      }
      if (termino && avisarLlegada) {
        avisarLlegada = false;
        Serial.printf("FIN_GO ref %.2f %.2f | medido %.2f %.2f grados\n", qr[0] * R2G, qr[1] * R2G, q[0] * R2G,
                      q[1] * R2G);
      }
      lazoPID();
      break;
    }
    case TRAYECTORIA: pasoTrayectoria(); break;
  }
  if (modo == PID || modo == TRAYECTORIA || modo == IDENT) protecciones();

#if USAR_DETECTOR_12V
  if (nPaso % 25 == 0 && analogRead(PIN_12V) > 2500 && modo != LIBRE && modo != FRENO)
    parar("sin 12 V (paro de emergencia o fuente apagada)");
#endif

  bool habilitado = (modo != LIBRE);
  for (int j = 0; j < 2; j++) {
    digitalWrite(PIN_EN[j], habilitado ? HIGH : LOW);
    escribirTension(j, habilitado ? u[j] : 0.0f);
    uProm[j] += (TS / 0.3f) * (u[j] - uProm[j]);
  }
  vigilar = (modo != LIBRE && modo != FRENO);
  digitalWrite(PIN_LED, (modo == PID || modo == TRAYECTORIA) ? HIGH : LOW);
  nPaso++;
  if (telemetria && nPaso % TELEMETRIA_CADA == 0) enviarTelemetria();
}

uint32_t tSiguiente = 0;

void setup() {
  for (int j = 0; j < 2; j++) {  // primero los EN en bajo: motores apagados
    pinMode(PIN_EN[j], OUTPUT);
    digitalWrite(PIN_EN[j], LOW);
  }
  Serial.setRxBufferSize(1024);
  Serial.setTxBufferSize(4096);  // para que la ayuda (?) con telemetría no detenga el control
  Serial.begin(BAUDIOS);
  for (int j = 0; j < 2; j++) {
    pwmIniciar(PIN_IN_A[j], 2 * j);
    pwmIniciar(PIN_IN_B[j], 2 * j + 1);
    escribirTension(j, 0);
    pinMode(PIN_ENC_A[j], INPUT_PULLUP);
    pinMode(PIN_ENC_B[j], INPUT_PULLUP);
    estadoEnc[j] = (uint8_t)((digitalRead(PIN_ENC_A[j]) << 1) | digitalRead(PIN_ENC_B[j]));
  }
  attachInterrupt(digitalPinToInterrupt(PIN_ENC_A[0]), isrEncoder1, CHANGE);
  attachInterrupt(digitalPinToInterrupt(PIN_ENC_B[0]), isrEncoder1, CHANGE);
  attachInterrupt(digitalPinToInterrupt(PIN_ENC_A[1]), isrEncoder2, CHANGE);
  attachInterrupt(digitalPinToInterrupt(PIN_ENC_B[1]), isrEncoder2, CHANGE);
  pinMode(PIN_LED, OUTPUT);
#if USAR_DETECTOR_12V
  pinMode(PIN_12V, INPUT);
#endif
  fijarAngulos(Q_HOME_DEG[0] * G2R, Q_HOME_DEG[1] * G2R);  // supone que arranca en la postura de reposo
  iniciarVigilante();
  if (!vigilanteOk) Serial.println("ERROR no arranco el vigilante: brazo_pc.py no movera el brazo");
  delay(200);
  Serial.println("\nLISTO brazo_control_v2 (control de diseno_control.py). Mecanismo volteado: supongo hombro en 90 (vertical) y codo en -175 (recogido a 5 grados); si no, ponlo asi y usa home, o usa z. ? = ayuda");
  tSiguiente = micros() + TS_US;
}

void loop() {
  atenderVigilante();  // antes que los comandos: si no, e contestaría que sigue sosteniendo
  leerSerie();
  uint32_t ahora = micros();
  if ((int32_t)(ahora - tSiguiente) >= 0) {
    tSiguiente += TS_US;
    if ((int32_t)(ahora - tSiguiente) > (int32_t)(5 * TS_US)) tSiguiente = ahora + TS_US;  // se atrasó mucho
    pasoControl();
  }
  volcarIdent();
}
