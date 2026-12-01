// main_mision.c - Mision completa con comando de audio (programa zumo_mision)
//
// 1) ESPERANDO: el Zumo esta en un granero y espera el tono por CAN (ID 0x200).
//      900 Hz  -> campo A (verde)     1200 Hz -> campo B (gris)
// 2) IDA:      Dijkstra del granero mas cercano a la entrada del campo (REQ-AUD-07)
// 3) TRABAJO:  campo A = la vuelta de waypoints.h (zigzag de los surcos)
//              campo B = arcos alrededor de la esquina blanca, de chicos a grandes
//              Cuenta los puntos de trabajo completados (REQ-CAM-06)
// 4) REGRESO:  Dijkstra de la salida del campo a su granero (REQ-CAM-07)
// Luego vuelve a ESPERANDO y acepta otro tono. Boton A o B = paro y espera.
#include <stdio.h>
#include <math.h>
#include "pico/stdlib.h"
#include <pololu_zumo_2040_robot.h>
#include "camera.h"
#include "route.h"
#include "config.h"
#include "waypoints.h"
#include "mision.h"
#include "dijkstra.h"

#define DT_MS  10
#define DT_S   (DT_MS / 1000.0f)

// ojo: el CAN usa GP0-GP3, por eso no se usa la pantalla, los LEDs RGB ni el boton C

typedef enum { ESPERANDO, IDA, TRABAJO, REGRESO } fase_t;
static const char *NOMBRE_FASE[] = { "WAIT", "GO", "WORK", "RETURN" };

static ruta_t ruta;
static hist_t hist;
static nodo_t nodos[N_NODOS];
static float costo[DIJ_MAX_NODOS][DIJ_MAX_NODOS];
static waypoint_t gris[2 * N_ARCOS];
static int n_gris = 0;
static waypoint_t camino_wp[DIJ_MAX_NODOS + 1];

static fase_t fase = ESPERANDO;
static int campo = 0;          // 1 = A (verde), 2 = B (gris)
static int puntos_hechos = 0;  // puntos de trabajo completados

// ---------------- preparacion ----------------

static waypoint_t punto_arco(float r, float ang_deg, float giro_deg) {
    waypoint_t w = { .x_mm = ESQ_BLANCA_X + r * cosf(ang_deg * DEG2RAD),
                     .y_mm = ESQ_BLANCA_Y + r * sinf(ang_deg * DEG2RAD),
                     .ang_deg = 0.0f, .giro_deg = giro_deg };
    return w;
}

// Campo B: arco 1 de INI a FIN, paso hacia afuera, arco 2 de FIN a INI, etc.
static void armar_gris(void) {
    n_gris = 0;
    for (int i = 0; i < N_ARCOS; i++) {
        float a0 = (i % 2 == 0) ? ARCO_ANG_INI : ARCO_ANG_FIN;
        float a1 = (i % 2 == 0) ? ARCO_ANG_FIN : ARCO_ANG_INI;
        // inicio del arco: el giro es el barrido (+ = antihorario = izquierda)
        gris[n_gris++] = punto_arco(RADIOS_GRIS_MM[i], a0, a1 - a0);
        // fin del arco: de aqui sale el paso recto al siguiente radio (giro 0)
        gris[n_gris++] = punto_arco(RADIOS_GRIS_MM[i], a1, 0.0f);
    }
}

// Nodos y matriz de costos (distancia en mm) para Dijkstra
static void armar_grafo(void) {
    for (int i = 0; i < N_NODOS; i++) nodos[i] = NODOS_FIJOS[i];
    nodos[N_ENTRADA_A].x = WAYPOINTS[WP_INICIO].x_mm;
    nodos[N_ENTRADA_A].y = WAYPOINTS[WP_INICIO].y_mm;
    nodos[N_ENTRADA_B].x = gris[0].x_mm;
    nodos[N_ENTRADA_B].y = gris[0].y_mm;
    nodos[N_SALIDA_B].x  = gris[n_gris - 1].x_mm;
    nodos[N_SALIDA_B].y  = gris[n_gris - 1].y_mm;

    for (int i = 0; i < DIJ_MAX_NODOS; i++)
        for (int j = 0; j < DIJ_MAX_NODOS; j++) costo[i][j] = DIJ_SIN_ARISTA;
    for (int k = 0; k < N_ARISTAS; k++) {
        int a = ARISTAS[k][0], b = ARISTAS[k][1];
        float d = hypotf(nodos[a].x - nodos[b].x, nodos[a].y - nodos[b].y);
        costo[a][b] = d;
        costo[b][a] = d;
    }
}

// ---------------- rutas de cada fase ----------------

// Ruta de Dijkstra desde la posicion actual. Devuelve false si ya esta en el destino.
static bool armar_camino(int origen, int destino) {
    int camino[DIJ_MAX_NODOS];
    float total = 0.0f;
    int m = dijkstra(N_NODOS, costo, origen, destino, camino, &total);
    if (m == 0) {
        printf("No path from %s to %s\n", nodos[origen].nombre, nodos[destino].nombre);
        return false;
    }
    printf("PATH (Dijkstra, %.0f mm):", total);
    for (int i = 0; i < m; i++) printf(" %s", nodos[camino[i]].nombre);
    printf("\n");

    // primer punto = donde esta el robot ahorita, luego los nodos que siguen
    int n = 0;
    camino_wp[n++] = (waypoint_t){ cam.x, cam.y, 0.0f, 0.0f };
    for (int i = 1; i < m; i++)
        camino_wp[n++] = (waypoint_t){ nodos[camino[i]].x, nodos[camino[i]].y, 0.0f, 0.0f };
    if (n < 2) return false;
    ruta_lista(&ruta, camino_wp, n, CAM_HAND);
    return true;
}

static int granero_mas_cercano(void) {
    float da = hypotf(cam.x - nodos[N_GRANERO_A].x, cam.y - nodos[N_GRANERO_A].y);
    float db = hypotf(cam.x - nodos[N_GRANERO_B].x, cam.y - nodos[N_GRANERO_B].y);
    return da <= db ? N_GRANERO_A : N_GRANERO_B;
}

static void empezar(fase_t f) {
    fase = f;
    hist_limpiar(&hist);
    ruta.v = 0.0f;
    printf("PHASE %s (field %c)\n", NOMBRE_FASE[f], campo == 1 ? 'A' : 'B');
}

static void ir_a_trabajo(void) {
    puntos_hechos = 0;
    if (campo == 1) ruta_vuelta(&ruta, WAYPOINTS, NUM_WP, WP_INICIO, CAM_HAND);
    else            ruta_lista(&ruta, gris, n_gris, CAM_HAND);
    empezar(TRABAJO);
}

static void ir_a_regreso(void) {
    int salida  = campo == 1 ? N_ENTRADA_A : N_SALIDA_B;
    int granero = campo == 1 ? N_GRANERO_A : N_GRANERO_B;
    if (armar_camino(salida, granero)) empezar(REGRESO);
    else { printf("MISSION DONE\n"); fase = ESPERANDO; }
}

static void ir_a_campo(int c) {
    campo = c;
    int origen  = granero_mas_cercano();
    int destino = c == 1 ? N_ENTRADA_A : N_ENTRADA_B;
    if (armar_camino(origen, destino)) empezar(IDA);
    else ir_a_trabajo();    // ya esta en la entrada
}

// ---------------- motores ----------------

static void mover(float v, float w) {
    float izq, der;
    ruedas(v, w, &izq, &der);
    motors_set_speeds((int32_t)(izq / MMS_POR_UNIDAD), (int32_t)(der / MMS_POR_UNIDAD));
    hist_guardar(&hist, (izq + der) / 2.0f, (der - izq) / ANCHO_ORUGAS_MM);
}

static void parar(void) {
    motors_set_speeds(0, 0);
    ruta.v = 0.0f;
    hist_guardar(&hist, 0.0f, 0.0f);
}

// Campo gris: radio con la camara contra lectura de los sensores de linea.
// Sirve para la curva de calibracion reflectancia -> radio (REQ-LOC-07/08).
static void registrar_gris(float t) {
    line_sensors_read();
    float suma = 0.0f;
    for (int i = 0; i < 5; i++) suma += line_sensors[i];
    float r_cam = hypotf(cam.x - ESQ_BLANCA_X, cam.y - ESQ_BLANCA_Y);
    printf("GRAY t=%.2f r_cam=%.0f ir_avg=%.0f s=%u,%u,%u,%u,%u\n", t, r_cam, suma / 5.0f,
           line_sensors[0], line_sensors[1], line_sensors[2], line_sensors[3], line_sensors[4]);
}

int main(void) {
    stdio_init_all();
    sleep_ms(2000);

    motors_init();
    motors_set_speeds(0, 0);
    camera_init();

    button boton_a = BUTTON_INIT(button_a_is_pressed);
    button boton_b = BUTTON_INIT(button_b_is_pressed);
    boton_a.debounce_us = 30000;
    boton_b.debounce_us = 30000;

    armar_gris();
    armar_grafo();
    const perfil_t perfil = PERFIL;

    printf("Mission ready. Put the Zumo in a barn and play the tone: 900 Hz = field A, 1200 Hz = field B\n");
    for (int i = 0; i < N_NODOS; i++)
        printf("node %s (%.0f, %.0f)\n", nodos[i].nombre, nodos[i].x, nodos[i].y);

    absolute_time_t t_inicio = get_absolute_time();
    int ciclo = 0, actual_prev = -1;
    bool sin_camara = false;

    absolute_time_t siguiente = get_absolute_time();
    while (true) {
        siguiente = delayed_by_ms(siguiente, DT_MS);
        sleep_until(siguiente);
        ciclo++;

        camera_leer(fase != ESPERANDO);
        bool boton = button_check(&boton_a) == 1 || button_check(&boton_b) == 1;
        float mag, snr;
        int tono = tono_tomar(&mag, &snr);

        // ---- esperando el tono en el granero ----
        if (fase == ESPERANDO) {
            yellow_led(cam_fresca());
            if (tono == 1 || tono == 2) {
                printf("TONE field %c received (mag=%.1f, snr=%.0f dB)\n",
                       tono == 1 ? 'A' : 'B', mag, snr);
                if (!cam_fresca()) {
                    printf("No camera data, cannot start\n");
                } else {
                    ir_a_campo(tono);
                    t_inicio = get_absolute_time();
                    actual_prev = -1;
                    siguiente = get_absolute_time();
                }
            }
            if (ciclo % 100 == 0)
                printf("WAIT cam=%s x=%.0f y=%.0f\n", cam_fresca() ? "OK" : "--", cam.x, cam.y);
            continue;
        }

        if (tono != 0) printf("Tone ignored, mission in progress\n");

        // ---- paro manual ----
        if (boton) {
            parar();
            yellow_led(false);
            fase = ESPERANDO;
            printf("Stopped by user, waiting for a tone\n");
            continue;
        }

        // ---- sin camara no se mueve ----
        if (!cam_fresca()) {
            parar();
            if (!sin_camara) printf("LPdata timeout: stopped\n");
            sin_camara = true;
            continue;
        }
        sin_camara = false;
        yellow_led(true);

        float edad = absolute_time_diff_us(cam_t, get_absolute_time()) / 1e6f;
        pose_t pose = hist_predecir(&hist, cam, edad + LATENCIA_S, DT_S, CAM_HAND);
        float v = 0.0f, w = 0.0f;
        ruta_estado_t estado = ruta_paso(&ruta, pose, &perfil, DT_S, &v, &w);
        float t = absolute_time_diff_us(t_inicio, get_absolute_time()) / 1e6f;

        // puntos de trabajo completados (REQ-CAM-06)
        if (fase == TRABAJO && ruta.actual != actual_prev) {
            if (actual_prev >= 0) {
                puntos_hechos++;
                printf("WORK point %d/%d done\n", puntos_hechos, ruta.n);
            }
            actual_prev = ruta.actual;
        }

        if (estado == RUTA_PERDIDA) {
            parar();
            yellow_led(false);
            printf("OFF TRACK in phase %s, error=%.0f mm. Waiting for a tone\n",
                   NOMBRE_FASE[fase], ruta.error_lat);
            fase = ESPERANDO;
            continue;
        }

        if (estado == RUTA_TERMINADA) {
            parar();
            if (fase == IDA) {
                ir_a_trabajo();
                actual_prev = -1;
            } else if (fase == TRABAJO) {
                puntos_hechos = ruta.n;
                printf("WORK done: %d/%d points, time=%.2f s\n", puntos_hechos, ruta.n, t);
                ir_a_regreso();
            } else {
                printf("BACK IN BARN, total time=%.2f s\n", t);
                yellow_led(false);
                fase = ESPERANDO;
            }
            continue;
        }

        mover(v, w);

        if (ciclo % 10 == 0) {
            printf("TRAJ %s t=%.2f x=%.0f y=%.0f ang=%.1f e=%.0f v=%.0f w=%.2f\n",
                   NOMBRE_FASE[fase], t, cam.x, cam.y, cam_ang_deg, ruta.error_lat, v, w);
            if (fase == TRABAJO && campo == 2) registrar_gris(t);
        }
    }
}
