// mision.h - Graneros, campos y grafo para Dijkstra (programa zumo_mision)
//
// Todas las coordenadas estan en mm en el marco de la camara (igual que waypoints.h).
// OJO: los valores marcados MEDIR son una estimacion sacada de la imagen de la pista.
// Hay que medirlos con zumo_capturar (poner el Zumo en el punto y copiar x, y).
#ifndef MISION_H
#define MISION_H

#include "route.h"

// ---------------- Grafo (REQ-AUD-07 y REQ-CAM-07) ----------------
// Nodos: graneros (rectangulos punteados), entrada/salida de cada campo y dos
// puntos de paso en la franja entre el campo verde y el gris.
enum {
    N_GRANERO_A = 0,   // rectangulo punteado junto al campo verde
    N_GRANERO_B,       // rectangulo punteado junto a la esquina blanca del gris
    N_ENTRADA_A,       // P14, inicio y fin de la vuelta del campo verde
    N_ENTRADA_B,       // inicio del primer arco del campo gris
    N_SALIDA_B,        // fin del ultimo arco del campo gris
    N_PASO_IZQ,        // franja entre campos, lado izquierdo
    N_PASO_DER,        // franja entre campos, lado derecho
    N_NODOS
};

typedef struct { float x, y; const char *nombre; } nodo_t;

// x, y (mm). Las entradas/salidas de los campos se calculan en main_mision.c
// (P14 de waypoints.h y los arcos del gris), aqui solo van los demas.
static const nodo_t NODOS_FIJOS[N_NODOS] = {
    [N_GRANERO_A] = { -680.0f,  1040.0f, "BARN_A"   },  // medido: (-0.68, 1.04) m
    [N_GRANERO_B] = {  670.0f, -1070.0f, "BARN_B"   },  // medido: (0.67, -1.07) m
    [N_ENTRADA_A] = {    0.0f,     0.0f, "ENTRY_A"  },  // = P14 (waypoints.h)
    [N_ENTRADA_B] = {    0.0f,     0.0f, "ENTRY_B"  },  // = inicio del arco 1
    [N_SALIDA_B]  = {    0.0f,     0.0f, "EXIT_B"   },  // = fin del ultimo arco
    [N_PASO_IZQ]  = { -680.0f,   -40.0f, "PASS_L"   },  // MEDIR
    [N_PASO_DER]  = {  680.0f,   -40.0f, "PASS_R"   },  // MEDIR
};

// Aristas (caminos permitidos, en los dos sentidos). El costo es la distancia.
static const int ARISTAS[][2] = {
    { N_GRANERO_A, N_ENTRADA_A },
    { N_GRANERO_A, N_PASO_IZQ  },
    { N_ENTRADA_A, N_PASO_IZQ  },
    { N_PASO_IZQ,  N_PASO_DER  },
    { N_PASO_DER,  N_SALIDA_B  },
    { N_PASO_DER,  N_GRANERO_B },
    { N_GRANERO_B, N_ENTRADA_B },
    { N_GRANERO_B, N_SALIDA_B  },
};
#define N_ARISTAS ((int)(sizeof(ARISTAS) / sizeof(ARISTAS[0])))

// ---------------- Campo B (gris): arcos alrededor de la esquina blanca ----------------
// El gris depende de la distancia a la esquina blanca, asi que un arco con centro
// en esa esquina tiene el mismo gris. Va de arcos chicos (claro) a grandes (oscuro),
// uno de ida y otro de regreso, unidos por un paso hacia afuera.
#define ESQ_BLANCA_X     540.0f    // medido: esquina blanca (0.54, -1.13) m
#define ESQ_BLANCA_Y   -1130.0f
// Angulos del arco (grados, 0 = +x, 90 = +y). Deben apuntar hacia DENTRO del gris.
// Con la esquina blanca abajo a la derecha, adentro es entre 90 y 180 grados.
#define ARCO_ANG_INI     100.0f
#define ARCO_ANG_FIN     170.0f
static const float RADIOS_GRIS_MM[] = { 300.0f, 500.0f, 700.0f, 900.0f };
#define N_ARCOS ((int)(sizeof(RADIOS_GRIS_MM) / sizeof(RADIOS_GRIS_MM[0])))

#endif