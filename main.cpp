#include <glad/glad.h>
#include <GLFW/glfw3.h>
#include <vector>
#include <iostream>
#include <string>
#include "delaunator.h"
#include "includes/Graph.h"
#include "includes/A-star.h"
#include "includes/Dijkstra.h"
#include "includes/BFS.h"
#include "includes/DFS.h"
#include "includes/GreedyBFS.h"
#include "includes/HillClimbing.h"
#include "includes/IDAStar.h"

using namespace std;
#define N 10000
//  CONFIGURACION Y GLOBALES
const unsigned int SCR_WIDTH = 2560;
const unsigned int SCR_HEIGHT = 1440;

std::vector<std::vector<Edge>> adj;
std::vector<double> points;

int startNode = -1;
int endNode = -1;

PathStepState currentStepState;
double lastTime = 0.0;
double stepDelay = 0.1;

Pathfinder* currentAlgorithm = nullptr;
int activeAlgorithmIndex = 1;

AStar astarInstance;
Dijkstra dijkstraInstance;
BFS bfsInstance;
DFS dfsInstance;
GreedyBFS greedyInstance;
HillClimbing hcInstance;
IDAStar idastarInstance;

// --- DECLARACIONES ---
void framebuffer_size_callback(GLFWwindow* window, int width, int height);
void processInput(GLFWwindow* window);
void mouse_button_callback(GLFWwindow* window, int button, int action, int mods);
void updateWindowTitle(GLFWwindow* window);

// --- FUNCIONES AUXILIARES ---
int getClosestNode(double x, double y) {
    int closest = -1;
    double min_dist = 9999999.0;
    for (size_t i = 0; i < points.size(); i += 2) {
        double dx = points[i] - x;
        double dy = points[i + 1] - y;
        double dist = dx * dx + dy * dy;
        if (dist < min_dist) {
            min_dist = dist;
            closest = i / 2;
        }
    }
    return closest;
}

double normX(double x) { return (x / SCR_WIDTH) * 2.0 - 1.0; }
double normY(double y) { return 1.0 - (y / SCR_HEIGHT) * 2.0; }

void generatePoints() {
    srand(time(NULL));
    for (int i = 0; i < N; i++) {
        points.push_back(rand() % SCR_WIDTH);
        points.push_back(rand() % SCR_HEIGHT);
    }
}

void construirGrafo(const delaunator::Delaunator& d) {
    int numPuntos = d.coords.size() / 2;
    adj.assign(numPuntos, std::vector<Edge>());

    for (size_t i = 0; i < d.triangles.size(); i += 3) {
        int indices[3] = { (int)d.triangles[i], (int)d.triangles[i + 1], (int)d.triangles[i + 2] };
        int edges[3][2] = { {indices[0], indices[1]}, {indices[1], indices[2]}, {indices[2], indices[0]} };

        for (auto& e : edges) {
            int u = e[0];
            int v = e[1];
            double dx = points[u * 2] - points[v * 2];
            double dy = points[u * 2 + 1] - points[v * 2 + 1];
            double dist = sqrt(dx * dx + dy * dy);

            bool existe = false;
            for (auto& edge : adj[u]) {
                if (edge.to == v) { existe = true; break; }
            }

            if (!existe) {
                adj[u].push_back({v, dist});
                adj[v].push_back({u, dist});
            }
        }
    }
}

// --- ACTUALIZACIÓN DE TÍTULO (MENÚ) ---
void updateWindowTitle(GLFWwindow* window) {
    std::string algName;
    switch(activeAlgorithmIndex) {
        case 1: algName = "A*"; break;
        case 2: algName = "Dijkstra"; break;
        case 3: algName = "BFS"; break;
        case 4: algName = "DFS"; break;
        case 5: algName = "Greedy Best-First"; break;
        case 6: algName = "Hill Climbing"; break;
        case 7: algName = "IDA*"; break;
    }
    std::string title = "[ Activo: " + algName + " ] | Teclas 1-7 para cambiar | Click Izq: Inicio | Click Der: Fin";
    glfwSetWindowTitle(window, title.c_str());
}

// --- FUNCIONES DE DIBUJO ---
void drawPoints() {
    glPointSize(5.0f);
    glBegin(GL_POINTS);
    for (size_t i = 0; i < points.size(); i += 2) {
        int index = i / 2;
        if (index == startNode) glColor3f(0.0f, 1.0f, 0.0f);      // Verde
        else if (index == endNode) glColor3f(1.0f, 0.0f, 0.0f);   // Rojo
        else glColor3f(1.0f, 1.0f, 1.0f);                         // Blanco
        glVertex2f(normX(points[i]), normY(points[i + 1]));
    }
    glEnd();
}

void drawTriangles(const delaunator::Delaunator& d) {
    glColor3f(0.5f, 0.5f, 0.5f); // Gris oscuro para el grafo
    glLineWidth(1.0f);
    glBegin(GL_LINES);
    for (size_t i = 0; i < d.triangles.size(); i += 3) {
        int i0 = d.triangles[i], i1 = d.triangles[i + 1], i2 = d.triangles[i + 2];
        glVertex2d(normX(points[i0*2]), normY(points[i0*2+1])); glVertex2d(normX(points[i1*2]), normY(points[i1*2+1]));
        glVertex2d(normX(points[i1*2]), normY(points[i1*2+1])); glVertex2d(normX(points[i2*2]), normY(points[i2*2+1]));
        glVertex2d(normX(points[i2*2]), normY(points[i2*2+1])); glVertex2d(normX(points[i0*2]), normY(points[i0*2+1]));
    }
    glEnd();
}

// --- NUEVO VISUALIZADOR DINÁMICO ---
void drawVisualizer() {
    // 1. Dibujar el camino dinámico (Línea amarilla que crece/cambia)
    if (!currentStepState.currentPath.empty()) {
        glColor3f(1.0f, 1.0f, 0.0f); // Amarillo
        glLineWidth(5.0f);
        glBegin(GL_LINE_STRIP);
        for (int nodeIndex : currentStepState.currentPath) {
            glVertex2f(normX(points[nodeIndex * 2]), normY(points[nodeIndex * 2 + 1]));
        }
        glEnd();
    }

    // 2. Dibujar la arista que se está explorando actualmente (Línea celeste efímera)
    if (!currentStepState.done && currentStepState.exploringEdge.first != -1) {
        glLineWidth(2.0f);
        glBegin(GL_LINES);
        glColor3f(0.0f, 0.8f, 1.0f); // Celeste
        int from = currentStepState.exploringEdge.first;
        int to = currentStepState.exploringEdge.second;
        glVertex2f(normX(points[from * 2]), normY(points[from * 2 + 1]));
        glVertex2f(normX(points[to * 2]), normY(points[to * 2 + 1]));
        glEnd();
    }
}

// --- MAIN ---
int main() {
    glfwInit();
    glfwWindowHint(GLFW_CONTEXT_VERSION_MAJOR, 3);
    glfwWindowHint(GLFW_CONTEXT_VERSION_MINOR, 3);
    glfwWindowHint(GLFW_OPENGL_PROFILE, GLFW_OPENGL_COMPAT_PROFILE);

    GLFWwindow* window = glfwCreateWindow(SCR_WIDTH, SCR_HEIGHT, "Pathfinding Mesh Visualizer", NULL, NULL);
    if (!window) { glfwTerminate(); return -1; }

    glfwMakeContextCurrent(window);
    glfwSetFramebufferSizeCallback(window, framebuffer_size_callback);
    glfwSetMouseButtonCallback(window, mouse_button_callback);

    if (!gladLoadGLLoader((GLADloadproc)glfwGetProcAddress)) return -1;

    // Inicialización de datos
    generatePoints();
    delaunator::Delaunator d(points);
    construirGrafo(d);

    // Asignar el algoritmo inicial por defecto
    currentAlgorithm = &astarInstance;
    activeAlgorithmIndex = 1;
    updateWindowTitle(window);

    while (!glfwWindowShouldClose(window))
    {
        processInput(window);

        // --- LÓGICA DE ANIMACIÓN PASO A PASO ---
        if (currentAlgorithm != nullptr && currentAlgorithm->isInitialized() && !currentStepState.done) {
            double currentTime = glfwGetTime();
            if (currentTime - lastTime > stepDelay) {
                currentStepState = currentAlgorithm->step();
                lastTime = currentTime;
            }
        }
        // ---------------------------------------

        glClearColor(0.1f, 0.1f, 0.1f, 1.0f);
        glClear(GL_COLOR_BUFFER_BIT);

        drawTriangles(d);
        drawVisualizer();
        drawPoints();

        glfwSwapBuffers(window);
        glfwPollEvents();
    }

    glfwTerminate();
    return 0;
}

// --- EVENTOS ---
void mouse_button_callback(GLFWwindow* window, int button, int action, int mods) {
    if (action == GLFW_PRESS) {
        double xpos, ypos;
        glfwGetCursorPos(window, &xpos, &ypos);

        int actualWidth, actualHeight;
        glfwGetWindowSize(window, &actualWidth, &actualHeight);

        double mappedX = (xpos / actualWidth) * SCR_WIDTH;
        double mappedY = (ypos / actualHeight) * SCR_HEIGHT;

        int node = getClosestNode(mappedX, mappedY);

        if (button == GLFW_MOUSE_BUTTON_LEFT) startNode = node;
        else if (button == GLFW_MOUSE_BUTTON_RIGHT) endNode = node;

        if (startNode != -1 && endNode != -1 && currentAlgorithm != nullptr) {
            currentAlgorithm->initialize(startNode, endNode, adj, points);
            currentStepState = currentAlgorithm->step();
            lastTime = glfwGetTime();
        }
    }
}

void processInput(GLFWwindow* window) {
    if (glfwGetKey(window, GLFW_KEY_ESCAPE) == GLFW_PRESS)
        glfwSetWindowShouldClose(window, true);

    bool changed = false;

    if (glfwGetKey(window, GLFW_KEY_1) == GLFW_PRESS && activeAlgorithmIndex != 1) {
        currentAlgorithm = &astarInstance; activeAlgorithmIndex = 1; changed = true;
    }
    else if (glfwGetKey(window, GLFW_KEY_2) == GLFW_PRESS && activeAlgorithmIndex != 2) {
        currentAlgorithm = &dijkstraInstance; activeAlgorithmIndex = 2; changed = true;
    }
    else if (glfwGetKey(window, GLFW_KEY_3) == GLFW_PRESS && activeAlgorithmIndex != 3) {
        currentAlgorithm = &bfsInstance; activeAlgorithmIndex = 3; changed = true;
    }
    else if (glfwGetKey(window, GLFW_KEY_4) == GLFW_PRESS && activeAlgorithmIndex != 4) {
        currentAlgorithm = &dfsInstance; activeAlgorithmIndex = 4; changed = true;
    }
    else if (glfwGetKey(window, GLFW_KEY_5) == GLFW_PRESS && activeAlgorithmIndex != 5) {
        currentAlgorithm = &greedyInstance; activeAlgorithmIndex = 5; changed = true;
    }
    else if (glfwGetKey(window, GLFW_KEY_6) == GLFW_PRESS && activeAlgorithmIndex != 6) {
        currentAlgorithm = &hcInstance; activeAlgorithmIndex = 6; changed = true;
    }
    else if (glfwGetKey(window, GLFW_KEY_7) == GLFW_PRESS && activeAlgorithmIndex != 7) {
        currentAlgorithm = &idastarInstance; activeAlgorithmIndex = 7; changed = true;
    }

    if (changed) {
        updateWindowTitle(window);
        std::cout << "Algoritmo cambiado a la opcion: " << activeAlgorithmIndex << std::endl;

        // Reiniciar la búsqueda automáticamente si cambiamos de algoritmo y ya hay nodos seleccionados
        if (startNode != -1 && endNode != -1) {
            currentAlgorithm->initialize(startNode, endNode, adj, points);
            currentStepState = currentAlgorithm->step();
            lastTime = glfwGetTime();
        }
    }
}

void framebuffer_size_callback(GLFWwindow* window, int width, int height) {
    glViewport(0, 0, width, height);
}