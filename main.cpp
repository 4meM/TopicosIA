#include <glad/glad.h>
#include <GLFW/glfw3.h>
#include <vector>
#include <iostream>
#include "delaunator.h"
#include "includes/Graph.h"
#include "includes/A-star.h" // Asegúrate de que el archivo se llame así

using namespace std;

// --- CONFIGURACIÓN Y GLOBALES ---
const unsigned int SCR_WIDTH = 1400;
const unsigned int SCR_HEIGHT = 900;

std::vector<std::vector<Edge>> adj;
std::vector<double> points;

int startNode = -1;
int endNode = -1;

PathStepState currentStepState;
double lastTime = 0.0;
double stepDelay = 0.1;

Pathfinder* currentAlgorithm = nullptr;
AStar astarInstance;

// --- DECLARACIONES ---
void framebuffer_size_callback(GLFWwindow* window, int width, int height);
void processInput(GLFWwindow* window);
void mouse_button_callback(GLFWwindow* window, int button, int action, int mods);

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
    for (int i = 0; i < 100; i++) {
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

    // Asignar el algoritmo inicial
    currentAlgorithm = &astarInstance;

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
        int node = getClosestNode(xpos, ypos);

        if (button == GLFW_MOUSE_BUTTON_LEFT) startNode = node;
        else if (button == GLFW_MOUSE_BUTTON_RIGHT) endNode = node;

        if (startNode != -1 && endNode != -1 && currentAlgorithm != nullptr) {
            // Inicializar el algoritmo (limpiar colas, setear inicio/fin)
            currentAlgorithm->initialize(startNode, endNode, adj, points);
            // Dar el primer paso inmediatamente
            currentStepState = currentAlgorithm->step();
            lastTime = glfwGetTime();
        }
    }
}

void processInput(GLFWwindow* window) {
    if (glfwGetKey(window, GLFW_KEY_ESCAPE) == GLFW_PRESS)
        glfwSetWindowShouldClose(window, true);

    // Ejemplo: Cambiar de algoritmo con las teclas (1 = A*, 2 = Dijkstra, etc.)
    if (glfwGetKey(window, GLFW_KEY_1) == GLFW_PRESS) {
        currentAlgorithm = &astarInstance;
        std::cout << "Algoritmo seleccionado: A*" << std::endl;
    }
}

void framebuffer_size_callback(GLFWwindow* window, int width, int height) {
    glViewport(0, 0, width, height);
}
