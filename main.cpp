#include <glad/glad.h>
#include <GLFW/glfw3.h>
#include <vector>
#include <iostream>
#include "delaunator.h"

using namespace std;

void framebuffer_size_callback(GLFWwindow* window, int width, int height);
void processInput(GLFWwindow* window);

const unsigned int SCR_WIDTH = 1400;
const unsigned int SCR_HEIGHT = 900;

std::vector<double> points;
void generatePoints()
{
    srand(time(NULL));

    for (int i = 0; i < 100; i++)
    {
        double x = rand() % SCR_WIDTH;
        double y = rand() % SCR_HEIGHT;

        points.push_back(x);
        points.push_back(y);
    }
}

void drawPoints()
{
    glPointSize(5.0f);

    glBegin(GL_POINTS);

    for (size_t i = 0; i < points.size(); i += 2)
    {
        double x = points[i];
        double y = points[i + 1];

        // Convertir de coordenadas de pantalla a OpenGL
        double nx = (x / SCR_WIDTH) * 2.0 - 1.0;
        double ny = 1.0 - (y / SCR_HEIGHT) * 2.0;

        glVertex2f(nx, ny);
    }

    glEnd();
}


void drawTriangles(const delaunator::Delaunator& d)
{
    glBegin(GL_LINES);

    for (size_t i = 0; i < d.triangles.size(); i += 3)
    {
        size_t i0 = d.triangles[i];
        size_t i1 = d.triangles[i + 1];
        size_t i2 = d.triangles[i + 2];
        cout << "Iteracion " << i << "\n";
        cout << i0 << " " << i1 << " " << i2 << endl;
        double x0 = points[i0 * 2];
        double y0 = points[i0 * 2 + 1];

        double x1 = points[i1 * 2];
        double y1 = points[i1 * 2 + 1];

        double x2 = points[i2 * 2];
        double y2 = points[i2 * 2 + 1];

        auto normalizeX = [](double x)
        {
            return (x / SCR_WIDTH) * 2.0 - 1.0;
        };

        auto normalizeY = [](double y)
        {
            return 1.0 - (y / SCR_HEIGHT) * 2.0;
        };

        // Línea 1
        glVertex2d(normalizeX(x0), normalizeY(y0));
        glVertex2d(normalizeX(x1), normalizeY(y1));

        // Línea 2
        glVertex2d(normalizeX(x1), normalizeY(y1));
        glVertex2d(normalizeX(x2), normalizeY(y2));

        // Línea 3
        glVertex2d(normalizeX(x2), normalizeY(y2));
        glVertex2d(normalizeX(x0), normalizeY(y0));
    }

    glEnd();
}


int main()
{
    // Inicializar GLFW
    glfwInit();

    glfwWindowHint(GLFW_CONTEXT_VERSION_MAJOR, 3);
    glfwWindowHint(GLFW_CONTEXT_VERSION_MINOR, 3);
    glfwWindowHint(GLFW_OPENGL_PROFILE, GLFW_OPENGL_COMPAT_PROFILE);

    // Crear ventana
    GLFWwindow* window = glfwCreateWindow(
        SCR_WIDTH,
        SCR_HEIGHT,
        "OpenGL Window",
        NULL,
        NULL
    );

    if (window == NULL)
    {
        std::cout << "Failed to create GLFW window\n";
        glfwTerminate();
        return 0;
    }

    glfwMakeContextCurrent(window);
    glfwSetFramebufferSizeCallback(window, framebuffer_size_callback);

    // Inicializar GLAD
    if (!gladLoadGLLoader((GLADloadproc)glfwGetProcAddress))
    {
        std::cout << "Failed to initialize GLAD\n";
        return 0;
    }
    // Loop principal
    generatePoints();
    delaunator::Delaunator d(points);
    while (!glfwWindowShouldClose(window))
    {
        processInput(window);

        // Color de fondo
        glClearColor(0.2f, 0.3f, 0.3f, 1.0f);
        glClear(GL_COLOR_BUFFER_BIT);
        drawPoints();
        drawTriangles(d);
        glfwSwapBuffers(window);
        glfwPollEvents();
    }

    glfwTerminate();
    return 1;
}

void processInput(GLFWwindow* window)
{
    if (glfwGetKey(window, GLFW_KEY_ESCAPE) == GLFW_PRESS)
    {
        glfwSetWindowShouldClose(window, true);
    }
}

void framebuffer_size_callback(GLFWwindow* window, int width, int height)
{
    glViewport(0, 0, width, height);
}