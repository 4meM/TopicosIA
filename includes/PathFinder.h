//
// Created by ERIK RAMOS on 10/05/2026.
//

#ifndef PATHFINDER_H
#define PATHFINDER_H

#include <vector>
#include <utility>
#include "Graph.h"

// Estructura que devuelven TODOS los algoritmos en cada paso
struct PathStepState {
    int currentNode = -1;
    std::pair<int, int> exploringEdge = {-1, -1};
    std::vector<int> currentPath;
    bool done = false;
    bool success = false;
};

class Pathfinder {
public:
    virtual ~Pathfinder() = default;

    // 1. Prepara las variables antes de empezar
    virtual void initialize(int startNode, int endNode,
                           const std::vector<std::vector<Edge>>& adj,
                           const std::vector<double>& coords) = 0;

    // 2. Ejecuta un solo ciclo del bucle (while) del algoritmo
    virtual PathStepState step() = 0;

    // 3. Avisa al main si está listo para ejecutarse
    virtual bool isInitialized() const = 0;
};
#endif //PATHFINDER_H
