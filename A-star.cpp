//
// Created by ERIK RAMOS on 10/05/2026.
//
#include "includes/A-star.h"
#include <cmath>
#include <algorithm>

void AStar::initialize(int startNode, int endNode, const std::vector<std::vector<Edge>>& adj, const std::vector<double>& coords) {
    start_ = startNode;
    goal_ = endNode;
    adj_ptr_ = &adj;
    coords_ptr_ = &coords;
    initialized_ = true;

    // Limpiar el estado de cualquier búsqueda anterior
    std::priority_queue<NodeScore, std::vector<NodeScore>, std::greater<NodeScore>> emptyQueue;
    openSet_.swap(emptyQueue);
    cameFrom_.clear();
    gScore_.clear();
    fScore_.clear();

    // Configurar el nodo inicial
    gScore_[start_] = 0.0;
    fScore_[start_] = heuristic(start_, goal_, *coords_ptr_);
    openSet_.push({fScore_[start_], start_});
}

double AStar::heuristic(int a, int b, const std::vector<double>& coords) {
    double dx = coords[a * 2] - coords[b * 2];
    double dy = coords[a * 2 + 1] - coords[b * 2 + 1];
    return std::sqrt(dx * dx + dy * dy);
}

PathStepState AStar::step() {
    PathStepState resultState;
    resultState.done = false;
    resultState.success = false;
    resultState.currentNode = -1;

    // Si la cola está vacía o no se ha inicializado, ya terminamos
    if (!initialized_ || openSet_.empty()) {
        resultState.done = true;
        return resultState; // No hay camino posible
    }

    // 1. Sacar el nodo con mejor fScore de la cola de prioridad
    int currentNode = openSet_.top().second;
    openSet_.pop();

    resultState.currentNode = currentNode;

    // 2. ANIMACIÓN: Guardar la arista por la que llegamos (Para la línea Celeste)
    if (currentNode != start_) {
        auto it = cameFrom_.find(currentNode);
        if (it != cameFrom_.end()) {
            resultState.exploringEdge = {it->second, currentNode}; // (Padre, Hijo)
        }
    }

    // 3. ANIMACIÓN: Reconstruir el camino desde el inicio hasta el nodo actual (Para la línea Amarilla)
    std::vector<int> path;
    int tempNode = currentNode;
    path.push_back(tempNode);
    while (cameFrom_.count(tempNode)) {
        tempNode = cameFrom_[tempNode];
        path.push_back(tempNode);
    }
    std::reverse(path.begin(), path.end());
    resultState.currentPath = path; // Esta línea amarilla crecerá y se adaptará

    // 4. Comprobar si llegamos al objetivo
    if (currentNode == goal_) {
        resultState.done = true;
        resultState.success = true;
        return resultState; // Devolvemos el estado final exitoso
    }

    // 5. Explorar los vecinos del nodo actual
    for (const auto& edge : (*adj_ptr_)[currentNode]) {
        double tentative_gScore = gScore_[currentNode] + edge.weight;

        // Si encontramos un camino más corto hacia el vecino
        if (!gScore_.count(edge.to) || tentative_gScore < gScore_[edge.to]) {
            cameFrom_[edge.to] = currentNode;
            gScore_[edge.to] = tentative_gScore;
            fScore_[edge.to] = tentative_gScore + heuristic(edge.to, goal_, *coords_ptr_);

            // Añadir el vecino a la cola para explorarlo más adelante
            openSet_.push({fScore_[edge.to], edge.to});
        }
    }

    // Devolvemos cómo quedó todo en este paso para que OpenGL lo dibuje
    return resultState;
}