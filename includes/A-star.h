//
// Created by ERIK RAMOS on 10/05/2026.
//

#ifndef A_STAR_H
#define A_STAR_H

#include "Pathfinder.h"
#include <queue>
#include <unordered_map>

class AStar : public Pathfinder {
public:
    void initialize(int startNode, int endNode,
                   const std::vector<std::vector<Edge>>& adj,
                   const std::vector<double>& coords) override;

    PathStepState step() override;

    bool isInitialized() const override { return initialized_; }

private:
    double heuristic(int a, int b, const std::vector<double>& coords);

    // Estado interno del algoritmo
    int start_ = -1, goal_ = -1;
    const std::vector<std::vector<Edge>>* adj_ptr_ = nullptr;
    const std::vector<double>* coords_ptr_ = nullptr;
    bool initialized_ = false;

    using NodeScore = std::pair<double, int>;
    std::priority_queue<NodeScore, std::vector<NodeScore>, std::greater<NodeScore>> openSet_;
    std::unordered_map<int, int> cameFrom_;
    std::unordered_map<int, double> gScore_;
    std::unordered_map<int, double> fScore_;
};

#endif //A_STAR_H
