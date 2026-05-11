//
// Created by ERIK RAMOS on 10/05/2026.
//

#ifndef IDASTAR_H
#define IDASTAR_H


#include "Pathfinder.h"
#include <cstddef>
#include <vector>

class IDAStar : public Pathfinder {
public:
    void initialize(int startNode, int endNode,
                   const std::vector<std::vector<Edge>>& adj,
                   const std::vector<double>& coords) override;
    PathStepState step() override;
    bool isInitialized() const override { return initialized_; }

private:
    double heuristic(int a, int b, const std::vector<double>& coords);

    int start_ = -1, goal_ = -1;
    const std::vector<std::vector<Edge>>* adj_ptr_ = nullptr;
    const std::vector<double>* coords_ptr_ = nullptr;
    bool initialized_ = false;

    double threshold_ = 0.0;
    double nextThreshold_ = 0.0;
    std::vector<int> path_;
    std::vector<double> pathDist_;
    std::vector<size_t> pathEdges_;
    bool searching_ = false;
};


#endif //IDASTAR_H
