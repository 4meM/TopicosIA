//
// Created by ERIK RAMOS on 10/05/2026.
//
#include "includes/HillClimbing.h"
#include <cmath>
#include <algorithm>

void HillClimbing::initialize(int startNode, int endNode, const std::vector<std::vector<Edge>>& adj, const std::vector<double>& coords) {
    start_ = startNode; goal_ = endNode;
    adj_ptr_ = &adj; coords_ptr_ = &coords;
    initialized_ = true;

    currentNode_ = start_;
    cameFrom_.clear();
    visited_.clear();
    visited_.insert(start_);
}

double HillClimbing::heuristic(int a, int b, const std::vector<double>& coords) {
    double dx = coords[a * 2] - coords[b * 2];
    double dy = coords[a * 2 + 1] - coords[b * 2 + 1];
    return std::sqrt(dx * dx + dy * dy);
}

PathStepState HillClimbing::step() {
    PathStepState result;
    result.done = false; result.success = false; result.currentNode = currentNode_;

    if (!initialized_ || currentNode_ == -1) { result.done = true; return result; }

    if (currentNode_ != start_ && cameFrom_.count(currentNode_)) {
        result.exploringEdge = {cameFrom_[currentNode_], currentNode_};
    }

    std::vector<int> path;
    int tempNode = currentNode_;
    path.push_back(tempNode);
    while (cameFrom_.count(tempNode)) {
        tempNode = cameFrom_[tempNode];
        path.push_back(tempNode);
    }
    std::reverse(path.begin(), path.end());
    result.currentPath = path;

    if (currentNode_ == goal_) { result.done = true; result.success = true; return result; }

    int bestNeighbor = -1;
    double bestHeuristic = heuristic(currentNode_, goal_, *coords_ptr_);

    for (const auto& edge : (*adj_ptr_)[currentNode_]) {
        if (visited_.find(edge.to) == visited_.end()) {
            double h = heuristic(edge.to, goal_, *coords_ptr_);
            if (h < bestHeuristic) {
                bestHeuristic = h;
                bestNeighbor = edge.to;
            }
        }
    }

    if (bestNeighbor != -1) {
        cameFrom_[bestNeighbor] = currentNode_;
        visited_.insert(bestNeighbor);
        currentNode_ = bestNeighbor;
    } else {
        result.done = true;
        currentNode_ = -1;
    }

    return result;
}