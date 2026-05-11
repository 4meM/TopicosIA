//
// Created by ERIK RAMOS on 10/05/2026.
//
#include "includes/GreedyBFS.h"
#include <cmath>
#include <algorithm>

void GreedyBFS::initialize(int startNode, int endNode, const std::vector<std::vector<Edge>>& adj, const std::vector<double>& coords) {
    start_ = startNode; goal_ = endNode;
    adj_ptr_ = &adj; coords_ptr_ = &coords;
    initialized_ = true;

    std::priority_queue<NodeScore, std::vector<NodeScore>, std::greater<NodeScore>> emptyQueue;
    std::swap(pq_, emptyQueue);
    cameFrom_.clear();
    visited_.clear();

    pq_.push({heuristic(start_, goal_, *coords_ptr_), start_});
}

double GreedyBFS::heuristic(int a, int b, const std::vector<double>& coords) {
    double dx = coords[a * 2] - coords[b * 2];
    double dy = coords[a * 2 + 1] - coords[b * 2 + 1];
    return std::sqrt(dx * dx + dy * dy);
}

PathStepState GreedyBFS::step() {
    PathStepState result;
    result.done = false; result.success = false; result.currentNode = -1;

    if (!initialized_ || pq_.empty()) { result.done = true; return result; }

    int current = pq_.top().second;
    pq_.pop();

    if (visited_.find(current) != visited_.end()) return result;
    visited_.insert(current);
    result.currentNode = current;

    if (current != start_ && cameFrom_.count(current)) {
        result.exploringEdge = {cameFrom_[current], current};
    }

    std::vector<int> path;
    int tempNode = current;
    path.push_back(tempNode);
    while (cameFrom_.count(tempNode)) {
        tempNode = cameFrom_[tempNode];
        path.push_back(tempNode);
    }
    std::reverse(path.begin(), path.end());
    result.currentPath = path;

    if (current == goal_) { result.done = true; result.success = true; return result; }

    for (const auto& edge : (*adj_ptr_)[current]) {
        if (visited_.find(edge.to) == visited_.end()) {
            if (cameFrom_.find(edge.to) == cameFrom_.end()) { // Evitar sobrescribir caminos previos inmediatos
                cameFrom_[edge.to] = current;
                pq_.push({heuristic(edge.to, goal_, *coords_ptr_), edge.to});
            }
        }
    }
    return result;
}