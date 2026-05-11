//
// Created by ERIK RAMOS on 10/05/2026.
//
#include "includes/Dijkstra.h"
#include <algorithm>

void Dijkstra::initialize(int startNode, int endNode, const std::vector<std::vector<Edge>>& adj, const std::vector<double>& coords) {
    start_ = startNode; goal_ = endNode;
    adj_ptr_ = &adj;
    initialized_ = true;

    std::priority_queue<NodeScore, std::vector<NodeScore>, std::greater<NodeScore>> emptyQueue;
    std::swap(pq_, emptyQueue);
    cameFrom_.clear();
    gScore_.clear();

    gScore_[start_] = 0.0;
    pq_.push({0.0, start_});
}

PathStepState Dijkstra::step() {
    PathStepState result;
    result.done = false; result.success = false; result.currentNode = -1;

    if (!initialized_ || pq_.empty()) { result.done = true; return result; }

    int current = pq_.top().second; pq_.pop();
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
        double tentative_gScore = gScore_[current] + edge.weight;
        if (!gScore_.count(edge.to) || tentative_gScore < gScore_[edge.to]) {
            cameFrom_[edge.to] = current;
            gScore_[edge.to] = tentative_gScore;
            pq_.push({tentative_gScore, edge.to});
        }
    }
    return result;
}