//
// Created by ERIK RAMOS on 10/05/2026.
//
#include "includes/BFS.h"
#include <algorithm>

void BFS::initialize(int startNode, int endNode, const std::vector<std::vector<Edge>>& adj, const std::vector<double>& coords) {
    start_ = startNode;
    goal_ = endNode;
    adj_ptr_ = &adj;
    initialized_ = true;

    std::queue<int> emptyQueue;
    std::swap(queue_, emptyQueue);
    cameFrom_.clear();
    visited_.clear();

    queue_.push(start_);
    visited_.insert(start_);
}

PathStepState BFS::step() {
    PathStepState result;
    result.done = false; result.success = false; result.currentNode = -1;

    if (!initialized_ || queue_.empty()) { result.done = true; return result; }

    int current = queue_.front();
    queue_.pop();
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
            visited_.insert(edge.to);
            cameFrom_[edge.to] = current;
            queue_.push(edge.to);
        }
    }
    return result;
}