//
// Created by ERIK RAMOS on 10/05/2026.
//
#include "includes/DFS.h"
#include <algorithm>

void DFS::initialize(int startNode, int endNode, const std::vector<std::vector<Edge>>& adj, const std::vector<double>& coords) {
    start_ = startNode;
    goal_ = endNode;
    adj_ptr_ = &adj;
    initialized_ = true;

    std::stack<int> emptyStack;
    std::swap(stack_, emptyStack);
    cameFrom_.clear();
    visited_.clear();

    stack_.push(start_);
}

PathStepState DFS::step() {
    PathStepState result;
    result.done = false; result.success = false; result.currentNode = -1;

    if (!initialized_ || stack_.empty()) { result.done = true; return result; }

    int current = stack_.top();
    stack_.pop();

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
            cameFrom_[edge.to] = current;
            stack_.push(edge.to);
        }
    }
    return result;
}