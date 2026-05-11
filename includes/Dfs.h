//
// Created by ERIK RAMOS on 10/05/2026.
//

#ifndef DFS_H
#define DFS_H
#include "Pathfinder.h"
#include <stack>
#include <unordered_map>
#include <unordered_set>

class DFS : public Pathfinder {
public:
    void initialize(int startNode, int endNode,
                   const std::vector<std::vector<Edge>>& adj,
                   const std::vector<double>& coords) override;
    PathStepState step() override;
    bool isInitialized() const override { return initialized_; }

private:
    int start_ = -1, goal_ = -1;
    const std::vector<std::vector<Edge>>* adj_ptr_ = nullptr;
    bool initialized_ = false;

    std::stack<int> stack_;
    std::unordered_map<int, int> cameFrom_;
    std::unordered_set<int> visited_;
};

#endif //DFS_H
