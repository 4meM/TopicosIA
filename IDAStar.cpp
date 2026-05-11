//
// Created by ERIK RAMOS on 10/05/2026.
//
#include "includes/IDAStar.h"
#include <cmath>
#include <algorithm>

void IDAStar::initialize(int startNode, int endNode, const std::vector<std::vector<Edge>>& adj, const std::vector<double>& coords) {
    start_ = startNode; goal_ = endNode;
    adj_ptr_ = &adj; coords_ptr_ = &coords;
    initialized_ = true;

    threshold_ = heuristic(start_, goal_, *coords_ptr_);
    path_.assign(1, start_);
    pathDist_.assign(1, 0.0);
    pathEdges_.assign(1, 0);
    searching_ = true;
    nextThreshold_ = 9999999.0;
}

double IDAStar::heuristic(int a, int b, const std::vector<double>& coords) {
    double dx = coords[a * 2] - coords[b * 2];
    double dy = coords[a * 2 + 1] - coords[b * 2 + 1];
    return std::sqrt(dx * dx + dy * dy);
}

PathStepState IDAStar::step() {
    PathStepState result;
    result.done = false; result.success = false; result.currentNode = -1;

    if (!initialized_ || !searching_) { result.done = true; return result; }

    int current = path_.back();
    double g = pathDist_.back();
    double f = g + heuristic(current, goal_, *coords_ptr_);

    result.currentNode = current;
    result.currentPath = path_;
    if (path_.size() > 1) {
        result.exploringEdge = {path_[path_.size() - 2], current};
    }

    if (f > threshold_) {
        nextThreshold_ = std::min(nextThreshold_, f);
        path_.pop_back();
        pathDist_.pop_back();
        pathEdges_.pop_back();
        if (path_.empty()) {
            threshold_ = nextThreshold_;
            nextThreshold_ = 9999999.0;
            path_.push_back(start_);
            pathDist_.push_back(0.0);
            pathEdges_.push_back(0);
        }
        return result;
    }

    if (current == goal_) {
        result.done = true; result.success = true; searching_ = false;
        return result;
    }

    bool advanced = false;
    size_t& edgeIndex = pathEdges_.back();

    // Reanudar la exploración desde el último índice de vecino guardado
    while (edgeIndex < (*adj_ptr_)[current].size()) {
        const auto& edge = (*adj_ptr_)[current][edgeIndex];
        edgeIndex++;
        if (std::find(path_.begin(), path_.end(), edge.to) == path_.end()) {
            path_.push_back(edge.to);
            pathDist_.push_back(g + edge.weight);
            pathEdges_.push_back(0);
            advanced = true;
            break;
        }
    }

    if (!advanced) {
        path_.pop_back();
        pathDist_.pop_back();
        pathEdges_.pop_back();
        if (path_.empty()) {
            if (nextThreshold_ >= 9999999.0) {
                result.done = true; searching_ = false; return result;
            }
            threshold_ = nextThreshold_;
            nextThreshold_ = 9999999.0;
            path_.push_back(start_);
            pathDist_.push_back(0.0);
            pathEdges_.push_back(0);
        }
    }

    return result;
}