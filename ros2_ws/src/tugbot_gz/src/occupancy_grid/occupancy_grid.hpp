#pragma once

#include <cstddef>
#include <optional>
#include <vector>

#include <nav_msgs/msg/occupancy_grid.hpp>
#include <std_msgs/msg/header.hpp>


class OccupancyGrid {
public:
    using Index = std::size_t;
    using CellOccupancy = double;
    using Grid = std::vector<CellOccupancy>;

    struct Point {
        double x;
        double y;
    };

    struct Return {
        Point endpoint;
        bool hits_obstacle;
    };

    OccupancyGrid(std::size_t width, std::size_t height, double resolution);

    void Clear();

    // Add a log-odds increment to the cell.
    void Update(double x, double y, CellOccupancy log_odds_delta);
    void UpdateScan(Point sensor, const std::vector<Return>& returns,
                    CellOccupancy hit_delta, CellOccupancy free_delta);

    nav_msgs::msg::OccupancyGrid ToRosMsg(
        const std_msgs::msg::Header& header = std_msgs::msg::Header{}) const;

private:
    std::optional<Index> WorldToCell(double x, double y) const;
    void UpdateCell(Index index, CellOccupancy log_odds_delta);
    void TraceFreeCells(Point sensor, Point endpoint, std::optional<Index> endpoint_cell,
                        std::vector<bool>& free_cells) const;

private:
    Grid log_odds_;
    std::vector<bool> observed_;

    double resolution_ = 0.0;
    std::size_t width_ = 0;
    std::size_t height_ = 0;

    double origin_x_ = 0.0;
    double origin_y_ = 0.0;
};

