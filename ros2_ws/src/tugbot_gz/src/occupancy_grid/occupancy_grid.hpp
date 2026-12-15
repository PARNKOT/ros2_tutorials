#pragma once

#include <vector>


class OccupancyGrid {
public:
    using CellOccupancy = double;
    using Grid = std::vector<std::vector<CellOccupancy>>;

    OccupancyGrid(std::size_t width, std::size_t height, double resolution);

    void Update(double x, double y, CellOccupancy val);

    nav_msgs::msg::OccupancyGrid ToRosMsg();

private:
    Grid grid_;

    double resolution_ = 0.0;
    std::size_t width_ = 0;
    std::size_t height_ = 0;
};

