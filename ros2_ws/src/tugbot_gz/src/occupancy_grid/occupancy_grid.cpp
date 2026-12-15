#include "occupancy_grid.hpp"


OccupancyGrid::OccupancyGrid(std::size_t width, std::size_t height, double resolution) :
width_{width}, height_{height}, resolution_{resolution} {
    grid_.resize(height_);
    for (auto& row : grid_) {
        row.assign(width_, CellOccupancy{});
    }
}

void OccupancyGrid::Update(double x, double y, CellOccupancy val) {
    cell_col = y / resolution_ - height_/2;
    cell_row = x / resolution_ - width_/2

    grid_[cell_col][cell_row] += val;
}

nav_msgs::msg::OccupancyGrid OccupancyGrid::ToRosMsg() {

}
