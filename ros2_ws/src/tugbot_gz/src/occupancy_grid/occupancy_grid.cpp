#include "occupancy_grid.hpp"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <limits>

OccupancyGrid::OccupancyGrid(std::size_t width, std::size_t height, double resolution) :
resolution_{resolution}, width_{width}, height_{height},
origin_x_{-resolution * width / 2.0}, origin_y_{-resolution * height / 2.0} {
    log_odds_.assign(width_ * height_, CellOccupancy{});
    observed_.resize(log_odds_.size(), false);
}

void OccupancyGrid::Clear() {
    std::fill(log_odds_.begin(), log_odds_.end(), CellOccupancy{});
    std::fill(observed_.begin(), observed_.end(), false);
}

void OccupancyGrid::Update(double x, double y, CellOccupancy log_odds_delta) {
    if (!std::isfinite(log_odds_delta)) {
        return;
    }

    if (const auto index = WorldToCell(x, y)) {
        UpdateCell(*index, log_odds_delta);
    }
}

void OccupancyGrid::UpdateCell(Index index, CellOccupancy log_odds_delta) {
    constexpr CellOccupancy log_odds_limit = 5.0;
    auto& log_odds = log_odds_[index];
    log_odds = std::clamp(log_odds + log_odds_delta, -log_odds_limit, log_odds_limit);
    observed_[index] = true;
}

void OccupancyGrid::UpdateScan(Point sensor, const std::vector<Return>& returns,
                               CellOccupancy hit_delta, CellOccupancy free_delta) {
    if (!std::isfinite(hit_delta) || !std::isfinite(free_delta)) {
        return;
    }

    std::vector<bool> free_cells(log_odds_.size(), false);
    std::vector<bool> hit_cells(log_odds_.size(), false);
    for (const auto& lidar_return : returns) {
        const auto endpoint = lidar_return.endpoint;
        const auto cell = WorldToCell(endpoint.x, endpoint.y);
        TraceFreeCells(sensor, endpoint, cell, free_cells);
        if (cell && lidar_return.hits_obstacle) {
            hit_cells[*cell] = true;
            UpdateCell(*cell, hit_delta);
        }
    }

    // Apply free evidence once per scan and let hits take precedence.
    for (Index cell = 0; cell < free_cells.size(); ++cell) {
        if (free_cells[cell] && !hit_cells[cell]) {
            UpdateCell(cell, free_delta);
        }
    }
}

void OccupancyGrid::TraceFreeCells(Point sensor, Point endpoint,
                                  std::optional<Index> endpoint_cell,
                                  std::vector<bool>& free_cells) const {
    const Point start{(sensor.x - origin_x_) / resolution_, (sensor.y - origin_y_) / resolution_};
    const Point direction{(endpoint.x - sensor.x) / resolution_,
                          (endpoint.y - sensor.y) / resolution_};
    if (!std::isfinite(start.x) || !std::isfinite(start.y) ||
        !std::isfinite(direction.x) || !std::isfinite(direction.y) ||
        (direction.x == 0.0 && direction.y == 0.0)) {
        return;
    }

    // Clip the segment parameter to the grid before stepping across cell boundaries.
    double entry = 0.0;
    double exit = 1.0;
    const auto clip_axis = [&](double position, double step, double extent) {
        if (step == 0.0) {
            return position >= 0.0 && position < extent;
        }
        const double lower_cross = -position / step;
        const double upper_cross = (extent - position) / step;
        entry = std::max(entry, std::min(lower_cross, upper_cross));
        exit = std::min(exit, std::max(lower_cross, upper_cross));
        return entry < exit;
    };
    if (!clip_axis(start.x, direction.x, width_) || !clip_axis(start.y, direction.y, height_)) {
        return;
    }

    const auto initial_cell = [](double position, double step, double extent) {
        position = std::clamp(position, 0.0, extent);
        if (step < 0.0) {
            position = std::nextafter(position, -std::numeric_limits<double>::infinity());
        }
        return static_cast<std::int64_t>(std::floor(position));
    };
    auto col = initial_cell(start.x + entry * direction.x, direction.x, width_);
    auto row = initial_cell(start.y + entry * direction.y, direction.y, height_);

    const auto crossing = [](double position, double step, std::int64_t cell) {
        if (step == 0.0) {
            return std::numeric_limits<double>::infinity();
        }
        const auto edge = (step > 0.0) ? cell + 1 : cell;
        return (edge - position) / step;
    };
    while (col >= 0 && row >= 0 &&
           static_cast<Index>(col) < width_ && static_cast<Index>(row) < height_) {
        const auto x_cross = crossing(start.x, direction.x, col);
        const auto y_cross = crossing(start.y, direction.y, row);
        const auto next = std::min({x_cross, y_cross, exit});
        const auto cell = static_cast<Index>(row) * width_ + static_cast<Index>(col);
        if (next > entry && cell != endpoint_cell) {
            free_cells[cell] = true;
        }
        if (next >= exit) {
            break;
        }
        if (x_cross <= y_cross) {
            col += direction.x > 0.0 ? 1 : -1;
        }
        if (y_cross <= x_cross) {
            row += direction.y > 0.0 ? 1 : -1;
        }
        entry = std::max(entry, next);
    }
}

auto OccupancyGrid::WorldToCell(double x, double y) const -> std::optional<Index> {
    const double col = std::floor((x - origin_x_) / resolution_);
    const double row = std::floor((y - origin_y_) / resolution_);
    if (!(col >= 0.0 && col < width_ && row >= 0.0 && row < height_)) {
        return std::nullopt;
    }

    return static_cast<Index>(row) * width_ + static_cast<Index>(col);
}

nav_msgs::msg::OccupancyGrid OccupancyGrid::ToRosMsg(const std_msgs::msg::Header& header) const {
    nav_msgs::msg::OccupancyGrid msg;
    msg.header = header;
    msg.info.width = static_cast<std::uint32_t>(width_);
    msg.info.height = static_cast<std::uint32_t>(height_);
    msg.info.resolution = static_cast<float>(resolution_);
    msg.info.origin.position.x = origin_x_;
    msg.info.origin.position.y = origin_y_;
    msg.info.origin.orientation.w = 1.0;

    constexpr std::int8_t unknown = -1;
    msg.data.resize(log_odds_.size(), unknown);
    for (Index index = 0; index < log_odds_.size(); ++index) {
        if (observed_[index]) {
            const auto probability = 1.0 / (1.0 + std::exp(-log_odds_[index]));
            msg.data[index] = static_cast<std::int8_t>(std::round(100.0 * probability));
        }
    }

    return msg;
}
