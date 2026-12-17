#include "room_layout.h"
#include <fstream>
#include <sstream>
#include <stdexcept>

RoomLayout::RoomLayout(const std::string &csv_path)
{
    std::ifstream file(csv_path);
    if (!file) throw std::runtime_error("RoomLayout: cannot open " + csv_path);

    std::string line;
    while (std::getline(file, line))
    {
        if (line.empty() || line[0] == '#' || line.rfind("id,", 0) == 0) continue;
        std::stringstream ss(line);
        std::string id, x, y, type;
        if (!std::getline(ss, id, ',') || !std::getline(ss, x, ',') || !std::getline(ss, y, ',') ||
            !std::getline(ss, type, ','))
            throw std::runtime_error("RoomLayout: bad line '" + line + "'");
        Corner c;
        c.p = Eigen::Vector2f(std::stof(x), std::stof(y));
        while (!type.empty() && (type.back() == '\r' || type.back() == ' ')) type.pop_back();
        c.convex = (type != "concave");
        corners_.push_back(c);
    }
    if (corners_.size() < 3) throw std::runtime_error("RoomLayout: fewer than 3 corners in " + csv_path);

    const size_t n = corners_.size();
    for (size_t i = 0; i < n; ++i)
    {
        const Eigen::Vector2f a = (corners_[(i + n - 1) % n].p - corners_[i].p).normalized();
        const Eigen::Vector2f b = (corners_[(i + 1) % n].p - corners_[i].p).normalized();
        corners_[i].bisector = (a + b).normalized();
    }
}

const std::vector<Corner> &RoomLayout::corners() const
{
    return corners_;
}

std::vector<LineSegment> RoomLayout::walls() const
{
    std::vector<LineSegment> walls;
    for (size_t i = 0; i < corners_.size(); ++i)
        walls.push_back({corners_[i].p, corners_[(i + 1) % corners_.size()].p, 0});
    return walls;
}

Eigen::AlignedBox2f RoomLayout::bounds() const
{
    Eigen::AlignedBox2f box;
    for (const auto &c : corners_) box.extend(c.p);
    return box;
}
