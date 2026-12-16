#pragma once

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <limits>
#include <map>
#include <stdexcept>
#include <tuple>
#include <unordered_map>
#include <utility>
#include <vector>

namespace spatial {

using Id = std::uint32_t;
struct Point { double x{}; double y{}; };
struct Item { Id id{}; Point point; };
struct Box { Point lo; Point hi; };

inline bool valid(Point point) {
    constexpr double extent = 1.0e12;
    return std::abs(point.x) <= extent && std::abs(point.y) <= extent;
}

inline double distance_squared(Point a, Point b) {
    const auto dx = a.x - b.x;
    const auto dy = a.y - b.y;
    return dx * dx + dy * dy;
}

inline bool contains(Box box, Point p) {
    return p.x >= box.lo.x && p.x <= box.hi.x && p.y >= box.lo.y && p.y <= box.hi.y;
}

inline bool valid_box(Box box) {
    return std::isfinite(box.lo.x) && std::isfinite(box.lo.y)
        && std::isfinite(box.hi.x) && std::isfinite(box.hi.y)
        && box.lo.x <= box.hi.x && box.lo.y <= box.hi.y;
}

inline Box radius_box(Point p, double radius) {
    if (!valid(p) || !(radius >= 0 && radius <= 2.0e12)) throw std::invalid_argument("spatial radius");
    return {{p.x - radius, p.y - radius}, {p.x + radius, p.y + radius}};
}

class SpatialHashGrid {
    private:
        struct Cell {
            std::int64_t x, y;
            bool operator==(const Cell&) const = default;
        };
        struct Hash {
            std::size_t operator()(Cell cell) const noexcept {
                const auto x = std::hash<std::int64_t>{}(cell.x);
                const auto y = std::hash<std::int64_t>{}(cell.y);
                return x ^ (y + std::size_t{0x9e3779b9} + (x << 6) + (x >> 2));
            }
        };
        double width;
        std::unordered_map<Cell, std::map<Id, Point>, Hash> buckets;
        std::map<Id, Cell> locations;

        Cell cell(Point p) const {
            return {static_cast<std::int64_t>(std::floor(p.x / width)),
                static_cast<std::int64_t>(std::floor(p.y / width))};
        }
        void erase_in(Cell address, Id id) {
            auto at = buckets.find(address);
            at->second.erase(id);
            if (at->second.empty()) buckets.erase(at);
        }

    public:
        explicit SpatialHashGrid(double cell_size) : width(cell_size) {
            if (!(width >= 1.0e-6 && width <= 1.0e12)) throw std::invalid_argument("grid cell size");
        }

        void upsert(Id id, Point p) {
            if (!valid(p)) throw std::invalid_argument("grid point");
            const auto address = cell(p);
            auto old = locations.find(id);
            if (old != locations.end() && old->second == address) {
                buckets.at(address).at(id) = p;
                return;
            }
            try {
                buckets[address].emplace(id, p);
                if (old == locations.end()) locations.emplace(id, address);
            } catch (...) {
                if (buckets.contains(address)) erase_in(address, id);
                throw;
            }
            if (old != locations.end()) {
                erase_in(old->second, id);
                old->second = address;
            }
        }

        bool erase(Id id) {
            const auto old = locations.find(id);
            if (old == locations.end()) return false;
            erase_in(old->second, id);
            locations.erase(old);
            return true;
        }

        std::vector<Item> query_aabb(Box box) const {
            if (!valid_box(box)) throw std::invalid_argument("grid box");
            const auto lo = cell({std::clamp(box.lo.x, -1.0e12, 1.0e12),
                std::clamp(box.lo.y, -1.0e12, 1.0e12)});
            const auto hi = cell({std::clamp(box.hi.x, -1.0e12, 1.0e12),
                std::clamp(box.hi.y, -1.0e12, 1.0e12)});
            std::vector<Item> result;
            const auto collect = [&](const auto& bucket) {
                for (const auto& [id, point] : bucket)
                    if (contains(box, point)) result.push_back({id, point});
            };
            const auto cells = (static_cast<long double>(hi.x) - lo.x + 1)
                * (static_cast<long double>(hi.y) - lo.y + 1);
            if (cells > static_cast<long double>(buckets.size())) {
                for (const auto& [address, bucket] : buckets) {
                    if (address.x >= lo.x && address.x <= hi.x && address.y >= lo.y && address.y <= hi.y)
                        collect(bucket);
                }
            } else {
                for (auto y = lo.y; y <= hi.y; ++y)
                    for (auto x = lo.x; x <= hi.x; ++x)
                        if (const auto at = buckets.find({x, y}); at != buckets.end()) collect(at->second);
            }
            std::ranges::sort(result, {}, &Item::id);
            return result;
        }

        std::vector<Item> query_radius(Point center, double radius) const {
            auto result = query_aabb(radius_box(center, radius));
            std::erase_if(result, [&](Item i) { return distance_squared(center, i.point) > radius * radius; });
            return result;
        }
};

class KdTree {
    private:
        std::vector<Item> points;

        static double axis(Point point, bool y) { return y ? point.y : point.x; }
        void build(std::size_t lo, std::size_t hi, bool y) {
            if (hi - lo < 2) return;
            const auto mid = lo + (hi - lo) / 2;
            std::nth_element(points.begin() + lo, points.begin() + mid, points.begin() + hi,
                [=](Item a, Item b) {
                    return std::pair{axis(a.point, y), a.id} < std::pair{axis(b.point, y), b.id};
                });
            build(lo, mid, !y);
            build(mid + 1, hi, !y);
        }

        void query(std::size_t lo, std::size_t hi, bool y, Box box, std::vector<Item>& result) const {
            if (lo == hi) return;
            const auto mid = lo + (hi - lo) / 2;
            const auto item = points[mid];
            const auto split = axis(item.point, y);
            if (contains(box, item.point)) result.push_back(item);
            if (axis(box.lo, y) <= split) query(lo, mid, !y, box, result);
            if (axis(box.hi, y) >= split) query(mid + 1, hi, !y, box, result);
        }

        void nearest_at(std::size_t lo, std::size_t hi, bool y, Point p,
            std::size_t k, std::vector<std::pair<double, Id>>& heap) const {
            if (lo == hi) return;
            const auto mid = lo + (hi - lo) / 2;
            const auto item = points[mid];
            const auto delta = axis(p, y) - axis(item.point, y);
            const auto candidate = std::pair{distance_squared(p, item.point), item.id};
            if (heap.size() < k) {
                heap.push_back(candidate);
                std::push_heap(heap.begin(), heap.end());
            } else if (candidate < heap.front()) {
                std::pop_heap(heap.begin(), heap.end());
                heap.back() = candidate;
                std::push_heap(heap.begin(), heap.end());
            }
            if (delta <= 0) {
                nearest_at(lo, mid, !y, p, k, heap);
                if (heap.size() < k || delta * delta <= heap.front().first) nearest_at(mid + 1, hi, !y, p, k, heap);
            } else {
                nearest_at(mid + 1, hi, !y, p, k, heap);
                if (heap.size() < k || delta * delta <= heap.front().first) nearest_at(lo, mid, !y, p, k, heap);
            }
        }

    public:
        explicit KdTree(std::vector<Item> items) : points(std::move(items)) {
            std::ranges::sort(points, {}, &Item::id);
            for (std::size_t i = 0; i < points.size(); ++i) {
                if (!valid(points[i].point) || (i && points[i - 1].id == points[i].id))
                    throw std::invalid_argument("KD point or repeated ID");
            }
            build(0, points.size(), false);
        }

        std::vector<Item> query_aabb(Box box) const {
            if (!valid_box(box)) throw std::invalid_argument("KD box");
            std::vector<Item> result;
            query(0, points.size(), false, box, result);
            std::ranges::sort(result, {}, &Item::id);
            return result;
        }

        std::vector<Item> query_radius(Point p, double radius) const {
            const auto box = radius_box(p, radius);
            std::vector<Item> result;
            query(0, points.size(), false, box, result);
            std::erase_if(result, [&](Item i) { return distance_squared(i.point, p) > radius * radius; });
            std::ranges::sort(result, {}, &Item::id);
            return result;
        }

        std::vector<Id> nearest(Point p, std::size_t k) const {
            if (!valid(p)) throw std::invalid_argument("KD point");
            std::vector<std::pair<double, Id>> heap;
            if (k == 0) return {};
            heap.reserve(std::min(k, points.size()));
            nearest_at(0, points.size(), false, p, k, heap);
            std::ranges::sort(heap);
            std::vector<Id> result;
            for (const auto& [distance, id] : heap) result.push_back(id);
            return result;
        }
};

} // namespace spatial
