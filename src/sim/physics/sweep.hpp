#pragma once

#include <algorithm>
#include <cstddef>
#include <utility>

namespace sim {

// Интервалы временные. При вертикальном проходе меняем оси до сортировки.
// Равные границы упорядочиваем по ключу, чтобы выбор пар был воспроизводим.
inline void visit_sweep_pairs(auto& items, bool vertical, auto key, auto visit) {
    if (vertical) {
        for (auto& s : items) {
            std::swap(s.low.x, s.low.y);
            std::swap(s.high.x, s.high.y);
        }
    }
    std::sort(items.begin(), items.end(), [&](const auto& a, const auto& b) {
        return a.low.x != b.low.x ? a.low.x < b.low.x : key(a) < key(b);
    });
    for (std::size_t i = 0; i < items.size(); ++i) {
        const auto& a = items[i];
        for (std::size_t j = i + 1; j < items.size() && items[j].low.x <= a.high.x; ++j) {
            const auto& b = items[j];
            if (a.high.y < b.low.y || b.high.y < a.low.y) continue;
            visit(a, b);
        }
    }
}

} // namespace sim
