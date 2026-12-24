namespace spatial {

template <class Visitor>
void KdTree::visit_aabb(Box box, Visitor&& visit) const {
    if (!valid_box(box)) throw std::invalid_argument("KD box");
    query(0, points.size(), false, box, visit);
}

template <class Visitor>
void KdTree::query(std::size_t lo, std::size_t hi, bool y, Box box, Visitor& visit) const {
    if (lo == hi) return;
    const auto mid = lo + (hi - lo) / 2;
    const auto item = points[mid];
    const auto split = axis(item.point, y);
    if (contains(box, item.point)) visit(item);
    if (axis(box.lo, y) <= split) query(lo, mid, !y, box, visit);
    if (axis(box.hi, y) >= split) query(mid + 1, hi, !y, box, visit);
}

} // namespace spatial
