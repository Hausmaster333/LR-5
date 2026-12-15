#pragma once

namespace search {

template <class Transition, class Cost>
bool SearchResult<Transition, Cost>::is_found() const noexcept {
    return status == SearchStatus::Found;
}

} // namespace search
