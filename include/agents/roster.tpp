#pragma once

namespace agents {

template <bool ReadOnly>
AgentView<ReadOnly>::operator AgentView<true>() const noexcept requires (!ReadOnly) {
    return {ship, role, scene, control, navigation, plan, retry, goal, last_plan_status, goal_status};
}

template <class Store>
AgentRoster<Store>::AgentRoster(Store storage) : store(std::move(storage)) {}

template <class Store>
void AgentRoster<Store>::erase_location(std::uint32_t actor, std::optional<std::uint32_t> scene) {
    if (!scene) return;
    const auto [first, last] = by_scene.equal_range(*scene);
    for (auto it = first; it != last; ++it) {
        if (it->second == actor) {
            by_scene.erase(it);
            return;
        }
    }
}

template <class Store>
std::optional<AgentRecord> AgentRoster<Store>::find(std::uint32_t actor) noexcept {
    if (!actors.contains(actor)) return std::nullopt;
    return store.find(actor);
}

template <class Store>
std::optional<AgentRead> AgentRoster<Store>::find(std::uint32_t actor) const noexcept {
    if (!actors.contains(actor)) return std::nullopt;
    return store.find(actor);
}

template <class Store>
bool AgentRoster<Store>::add(std::uint32_t actor, Role role, std::optional<std::uint32_t> scene) {
    if (actors.contains(actor) || !store.add(actor, role, scene)) return false;
    try {
        actors.insert(actor);
        if (scene) by_scene.emplace(*scene, actor);
    } catch (...) {
        actors.erase(actor);
        store.erase(actor);
        throw;
    }
    return true;
}

template <class Store>
bool AgentRoster<Store>::erase(std::uint32_t actor) {
    if (!actors.erase(actor)) return false;
    const auto record = store.find(actor);
    if (record) {
        erase_location(actor, record->scene);
        store.erase(actor);
    }
    return true;
}

template <class Store>
bool AgentRoster<Store>::enter_scene(std::uint32_t actor, std::optional<std::uint32_t> scene) {
    auto record = find(actor);
    if (!record) return false;
    if (record->scene == scene) return true;
    if (scene) by_scene.emplace(*scene, actor);
    erase_location(actor, record->scene);
    record->scene = scene;
    return true;
}

template <class Store>
std::vector<std::uint32_t> AgentRoster<Store>::in_scene(std::uint32_t scene) const {
    std::vector<std::uint32_t> result;
    const auto [first, last] = by_scene.equal_range(scene);
    for (auto it = first; it != last; ++it) {
        result.push_back(it->second);
    }
    std::sort(result.begin(), result.end());
    return result;
}

template <class Store>
bool AgentRoster<Store>::indexes_consistent() const {
    std::size_t placed = 0;
    for (const auto actor : actors) {
        const auto record = store.find(actor);
        if (!record) return false;
        if (record->scene) {
            const auto [first, last] = by_scene.equal_range(*record->scene);
            if (std::count_if(first, last, [actor](const auto& entry) {
                    return entry.second == actor;
                }) != 1) return false;
            ++placed;
        }
    }
    return placed == by_scene.size();
}

template <class Store>
std::vector<std::uint32_t> AgentRoster<Store>::ordered_ships() const {
    std::vector<std::uint32_t> result(actors.begin(), actors.end());
    std::ranges::sort(result);
    return result;
}

} // namespace agents
