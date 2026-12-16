#pragma once

#include <cstdint>
#include <limits>
#include <optional>

namespace agents {

enum class Controller {
    Player,
    Agent
};

struct ControlPermit {
    Controller owner;
    std::uint64_t epoch;

    bool operator==(const ControlPermit&) const = default;
};

class ControlOwnership {
    private:
        ControlPermit current{Controller::Agent, 0};
        std::optional<Controller> pending;

    public:
        explicit ControlOwnership(Controller initial = Controller::Agent)
            : current{initial, 0} {}

        ControlPermit permit() const noexcept {
            return current;
        }

        bool allows(ControlPermit candidate) const noexcept {
            return candidate == current;
        }

        void request_handoff(Controller next) noexcept {
            pending = next;
        }

        bool apply_tick_boundary() noexcept {
            if (!pending) {
                return false;
            }
            const auto next = *pending;
            pending.reset();
            if (next == current.owner || current.epoch == std::numeric_limits<std::uint64_t>::max()) {
                return false;
            }
            // Эпоха относится только к новым командам, не к принятым заявкам корабля.
            current = {next, current.epoch + 1U};
            return true;
        }
};

}
