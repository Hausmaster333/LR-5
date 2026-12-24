#pragma once

#include "app/presentation_profile.hpp"
#include "sim/world/frontier.hpp"

#include <memory>
#include <stdexcept>
#include <utility>

namespace app {

class GameSession {
    private:
        std::unique_ptr<sim::Frontier> generated;
        std::unique_ptr<sim::Simulation> scenario;
        std::unique_ptr<sim::AgentSimulation> controller;

    public:
        GameSession(const PresentationProfile& profile, std::unique_ptr<sim::Frontier> initial)
            : generated(std::move(initial)) {
            if (!generated) {
                if (!profile.build_world) throw std::invalid_argument("missing world source");
                scenario = std::make_unique<sim::Simulation>(profile.build_world(), 42);
            }
        }

        GameSession(const GameSession&) = delete;
        GameSession& operator=(const GameSession&) = delete;

        sim::Frontier* frontier() const noexcept { return generated.get(); }
        sim::Simulation& world() noexcept { return generated ? generated->world() : *scenario; }
        sim::AgentSimulation* agents() const noexcept {
            return generated ? &generated->civilians() : controller.get();
        }

        void attach(std::unique_ptr<sim::AgentSimulation> value) {
            if (generated || controller || !value) throw std::logic_error("invalid scenario controller");
            controller = std::move(value);
        }

        void step(const sim::ControlState& controls) {
            if (generated) {
                generated->step(controls);
                return;
            }
            if (controller) controller->tick(scenario->tick());
            scenario->step(sim::constants::fixed_time_step, controls);
        }
};

} // namespace app
