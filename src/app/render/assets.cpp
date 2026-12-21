#include "app/application.hpp"
#include <array>
#include <random>

bool Application::load_texture(sf::Texture& texture, const std::string& name) {
    const std::array<std::filesystem::path, 4> paths{
        executable_directory / "assets" / name,
        executable_directory / ".." / "assets" / name,
        executable_directory / ".." / ".." / "assets" / name,
        std::filesystem::path("assets") / name
    };

    for (const std::filesystem::path& path : paths) {
        if (texture.loadFromFile(path.string())) {
            texture.setSmooth(true);
            return true;
        }
    }
    return false;
}

// Загружает шрифт и спрайты
void Application::load_assets() {
    const std::array<std::filesystem::path, 8> fonts{
        executable_directory / "assets" / "GolosText.ttf",
        executable_directory / ".." / "assets" / "GolosText.ttf",
        std::filesystem::path("assets") / "GolosText.ttf",
        executable_directory / "assets" / "DejaVuSans.ttf",
        std::filesystem::path("assets") / "DejaVuSans.ttf",
        "C:/Windows/Fonts/segoeui.ttf",
        "C:/Windows/Fonts/arial.ttf",
        "/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf"
    };
    // Сначала ищем шрифт проекта, затем системный
    for (const std::filesystem::path& path : fonts) {
        if (font.loadFromFile(path.string())) { font_loaded = true; break; }
    }

    // Загружаем спрайты с процедурным запасным вариантом
    interceptor_loaded = load_texture(interceptor_texture, "ship.png");
    cruiser_loaded = load_texture(cruiser_texture, "heavy_cruiser.png");
    battleship_loaded = load_texture(battleship_texture, "heavy_battleship.png");
    station_loaded = load_texture(station_texture, "station.png");
    trappist_station_loaded = load_texture(
        trappist_station_texture,
        "trappist_research_station.png"
    );
    andromeda_station_loaded = load_texture(
        andromeda_station_texture,
        "andromeda_bastion.png"
    );
    standard_missile_loaded = load_texture(standard_missile_texture, "standard_missile.png");
    homing_missile_loaded = load_texture(homing_missile_texture, "homing_missile.png");
    heavy_standard_missile_loaded = load_texture(
        heavy_standard_missile_texture,
        "heavy_standard_missile.png"
    );
    heavy_homing_missile_loaded = load_texture(
        heavy_homing_missile_texture,
        "heavy_homing_missile.png"
    );
}

// Создает постоянный фон из звезд
void Application::create_stars() {
    // Фиксированный seed сохраняет одинаковый фон
    std::mt19937 random(20260621);
    std::uniform_real_distribution<float> unit(0.0f, 1.0f);
    for (int i = 0; i < 260; ++i) stars.push_back({unit(random), unit(random), unit(random)});
}

// Создает частицы в точке события
