#include "app/application.hpp"
#include <array>
#include <random>

bool Application::load_texture(sf::Texture& texture, const std::string& name) {
    if (!texture.loadFromFile((executable_directory / "assets" / name).string())) return false;
    texture.setSmooth(true);
    return true;
}

// Загружает шрифт и спрайты
void Application::load_assets() {
    const std::array<std::filesystem::path, 4> fonts{
        executable_directory / "assets" / "GolosText.ttf",
        "C:/Windows/Fonts/segoeui.ttf",
        "C:/Windows/Fonts/arial.ttf",
        "/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf"
    };
    // Сначала ищем шрифт проекта, затем системный
    for (const std::filesystem::path& path : fonts) {
        if (font.loadFromFile(path.string())) { font_loaded = true; break; }
    }

    // Загружаем спрайты с процедурным запасным вариантом
    hull_loaded = load_texture(hull_texture, "ship.png");
    if (hull_loaded) hull_texture.generateMipmap();
    station_loaded = load_texture(station_texture, "station.png");
    standard_missile_loaded = load_texture(standard_missile_texture, "standard_missile.png");
    homing_missile_loaded = load_texture(homing_missile_texture, "homing_missile.png");
}

// Создает постоянный фон из звезд
void Application::create_stars() {
    // Фиксированный seed сохраняет одинаковый фон
    std::mt19937 random(20260621);
    std::uniform_real_distribution<float> unit(0.0f, 1.0f);
    for (int i = 0; i < 260; ++i) stars.push_back({unit(random), unit(random), unit(random)});
}

// Создает частицы в точке события
