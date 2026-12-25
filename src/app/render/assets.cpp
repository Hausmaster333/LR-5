#include "app/application.hpp"
#include <array>
#include <algorithm>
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
    if (station_loaded) station_texture.generateMipmap();
    for (const std::string name : {"stellar_gate", "galactic_gate", "local_beacon", "stellar_beacon",
                                   "ore", "ice", "mining_complex", "cargo_terminal", "research_station", "fuel_station"}) {
        sf::Image image;
        if (!image.loadFromFile((executable_directory / "assets" / (name + ".png")).string())) continue;
        // Диаметр относится к модели. Не включаем в него поля прозрачного холста.
        const auto size = image.getSize();
        unsigned left = size.x, top = size.y, right = 0, bottom = 0;
        const auto* pixels = image.getPixelsPtr();
        for (unsigned y = 0; y < size.y; ++y) {
            for (unsigned x = 0; x < size.x; ++x) {
                if (pixels[4 * (y * size.x + x) + 3] < 48) continue;
                left = std::min(left, x);
                right = std::max(right, x);
                top = std::min(top, y);
                bottom = std::max(bottom, y);
            }
        }
        if (right <= left || bottom <= top) continue;
        auto& texture = object_textures[name];
        if (!texture.loadFromImage(image, sf::IntRect(left, top, right - left + 1, bottom - top + 1))) {
            object_textures.erase(name);
            continue;
        }
        texture.setSmooth(true);
        texture.generateMipmap();
    }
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
