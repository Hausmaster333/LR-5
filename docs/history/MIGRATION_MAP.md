# Карта переноса и проверка полноты

[Оглавление](../README.md) · [Архив оригиналов](ARCHIVE.md) · [Машиночитаемый manifest](migration_manifest.json) · [Скрипт проверки](verify_migration.py)

Каждый блок исходного текста перенесён дословно, включая Markdown, код, таблицы и схемы. Метки `NEXUS_SOURCE_BEGIN/END` ограничивают точные байты исходного блока; добавленные заголовки и ссылки находятся вне них. Номера исходных разделов сохранены. Для старых текстовых ссылок вида `§5.1.1` используйте эту карту. Оглавление старого документа сохранено отдельно как архивный текст.

## NEXUS_Technical_Design_v0.7.md

Строк: 1615; SHA-256: `3652aefe74be4edc41cec3afed5aeafd6fd6bf0dab9dda2296d93646446bb745`.

| Строки | Исходный раздел | Назначение |
|---|---|---|
| 1–45 | История версий и исходные оговорки | [history/CHANGELOG.md](../history/CHANGELOG.md#t-0001-0045) |
| 46–77 | Исходное оглавление (архивная навигация) | [history/LEGACY_TOC.md](../history/LEGACY_TOC.md#t-0046-0077) |
| 78–116 | 1. Концепция и цели | [PROJECT_SCOPE.md](../PROJECT_SCOPE.md#t-0078-0116) |
| 117–151 | 2. Состояние LR-5 и стратегия миграции | [planning/MIGRATION_LR5.md](../planning/MIGRATION_LR5.md#t-0117-0151) |
| 152–207 | 3. Архитектура движка | [TECHNICAL_DESIGN.md](../TECHNICAL_DESIGN.md#t-0152-0207) |
| 208–256 | 4. Модель Вселенной и координаты | [architecture/WORLD_STATE.md](../architecture/WORLD_STATE.md#t-0208-0256) |
| 257–279 | 5, 5.1. Сущности и DOD | [architecture/WORLD_STATE.md](../architecture/WORLD_STATE.md#t-0257-0279) |
| 280–401 | 5.1.1. ECS Core (все шесть подразделов) | [architecture/ECS.md](../architecture/ECS.md#t-0280-0401) |
| 402–420 | 5.2. Обязательные индексы и структуры данных | [algorithms/DATA_STRUCTURES.md](../algorithms/DATA_STRUCTURES.md#t-0402-0420) |
| 421–434 | 5.3. Внешние ID и производные индексы | [architecture/WORLD_STATE.md](../architecture/WORLD_STATE.md#t-0421-0434) |
| 435–459 | 5.4. Пространственные индексы | [algorithms/SPATIAL_SEARCH.md](../algorithms/SPATIAL_SEARCH.md#t-0435-0459) |
| 460–488 | 5.5. Собственные структуры и эталоны | [algorithms/DATA_STRUCTURES.md](../algorithms/DATA_STRUCTURES.md#t-0460-0488) |
| 489–515 | 6. Физическая модель | [domain/ENVIRONMENT.md](../domain/ENVIRONMENT.md#t-0489-0515) |
| 516–604 | 7. Навигационный граф | [algorithms/GRAPH_CORE.md](../algorithms/GRAPH_CORE.md#t-0516-0604) |
| 605–656 | 8. Способы перемещения и свободный варп | [domain/TRAVEL.md](../domain/TRAVEL.md#t-0605-0656) |
| 657–728 | 9. Стоимость маршрутов и риск | [algorithms/NAVIGATION.md](../algorithms/NAVIGATION.md#t-0657-0728) |
| 729–776 | 10, 10.1–10.2. Алгоритмы и абстрактный интерфейс | [algorithms/GRAPH_CORE.md](../algorithms/GRAPH_CORE.md#t-0729-0776) |
| 777–794 | 10.3–10.4. A* и трассировка | [algorithms/NAVIGATION.md](../algorithms/NAVIGATION.md#t-0777-0794) |
| 795–827 | 11. Иерархическая навигация | [algorithms/NAVIGATION.md](../algorithms/NAVIGATION.md#t-0795-0827) |
| 828–851 | 12. Динамический граф и перепланирование | [algorithms/NAVIGATION.md](../algorithms/NAVIGATION.md#t-0828-0851) |
| 852–920 | 13. Исполнение маршрутов и варп | [domain/TRAVEL.md](../domain/TRAVEL.md#t-0852-0920) |
| 921–948 | 14. Генерация Вселенной | [algorithms/WORLD_GENERATION.md](../algorithms/WORLD_GENERATION.md#t-0921-0948) |
| 949–975 | 15, 15.1. Общие команды игрока и ИИ | [architecture/COMMANDS_AND_EVENTS.md](../architecture/COMMANDS_AND_EVENTS.md#t-0949-0975) |
| 976–981 | 15.2. Корабли и модули | [domain/SPACECRAFT.md](../domain/SPACECRAFT.md#t-0976-0981) |
| 982–987 | 15.3. Станции и игровые взаимодействия | [domain/STATIONS.md](../domain/STATIONS.md#t-0982-0987) |
| 988–1007 | 16, 16.1. Уровни принятия решений | [architecture/AGENTS.md](../architecture/AGENTS.md#t-0988-1007) |
| 1008–1013 | 16.2. Иерархия потребностей и Utility AI | [algorithms/UTILITY_AI.md](../algorithms/UTILITY_AI.md#t-1008-1013) |
| 1014–1030 | 16.3. FSM для исполнения действий | [architecture/AGENTS.md](../architecture/AGENTS.md#t-1014-1030) |
| 1031–1058 | 16.4. GOAP | [algorithms/GOAP.md](../algorithms/GOAP.md#t-1031-1058) |
| 1059–1068 | 16.5. Аудит стыков подсистем — предложения | [architecture/AGENTS.md](../architecture/AGENTS.md#t-1059-1068) |
| 1069–1131 | 17. Фракции, территория и безопасность | [domain/FACTIONS.md](../domain/FACTIONS.md#t-1069-1131) |
| 1132–1169 | 18. Экономика и логистика | [domain/RESOURCES.md](../domain/RESOURCES.md#t-1132-1169) |
| 1170–1175 | 19, 19.1. Время и Simulation Clock | [architecture/SIMULATION_LOOP.md](../architecture/SIMULATION_LOOP.md#t-1170-1175) |
| 1176–1197 | 19.2. Simulation LOD | [architecture/SIMULATION_LOD.md](../architecture/SIMULATION_LOD.md#t-1176-1197) |
| 1198–1210 | 19.3. Планировщик событий | [architecture/COMMANDS_AND_EVENTS.md](../architecture/COMMANDS_AND_EVENTS.md#t-1198-1210) |
| 1211–1227 | 19.4. Порядок выполнения шага | [architecture/SIMULATION_LOOP.md](../architecture/SIMULATION_LOOP.md#t-1211-1227) |
| 1228–1269 | 20. Контент, сохранения и воспроизводимость | [architecture/DATA_AND_PERSISTENCE.md](../architecture/DATA_AND_PERSISTENCE.md#t-1228-1269) |
| 1270–1328 | 21. Интерфейс и наблюдение за алгоритмами | [architecture/INTERFACE.md](../architecture/INTERFACE.md#t-1270-1328) |
| 1329–1398 | 22. Структура репозитория и зависимости | [TECHNICAL_DESIGN.md](../TECHNICAL_DESIGN.md#t-1329-1398) |
| 1399–1431 | 23, 23.1. Проверки и контрпримеры | [research/TESTING.md](../research/TESTING.md#t-1399-1431) |
| 1432–1473 | 23.2–23.4. Эксперименты, методика, матрица | [research/BENCHMARKS.md](../research/BENCHMARKS.md#t-1432-1473) |
| 1474–1515 | 24. План разработки и критерии готовности | [planning/ROADMAP.md](../planning/ROADMAP.md#t-1474-1515) |
| 1516–1539 | 25. Сценарий демонстрации | [planning/DEMONSTRATION.md](../planning/DEMONSTRATION.md#t-1516-1539) |
| 1540–1573 | 26, 26.1. Реестр ADR | [adr/INDEX.md](../adr/INDEX.md#t-1540-1573) |
| 1574–1590 | 26.2. Открытые вопросы механик | [planning/OPEN_QUESTIONS.md](../planning/OPEN_QUESTIONS.md#t-1574-1590) |
| 1591–1608 | 27. Материалы для изучения | [research/REFERENCES.md](../research/REFERENCES.md#t-1591-1608) |
| 1609–1615 | Формулировка для преподавателя | [PROJECT_SCOPE.md](../PROJECT_SCOPE.md#t-1609-1615) |

## NEXUS_Domain_Simulation_Design_v0.6.md

Строк: 382; SHA-256: `e7503eff933fc6b4cafc95ed052c73fb003fa3b88660312961df3380b3ac4752`.

| Строки | Исходный раздел | Назначение |
|---|---|---|
| 1–6 | Вводные сведения Domain Design | [history/CHANGELOG.md](../history/CHANGELOG.md#d-0001-0006) |
| 7–38 | 0. DOM-001–019 и уточнение ECS | [adr/DOMAIN_DECISIONS.md](../adr/DOMAIN_DECISIONS.md#d-0007-0038) |
| 39–56 | 1. Принципы мира и три режима | [DOMAIN_DESIGN.md](../DOMAIN_DESIGN.md#d-0039-0056) |
| 57–87 | 2. Сущности и пространственная структура | [architecture/WORLD_STATE.md](../architecture/WORLD_STATE.md#d-0057-0087) |
| 88–142 | 3. Корабли: каталог, модули, состояния | [domain/SPACECRAFT.md](../domain/SPACECRAFT.md#d-0088-0142) |
| 143–178 | 4. Станции, стыковка и сервис | [domain/STATIONS.md](../domain/STATIONS.md#d-0143-0178) |
| 179–191 | 5. Природная среда | [domain/ENVIRONMENT.md](../domain/ENVIRONMENT.md#d-0179-0191) |
| 192–234 | 6. Перемещения, ресурсы, риск, выполнение | [domain/TRAVEL.md](../domain/TRAVEL.md#d-0192-0234) |
| 235–265 | 7. Взаимодействие корабля со средой | [domain/INTERACTIONS.md](../domain/INTERACTIONS.md#d-0235-0265) |
| 266–271 | 8. Восприятие и игровой конфликт | [domain/INTERACTIONS.md](../domain/INTERACTIONS.md#d-0266-0271) |
| 272–285 | 9. Роли и базовая логика агентов | [architecture/AGENTS.md](../architecture/AGENTS.md#d-0272-0285) |
| 286–299 | 9.1. Пирамида потребностей и самосохранение | [algorithms/UTILITY_AI.md](../algorithms/UTILITY_AI.md#d-0286-0299) |
| 300–305 | 9.2. Планирование и исполнение | [algorithms/GOAP.md](../algorithms/GOAP.md#d-0300-0305) |
| 306–311 | 10. Фракции | [domain/FACTIONS.md](../domain/FACTIONS.md#d-0306-0311) |
| 312–322 | 11. Ресурсы и минимальная логистика | [domain/RESOURCES.md](../domain/RESOURCES.md#d-0312-0322) |
| 323–332 | 12. Уровни симуляции и события | [architecture/SIMULATION_LOD.md](../architecture/SIMULATION_LOD.md#d-0323-0332) |
| 333–342 | 13. Генерация мира | [algorithms/WORLD_GENERATION.md](../algorithms/WORLD_GENERATION.md#d-0333-0342) |
| 343–346 | 13.1. Связь объектов с ECS и жизненным циклом | [architecture/WORLD_STATE.md](../architecture/WORLD_STATE.md#d-0343-0346) |
| 347–361 | 14. Сквозные сценарии приёмки | [research/TESTING.md](../research/TESTING.md#d-0347-0361) |
| 362–365 | 15. Связь с технической и исследовательской частью | [DOMAIN_DESIGN.md](../DOMAIN_DESIGN.md#d-0362-0365) |
| 366–382 | 16. Следующие решения для согласования | [planning/OPEN_QUESTIONS.md](../planning/OPEN_QUESTIONS.md#d-0366-0382) |

## Как проверить

Из `docs/` выполните `python3 history/verify_migration.py`. Скрипт проверяет контрольные суммы архивов, диапазоны, точность каждого блока и полное восстановление обоих исходных документов; PDF сверяется побайтово. При дальнейших осознанных правках проверка миграции может перестать проходить: это снимок состояния **на момент переноса**, а не запрет редактировать спецификации. Архивные оригиналы не редактировать.
