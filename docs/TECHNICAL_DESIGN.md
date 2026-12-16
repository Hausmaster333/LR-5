# Техническая архитектура NEXUS

> NEXUS · модульная редакция 1.16 · 16 декабря 2026 г.
> [Оглавление](README.md) · [Карта переноса](history/MIGRATION_MAP.md) · [ADR](adr/INDEX.md) · [DOM](adr/DOMAIN_DECISIONS.md)

Обзор слоёв, зависимости, контракты подсистем и технологический стек. Детализация вынесена в тематические документы; старое дерево docs в §22 — исторический эскиз структуры, актуальная структура приведена в README.

**Принято в v1.3.** [ADR-035](architecture/WORLD_STATE.md#adr-035) определяет границы доступа к WorldState. Прикладные системы читают данные через WorldRead и специализированные выборки. Запись разделена между ограниченными контекстами и доменными операциями через WorldMutator. Долгоживущие потребители получают неизменяемые снимки.

**Принято в v1.4.** [ADR-037](algorithms/GRAPH_CORE.md#adr-037) разделяет явный граф и задачу поиска. Обычные графы, навигация и GOAP используют общее ядро A* и Дейкстры через `SearchProblem`. Зависимости от мира и его правил остаются в прикладных задачах.

**Принято в v1.16.** [ADR-049](algorithms/GRAPH_CORE.md#adr-049) определяет простые альтернативы Йена по конкретным рёбрам и правила частичного результата. Ограничения подзапросов относятся к поиску; граф, физика и политика исполнения не меняются.

**Принято в v1.15.** [ADR-048](algorithms/GRAPH_CORE.md#adr-048) определяет невзвешенный BFS по конкретным рёбрам и итеративный DFS по плотной смежности. Оба алгоритма работают на `Graph` и не зависят от исполнения маршрута.

**Принято в v1.14.** [ADR-047](algorithms/GRAPH_CORE.md#adr-047) сохраняет содержимое бинарной кучи при исключении компаратора и ограничивает заимствования `GraphSearch` временем жизни графа и адаптера.

**Принято в v1.13.** [ADR-046](algorithms/GRAPH_CORE.md#adr-046) задаёт очередь поиска, `SearchResult`, счётчики и бюджет раскрытий для Дейкстры и A*. Если требуется раскрытие сверх лимита, запрос завершается с `BudgetExceeded`.

**Принято в v1.12.** [ADR-045](algorithms/GRAPH_CORE.md#adr-045) закрепляет `SearchSolver<Transition, Cost>`. Его методы переиспользуют рабочую память между последовательными запросами. Для разового поиска свободная функция создаёт временный экземпляр.

**Принято в v1.11.** [ADR-044](algorithms/GRAPH_CORE.md#adr-044) сохраняет весь диапазон стоимости. Поле `previous` отмечает найденный путь. Переполнение на одной ветви позволяет продолжить поиск по другим.

**Принято в v1.10.** [ADR-043](algorithms/GRAPH_CORE.md#adr-043) позволяет задаче выбрать целочисленный или вещественный тип стоимости через `Problem::Cost`.

**Принято в v1.9.** [ADR-042](algorithms/GRAPH_CORE.md#adr-042) оставляет три обязательных метода задачи поиска. Дейкстра использует нулевую оценку. A* принимает функцию вторым аргументом или вызывает метод задачи.

**Принято в v1.8.** [ADR-041](algorithms/GRAPH_CORE.md#adr-041) задаёт единый обход через `next()`. Алгоритмы получают плотные позиции через `index_of`, `id_at` и `neighbors_at` непосредственно у графа. Публичные ID сохраняются при перемещении записей.

**Связанные спецификации:**

- [ECS Core — спецификация библиотеки](architecture/ECS.md)
- [Автономные агенты — архитектура](architecture/AGENTS.md)
- [World State — состояние Вселенной](architecture/WORLD_STATE.md)
- [Команды, события и очередь](architecture/COMMANDS_AND_EVENTS.md)
- [Симуляционный цикл и время](architecture/SIMULATION_LOOP.md)
- [Simulation LOD](architecture/SIMULATION_LOD.md)
- [Контент, сохранения и воспроизводимость](architecture/DATA_AND_PERSISTENCE.md)
- [Интерфейс и визуализация](architecture/INTERFACE.md)
- [Собственная библиотека АТД](algorithms/DATA_STRUCTURES.md)
- [Графовое ядро](algorithms/GRAPH_CORE.md)
- [Маршрутизация](algorithms/NAVIGATION.md)
- [Объём проекта и постановка задачи](PROJECT_SCOPE.md)
- [Предметная область NEXUS](DOMAIN_DESIGN.md)

---


<a id="t-0152-0207"></a>

> Источник: [NEXUS_Technical_Design_v0.7.md](history/originals/NEXUS_Technical_Design_v0.7.md) · строки 152–207 · 3. Архитектура движка.

<!-- NEXUS_SOURCE_BEGIN T-0152-0207 -->
## 3. Архитектура движка

### 3.1. Общая схема

```mermaid
flowchart TB
    UI[SFML Application / Observer] --> CMD[Command Queue]
    CLI[Headless CLI / Benchmarks] --> CMD
    CMD --> E[Simulation Engine]
    E --> NAV[Navigation System]
    E --> TR[Travel System]
    E --> PH[Physics / Collision]
    E --> SH[Ship / Docking / Weapon Systems]
    E --> AI[AI System]
    E --> FA[Faction / Influence]
    E --> EC[Economy / Logistics]
    E --> EV[Event Scheduler]
    NAV --> ALG[Generic Graph Algorithms]
    TR --> TM[Travel Model]
    NAV --> TM
    AI --> NAV
    AI --> ALG
    FA --> ALG
    EC --> NAV
    E --> WS[World State / Entity Registry]
    E --> SNAP[Read-only Snapshot / Diagnostics]
    SNAP --> UI
    SNAP --> CLI
```

### 3.2. Контракты подсистем

| Модуль | Вход | Выход / ответственность |
|---|---|---|
| `algorithms` | Абстрактный граф, функция стоимости, запрос | Путь, компоненты, MST, метрики; не знает о космосе |
| `ecs_core` | Entity, компоненты, структурные команды | Registry, ComponentPool, View; не зависит от домена |
| `world` | Описание мира, seed, команды жизненного цикла | Иерархия, сущности, индексы, валидные ссылки |
| `navigation` | Снимок графа, профиль корабля, контекст доступа | Route или причина отсутствия маршрута |
| `travel` | Route, состояние корабля, TravelModel | Начало/окончание/ошибка перехода, изменения ресурсов |
| `physics` | Локальные тела, силы, dt | Интегрированное положение, скорость, контакты |
| `spacecraft` | Команды, состояние корабля | Изменения систем корабля, игровые события |
| `ai` | Наблюдение, задачи, доступные действия | Команды/запросы маршрута; не меняет координаты напрямую |
| `factions` | Отношения, инфраструктура, события | Доступ, влияние, оценки угрозы |
| `economy` | Запасы, спрос, задания перевозок | Логистические заявки и изменения запасов |
| `simulation` | Команды, время, состояние | Упорядоченное выполнение систем, события, снимок |
| `app` | Снимок, ввод игрока | Отрисовка, выбор объектов, отправка команд |

### 3.3. Правила зависимостей

- SFML, камера, клавиатура и HUD находятся за пределами вычислительного ядра.
- Состояние мира имеет единственного владельца; системы получают необходимый доступ, а не произвольные глобальные ссылки.
- Команды — намерения; события — уже произошедшие факты. Например `RequestTravel` против `ShipArrived`.
- В первой версии один поток обновления, фиксированный порядок систем и стабильный порядок обработки событий. Параллелизм только после профилирования.
- Навигационные алгоритмы чистые относительно состояния мира: работают со снимком либо неизменяемым представлением графа.
- Данные UI читаются из снимка; выбор камеры не изменяет существование кораблей или исходы симуляции. Если камера определяет визуальный LOD, точность симуляции задаётся отдельной политикой и журналируется.

<!-- NEXUS_SOURCE_END T-0152-0207 -->

---


<a id="t-1329-1398"></a>

> Источник: [NEXUS_Technical_Design_v0.7.md](history/originals/NEXUS_Technical_Design_v0.7.md) · строки 1329–1398 · 22. Структура репозитория и зависимости.

<!-- NEXUS_SOURCE_BEGIN T-1329-1398 -->
## 22. Структура репозитория и зависимости

Предлагаемая организация. Не требуется переносить все файлы одновременно; существующие тесты и CMake-цели сохраняем в процессе миграции.

```text
NEXUS/ (пока LR-5)
├── include/nexus/
│   ├── core/                 # Math, IDs, units, errors, time
│   ├── algorithms/
│   │   ├── graph/            # BFS, DFS, Dijkstra, AStar, Yen, MST, SCC
│   │   ├── containers/       # HashMap, BinaryMinHeap, DSU, SparseSet, BinarySearch
│   │   └── spatial/          # SpatialHashGrid, KDTree, Quadtree
│   ├── ecs/                  # Entity, EntityRegistry, ComponentPool, Registry, View, CommandBuffer
│   ├── world/                # Universe, membership indexes, Loader, Generator
│   ├── physics/              # Integrator, Gravity, Ephemeris, Collision
│   ├── navigation/           # Graph, RoutePlanner, HierarchicalSearch
│   ├── travel/               # TravelModel, TravelExecutor, WarpState
│   ├── spacecraft/           # Commands, Propulsion, Docking, Weapons
│   ├── ai/                   # Perception, Utility, FSM, GOAP
│   ├── factions/             # Diplomacy, Access, Influence
│   ├── economy/              # Inventory, Logistics, TransportOrders
│   └── simulation/           # Engine, Clock, EventScheduler, Snapshots, LOD
├── src/                      # Реализации соответствующих модулей
│   └── app/                  # SFML, Input, Renderer, Map, HUD, Inspectors
├── data/                     # Миры, системы, корабли, сценарии
├── assets/
├── tests/
│   ├── ecs/                  # Registry / pools / views / command buffer
│   ├── unit/
│   ├── integration/
│   └── regression/
├── benchmarks/
│   ├── ecs/                  # join, churn, memory, access
│   ├── containers/           # ID lookup, heap, DSU
│   ├── spatial/              # radius, kNN, movement updates
│   ├── graph/                # edge list, adjacency, CSR, routing
│   └── simulation/           # event queues, LOD, end-to-end workloads
├── docs/
│   ├── technical-design.md
│   ├── adr/                  # Architecture Decision Records
│   └── experiments/
└── CMakeLists.txt
```

```mermaid
flowchart TD
    APP[nexus_app: SFML] --> ENG[simulation_core]
    CLI[nexus_cli / benchmarks] --> ENG
    ENG --> NAV[navigation_core]
    ENG --> PHY[sim_core / physics]
    ENG --> AI[ai_core]
    ENG --> WORLD[world_core]
    ENG --> ECS[ecs_core]
    WORLD --> ECS
    ECS --> ALG
    ENG --> FAC[faction / economy]
    NAV --> ALG[algorithms_core]
    AI --> ALG
    FAC --> ALG
    AI --> NAV
    WORLD --> CORE[core: ID, units, time, math]
    PHY --> CORE
    ALG --> CORE
    NAV --> CORE
```

Схема CMake-целей условная: не обязательно создавать статическую библиотеку для каждой папки, если это не даёт пользы. `TravelModel` должен быть доступен планировщику и исполнителю без циклической зависимости: можно вынести общий контракт в отдельный модуль или разместить в нижележащем navigation/travel model target. Адаптеры связывают модули; AI не зависит от app. Утверждённый стандарт — C++20 (`target_compile_features(... PUBLIC cxx_std_20)`); concepts, ranges, std::span применяем по необходимости. Для типизированных ошибок — C++20-совместимый Result<T, E>; расширения компилятора отключаем (`CXX_EXTENSIONS OFF` для целей). Проверяем компилятор и стандартную библиотеку на целевых платформах. Переход на SFML 3, ImGui/ImPlot и дополнительные библиотеки — отдельное техническое решение после проверки; физика остаётся независимой от UI.

Код: явно обозначенные единицы, RAII, const-correctness, проверяемые контракты, отсутствие глобального изменяемого состояния, ошибки через типизированные статусы там, где они ожидаемы. Не вводим абстракции только ради SOLID: каждый выделенный модуль должен решать конкретную проблему тестируемости, ответственности или производительности.

<!-- NEXUS_SOURCE_END T-1329-1398 -->

---

