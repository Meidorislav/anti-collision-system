# Drilling Rig Anti-Collision System

[Русский](#русский) · [English](#english) · [MIT](LICENSE)

## Русский

Прототип автоматизированной системы предотвращения столкновений (АСПС) на буровой установке. Ядро на C11 рассчитывает путь остановки и минимальный зазор между балконом верхового рабочего и движущимися частями — верхним приводом, штропами и элеватором. При угрозе столкновения или нехватке данных система блокирует движение в модели.

Прошивка работает на виртуальном STM32F405 в QEMU. Проект предназначен только для моделирования и стендовых испытаний.

[Техническое задание](docs/TS.md) · [Расчётное ядро](core/README.md) · [Сценарии стенда](emulator/README.md)

## English

A prototype anti-collision system for drilling rigs. Its C11 core predicts stopping distance and minimum clearance between the derrickman’s platform and the moving top drive, elevator links and elevator. It blocks motion in the simulation when it detects a collision risk or cannot assess it reliably.

The firmware runs on a virtual STM32F405 in QEMU. This prototype is for simulation and bench testing only.

[Specification](docs/TS.md) · [Core](core/README.md) · [Simulator scenarios](emulator/README.md) (in Russian)

## Быстрый старт / Quick start

**Зависимости / Requirements** — Make, Python 3.10+, QEMU (`qemu-system-arm`), Arm GNU Toolchain (`arm-none-eabi-gcc` + Newlib).

```sh
make -C emulator panel
```

Откройте [пульт](http://127.0.0.1:8765) и нажмите **Сбросить** → **Подъём**.

Open the [control panel](http://127.0.0.1:8765) and select **Сбросить** (Reset) → **Подъём** (Hoist).

## Лицензия / License

[MIT](LICENSE). Лицензия не распространяется на [сторонние PDF](docs/analogs/pdf/).

The MIT license excludes [third-party PDFs](docs/analogs/pdf/).
