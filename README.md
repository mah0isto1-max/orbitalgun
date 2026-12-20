# Orbital Gun — Flight & Hover Controller

Контроллер зависания и стабилизации орбитальной пушки для **Minecraft 1.21.1** (`Create: Propulsion` + `Sable` + `ComputerCraft CEE Addon`).

## Быстрый запуск на компьютере

Первый запуск (одной командой, скачает `orbital.lua` и сразу запустит):
```
wget run https://raw.githubusercontent.com/mah0isto1-max/orbitalgun/main/update.lua
```

Или сохранить загрузчик `update.lua` навсегда (2 команды):
```
wget https://raw.githubusercontent.com/mah0isto1-max/orbitalgun/main/update.lua update.lua
update
```

Последующие обновления и запуски:
```
update
```
Или с указанием своей высоты:
```
update 60
update +15
```

## Управление
- `Space` / `Left Shift` — целевая высота `+1 м` / `-1 м`
- `PageUp` / `PageDown` — целевая высота `+5 м` / `-5 м`
- `Q` / `E` — поворот по рысканью (Yaw) `±15°`
- `H` — перефиксировать текущие координаты X/Z
- `L` — плавная посадка
- `X` или `Ctrl+T` — немедленная остановка двигателей (`thrusters.release`)

## Логи
Полная телеметрия (двигатели, инерция, CEE-пины, батарея, углы, команды и невязки солвера) сохраняется в файл `orbital.log`.
