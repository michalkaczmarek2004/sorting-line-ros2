# Automatyczna kontrola jakości i sortowanie produktów

Gazebo Harmonic + ROS 2 Jazzy + Python (rclpy) + ros2_control + MoveIt 2 + OpenCV.

```
  WEJŚCIE -> [TAŚMA] -> [BRAMKA: kamera + czujnik] -> [STREFA ODBIORU]
   x=-1.5                    x=-0.8                      x=0.3
                                                           |
                                                  [RAMIĘ 6-osiowe (0.3,-0.5)]
                                                    /                \
                                     [BOX NOK (-0.15,-0.85)]   [BOX OK (0.75,-0.85)]
```

Zielony produkt = OK, czerwony = NOK, żółty = odczyt niejednoznaczny (trafia do NOK).

## Pakiety

| Pakiet | Zawartość |
|---|---|
| `sorting_line` (Python) | maszyna stanów, czujniki, bramka OpenCV, spawner, robot_executor (MoveIt), węzły testowe |
| `sorting_description` (C++/SDF) | świat `production_line.sdf`, modele (taśma, bramka, kosze, strefa), plugin Gazebo `SortingVacuumGripper`, konfiguracja `ros_gz_bridge` |
| `sorting_robot_config` | URDF ramienia `sorter_arm` (6 osi + przyssawka), `ros2_controllers.yaml`, konfiguracja MoveIt 2 (SRDF, KDL, OMPL), launch |

### Węzły (`sorting_line`)

| Węzeł | Rola |
|---|---|
| `line_manager` | maszyna stanów linii, timeouty, statystyki, `/line/reset` |
| `fake_gate`, `fake_robot` | test logiki bez Gazebo (M1); `fake_robot` może też usuwać produkt z Gazebo |
| `conveyor_driver` | `/conveyor/command` (Bool) -> prędkość taśmy (TrackController w Gazebo) |
| `presence_sensor` | kamera logiczna Gazebo -> jednorazowa detekcja produktu (bramka i strefa odbioru) |
| `gate_detector` | ocena jakości: OpenCV HSV (`mode:=camera`) albo ze scenariusza (`mode:=scenario`) |
| `product_spawner` | podaje produkty ze scenariusza, jeden na cykl linii |
| `robot_executor` | HOME -> PRE_PICK -> PICK -> LIFT -> PRE_BOX -> PLACE -> RELEASE -> HOME przez MoveIt 2 |
| `bin_monitor` | sprawdza, w którym pojemniku produkt naprawdę wylądował; liczy trafienia i pomyłki |

## Interfejsy ROS 2

API MVP ze specyfikacji (bez zmian):

| Topic | Typ | Kierunek |
|---|---|---|
| `/quality_result` | `std_msgs/String` `OK`/`NOK` | bramka -> line_manager |
| `/conveyor/command` | `std_msgs/Bool` | line_manager -> taśma (transient local) |
| `/robot/pick_request` | `std_msgs/String` `OK`/`NOK` | line_manager -> robot |
| `/robot/pick_done` | `std_msgs/Bool` | robot -> line_manager |

Rozszerzenia (ID produktu, druga strefa, diagnostyka):

| Topic / serwis | Opis |
|---|---|
| `/gate/product_detected`, `/pick_zone/product_detected` | ID produktu (`product_007`) z czujników obecności |
| `/line/state`, `/line/current_product`, `/line/error`, `/line/event` | stan linii, bieżący produkt, komunikat błędu, zdarzenia JSON |
| `/line/reset` (`std_srvs/Trigger`) | wyjście ze stanu ERROR |
| `/gate/inspection` | szczegóły oceny (udział zielonych/czerwonych pikseli, głosy) |
| `/products/spawned` | `nazwa:JAKOŚĆ` (prawda do oceny skuteczności) |
| `/bin/arrival`, `/sorting/stats` | produkt wykryty w pojemniku, statystyki poprawnych sortowań |
| `/gripper/command`, `/gripper/state`, `/gripper/attached` | przyssawka (plugin Gazebo) |

## Maszyna stanów

```
WAIT_FOR_PRODUCT --(/gate/product_detected)--> STOP_CONVEYOR -> INSPECT
INSPECT --(/quality_result)--> WAIT_AT_PICK_ZONE   (taśma rusza)
WAIT_AT_PICK_ZONE --(/pick_zone/product_detected, to samo ID)--> PICK  (taśma stoi)
PICK --(/robot/pick_done true)--> RESUME_CONVEYOR -> WAIT_FOR_PRODUCT
dowolny błąd / timeout / zły produkt --> ERROR (taśma stoi, komunikat, /line/reset)
```

W trybie MVP (domyślne parametry `require_gate_trigger:=false`, `require_pick_zone:=false`)
`line_manager` zachowuje się dokładnie jak szkielet z punktu 8 specyfikacji. Wynik, który nie
jest `OK`/`NOK`, zależy od `unknown_policy` (`NOK` domyślnie, `ERROR` albo `IGNORE`).

## Instalacja

```bash
source /opt/ros/jazzy/setup.bash
sudo apt update
sudo apt install python3-colcon-common-extensions python3-opencv \
    ros-jazzy-ros-gz ros-jazzy-gz-ros2-control ros-jazzy-ros2-controllers \
    ros-jazzy-moveit ros-jazzy-xacro
```

## Budowanie

**Ważne:** w tym systemie `python3` w PATH pochodzi z Minicondy. Pakiety ROS muszą być budowane
i uruchamiane systemowym Pythonem, więc najpierw `conda deactivate` (albo `conda config --set
auto_activate_base false`).

```bash
cd ~/praca/verification_sorting_line
conda deactivate
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install
source install/setup.bash
colcon test --packages-select sorting_line && colcon test-result --verbose
```

## Uruchamianie

### M1: sama logika (bez Gazebo)

```bash
ros2 run sorting_line line_manager
ros2 topic pub --once /quality_result std_msgs/msg/String "{data: 'OK'}"
ros2 topic pub --once /robot/pick_done std_msgs/msg/Bool "{data: true}"
ros2 topic echo /robot/pick_request
ros2 topic echo /conveyor/command
ros2 service call /line/reset std_srvs/srv/Trigger      # po pick_done = false

# automatycznie: scenariusz 20 sztuk, z losowymi błędami robota
ros2 launch sorting_line sorting_demo.launch.py failure_rate:=0.2
```

### M4/M5: Gazebo + taśma + bramka z kamerą, bez ramienia

```bash
ros2 launch sorting_line sim.launch.py robot:=fake
```

### M2-M6: pełna linia z ramieniem i MoveIt 2

```bash
ros2 launch sorting_line sim.launch.py                    # 20 sztuk, kamera, GUI Gazebo
ros2 launch sorting_line sim.launch.py rviz:=true         # + RViz z MoveIt
ros2 launch sorting_line sim.launch.py count:=5 gui:=false
ros2 launch sorting_line sim.launch.py gate_mode:=scenario
ros2 launch sorting_line sim.launch.py scenario:=$(ros2 pkg prefix sorting_line)/share/sorting_line/config/scenario_10.yaml
```

Same elementy osobno:

```bash
ros2 launch sorting_description gazebo.launch.py                  # świat + bridge
ros2 launch sorting_robot_config robot.launch.py rviz:=true       # ramię + kontrolery + MoveIt
ros2 topic pub --once /conveyor/command_manual std_msgs/msg/Bool "{data: true}"   # ręcznie taśma
ros2 topic pub --once /gripper/command std_msgs/msg/Bool "{data: true}"           # przyssawka
```

Wyniki: `ros2 topic echo /sorting/stats`, a na końcu `line_manager` wypisuje
`KONIEC: posortowano N szt. ... sredni czas cyklu X s`.

## Jak działa fizyka

- **Taśma**: system `TrackController` Gazebo (prędkość powierzchni kontaktu); zatrzymanie taśmy
  zatrzymuje produkt.
- **Czujniki obecności**: sensory `logical_camera` (nie wymagają renderowania), zwracają nazwę
  i pozycję modelu; `presence_sensor` robi debouncing i podaje ID raz na produkt.
- **Kamera bramki**: sensor `camera` 320x240, `gate_detector` liczy piksele w ROI (HSV).
- **Chwytak**: plugin `SortingVacuumGripper` tworzy w Gazebo stały przegub między
  `link_6` a najbliższym produktem (promień 5 cm), gdy `/gripper/command = true`; `false`
  usuwa przegub i produkt spada do pojemnika. Produkt jest przenoszony przez fizykę, a nie
  teleportowany.
- **Strefa bezpieczeństwa**: `robot_executor` przyjmuje cele tylko w prostopadłościanach nad
  strefą odbioru i koszami; MoveIt ma w scenie taśmę, bramkę, ogranicznik i ścianki koszy,
  a przenoszony produkt jest do niego dołączany jako obiekt kolizyjny.

## Etapy odbioru (punkt 13)

| Kryterium | Jak sprawdzić |
|---|---|
| Taśma, bramka, ramię, dwa pojemniki widoczne | `sim.launch.py` (GUI) |
| HOME -> PICK -> HOME | RViz/MotionPlanning albo log `robot_executor` |
| Chwytak przenosi przedmiot z fizyką | `/gripper/state`, produkt w koszu (`bin_monitor`) |
| Bramka dla 10 produktów | `scenario:=.../scenario_10.yaml`, log `gate_detector` (`prawda: ...`) |
| OK -> pojemnik OK, NOK -> NOK | `/bin/arrival`, `/sorting/stats` |
| Taśma czeka na koniec ruchu | stan `PICK` do `/robot/pick_done` |
| Błąd -> stop + komunikat | `/line/error`, `fake_robot failure_rate:=...` |
| Test 20 sztuk | domyślny `scenario_20.yaml`, `/sorting/stats` + podsumowanie `KONIEC` |

### Wynik testu (Gazebo Harmonic, WSL2, `sim.launch.py gui:=false`, scenariusz 20 szt.)

- 20/20 produktów w poprawnym pojemniku, 0 pomyłek, 0 błędów; oba żółte (niejednoznaczne) -> NOK.
- Bramka OpenCV: 20/20 zgodnych z prawdą (3 głosy na produkt).
- Czas cyklu (od wjazdu do bramki do potwierdzenia robota): 21-25 s, w tym ruch robota ~14-16 s.
- Produkty są odkładane w siatce 3x3 w każdym koszu (`bin_slot_pitch`), żeby nie tworzyły słupka
  ponad krawędzią.

## WSL2

Gazebo działa w WSLg; `gui:=false` uruchamia sam serwer z `--headless-rendering`
(kamera nadal renderuje obraz). Przy problemach z GUI: `export LIBGL_ALWAYS_SOFTWARE=1`.
