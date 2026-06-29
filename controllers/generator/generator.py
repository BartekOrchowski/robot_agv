"""Supervisor generatora paczek sterowany czujnikiem odległości AGV.

Logika jednego przejazdu:
1. Robot zbliża się do generatora.
2. Gdy po raz pierwszy podczas zbliżania przekroczy odległość DELETE_APPROACH_DISTANCE,
   stara paczka (jeżeli istnieje) zostaje usunięta.
3. Gdy robot zatrzyma się bardzo blisko sensora na STABLE_TIME, powstaje jedna nowa paczka.
4. Podczas odjazdu paczka NIE jest usuwana.
5. Dopiero po pełnym oddaleniu robot uzbraja generator na kolejny podjazd.

Kontroler należy przypisać do robota Generator z polem supervisor TRUE.
"""

from collections import deque
from controller import Supervisor
import math
import random


class PackageSupervisor:
    # ------------------------------------------------------------------
    # CONFIG - parametry do strojenia
    # ------------------------------------------------------------------

    SENSOR_NAME = "czuj_odl_gen_paczek"

    # Gdy robot podczas ZBLIŻANIA pierwszy raz zejdzie poniżej tej odległości,
    # poprzednia aktywna paczka zostanie usunięta [m].
    DELETE_APPROACH_DISTANCE = 1.00

    # Dopiero po oddaleniu się powyżej tej wartości nowy podjazd może znowu
    # usuwać/generować paczkę [m]. Powinna być większa od progu usuwania.
    REARM_DISTANCE = 1.05

    # Minimalne zmniejszenie pomiaru potrzebne do uznania, że robot jedzie
    # W STRONĘ czujnika [m na krok symulacji].
    APPROACH_EPSILON = 0.0001

    # Paczka może powstać, gdy robot zatrzyma się nie dalej niż ta odległość [m].
    # Dla odczytu końcowego około 0.008-0.020 m wartość 0.03 daje mały zapas.
    SPAWN_DISTANCE_MAX = 0.1

    # Czas wymaganego stabilnego postoju przed stworzeniem paczki [s].
    STABLE_TIME = 1.0

    # Maksymalna różnica odczytów w czasie STABLE_TIME, aby uznać robot za
    # nieruchomy [m].
    STABLE_DISTANCE_TOLERANCE = 0.005

    # Co ile sekund wypisywać pomiar sensora do konsoli.
    SENSOR_PRINT_INTERVAL = 0.50
    STATUS_PRINT_INTERVAL = 10.0

    # Punkt generowania paczki - zachowany z dotychczasowego kontrolera.
    CONVEYOR_SURFACE_Z = 0.60
    SPAWN_X_RANGE = (3.0, 3.0)
    SPAWN_Y_RANGE = (-1.6, -1.6)
    SPAWN_YAW_RANGE = (0.0, 0.0)

    # Losowanie typu/koloru paczki pozostaje zachowane.
    SPAWN_MODE = "random"
    PACKAGE_SEQUENCE = ("A", "B", "C")

    # Wymiary, masa oraz kolory zachowane z dotychczasowego pliku generatora.
    PACKAGES = {
        "A": {
            "size": (0.38, 0.64, 0.08),
            "mass": 0.1,
            "color": (0.20, 0.45, 0.95)#(0.95, 0.80, 0.20),
        },
        "B": {
            "size": (0.38, 0.64, 0.19),
            "mass": 0.1,
            "color": (0.20, 0.45, 0.95),  # (0.20, 0.45, 0.95),
        },
        "C": {
            "size": (0.38, 0.64, 0.41),
            "mass": 0.1,
            "color": (0.20, 0.45, 0.95) #(0.85, 0.25, 0.20),
        },
    }

    # ------------------------------------------------------------------

    def __init__(self, supervisor: Supervisor):
        self.robot = supervisor
        self.timestep = int(self.robot.getBasicTimeStep())

        self.root = self.robot.getRoot()
        self.children_field = self.root.getField("children")

        self.sensor = self.robot.getDevice(self.SENSOR_NAME)
        self.sensor.enable(self.timestep)

        samples = max(
            2,
            int(math.ceil(self.STABLE_TIME / (self.timestep / 1000.0)))
        )
        self.distance_history = deque(maxlen=samples)

        # Generator nadzoruje dokładnie jedną swoją paczkę.
        self.active_package = None
        self.package_counter = 0
        self.sequence_index = 0

        self.previous_distance = None

        # Te dwie flagi zapewniają jednorazowe wykonanie operacji na przejazd.
        self.cleanup_done_for_visit = False
        self.spawn_done_for_visit = False

        self.last_sensor_print_time = -self.SENSOR_PRINT_INTERVAL
        self.last_status_print_time = -self.STATUS_PRINT_INTERVAL

        print("[PackageSupervisor] Start generatora sterowanego sensorem.")
        print(
            f"[PackageSupervisor] Delete on approach < {self.DELETE_APPROACH_DISTANCE:.2f} m, "
            f"spawn after {self.STABLE_TIME:.1f} s stop <= {self.SPAWN_DISTANCE_MAX:.3f} m."
        )

    def choose_package_type(self) -> str:
        if self.SPAWN_MODE == "cycle":
            package_type = self.PACKAGE_SEQUENCE[
                self.sequence_index % len(self.PACKAGE_SEQUENCE)
            ]
            self.sequence_index += 1
            return package_type
        return random.choice(list(self.PACKAGES.keys()))

    def random_spawn_pose(self, package_height: float):
        x = random.uniform(*self.SPAWN_X_RANGE)
        y = random.uniform(*self.SPAWN_Y_RANGE)
        z = self.CONVEYOR_SURFACE_Z + package_height / 2.0
        yaw = random.uniform(*self.SPAWN_YAW_RANGE)
        return x, y, z, yaw

    def spawn_package(self):
        if self.active_package is not None:
            print("[PackageSupervisor] Spawn pominiety: aktywna paczka nadal istnieje.")
            return

        package_type = self.choose_package_type()
        package = self.PACKAGES[package_type]
        size_x, size_y, size_z = package["size"]
        mass = package["mass"]
        r, g, b = package["color"]
        x, y, z, yaw = self.random_spawn_pose(size_z)

        self.package_counter += 1
        def_name = f"PACKAGE_{package_type}_{self.package_counter}"
        solid_name = f"package_{package_type}_{self.package_counter}"

        package_string = f"""
        DEF {def_name} Solid {{
          translation {x:.4f} {y:.4f} {z:.4f}
          rotation 0 0 1 {yaw:.4f}
          children [
            Shape {{
              appearance PBRAppearance {{
                baseColor {r:.3f} {g:.3f} {b:.3f}
                roughness 0.55
                metalness 0
              }}
              geometry Box {{
                size {size_x:.4f} {size_y:.4f} {size_z:.4f}
              }}
            }}
          ]
          name "{solid_name}"
          boundingObject Box {{
            size {size_x:.4f} {size_y:.4f} {size_z:.4f}
          }}
          physics Physics {{
            density -1
            mass {mass:.4f}
          }}
        }}
        """

        index = self.children_field.getCount()
        self.children_field.importMFNodeFromString(-1, package_string)
        node = self.children_field.getMFNode(index)

        self.active_package = {
            "node": node,
            "spawn_time": self.robot.getTime(),
            "type": package_type,
            "def_name": def_name,
            "mass": mass,
            "size": (size_x, size_y, size_z),
        }

        print(
            f"[PackageSupervisor] SPAWN: {solid_name}, type={package_type}, "
            f"size=({size_x:.2f}, {size_y:.2f}, {size_z:.2f}) m, "
            f"pos=({x:.2f}, {y:.2f}, {z:.2f})"
        )

    def remove_active_package(self):
        if self.active_package is None:
            print("[PackageSupervisor] Wjazd wykryty: brak starej paczki do usuniecia.")
            return

        package = self.active_package
        print(
            f"[PackageSupervisor] REMOVE: {package['def_name']}, "
            f"type={package['type']} - robot zbliza sie do stanowiska."
        )
        package["node"].remove()
        self.active_package = None

    def robot_is_approaching(self, distance: float) -> bool:
        if self.previous_distance is None:
            return False
        return distance < self.previous_distance - self.APPROACH_EPSILON

    def handle_removal_only_on_approach(self, distance: float):
        if self.cleanup_done_for_visit:
            return

        if (
            distance < self.DELETE_APPROACH_DISTANCE
            and self.robot_is_approaching(distance)
        ):
            self.remove_active_package()
            self.cleanup_done_for_visit = True
            self.distance_history.clear()
            print("[PackageSupervisor] Usuwanie dla tego podjazdu wykonane.")

    def update_stop_history(self, distance: float):
        if distance <= self.SPAWN_DISTANCE_MAX:
            self.distance_history.append(distance)
        else:
            self.distance_history.clear()

    def robot_has_stopped_at_loading_point(self) -> bool:
        if len(self.distance_history) < self.distance_history.maxlen:
            return False

        readings = list(self.distance_history)
        return (
            max(readings) <= self.SPAWN_DISTANCE_MAX
            and max(readings) - min(readings) <= self.STABLE_DISTANCE_TOLERANCE
        )

    def handle_spawn_after_stable_stop(self, distance: float):
        if self.spawn_done_for_visit:
            return

        self.update_stop_history(distance)

        if not self.robot_has_stopped_at_loading_point():
            return

        # Normalnie cleanup_done_for_visit jest True, bo robot musiał wcześniej
        # przejechać przez próg 1 m. Warunek active_package chroni także start
        # symulacji z robotem już postawionym przy czujniku.
        if self.active_package is None:
            print(
                f"[PackageSupervisor] Stabilny postoj wykryty: "
                f"distance={distance:.4f} m przez {self.STABLE_TIME:.1f} s."
            )
            self.spawn_package()
            self.spawn_done_for_visit = True
        else:
            print(
                "[PackageSupervisor] Stabilny postoj, ale paczka juz istnieje - "
                "nowa nie zostanie utworzona."
            )
            self.spawn_done_for_visit = True

    def rearm_after_robot_leaves(self, distance: float):
        if distance <= self.REARM_DISTANCE:
            return

        if self.cleanup_done_for_visit or self.spawn_done_for_visit:
            print(
                "[PackageSupervisor] Robot oddalil sie od stanowiska. "
                "Generator uzbrojony na nastepny podjazd."
            )

        self.cleanup_done_for_visit = False
        self.spawn_done_for_visit = False
        self.distance_history.clear()

    def print_sensor(self, distance: float):
        current_time = self.robot.getTime()
        if current_time - self.last_sensor_print_time < self.SENSOR_PRINT_INTERVAL:
            return

        self.last_sensor_print_time = current_time
        direction = "-"
        if self.previous_distance is not None:
            if distance < self.previous_distance - self.APPROACH_EPSILON:
                direction = "DO SENSORA"
            elif distance > self.previous_distance + self.APPROACH_EPSILON:
                direction = "OD SENSORA"
            else:
                direction = "POSTOJ"

        print(
            f"[Sensor] distance={distance:.4f} m | {direction} | "
            f"cleanup={self.cleanup_done_for_visit} | "
            f"spawn={self.spawn_done_for_visit}"
        )

    def print_status(self):
        current_time = self.robot.getTime()
        if current_time - self.last_status_print_time < self.STATUS_PRINT_INTERVAL:
            return

        self.last_status_print_time = current_time

        if self.active_package is None:
            print("[PackageSupervisor] Active package: brak")
            return

        package = self.active_package
        pos = package["node"].getPosition()
        age = current_time - package["spawn_time"]
        print(
            f"[PackageSupervisor] Active package: {package['def_name']}, "
            f"type={package['type']}, age={age:.1f} s, "
            f"pos=({pos[0]:.2f}, {pos[1]:.2f}, {pos[2]:.2f})"
        )

    def step(self):
        distance = self.sensor.getValue()

        self.print_sensor(distance)

        # Usuwanie następuje TYLKO podczas zbliżania. Odjazd robota nie może
        # usunąć paczki znajdującej się już na jego platformie.
        self.handle_removal_only_on_approach(distance)

        # Tworzenie paczki następuje dopiero po stabilnym postoju blisko sensora.
        self.handle_spawn_after_stable_stop(distance)

        # Po pełnym odjeździe przygotowujemy nowy cykl podjazdu.
        self.rearm_after_robot_leaves(distance)

        self.print_status()
        self.previous_distance = distance


def main():
    robot = Supervisor()
    supervisor = PackageSupervisor(robot)
    timestep = int(robot.getBasicTimeStep())

    while robot.step(timestep) != -1:
        supervisor.step()


if __name__ == "__main__":
    main()
