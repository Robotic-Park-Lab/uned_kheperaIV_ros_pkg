# uned_kheperaiv_driver

Paquete `ament_python` con los **dos** drivers del Khepera IV — el físico y el de Webots — y los módulos que comparten, con la misma organización que `uned_crazyflie_driver`.

## Estructura

- **`kheperaIV_client_driver.py`** (punto de entrada `kheperaIV_client_driver`): `KheperaIVDriver`, cliente TCP que habla con el programa en C que corre en el Linux embebido del propio robot (`scripts/server.c` en la raíz del repositorio, compilado contra `libkhepera` — ver el README raíz y `scripts/Makefile`). Un nodo por robot físico, lanzado con `namespace=<robot_id>`. La migración del 2026-11-22 no lo cambia (solo espacios para el lint), porque no se puede verificar sin un robot real.
- **`webots_driver.py`**: `KheperaWebotsDriver`, el Khepera IV **virtual** en Webots. No es un nodo de `ros2 run`: lo carga `webots_ros2_driver` desde el URDF del robot, `<plugin type="uned_kheperaiv_driver.webots_driver.KheperaWebotsDriver">`. Se trasladó aquí desde `uned_kheperaiv_webots/khepera_driver.py` el 2026-11-22; la ruta de clase antigua sigue funcionando mediante un alias en ese paquete.
- **`driver_config.py`**: `resolve_driver_config()` (configuración por robot de solo lectura, con todas las claves y valores por defecto) y `resolve_variable_config()` (estado inicial en ejecución).
- **`multi_agent_config.py`**: `parse_relationship()` y `load_formation_params()` — preparación de la tarea de formación (relaciones, ley, umbrales de eventos, publicadores, temporizador).
- **`pid_controller.py`**: `PIDController`, compartido por los dos drivers.
- **`agent.py`**: `Agent`, seguimiento de vecinos para el driver de Webots (objetivos de distancia/punto/geometría, marcadores RViz). Del padre solo usa `driver_cfg`, `id`, `agent_list` y `current_pose()`.

### Dos clases `Agent`, a propósito

`kheperaIV_client_driver.py` tiene su **propia** clase `Agent` (no la de este módulo), que habla con el robot físico por el protocolo TCP real (`self.sock.sendall(...)`, órdenes `"n <id> <d> <k>"`/`"m <id> <x> <y> <z>"` que entiende `scripts/server.c`). **No** se unifica con la de `agent.py`: resuelven problemas distintos (protocolo real frente a seguimiento simulado solo en ROS), y fusionarlas cambiaría comportamiento de cara al hardware que no se puede verificar sin un robot.

## Driver de Webots (migración del 2026-11-22)

Mismo modelo de estado que `CrazyflieWebotsDriver`:

| Contenedor | Contenido |
|---|---|
| `self.driver_cfg` | Configuración de solo lectura: `physical`/`digital_twin`, `communication`, `local_pose`/`path`/`local_twist`/`mars_data`, controlador de bajo nivel (`controller_enable`, `controller_ipc`) y la tarea de formación (`task_type`, `task_role`, `task_enable`, `task_contr_*`). |
| `self.variables` | Estado en ejecución: `pose`, `target_pose`, `target_twist`, `formation`, `controller_type` (**la ley de formación**), `N`, estado del disparo por eventos, `position_control`/`velocity_control`, `formation_velocity`, integral del IPC `eomas`. |
| `self.publisher` / `self.subscriber` | Interfaces ROS; `goal_pose`, `global_error` y `event_fx/fy/fz` los añade `load_formation_params()`. |

**Leyes de formación.** Cada combinación de tarea y ley tiene ahora su temporizador:

| `task.type` | `task.controller.type` | Método |
|---|---|---|
| `distance` | `gradient`, `ML1`, `ML2`, `ML3` (+ `_p`/`_v`) | `distance_gradient_controller()` |
| `distance` | `pid` | `distance_pid_controller()` |
| `pose` | `gradient` | `pose_gradient_controller()` |
| `pose` | `pid` | `pose_pid_controller()` |
| `reactive` | cualquiera | `reactive_controller()` (la «oveja» del pastoreo) |

Antes de la migración solo tenían temporizador las leyes por gradiente/ML y la reactiva, y las relaciones `pose` ni se leían, así que las formaciones `pid` y `pose` no hacían nada en Webots. `ML1`/`ML2`/`ML3` sin una superficie compatible se rechazan al arrancar (`ML2` y `ML3` solo con esfera).

**Cómo llega la acción a las ruedas.** El Khepera IV es un robot diferencial:

- Leyes `_v`: la salida de la ley (dx, dy) es la velocidad plana deseada, que `step()` aplica por linealización por realimentación de un punto `FL_OFFSET` = 5 cm por delante del eje: `v = vx·cosθ + vy·sinθ`, `ω = (−vx·sinθ + vy·cosθ)/FL_OFFSET`, y velocidades de rueda en unidades SI (`drive_si()`, radio 0,021 m, eje 0,1054 m, saturando v y ω a la vez). Antes, `_v` mandaba `2·dx` como velocidad de avance del cuerpo por el mezclador en lazo abierto, ignorando `dy` y el marco del mundo, y el robot apenas se movía.
- Leyes `_p`, sin sufijo, `pid`, `pose` y `reactive`: paso de posición `target_pose = pose + (dx, dy)` que sigue el controlador de posición (IPC o campo de fuerzas), como antes.

**Otras correcciones.** El driver se suscribe también a `<id>/target_pose` (el topic del supervisor, como en el driver del Crazyflie; `goal_pose` se retira al empezar la tarea de formación, así que los Khepera nunca recibían sus consignas previas a la formación). El controlador de campo de fuerzas calculaba un twist pero nunca mandaba los motores. Las órdenes `take_off`/`land`/`end`/`led-*` se ignoran en lugar de registrarse como error. Los publicadores desactivados en el YAML (`local_pose`, `mars_data`, …) ya no se usan sin comprobarlo. La consigna inicial ya no sobrescribe dos veces la `x`.

**Validado en Webots** (`basicTimeStep 20`): flota híbrida del configurador web (4 Crazyflie + 3 Khepera IV, `gradient_v`): el `global_error` de los Khepera pasa de 4,5–7 a ≤ 0,11 (antes se quedaba en 1,28) y el de los drones a ≤ 0,02; tres Khepera solos con `gradient_p`, `pid` por distancias, gradiente `pose` y `pid` `pose`: todas las parejas a menos de 2 cm de su distancia deseada; pastoreo (oveja reactiva) sin cambios, ya con la ruta nueva del plugin.

**Límite conocido, sin cambiar:** el IPC limita la orden de rueda a 1 rad/s (≈ 2 cm/s). Las fases cortas de posicionamiento previo (la plantilla híbrida del configurador da 4 s) no bastan para que los Khepera lleguen a sus huecos, y la ley por distancias puede quedarse entonces en una configuración equivocada; con 45 s converge.

**Límite conocido, sin cambiar:** con las leyes de paso de posición (`_p` o sin sufijo), cuando el paso baja de 1 cm la zona muerta del IPC para el robot. En `Demo_formation_webots.yaml` (4 Khepera IV, `gradient`) se forma el cuadrado (Σ error 16 → 0,28) pero queda un 7–10 % más grande. Aplicar esas leyes con la misma linealización por realimentación que `_v` lo quitaría, pero cambia la dinámica de los experimentos de Webots que ya usan esas leyes, así que queda a tu decisión.

## Tests

- `test_formation_config.py` (2026-11-22): formatos de `parse_relationship()`; valores por defecto de `resolve_driver_config()`; cada combinación de tarea y ley tiene su temporizador; se rechazan las leyes sin superficie; `_v` activa el modo velocidad y `_p` un paso de posición; se ignoran las órdenes de vuelo.
- `test_pid_controller.py`: `PIDController.update()`/`eval_threshold()`.
- `test_agent.py`: `Agent` contra un nodo/padre simulado mínimo.
- `colcon test`: pasan 24 y se omite 1, incluidos `flake8`/`pep257`/`copyright`.
- **Sin test**: `KheperaIVDriver` (socket TCP real al hardware) y su propia clase `Agent`.
