# Práctica 1 — Extracción y análisis de datos cinemáticos del UR3e con ROS 2

**Autores:** Sofía Fernández Pellón, Gaizka Carrasco y Joana Artetxe

---


## 1. Estructura del repositorio

```
ros_workspace/src/
├── practica1/                         # Paquete propio (ament_python)
│   ├── practica1/
│   │   ├── nodoSuscriptor.py          # Nodo suscriptor: cálculo, filtrado, CSV y publicación
│   │   ├── trayectoria01.py           # Trayectoria 1: movimiento Joint
│   │   ├── trayectoria02.py           # Trayectoria 2: Joint (posición inicial) + Lineal
│   │   ├── trayectoria03.py           # Trayectoria 3: Joint + Lineal + Circular
│   │   └── volver_posicion_inicial.py # Utilidad: devuelve el robot a la pose de inicio
│   └── ejemplos/control_robot.py      # Copia del ejemplo
└── practica1_interfaces/              # Paquete de interfaces (ament_cmake)
    └── msg/JointKinematics.msg        # Mensaje personalizado
```

Por defecto, los datos generados se guardan en
`~/ros_workspace/src/practica1/data/joint_states.csv`.

## 2. Cómo ejecutarlo

**0. Arrancar el entorno** (desde la raíz del repositorio):

```bash
lab.bat iniciar        # Windows
./lab.sh iniciar       # Linux
```

Abrir el escritorio en `http://localhost:6081` y conectar VS Code al contenedor (*Attach to Running Container*).

**1. Compilar** (dentro del contenedor):

```bash
cd ~/ros_workspace
colcon build
```

**2. Abrir 4 terminales.** En todas, primero:

```bash
cd ~/ros_workspace
source install/setup.bash
```

| Terminal | Comando | Para qué |
|---|---|---|
| 1 · Simulación | `ros2 launch launcher_robots_lab_robotica sim_203.launch.py` | Lanza el UR3e simulado + MoveIt |
| 2 · Suscriptor | `python src/practica1/practica1/nodoSuscriptor.py` | Lee, calcula y guarda los datos |
| 3 · Mensaje propio | `ros2 topic echo /practica1/joint_kinematics` | Ver el mensaje personalizado en vivo |
| 4 · Trayectorias | ver abajo | Mueve el robot |

Terminal 4:

```bash
cd ~/ros_workspace/src/practica1
export PYTHONPATH=$PYTHONPATH:$(pwd)
python practica1/trayectoria0X.py         (Cambiar Trayectoria0X.py por una de las 3) 
```

Al parar el suscriptor (`Ctrl+C`) se muestra cuántas muestras/filas se han guardado y la ruta del CSV.

## 3. Requisitos mínimos

| Requisito | Dónde se cumple |
|---|---|
| Suscriptor en tiempo real al estado de las articulaciones | `SuscriptorArticulaciones` en `nodoSuscriptor.py`, suscrito a `/joint_states` |
| Hasta 3 trayectorias con movimientos **Joint, Lineal y Circular** | `trayectoria01.py` (Joint), `trayectoria02.py` (Joint + Lineal en L), `trayectoria03.py` (Joint + Lineal + Circular de 36 puntos, r = 2 cm) |
| Posición, velocidad y aceleración con marca de tiempo, **separadas por trayectoria** | Las muestras no se dividen en archivos: cada fila lleva `run`, `trayectoria` y `time_s` |

**Cómo se calculan los datos:**

- **Tiempo:** se usa el sello del propio mensaje (`header.stamp`, en ns para no perder precisión). Si viene vacío, se usa el reloj del nodo. Se descartan muestras cuyo tiempo no avanza.
- **Posición:** directamente de `/joint_states`, buscando cada articulación **por nombre** (el orden del mensaje no está garantizado).
- **Velocidad:** la que publica `/joint_states`; si no viene o no es válida, se estima por diferencias finitas: `v = (q - q_anterior) / Δt`.
- **Aceleración:** por diferencias finitas de la velocidad: `a = (v - v_anterior) / Δt`.
- Al empezar una trayectoria o segmento nuevo se reinicia la referencia temporal, para **no mezclar derivadas entre trayectorias distintas**. Por eso la primera muestra de cada segmento no tiene aceleración (celda vacía en el CSV, `NaN` en el mensaje).

**Formato del CSV** (una fila por articulación y por instante):

```
run,trayectoria,time_s,joint_name,posicion,velocidad,aceleracion
```

- `run`: identificador único (UUID) de cada ejecución de un script de trayectoria.
- `trayectoria`: `trayectoria_01`, `trayectoria_02`, `trayectoria_03` o `volver_posicion_inicial`.
- Unidades: s, rad, rad/s, rad/s².

Las muestras no se almacenan en archivos distintos para cada trayectoria.
Todas las ejecuciones se guardan en el mismo CSV y se distinguen mediante
las columnas `run` y `trayectoria`:

- `trayectoria` identifica el recorrido ejecutado (`trayectoria_01`,
  `trayectoria_02` o `trayectoria_03`).
- `run` identifica una ejecución concreta mediante un UUID. Así, dos veces que
  se ejecute la misma trayectoria tienen valores de `run` diferentes.

Por ejemplo, las filas de una ejecución quedan asociadas a un mismo par
`run + trayectoria`. Esto permite filtrar los datos de una trayectoria concreta
o separar varias ejecuciones de la misma trayectoria sin mezclar sus marcas de
tiempo ni sus referencias cinemáticas.

## 4. Retos opcionales

### 4.1 Mensaje ROS 2 personalizado

Paquete `practica1_interfaces`, archivo `msg/JointKinematics.msg`:

```
float64   time_s
string[]  joint_names
float64[] posicion
float64[] velocidad
float64[] aceleracion
```

El suscriptor lo publica en **`/practica1/joint_kinematics`** con cada muestra guardada, empaquetando posición, velocidad y aceleración de las 6 articulaciones en un solo mensaje.

### 4.2 Ingesta inteligente (solo cuando el robot se mueve)

1. **¿Hay una trayectoria en curso?**
   
 Los scripts de trayectoria publican su estado en `/practica1/trajectory_status` (JSON con `active`, `run_id`, `trajectory_id`, `motion_type`). Para ello se añadió a `ControlRobot` el método `publicar_estado_trayectoria()`. El topic usa QoS `TRANSIENT_LOCAL` para que el suscriptor reciba el último estado aunque arranque después. Cada segmento se marca como activo al empezar y se desmarca **siempre** al terminar (`try/finally`), aunque falle.
 
2. **¿Se está moviendo de verdad?**

Aunque haya trayectoria activa, solo se guarda la muestra si alguna articulación supera:
   - un cambio de posición ≥ `0.001 rad` (`UMBRAL_MOVIMIENTO_RAD`), o
   - una velocidad ≥ `0.01 rad/s` (`UMBRAL_VELOCIDAD_RAD_S`).

Los periodos estáticos se ignoran por completo; el log indica cuándo empieza y se pausa el registro.

**Otros cambios en `ejemplos/control_robot.py`:** método `cerrar()` para parar el ejecutor y su hilo limpiamente, y log del código de error de MoveIt cuando no puede calcular la trayectoria cartesiana completa.

