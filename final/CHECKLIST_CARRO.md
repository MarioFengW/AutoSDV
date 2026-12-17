# Pruebas en el carro C: proyecto final (opción 2, pasillo)

Una sesión: primero cada segmento por separado, luego la vuelta completa.
Coordenadas en metros, en el marco del mapa (`final/map`, el de la grabación
16_58_43). El origen (0, 0) es donde empezó el recorrido de mapeo, en el
pasillo de abajo.

## 0. Antes de ir (en el PC)

```bash
cd ~/lab3/team3/AutoSDV && git push        # sin esto el carro no ve los cambios
```

Material:
- batería cargada y control remoto;
- una persona con el control lista para tomar el mando en cada prueba;
- caja de ~0.3 m;
- cinta para marcar en el piso y un metro.

## 1. Preparar el carro (VNC)

```bash
cd <carpeta del repo en el carro>          # la misma de Lab 3
git status                                 # anota si hay cambios locales
git pull                                   # rama final-project
git log --oneline -1                       # debe coincidir con el último commit del PC
source scripts/env.sh
colcon build --base-paths src --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=Release \
    --packages-select autosdv_launch       # hay archivos nuevos en planning_rc/
```

Verifica, sin arrancar nada, que se carguen nuestros parámetros:

```bash
play_launch dump -o tmp/dump.yaml launch autosdv_launch autosdv.launch.yaml \
    vehicle_id:=car_b planning_profile:=rc map_path:=$PWD/final/map
grep -c "planning_rc/stop_line.param.yaml" tmp/dump.yaml          # >= 1
grep -c "planning_rc/static_obstacle_avoidance.param.yaml" tmp/dump.yaml   # >= 1
grep "max_speed_kmh" src/planning/autosdv_speed_limit/config/speed_limit.yaml   # 10
```

## 2. Arrancar y localizar

Atajos: `just final launch car_b` (or `car_c`: the car you are on) = `VEHICLE=car_b MAP=final/map lab3/run.sh`, `just final goal 2 --init`
= `python3 final/goal.py 2 --init`, `just final record` = `lab3/record_lap.sh`.

Terminal 1 (el carro en el que estés):
```bash
just final launch car_b
```

Coloca el carro en el **inicio del segmento** que vas a probar (tabla de
abajo), orientado en la dirección indicada. En la terminal 2:

```bash
source scripts/env.sh
python3 final/goal.py <segmento> --init    # pone la pose inicial y la ruta
```

- Mira en RViz que la nube del LiDAR coincida con el mapa. Si no coincide,
  usa 2D Pose Estimate y repite `goal.py <segmento>` sin `--init`.
- `goal.py` **nunca arranca el carro**: pulsa **Auto** tú cuando la ruta en
  RViz se vea bien.
- Antes de cada prueba, en la terminal 3: `lab3/record_lap.sh`. Al terminar,
  **Ctrl-C primero aquí** y después en `run.sh`. Anota el nombre del bag
  (`lab3/bags/rosbag2_...`) junto al número de prueba.

| segmento | inicio (x, y), mirando hacia | meta | dónde es |
|---|---|---|---|
| `1` parking | (15.0, −0.3), hacia −x (los elevadores) | (−1.5, −0.3) | pasillo de abajo, ~5 m antes de la esquina del pasillo derecho |
| `2` uturn | (−4.85, −3.0), hacia −y (los elevadores) | el mismo punto, hacia +y | pasillo corto de los elevadores, ~2 m después de entrar |
| `3` obstacle | (−4.85, −1.0), hacia +y | (−5.95, 22.0) | salida del pasillo de los elevadores, hacia el pasillo izquierdo |
| `4` speed | (−3.0, 25.6), hacia +x | (17.8, 25.6) | pasillo de arriba, ~3 m después de la esquina |
| `full` | como el 1 | como el 4 | demo completa |
| `home` | (17.8, 25.6) | (15.0, −0.3) | regreso al inicio, sin desafío |

## 3. Pruebas, en este orden

Anota en cada una: OK o FALLA, qué viste y el nombre del bag.

### P1: U-turn (`goal.py 2 --init`). La más arriesgada; va primero.
- El carro baja por el pasillo corto, gira dentro del cuarto de 4×4 m con
  **radio 1.4 m** y regresa por el mismo pasillo.
- Fíjate en:
  - si el carro gira **más abierto** que la ruta de RViz (la calibración de
    dirección del carro C es provisional);
  - la distancia mínima a las paredes;
  - si se detiene solo a mitad del giro.
- Si toca pared o se va abierto, toma el control y anota **dónde** y
  **cuánto** se abrió.

### P2: Parking (`goal.py 1 --init`)
- Debe frenar a ~0.7 m/s, girar a la derecha y **meterse en el primer hueco**
  detrás de la línea de pared del pasillo, y **detenerse ~3 s**. Debe parar a
  ~6 m del inicio y ~2.4 m a la derecha de la línea por la que venía, del todo
  dentro del hueco (mide ~0.85 m de fondo: quedan ~25 cm a cada lado). Luego
  sale con un giro a la izquierda, antes del pilar.
- Vigila la distancia a la pared del hueco y al pilar.
- Marca en el piso dónde quedó.

### P3: Obstáculo (`goal.py 3 --init`)
1. **Primero sin caja:** marca en el piso la línea por la que pasa el carro
   entre ~11.5 y ~13.5 m después de salir del pasillo de los elevadores
   (es la parte más ancha del pasillo izquierdo).
2. **Luego con la caja** sobre esa línea, a ~12.5 m. El carro debe frenar,
   **detenerse ~1 m antes**, quedarse quieto y seguir cuando alguien **quite
   la caja**. Espera unos 3–5 s antes de quitarla.
- Si el carro avanza poco a poco hacia la caja, toma el control y anótalo.

### P4: Velocidad (`goal.py 4 --init`)
- Primera vez a velocidad baja: pon `max_speed_kmh: 3.6` en
  `src/planning/autosdv_speed_limit/config/speed_limit.yaml` (se aplica solo,
  en ~1 s). Si todo va bien, vuelve a **10** y repite.
- Debe:
  - pasar el tope (~x 4.2, ~7 m después de la esquina) a ~1 m/s;
  - acelerar a 10 km/h (2.78 m/s) después del tope;
  - frenar hasta parar en x 17.8, justo antes de la entrada al pasillo derecho.
- Que se mantenga ≥ 1 s a 2.5 m/s o más lo mido yo en el bag.

### P5: Vuelta completa (`goal.py full --init`), grabando
- 1 → 2 → 3 → 4 sin tocar el carro (solo quitar la caja en el segmento 3).
- Después `goal.py home` y **Auto** para volver al inicio.
- Si sale bien, repítela 2–3 veces (videos para la presentación).

## 4. Qué traerme

- La lista de pruebas con OK/FALLA, lo que viste y el nombre de cada bag.
- Los bags copiados al PC en `lab3/bags/`.
- Fotos o video del U-turn y de dónde se detuvo en parking y ante la caja.

Con eso ajusto lo que falle: radio del U-turn, punto de parada del parking,
distancia ante la caja y tiempo a 2.78 m/s.
