# README — Laboratorio PyBullet Showcase (Local GUI + DIRECT)

[![DOI](https://zenodo.org/badge/DOI/10.5281/zenodo.25427648.svg)](https://doi.org/10.5281/zenodo.25427648)

## 1. Propósito

Este laboratorio muestra capacidades clave de **PyBullet** en un flujo reproducible:

* Dinámica rígida, gravedad, colisiones, fricción y restitución.
* Carga y control de un robot articulado (KUKA iiwa).
* Cinemática inversa (IK) para mover el efector final.
* Articulaciones tipo bisagra (puerta) como **multibody con joint revolute**.
* Mini‑showcase final: robot empuja un objeto hacia una meta.

El laboratorio está diseñado para correr:

* En **GUI** (local) para visualización interactiva.
* En **DIRECT** (headless) para grabar animaciones en `./artifacts`.

Archivos principales:

* `laboratorio_pybullet_showcase_local.py`
* `environment.yaml`

---

## 2. Requisitos

* Conda (Miniconda/Anaconda)
* GPU no es obligatoria; PyBullet GUI usa OpenGL (tu driver del sistema)

---

## 3. Instalación (entorno Conda)

### 3.1 Crear entorno

```bash
conda env create -f environment.yaml
```

### 3.2 Activar

```bash
conda activate pybullet-lab
```

### 3.3 Verificación rápida

```bash
python -c "import pybullet as p; import pybullet_data; print('ok')"
```

---

## 4. Ejecución

### 4.1 Ejecutar todo (GUI)

Abre la ventana PyBullet y corre los 6 demos consecutivos.

```bash
python laboratorio_pybullet_showcase_local.py
```

### 4.2 Ejecutar un demo específico

Usa `--only` con: `01`, `02`, `03`, `04`, `05`, `06`.

Ejemplos:

```bash
python laboratorio_pybullet_showcase_local.py --only 01
python laboratorio_pybullet_showcase_local.py --only 02
python laboratorio_pybullet_showcase_local.py --only 03
python laboratorio_pybullet_showcase_local.py --only 04
python laboratorio_pybullet_showcase_local.py --only 05
python laboratorio_pybullet_showcase_local.py --only 06
```

### 4.3 Ejecutar headless (DIRECT) + grabación de animaciones

Esto no abre GUI. Guarda APNGs en `./artifacts`.

```bash
python laboratorio_pybullet_showcase_local.py --mode DIRECT --record
```

Ejecutar un demo específico en DIRECT y grabarlo:

```bash
python laboratorio_pybullet_showcase_local.py --mode DIRECT --record --only 05
```

---

## 5. Demos incluidos (qué esperar)

### Demo 01 — Caída y colisión de una caja

* Carga un plano.
* Crea una caja con masa y propiedades de fricción/restitución.
* Observa la caída y rebote.

**GUI**

```bash
python laboratorio_pybullet_showcase_local.py --only 01
```

**DIRECT + grabación**

```bash
python laboratorio_pybullet_showcase_local.py --mode DIRECT --record --only 01
```

---

### Demo 02 — Rampa y fricción (comparativo)

* Plano inclinado.
* Dos cajas idénticas con fricciones distintas.
* Observa que una resbala y la otra casi no.

**GUI**

```bash
python laboratorio_pybullet_showcase_local.py --only 02
```

**DIRECT + grabación**

```bash
python laboratorio_pybullet_showcase_local.py --mode DIRECT --record --only 02
```

---

### Demo 03 — Robot KUKA: inspección de joints + control por posición

* Carga `kuka_iiwa/model.urdf`.
* Lista articulaciones y límites.
* Mueve el robot a una postura objetivo con `POSITION_CONTROL`.

**GUI**

```bash
python laboratorio_pybullet_showcase_local.py --only 03
```

**DIRECT + grabación**

```bash
python laboratorio_pybullet_showcase_local.py --mode DIRECT --record --only 03
```

---

### Demo 04 — Robot KUKA: Cinemática inversa (IK) y trayectoria

* Define un objetivo circular para el efector final.
* Calcula IK con `calculateInverseKinematics`.
* Controla articulaciones para seguir la trayectoria.

**GUI**

```bash
python laboratorio_pybullet_showcase_local.py --only 04
```

**DIRECT + grabación**

```bash
python laboratorio_pybullet_showcase_local.py --mode DIRECT --record --only 04
```

---

### Demo 05 — Puerta con bisagra (multibody + joint revolute)

* Construye un poste (base) y un panel como link.
* La bisagra es un **joint revolute** real del multibody.
* Aplica una fuerza externa para abrir la puerta.

**GUI**

```bash
python laboratorio_pybullet_showcase_local.py --only 05
```

**DIRECT + grabación**

```bash
python laboratorio_pybullet_showcase_local.py --mode DIRECT --record --only 05
```

---

### Demo 06 — Mini‑showcase: empuje hacia una meta

* KUKA empuja un cubo hasta acercarlo a una meta.
* Métrica simple: distancia final en XY objeto→meta.

**GUI**

```bash
python laboratorio_pybullet_showcase_local.py --only 06
```

**DIRECT + grabación**

```bash
python laboratorio_pybullet_showcase_local.py --mode DIRECT --record --only 06
```

---

## 6. Dónde quedan las salidas

* En modo `DIRECT --record` se crea el directorio:

  * `./artifacts/`
* Ahí se guardan `.apng` por demo (si `numpngw` está instalado).

---

## 7. Problemas comunes y soluciones

### 7.1 No abre la ventana (GUI)

* Verifica que tu sistema tenga soporte OpenGL.
* En Linux, revisa que no estés en un entorno sin display (`$DISPLAY`).

Prueba rápida:

```bash
python -c "import pybullet as p; p.connect(p.GUI); p.disconnect(); print('GUI ok')"
```

### 7.2 `ImportError` de `numpngw` o `imageio`

* Si no vas a grabar, no son necesarios.
* Para grabar, asegúrate de crear el entorno con `environment.yaml`.

### 7.3 Quiero grabar GIF en lugar de APNG

* En el script existe `save_gif(...)`.
* Puedes cambiar el guardado en cada demo o añadir una bandera (si lo deseas).

---

## 8. Licencia
**Autor:** Mtro. Omar Francisco Velazquez Juárez
**Año:** 2026

Este proyecto se distribuye bajo **Creative Commons Attribution 4.0 International**.

* **SPDX-License-Identifier:** `CC-BY-4.0`
* **Nombre corto:** CC BY 4.0

**Requisito principal:** debes otorgar atribución adecuada, incluir referencia a la licencia e indicar si realizaste cambios.

Para el texto completo y oficial de la licencia, consulta:

* [https://creativecommons.org/licenses/by/4.0/](https://creativecommons.org/licenses/by/4.0/)
* [https://creativecommons.org/licenses/by/4.0/legalcode](https://creativecommons.org/licenses/by/4.0/legalcode)

