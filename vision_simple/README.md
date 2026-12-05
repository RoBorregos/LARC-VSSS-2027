# Pipeline de visión (versión simple, sin ROS 2)

Un solo programa: cámara -> ArUco, color y forma -> ventana con las detecciones.

## Instalación

    python -m venv .venv
    .venv/bin/pip install -r requirements.txt     (Windows: .venv\Scripts\pip install -r requirements.txt)

## Correr desde VS Code

Abre esta carpeta en VS Code, elige el intérprete `.venv` y abre `main.py`.
Pulsa F5 (o el botón de ejecutar) y elige "Pipeline de visión".

## Controles

- `p`: guarda los umbrales actuales en `thresholds.yaml`.
- `q`: sale.

Las trackbars HSV están en la ventana "Vision"; la máscara se ve en "Mascara".

## Archivos

- `main.py`: cámara, bucle principal y ventanas.
- `detectores.py`: ArUco, color y forma (funciones puras, sin ROS).
- `thresholds.yaml`: ID de cámara, umbrales HSV, área mínima y circularidad.
