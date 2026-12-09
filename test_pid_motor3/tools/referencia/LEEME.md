# Copia de referencia de `robot.py`

`robot.py` (la cinemática del robot) no está en este repo ni en `larc-vsss-2026`.
Esta carpeta tiene una copia exacta del archivo que me pasaste, para que las pruebas de cinemática tengan contra qué compararse.

- `tools/verificar_cinematica.py` usa esta copia si no le pasas otra con `--robot-py <ruta>`.
- Si cambias `robot.py` en el proyecto de estrategia (por ejemplo, porque Emi cambió los ángulos en el CAD), corre esto para comparar contra el archivo nuevo y regenerar los casos de la prueba unitaria:

```bash
python verificar_cinematica.py --robot-py <ruta>/robot.py --generar-header
```

No edites esta copia a mano: si cambia el original, vuelve a copiarlo.
