# uned_kheperaiv_webots

Paquete `ament_python` que se mantiene por compatibilidad. Desde el 2026-11-22 el driver del Khepera IV virtual está en [`uned_kheperaiv_driver/webots_driver.py`](../uned_kheperaiv_driver/README_es.md) (misma organización que `uned_crazyflie_driver`).

## Estructura

- **`khepera_driver.py`**: alias que reexporta `uned_kheperaiv_driver.webots_driver.KheperaWebotsDriver`, para que los URDF que aún dicen `<plugin type="uned_kheperaiv_webots.khepera_driver.KheperaWebotsDriver">` (por ejemplo los ~100 URDF de `PhD_MRS_Thesis/mars_thesis_pkg/urdf/`) sigan funcionando. Los URDF nuevos deben usar `uned_kheperaiv_driver.webots_driver.KheperaWebotsDriver`.
- **`resources/`**: `kheperaiv.urdf`, `kheperaiv_IPC.urdf`, `kheperaiv_ForceField.urdf` (ya con la ruta nueva), `default_config.yaml`, `ros2control.yml`. No los referencia ningún launch del laboratorio; se conservan hasta que decidas si se retiran (ver `AUDIT.md`, rama `doc`).
- Se ha retirado el script `khepera_driver` de `console_scripts`, que apuntaba a un `main()` que nunca existió.

## Tests

Solo los tests de lint estándar `copyright`/`flake8`/`pep257`; pasan los 3. Los tests del driver están en `uned_kheperaiv_driver`.
