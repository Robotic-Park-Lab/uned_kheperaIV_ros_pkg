# uned_kheperaiv_webots

`ament_python` package kept for compatibility. Since 2026-11-22 the virtual Khepera IV driver lives in [`uned_kheperaiv_driver/webots_driver.py`](../uned_kheperaiv_driver/README.md) (same layout as `uned_crazyflie_driver`).

## Structure

- **`khepera_driver.py`**: alias that re-exports `uned_kheperaiv_driver.webots_driver.KheperaWebotsDriver`, so URDFs that still say `<plugin type="uned_kheperaiv_webots.khepera_driver.KheperaWebotsDriver">` (for example the ~100 URDFs in `PhD_MRS_Thesis/mars_thesis_pkg/urdf/`) keep working. New URDFs should use `uned_kheperaiv_driver.webots_driver.KheperaWebotsDriver`.
- **`resources/`**: `kheperaiv.urdf`, `kheperaiv_IPC.urdf`, `kheperaiv_ForceField.urdf` (already pointing to the new class path), `default_config.yaml`, `ros2control.yml`. Not referenced by the lab's launch files; kept until you decide whether to remove them (see `AUDIT.md`, `doc` branch).
- The broken `khepera_driver` console script (it pointed to a `main()` that never existed) has been removed.

## Tests

Only the standard `copyright`/`flake8`/`pep257` lint tests; 3/3 pass. The driver's own tests are in `uned_kheperaiv_driver`.
