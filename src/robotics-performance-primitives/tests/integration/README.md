# Integration tests

Live tests for the simulated robot and full stack: guardrails, online calibration,
ESDF mapping, semantic fusion, scripted manipulation, and VLA manipulation. Run
them with `scripts/rpp_integration_tests.py`; see the
[integration tests guide](../../docs/testing/integration-tests.md).

| Path        | Contents                                                                       |
| ----------- | ------------------------------------------------------------------------------ |
| `config/`   | Pass and fail limits and scripted scenarios                                    |
| `harness/`  | ROS test client, simulator ground truth, teleop driver, and checks             |
| `rviz/`     | RViz layout used by `--rviz`                                                   |
| `unit/`     | Offline tests for the test client (`python3 -m pytest tests/integration/unit`) |
| `test_*.py` | Live integration tests, skipped without `--live`                               |
