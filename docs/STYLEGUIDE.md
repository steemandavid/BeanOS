# Style Guide

## Code Formatting

This project enforces **automatic code formatting** using [`clang-format`](https://clang.llvm.org/docs/ClangFormat.html).

* The formatting rules are defined in the `.clang-format` file at the repository root.
* **CI Enforcement**: A GitHub Actions pipeline automatically checks code formatting using `clang-format` version **18**.

  ```yaml
  - uses: actions/checkout@v4
  - name: Run clang-format style check for C/C++/Protobuf programs.
    uses: jidicula/clang-format-action@v4.15.0
    with:
      clang-format-version: '18'
      check-path: './'
  ```
* To format code locally, run the provided script:

  ```bash
  ./format.sh
  ```

  This script applies formatting to the entire source tree.

> **Important:** All code must be formatted before submitting a pull request. The CI pipeline will fail if formatting issues are found.

## Conventions

- **Decisions apart from hardware.** A file that decides something is pure C, without ESP-IDF headers, and has tests in `tests/host`. The part that touches hardware stays thin.
- **Names:** `snake_case`, with the component in front of public functions (`bean_pyro_init`), `_t` behind types, capitals for constants. Put the unit in the name: `pulse_ms`, `height_dm`, `main_altitude_m`.
- **Comments** say why, not what. Refer to a rule with its number, such as `FL-12`, see [Requirement numbers](REQUIREMENTS.md).
- **Errors:** return `esp_err_t`. A failing part may not stop the rest: without WiFi the device still logs.
- **Never wait in the flight task.** No file, no WiFi, no `printf`.
- **A new setting** needs a line in `config_rules.c`, `default.json`, `conf_help.txt`, `web/index.html` and [Settings](CONFIGURATION.md). The tests check the first four.
- **Numbers in logs and frames** never change meaning. Add new ones at the end, in `flight_log.h` as well as in `tools/flightlog.py`.
- **Warnings are errors** in the PC tests, and the firmware must build without warnings.
