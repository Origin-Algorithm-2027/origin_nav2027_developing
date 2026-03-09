# AGENTS Guide for `origin_nav2026_developing`
This repository is a ROS 2 multi-package colcon workspace.
Use this as the default execution playbook for coding agents.

## Workspace Basics
- Workspace root: `origin_nav2026_developing`
- Source root: `src/`
- Build system: `colcon` + `ament_cmake` + `ament_python`
- Artifact directories: `build/`, `install/`, `log/` (do not edit manually)

## Environment Setup
Run from workspace root:
```bash
source /opt/ros/<distro>/setup.bash
colcon build --symlink-install
source install/setup.bash
```
- Replace `<distro>` with installed ROS 2 distro.
- Re-source `install/setup.bash` after successful builds.

## Build Commands
Build all:
```bash
colcon build --symlink-install
```
Build selected package(s):
```bash
colcon build --symlink-install --packages-select <pkg>
colcon build --symlink-install --packages-up-to <pkg>
```
Build with explicit CMake type when needed:
```bash
colcon build --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=Release
```

## Test Commands
Run all tests:
```bash
colcon test
colcon test-result --verbose
```
Run tests for one package:
```bash
colcon test --packages-select <pkg>
colcon test-result --verbose
```
Run one CTest/GTest target (single test):
```bash
colcon test --packages-select <pkg> --ctest-args -R <test_name> --output-on-failure
```
Concrete C++ example in this repo:
```bash
colcon test --packages-select costmap_converter --ctest-args -R test_costmap_polygons --output-on-failure
```
Run one Python test file via colcon:
```bash
colcon test --packages-select <python_pkg> --pytest-args test/test_flake8.py
```
Run one Python test function directly:
```bash
python3 -m pytest src/<python_pkg>/test/test_*.py::test_<name>
```

## Lint Commands
Most packages wire lint via `BUILD_TESTING` and `ament_lint_auto`.
Recommended lint flow:
```bash
colcon test --packages-select <pkg>
colcon test-result --verbose
```
Python lint examples:
```bash
colcon test --packages-select rm_serial --pytest-args test/test_flake8.py
colcon test --packages-select rm_serial --pytest-args test/test_pep257.py
colcon test --packages-select dec_tree --pytest-args test/test_flake8.py
```
Format C++ file where `.clang-format` exists:
```bash
clang-format -i <file>
```

## Style from Repository Configuration
Observed `.clang-format` settings in repo packages:
- `BasedOnStyle: Google`
- `ColumnLimit: 100`
- `BreakBeforeBraces: Custom`
- `PointerAlignment: Middle`
Observed `.clang-tidy` naming/check style:
- modernize/performance/readability checks enabled
- Class/Enum/Union: `CamelCase`
- Methods: `camelBack`
- Variables: `lower_case`
- Private/Protected members: `lower_case_`
- Global/static constants: `UPPER_CASE`
Python style enforcement is through ament flake8 + pep257 tests in multiple packages.

## Agent Code Style Rules

### Imports and Includes
- Keep imports/includes minimal and deterministic.
- Avoid wildcard imports.
- Keep include groups stable: std, third-party, project/ROS headers.

### Formatting
- Match existing style in touched files.
- Do not reformat unrelated code.
- Stay near 100 columns when practical.

### Types and Interfaces
- Respect each package's C++ standard (repo contains both C++14 and C++17 packages).
- Use `nullptr`, `override`, and const-correct signatures in C++ changes.
- Add Python type hints for new/edited functions when useful and non-disruptive.
- Do not change ROS msg/srv/action contracts unless explicitly requested.

### Naming Conventions
- C++ classes/types: `CamelCase`
- C++ methods: `camelBack`
- C++ variables: `lower_case`
- C++ private members: trailing underscore
- Python modules/functions/variables: `snake_case`
- Preserve existing topic/frame/parameter names unless task requires rename.

### Error Handling and Logging
- Validate external inputs (params, transforms, serial data, message fields).
- Prefer early returns over deep nesting on error paths.
- Use ROS logging (`RCLCPP_*`, node logger APIs), not raw `printf`.
- Log actionable context (topic, frame, parameter, or subsystem).
- Prefer safe degradation (return failure/skip cycle) over crashes.

## Testing Expectations for Changes
- Minimum: run package-scoped tests for each touched package.
- If shared libraries/interfaces change, run wider workspace tests.
- Always inspect `colcon test-result --verbose` and report failing test names.

## Package-Specific Notes
- `ament_lint_auto_find_test_dependencies()` is common; keep it intact.
- Vendor/third-party code exists (for example `Adaptive-LIO/thirdparty`); avoid style-only rewrites there unless requested.
- Some packages are mostly launch/config/plugin wrappers; keep edits focused.

## Cursor/Copilot Rules
Checked for additional instruction files:
- `.cursor/rules/`
- `.cursorrules`
- `.github/copilot-instructions.md`
Result: none found in this repository.

## Agent Checklist
- Identify touched package(s) first.
- Build narrowly using `--packages-select` or `--packages-up-to`.
- Run focused tests; use single-test commands while debugging.
- Expand to wider tests only when needed.
- Keep diffs minimal and avoid unrelated cleanup.
- Report exact commands run and remaining risks.
