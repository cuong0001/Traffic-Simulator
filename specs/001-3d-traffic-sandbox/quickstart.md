# Quickstart: proving the feature works

Prerequisites: CMake 3.16+, a C++20 compiler, Ninja, a desktop browser. Node 22+
and Chrome for the client tests.

1. **Build**: `cmake -S . -B build -G Ninja && cmake --build build`
2. **Verify the engine**: `build/qa_simulation_suite`, about 4 minutes. Expect every line `PASS` and
   exit code 0. One test: `build/qa_simulation_suite performance`.
3. **Verify the client**: `npm install` in `tests/client` once, then
   `node --test "tests/client/*.test.mjs"`. Without the install, the browser tests say so and skip.
4. **Play**: `run.bat`, or `build/traffic_sandbox`. It opens the browser itself. Options:
   `--port N`, `--scenario id`, `--no-open`.
5. **By hand**: fly with `W A S D`; click a vehicle, press `F`, then `P`; press `F3`; pick the zone
   tool and drag along a road; press `Ctrl+Z`.
6. **Classic simulator still works**: `build/test_simulation_unit`, `run.bat classic`.
