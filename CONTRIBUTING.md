# Contributing & Engineering Standards

## Code Organization Rules

1. **Respect the 4-layer dependency DAG**:
   - `core` → no imports from `hardware`, `services`, or `server`
   - `hardware` → imports `core` only
   - `services` → imports `core`, `hardware`
   - `server` → imports `core`, `hardware`, `services`
2. **Zero external pip dependencies**: Keep `app/` pure Python 3.13 stdlib (only `can` and `pyAgxArm` are lazily imported inside `hardware/arm_driver.py` when connecting to real hardware).
3. **Type annotations & docstrings**: Use `from __future__ import annotations`, explicit type hints on public functions/methods, and concise docstrings.
4. **Atomic persistence**: Always write mutable JSON state through `core.config.atomic_write_json`.
5. **Frontend zero-build ES modules**: Keep browser code standard ES2022+ under `app/web/` and `app/web/js/`. Share kinematics strictly from `app/web/js/kinematics.js`.

## Commit Convention

Follow [Conventional Commits](https://www.conventionalcommits.org/):

- `feat(scope): ...` — new user-facing capability
- `fix(scope): ...` — bug fix
- `refactor(scope): ...` — architectural or code restructuring without changing external behavior
- `test(scope): ...` — test additions or updates
- `docs(scope): ...` — documentation changes
- `chore(scope): ...` — build, tooling, or config changes

## Pre-Commit Verification Checklist

```powershell
runtime\python.exe -X utf8 -m unittest discover -s tests -v
node --check app\web\ui.js
node --check app\web\scene.js
node --check app\web\vision.js
node --test tests\test_web_modules.mjs
```
