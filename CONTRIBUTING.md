# Contributing

Start with [B00](tests/test_plan.md): can you build, link and see neutral controls with motor power disconnected? Use the **First build report** issue form for a pass, failure or partial result. During review the forms may not be available on main; [open a blank issue](https://github.com/kingbunny95024/ESP32-Smart-Robot/issues/new) titled "First build: <board> / <result>" and include the same fields.

1. Check [known cases](tests/cases.md) before opening a bug. Include revision, tool versions, board/module markings, steps, expected and actual behavior and sanitized evidence. Separate observed failures from missing tests.
2. Branch from the agreed base. Before the firmware lands on main, reference PR #1. The grid is not MIT-licensed; see [artwork scope](docs/grid-provenance.md). Keep changes small and preserve third-party notices. Only submit original firmware code you can license under the [project terms](LICENSE); document separate rights for any asset.
3. Follow [the pinned build](docs/installation.md). Keep both Packet.h layouts compatible. Use non-blocking mode state machines, no long delays, and bounded memory. Build both ends and include sizes. For motor changes include raised-wheel neutral, direction and link-loss results or mark the PR blocked pending tests.
4. Review git diff --cached and git diff --cached --check. Never stage real MACs, serial numbers, private paths, personal logs, build output or local display overrides. Check Git author email before committing. Use a GitHub no-reply address if preferred.
5. Open a PR describing scope, risks and untested hardware. Build-only CI cannot verify motion. No automatic flashing or releases.
