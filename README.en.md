# Compressedgame

[Português do Brasil](README.md)

Archived experimental prototype. Active development has ended. Compressedgame explores a procedural sandbox with physics, interiors, and interactions in one native executable under 15,000,000 bytes. The preserved version targets Windows x64, uses Direct3D 11, and runs offline. The game is in English.

**Public build audio:** builds from this repository use procedural effects. The original sounds from the historical builds, including recordings and generated samples in the ADPCM bank, are excluded.

The current vehicle, character, and tool models are placeholders. The plan called for final models directed by the owner, authored with other AI tools, and reconstructed locally at game startup, drawing on `.kkrieger`.

In **New Game**, Living v7 creates a world with streets, homes, offices, and traffic. You can open doors and cabinets, pick up objects, drive, carry cargo, operate taps, and trade with a clerk. Progression includes an introductory delivery and an experimental ownership, dispute, and sale route. The scope of these systems varies by location and seed.

| Action | Control |
|---|---|
| Move and look | WASD and mouse |
| Run, jump | Shift, Space |
| Interact, pick up, enter or exit a car | E |
| Drop or unload | Shift+E |
| Car camera, handbrake | V, Ctrl |
| Map, inventory, pause | Tab, I, Esc |
| Quick save and load | F5, F9 |

Living v7 is the main candidate. The water preview adds positional audio and droplets, with six focused checks. [Notes and hashes](docs/releases/LIVING.md). The C++ code, shaders, CMake build, and tests are available. The main branch contains Living v7. The [water preview](https://github.com/zwtrz/3MBSandbox/tree/codex/water-preview) has a separate snapshot. The public code builds with procedural audio. The original bank and historical executables remain private.

- [Development history](docs/en/DEVELOPMENT.md)
- [Architecture](docs/en/ARCHITECTURE.md)
- [Build and run](docs/en/BUILD.md)
- [Testing and performance](docs/en/TESTS_AND_PERFORMANCE.md)
- [AI, prompts, and costs](docs/en/AI_PROMPTS_AND_COSTS.md)
- [Limitations and closure](docs/en/LIMITATIONS_AND_CLOSURE.md)

The owner directed the project, playtested it, and made scope decisions. AI tools contributed to implementation, research, documentation, and some sounds. The game uses Jolt Physics by Jorrit Rouwe and contributors. [MIT license](LICENSE) · [Third-party notices](THIRD_PARTY_NOTICES.md) · [Asset provenance](ASSET_LICENSES.md).

[Português do Brasil](README.md)
