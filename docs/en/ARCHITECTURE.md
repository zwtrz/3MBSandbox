[Português do Brasil](../pt-BR/ARQUITETURA.md) · [Home](../../README.en.md)

# Architecture

The Windows C++20 executable uses Win32 for windows and input, DX11 for rendering, and statically linked Jolt CPU. Simulation runs at 60 Hz. Presentation interpolates simulation states, with pacing affected by load, window state, and video settings. Shader Model 5 HLSL is compiled with `fxc` and embedded in the executable.

| Modules | Responsibility |
|---|---|
| `world.cpp`, `world_network.cpp`, `building_grammar.cpp` | Seeds, regions, streets, lots, plans, and shared geometry |
| `main.cpp`, `renderer.cpp`, `irradiance.cpp` | Native loop, streaming, rendering, shadows, and approximate local lighting |
| `physics.cpp`, `mobility.cpp`, `character_sim.cpp` | Bodies, capsule, hinges, vehicles, and local behavior |
| `session.cpp`, `gameplay.cpp`, `equipment.cpp`, `world_facts.cpp` | Session state, equipment, cargo, ownership, and trade |
| `menu.cpp`, `persistence.cpp` | Menus, settings, slots, and serialized state |
| `sound.cpp`, `music.cpp` | Spatial mixer, procedural Foley, and compact audio |

```mermaid
flowchart LR
  G["Seed and generation version"] --> C["Chunks and recipes"]
  C --> R["DX11"]
  C --> P["Jolt CPU"]
  P <--> S["Session and interactions"]
  S <--> F["Slots and persistence"]
```

Network v5, Neighborhood v6, and Living v7 are generation versions. Older slots retain their generator. The `CGWORLD` reader accepts versions 1 through 12 subject to format validation. The application keeps slots and settings in `%LOCALAPPDATA%/Compressedgame`. The save format has its own versioning.

Vehicle recipes describe body shape and chassis, with wheel animation driven by travel. Nearby traffic can use physical bodies, and distant traffic uses a simplified representation. Building geometry is parametric, with rules and presets for layouts, facades, and uses. It combines hand-authored parameters with seed variation. The IMA ADPCM bank combines clips of several origins. Preview water audio uses the mixer and procedural synthesis.

The vehicle, character, and tool models in the prototype were created as placeholders. The owner planned to personally direct the creation of final models using other kinds of AI tools. Following the initial design inspired by `.kkrieger`, the intent was to encode the final models as compact recipes and reconstruct their geometry when the game opened. AI tools would be used during authoring. The executable would remain independent of them. This final production stage remained a proposal.

The Python harness with Git, SQLite state, and MCP tools, goals, Markdown/Obsidian notes, and QMD search supported development. The executable and native build run independently of those tools and services.
