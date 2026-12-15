# Development history

[Português do Brasil](../pt-BR/DESENVOLVIMENTO.md) · [Home](../../README.en.md)

The project began with a technical question. How much of an open-world sandbox could fit into a native executable under 15 MB? The limit encouraged procedural recipes, shaders compiled with the game, integrated physics, and compact audio. The project also tested how to direct AI agents with verifiable goals and limited resources. The owner's stated creative references were .kkrieger for the size constraint, GTA, Garry’s Mod, and Skyrim for sandbox play, and Caves of Qud for interconnected systems.

On November 26, 2026, the experiments began with a DX11 triangle and instancing (`4167318`), deterministic mesh generation (`a5445d4`), and a bounded irradiance cache (`fda30f7`). Jolt evaluation started in `36f43b0`. On November 27, `85e32dc` integrated a capsule, hinges, regional streaming, and object manipulation. `c02ec9d` repaired object pickup after reproducing the input that caused the fault. Isolated evaluation branches remained separate from the main executable.

On December 2, Network v5 (`3601170`) connected streets, multistory lots, and furnished interiors to **New Game**. Native menus and versioned slots landed in `b096d01` on December 4. `236bb2e` connected equipment, claims, and nearby physical traffic. `5674a5e` and `e227d3e` brought hinged cabinets and retrievable stock to shops and other interiors. Cabinets and door swings blocked passages and required reach and clearance work.

On December 13, Rev13 recovered the stock, car, and trade journey with claims, refusal, and settlement (`8b17d94`). Generated fleet recipes matched body appearance and physical dimensions across seven classes. Checkpoint `6524908` passed focused queue and cargo routes and failed two regional routes. Neighborhood v6 (`e9a747f`) introduced versioned residential plans. Audits found repetition and circulation problems.

On December 14, Living v7 reserved space around stairs, doors, and taps and opened mixed-use floors. Intermediate regression `9e79252` stalled on a crossing in seed 137. The `01ddc78` fix waited for a gap in traffic before crossing. The checkpoint passed the 48-test suite. Water preview `7a246d3` added positional water audio and animated droplets. [Results and limits](TESTS_AND_PERFORMANCE.md).

The owner directed requirements, priorities, and playtest feedback. Automated routes helped locate faults, while narrow checks missed circulation barriers, uneven driving behavior, and presentation and sound issues. Branch integration, repeated context, long prompts, and quota interruptions added verification work. Closure preserves the outcome as a prototype and case study. [Closure decision](LIMITATIONS_AND_CLOSURE.md).
