# Testing and performance

[Português do Brasil](../pt-BR/TESTES_E_DESEMPENHO.md) · [Home](../../README.en.md)

| Checkpoint | Historical evidence |
|---|---|
| Rev13 fleet `6524908` | 36/38 in 195.08 s. `expansion_42` and `expansion_999` failed. |
| Rev13 `4b6640a` | 40/40 Release in 229.28 s. No queue impacts on seeds 42 and 137. Regional probes counted 2, 0, and 1 contacts on 42, 137, and 999. |
| Intermediate Living `9e79252` | 47/48. A crossing stalled `living_137` after settlement. |
| Living `01ddc78` | 48/48 Release in 246.50 s, serial, muted audio, 1080p capture. |
| Preview `7a246d3` | Six focused checks. House and office tours on 42 and 137, plus input/audio on 42 and the sound proof. On and off tap gain was checked with game output muted. |

The audit sampled 12 seeds × 4 regions. In v6, 308 of 595 houses were flagged. In Living v7, 776 buildings passed including offices, with 318 one-floor, 376 two-floor, and 82 three-floor buildings. The checks covered 1,295 tap approaches and 579 structural signatures based on area and adjacency. Coverage describes circulation and structure in the samples, with furnishing still incomplete. On seeds 42 and 137, the tours reached 8 and 10 house rooms and 15 and 12 mixed-use rooms, respectively. Cargo and trade routes exercised chunk eviction and return with no measured drift or duplicate reward.

## Public builds with procedural audio

| Variant | Built commit | Release CTest | EXE bytes | EXE SHA-256 |
|---|---|---:|---:|---|
| [Living v7](../evidence/public-procedural-living.txt) | `240a507` | 48/48 in 255.02 s | 2,911,744 | `7e1c993bdff89b4add59b605e26589314ecb866a9c75e887da6a6d9c6ba1cbd4` |
| [Water preview](../evidence/public-procedural-water.txt) | `2033f4d` | 48/48 in 254.48 s | 2,913,280 | `aa9a725b813ad038c455cc0a6b04b02df70fc249da0a33cdd514e0baff629a23` |

Both builds came from clean copies without the original bank. Both passed the seed 42 replay from a directory containing only the EXE. The audio proof confirmed procedural synthesis and zero reference clips. The hashes identify these rebuilds, which differ from the historical builds.

## Closure rebuild

A clean copy of `01ddc78`, with all files required by the suite including the historical E11 fixture, passed 48/48 in 250.95 s. A seed 42 replay returned exit code zero from a directory initially containing only the EXE. The save profile was isolated. The rebuilt executable is 3,003,392 bytes and its SHA-256 is `E7928F2B5A36FD43ED0238EA929C62CDD8673FE601DF074C550C15C39A4F9DBB`. This verification applies to the rebuild. [Selected log](../evidence/closure-living-ctest.txt).

The preview rebuild from `7a246d3` recorded 48/48 in 254.62 s in a serial run with audio muted. The EXE-only replay returned exit code 0. The new EXE is 3,004,928 bytes with SHA-256 `03C8C74D5FF8A4848D7BCBF35FC940EAC2B1BA5E9C4161D455415A5EB2EE2143`. The preview's historical evidence remains the six checks above. [Selected log](../evidence/closure-water-ctest.txt).

## Living city timing

i7-11800H, RTX 3070 Laptop GPU, 1080p, seed 42, four serial runs of 30 seconds with the first 3 seconds excluded. Use `--city-pacing DIR --neighborhood --uncapped --seed 42` / `--city-pacing DIR --living --uncapped --seed 42`. All runs recorded zero focused samples.

| Version | Mean throughput (FPS) | p95 (ms) | p99 (ms) | Slowest 1% (FPS) | Mean GPU (ms) |
|---|---:|---:|---:|---:|---:|
| v6 | 549.41 | 11.99 | 17.72 | 55.72 | 1.773 |
| v7 | 560.26 | 11.95 | 17.69 | 55.77 | 1.734 |
| v7 | 552.84 | 11.98 | 17.64 | 55.59 | 1.763 |
| v6 | 555.43 | 11.97 | 17.73 | 55.75 | 1.752 |

The slowest 1% is the reciprocal of mean frame time in the slowest percentile. GPU timers measure recorded GPU work, and application throughput measures background frame processing. The 144 FPS slowest-1% goal and the 180/240 FPS visible-play targets remain unverified. Recorded peak chunk installation time was 24.48 ms for v7 and 21.00 ms for v6. The cause of the tails remains open.

[Selected records](../evidence/README.md) · [Hashes](../releases/LIVING.md)
