# AI, prompts, and costs

[Português do Brasil](../pt-BR/IA_PROMPTS_E_CUSTOS.md) · [Home](../../README.en.md)

The owner set requirements, evaluated the experience, and decided priorities. Codex contributed to implementation, testing, research, and integration. Project records call the Codex lead Astra and document bounded tasks with Sol and Luna. Antigravity appears in coordination and worktree records, while Neon appears in usage and planning records with insufficient token measurement. These names describe the observed environment and provide no basis for SKU pricing. Stable Audio 3 Small SFX generated some of the Foley.

Managed usage moved from blocking calls with preflight checks to a serial App Server that tracked quota and interrupted owned turns. A real one-second deadline check returned `interrupted`. In another window, snapshots climbed from 26% to 87% between checks and a physics worker reported a limit. Provider lag and per-turn attribution were undetermined. The local database contains 47 jobs and 259 state events, with no token counters in its schema. Events do not correspond to billable turns.

## Measured subtotal

Two Codex sessions that started on December 13, 2026 had JSONL events with cumulative counters. The calculation uses the last total per session, among 1,207 events with totals, with zero duplicate session files and zero invalid lines after project identification. Source format `event_msg/token_count → info.total_token_usage`. The subtotal covers local sessions identified by the project directory before December 15, 2026.

| Input | Cached input ⊂ input | Output | Reasoning ⊂ output | Total |
|---:|---:|---:|---:|---:|
| 158,235,758 | 156,005,888 | 411,214 | 158,094 | 158,646,972 |

Uncached input for these sessions was 2,229,870. Event frequency varies and the subtotal covers only the recovered sessions, workers, and providers. Cached and reasoning counts are already included in input and output. Quota percentages were left as observed percentages.

| Item | Attributable amount |
|---|---|
| ChatGPT Plus, multipurpose subscription | N/A |
| Google AI Pro, multipurpose subscription | N/A |
| API, credits, and any additional usage | N/A |
| Local GPU time and energy | N/A |
| Antigravity/Neon tokens and project-wide total | N/A |

Foley generation records documented local CUDA inference, seed, duration, and parameters. The reviewed material lacked receipts sufficient to calculate a cost. [Prompt index and excerpts for review](../prompts/README.md).
