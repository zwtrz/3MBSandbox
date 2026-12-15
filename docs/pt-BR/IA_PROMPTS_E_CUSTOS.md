# IA, prompts e custos

[English](../en/AI_PROMPTS_AND_COSTS.md) · [Início](../../README.md)

O proprietário definiu requisitos, avaliou a experiência e decidiu as prioridades. Codex participou de implementação, testes, pesquisa e integração. Os registros do projeto chamam a direção Codex de Astra e registram trabalhos delimitados com Sol e Luna. Antigravity aparece na coordenação e nos worktrees; Neon aparece nos registros de uso e planejamento, com medição de tokens insuficiente. Esses nomes descrevem o ambiente observado e não permitem precificar SKUs. Stable Audio 3 Small SFX é o gerador de áudio usado em parte do Foley.

O uso gerenciado passou de chamadas bloqueantes com checagem prévia a um App Server serial com acompanhamento de quota e interrupção de turns próprios. Um teste real de prazo de um segundo retornou `interrupted`. Em outra janela, snapshots subiram de 26% para 87% entre consultas, e um worker de física reportou limite. O atraso do provedor e o consumo por turn ficaram indeterminados. O banco local conta 47 jobs e 259 eventos de estado, com esquema sem contadores de tokens. Os eventos não equivalem a turns faturáveis.

## Subtotal medido

Duas sessões Codex que começaram em 13/12/2026 tiveram eventos JSONL com totais cumulativos. Foram usados os últimos totais por sessão, entre 1.207 eventos com total, com zero arquivos duplicados de sessão e zero linhas inválidas após identificar o projeto. Formato de origem `event_msg/token_count → info.total_token_usage`. O subtotal cobre as sessões locais identificadas pelo diretório do projeto antes de 15/12/2026.

| Entrada | Entrada em cache ⊂ entrada | Saída | Raciocínio ⊂ saída | Total |
|---:|---:|---:|---:|---:|
| 158.235.758 | 156.005.888 | 411.214 | 158.094 | 158.646.972 |

Entrada sem cache nesse recorte: 2.229.870. A frequência dos eventos varia, e o subtotal não abrange todas as sessões, workers ou provedores. Os contadores de cache e raciocínio já integram entrada e saída. Nenhum valor de quota foi convertido em tokens ou em dinheiro.

| Item | Valor atribuível |
|---|---|
| ChatGPT Plus, assinatura multiuso | N/D |
| Google AI Pro, assinatura multiuso | N/D |
| API, créditos e eventual consumo adicional | N/D |
| Horas de GPU local e energia | N/D |
| Tokens de Antigravity/Neon e total do projeto | N/D |

A geração de Foley registrou execução local em CUDA, seed, duração e parâmetros. Ausência de um recibo no material revisto não prova custo zero. [Índice de prompts e trechos para revisão](../prompts/README.md).
