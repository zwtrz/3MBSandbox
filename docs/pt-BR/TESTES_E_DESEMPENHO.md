# Testes e desempenho

[English](../en/TESTS_AND_PERFORMANCE.md) · [Início](../../README.md)

| Checkpoint | Evidência histórica |
|---|---|
| Rev13 frota `6524908` | 36/38 em 195,08 s. Falharam `expansion_42` e `expansion_999`. |
| Rev13 `4b6640a` | 40/40 Release em 229,28 s. Filas sem impactos nas seeds 42 e 137. Sondas regionais contaram 2, 0 e 1 contatos em 42, 137 e 999. |
| Living intermediário `9e79252` | 47/48. Travessia interrompeu `living_137` depois do acordo. |
| Living `01ddc78` | 48/48 Release em 246,50 s, serial, áudio mutado, captura a 1080p. |
| Preview `7a246d3` | Seis checks focados. Tours de casa e escritório em 42 e 137, entrada/áudio em 42 e prova de som. Checks de ganho ativo e inativo de torneiras ocorreram com saída de jogo mutada. |

A auditoria varreu 12 seeds × 4 regiões. Em v6, 308 de 595 casas foram sinalizadas. Em Living v7, o teste passou para 776 edifícios incluindo escritórios, sendo 318 de um piso, 376 de dois e 82 de três. Houve 1.295 posições verificadas de acesso a torneiras e 579 assinaturas estruturais baseadas em área e adjacência. A cobertura mede circulação e estrutura nas amostras, com mobiliário ainda incompleto. Nas seeds 42 e 137, os percursos entraram em 8 e 10 cômodos residenciais e 15 e 12 cômodos de edifícios mistos, respectivamente. Carga e comércio foram exercitados com descarregamento de chunks e retorno sem deriva medida ou recompensa duplicada.

## Builds públicas com áudio procedural

| Variante | Commit compilado | CTest Release | Bytes do EXE | SHA-256 do EXE |
|---|---|---:|---:|---|
| [Living v7](../evidence/public-procedural-living.txt) | `240a507` | 48/48 em 255,02 s | 2,911,744 | `7e1c993bdff89b4add59b605e26589314ecb866a9c75e887da6a6d9c6ba1cbd4` |
| [Water preview](../evidence/public-procedural-water.txt) | `2033f4d` | 48/48 em 254,48 s | 2,913,280 | `aa9a725b813ad038c455cc0a6b04b02df70fc249da0a33cdd514e0baff629a23` |

As duas builds foram feitas a partir de cópias limpas, sem o banco original. Ambas passaram no replay da seed 42 a partir de uma pasta contendo apenas o EXE. A prova de áudio confirmou a síntese procedural e zero clipes de referência. Os hashes identificam essas recompilações, que são distintas dos builds históricos.

## Recompilação de encerramento

Uma cópia limpa de `01ddc78`, com os arquivos exigidos pela suíte incluindo o fixture histórico E11, passou 48/48 em 250,95 s. Um replay da seed 42 saiu com código zero em uma pasta que inicialmente continha só o EXE. O perfil de saves foi isolado. O executável recompilado tem 3.003.392 bytes e SHA-256 `E7928F2B5A36FD43ED0238EA929C62CDD8673FE601DF074C550C15C39A4F9DBB`. Esta verificação se refere à recompilação. [Log selecionado](../evidence/closure-living-ctest.txt).

A recompilação do preview a partir de `7a246d3` registrou 48/48 em 254,62 s, em execução serial com áudio mutado. O replay com apenas o EXE terminou com código zero. O EXE novo tem 3.004.928 bytes e SHA-256 `03C8C74D5FF8A4848D7BCBF35FC940EAC2B1BA5E9C4161D455415A5EB2EE2143`. Os resultados históricos do preview continuam sendo os seis checks acima. [Log selecionado](../evidence/closure-water-ctest.txt).

## Temporização de cidade em Living

i7-11800H, RTX 3070 Laptop GPU, 1080p, seed 42, quatro passagens seriais de 30 s com os primeiros 3 s excluídos. Use `--city-pacing DIR --neighborhood --uncapped --seed 42` / `--city-pacing DIR --living --uncapped --seed 42`. Todas as passagens tiveram zero amostras em foco.

| Versão | Throughput médio (FPS) | p95 (ms) | p99 (ms) | 1% mais lento (FPS) | GPU média (ms) |
|---|---:|---:|---:|---:|---:|
| v6 | 549.41 | 11.99 | 17.72 | 55.72 | 1.773 |
| v7 | 560.26 | 11.95 | 17.69 | 55.77 | 1.734 |
| v7 | 552.84 | 11.98 | 17.64 | 55.59 | 1.763 |
| v6 | 555.43 | 11.97 | 17.73 | 55.75 | 1.752 |

O 1% mais lento é o inverso da média dos tempos no centésimo mais lento. A GPU mede trabalho registrado por temporizadores, e o throughput da aplicação mede quadros processados em segundo plano. A meta de 144 FPS no 1% mais lento e as metas de 180/240 FPS em jogo visível continuam sem comprovação. O maior tempo registrado para instalação de chunks foi 24,48 ms em v7 e 21,00 ms em v6. A origem das caudas segue aberta.

[Registros selecionados](../evidence/README.md) · [Hashes](../releases/LIVING.md)
