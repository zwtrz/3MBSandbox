# Compressedgame

[English](README.en.md)

Protótipo experimental arquivado. O desenvolvimento ativo foi encerrado. Compressedgame explora um sandbox procedural com física, interiores e interações em um único executável nativo de menos de 15.000.000 bytes. A versão preservada é para Windows x64, usa Direct3D 11 e roda offline. O jogo permanece em inglês.

**Áudio da versão pública:** a compilação a partir deste repositório usa efeitos procedurais. Ela não inclui os sons originais dos builds históricos, como as gravações e amostras geradas do banco ADPCM.

Os modelos atuais de veículos, personagens e ferramentas são provisórios. O projeto previa modelos finais com direção do proprietário, apoio de outras ferramentas de IA e reconstrução local na abertura do jogo, inspirada em `.kkrieger`.

Em **New Game**, a versão Living v7 cria um mundo com ruas, casas, escritórios e tráfego. É possível abrir portas e armários, pegar objetos, dirigir, transportar carga, operar torneiras e negociar com um comerciante. A progressão inclui uma entrega inicial e um percurso experimental de propriedade, contestação e venda. O alcance desses sistemas depende do local e da seed.

| Ação | Controle |
|---|---|
| Movimento e visão | WASD e mouse |
| Correr, pular | Shift, Espaço |
| Interagir, pegar, entrar ou sair do carro | E |
| Soltar ou descarregar | Shift+E |
| Câmera do carro, freio de mão | V, Ctrl |
| Mapa, inventário, pausa | Tab, I, Esc |
| Salvar e carregar rapidamente | F5, F9 |

Living v7 é o candidato principal. A prévia de água acrescenta áudio posicional e gotas, com seis verificações focadas. [Notas e hashes](docs/releases/LIVING.md). O código C++, os shaders, o CMake e os testes estão disponíveis. Living v7 está na branch principal. A [prévia de água](https://github.com/zwtrz/3MBSandbox/tree/codex/water-preview) tem um snapshot separado. O código público compila com áudio procedural. O banco original e os executáveis históricos permanecem privados.

- [História do desenvolvimento](docs/pt-BR/DESENVOLVIMENTO.md)
- [Arquitetura](docs/pt-BR/ARQUITETURA.md)
- [Compilação e execução](docs/pt-BR/COMPILACAO.md)
- [Testes e desempenho](docs/pt-BR/TESTES_E_DESEMPENHO.md)
- [IA, prompts e custos](docs/pt-BR/IA_PROMPTS_E_CUSTOS.md)
- [Limitações e encerramento](docs/pt-BR/LIMITACOES_E_ENCERRAMENTO.md)

A direção do projeto, os playtests e as decisões de escopo vieram do proprietário. Ferramentas de IA participaram da implementação, pesquisa, documentação e produção de parte dos sons. O jogo usa Jolt Physics, de Jorrit Rouwe e colaboradores. [Licença MIT](LICENSE) · [Avisos de terceiros](THIRD_PARTY_NOTICES.md) · [Proveniência de recursos](ASSET_LICENSES.md).

[English](README.en.md)
