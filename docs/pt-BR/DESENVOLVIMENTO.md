# História do desenvolvimento

[English](../en/DEVELOPMENT.md) · [Início](../../README.md)

O projeto partiu de uma pergunta técnica. Quanto de um sandbox de mundo aberto caberia em um executável nativo de menos de 15 MB? O limite incentivou receitas procedurais, shaders compilados junto do jogo, física integrada e áudio compacto. O projeto também testou como orientar agentes de IA com metas verificáveis e recursos limitados. As referências criativas citadas pelo proprietário foram .kkrieger para a restrição de tamanho, GTA, Garry’s Mod e Skyrim para sandbox e Caves of Qud para sistemas interligados.

Em 26 de novembro de 2026, os experimentos começaram com triângulo DX11 e instanciamento (`4167318`), malha determinística (`a5445d4`) e um cache limitado de irradiância (`fda30f7`). A avaliação de Jolt começou em `36f43b0`. No dia 27, `85e32dc` integrou cápsula, dobradiças, carregamento por regiões e manipulação. `c02ec9d` corrigiu o comportamento de pegar objetos após reproduzir a entrada que provocava o defeito. As trilhas de avaliação isolada foram mantidas separadas do executável principal.

Em 2 de dezembro, Network v5 (`3601170`) conectou ruas, lotes de vários pisos e interiores mobiliados a **New Game**. Em 4 de dezembro, os menus e slots versionados chegaram em `b096d01`. `236bb2e` conectou equipamentos, reivindicações e tráfego físico próximo. `5674a5e` e `e227d3e` levaram armários com dobradiças e estoque recuperável a lojas e outros interiores. A passagem bloqueada ao abrir armários e portas exigiu revisão de alcance e espaço de circulação.

Em 13 de dezembro, Rev13 recuperou o percurso de estoque, carro e comércio com reivindicação, recusa e acordo (`8b17d94`). A frota gerada associava aparência e dimensões físicas a sete classes. O checkpoint `6524908` passou nos percursos focados de fila e carga, mas falhou em duas rotas regionais. Neighborhood v6 (`e9a747f`) introduziu plantas residenciais versionadas. Auditorias constataram repetição e problemas de circulação.

Em 14 de dezembro, Living v7 reservou espaço para escadas, portas e torneiras e abriu pisos em edifícios de uso misto. A regressão intermediária `9e79252` travou a seed 137 em uma travessia. A correção `01ddc78` aguardou a abertura no trânsito antes de cruzar. O checkpoint passou na suíte de 48 testes. O preview `7a246d3` adicionou áudio posicional de água e animação de gotas. [Resultados e limites](TESTES_E_DESEMPENHO.md).

O proprietário orientou requisitos, prioridades e feedback de jogo. Os percursos automatizados ajudaram a localizar problemas, mas testes estreitos deixaram passar bloqueios de circulação, direção irregular e problemas de apresentação e som. A integração de branches, a repetição de contexto, os prompts extensos e as interrupções por quota aumentaram o trabalho de validação. O encerramento preserva o resultado como protótipo e estudo de caso. [Decisão de encerramento](LIMITACOES_E_ENCERRAMENTO.md).
