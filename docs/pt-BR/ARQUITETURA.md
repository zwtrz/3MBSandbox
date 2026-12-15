[English](../en/ARCHITECTURE.md) · [Início](../../README.md)

# Arquitetura

O executável C++20 para Windows usa Win32 para janelas e entrada, DX11 para renderização e Jolt CPU ligado estaticamente. O tick de simulação é de 60 Hz. A apresentação interpola estados de simulação; o ritmo de apresentação depende da carga, da janela e das opções de vídeo. Os shaders HLSL Shader Model 5 são compilados com `fxc` e incorporados ao executável.

| Módulos | Responsabilidade |
|---|---|
| `world.cpp`, `world_network.cpp`, `building_grammar.cpp` | Seeds, regiões, vias, lotes, plantas e geometria compartilhada |
| `main.cpp`, `renderer.cpp`, `irradiance.cpp` | Loop nativo, streaming, renderização, sombras e iluminação local aproximada |
| `physics.cpp`, `mobility.cpp`, `character_sim.cpp` | Corpos, cápsula, dobradiças, veículos e comportamento local |
| `session.cpp`, `gameplay.cpp`, `equipment.cpp`, `world_facts.cpp` | Estado da sessão, equipamento, carga, propriedade e comércio |
| `menu.cpp`, `persistence.cpp` | Menus, configurações, slots e estados serializados |
| `sound.cpp`, `music.cpp` | Mixer espacial, Foley procedural e áudio compacto |

```mermaid
flowchart LR
  G["Seed e versão de geração"] --> C["Chunks e receitas"]
  C --> R["DX11"]
  C --> P["Jolt CPU"]
  P <--> S["Sessão e interações"]
  S <--> F["Slots e persistência"]
```

Network v5, Neighborhood v6 e Living v7 são versões de geração. Slots antigos mantêm seu gerador. O leitor de estados `CGWORLD` aceita versões 1 a 12, sujeito às validações do formato. A aplicação guarda slots e opções em `%LOCALAPPDATA%/Compressedgame`. Esse formato de save tem versionamento próprio.

Veículos usam receitas de forma e chassi, com rodas animadas pelo deslocamento. Trânsito próximo pode usar corpos físicos, e o tráfego distante usa representação simplificada. A geometria de edifícios é paramétrica, com regras e predefinições de planta, fachada e uso. O conjunto inclui parâmetros feitos à mão e variações por seed. O banco de amostras é IMA ADPCM, com clipes de origens distintas. O áudio de água do preview usa o mixer e síntese procedural.

O harness Python com Git, estado SQLite e ferramentas MCP, os goals, as notas em Markdown/Obsidian e a busca QMD foram usados no desenvolvimento. O executável e a compilação nativa dispensam essas ferramentas e serviços.
