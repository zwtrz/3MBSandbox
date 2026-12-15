# Proveniência de recursos / Asset provenance

## Português

Geometria, materiais, veículos, personagens e parte do áudio são reconstruídos por código e parâmetros. As compilações históricas de Living v7 e do preview de água usam `game/rev11_audio.hpp`, um banco compacto de amostras mono a 48 kHz com IMA ADPCM. As builds públicas usam áudio procedural e não incluem o banco de sons originais. Os arquivos de referência e pesos ficam fora da distribuição.

Onze eventos do banco são atribuídos a Stable Audio 3 Small SFX. Os onze eventos têm registros de geração por seed com a revisão `05ca3857881c94a2b84026b1111c537d78f5f9f0` e parâmetros registrados. Os doze arquivos de origem do banco, incluindo a gravação, foram verificados por hash. A remontagem reproduziu o cabeçalho ADPCM byte a byte. A licença efetiva do artefato de modelo prevê termos para uso do material do modelo, registro quando aplicável a uso comercial, e titularidade de saídas entre as partes na medida permitida por lei. O proprietário informou uso de demonstração e teste sem intenção de venda. A confirmação do aceite aplicável segue pendente. [Licença da revisão do modelo](https://huggingface.co/stabilityai/stable-audio-3-small-sfx/blob/05ca3857881c94a2b84026b1111c537d78f5f9f0/LICENSE.md).

O evento `marker` é atribuído a Vincent Sevedge (Tabasco), *Gunshot Sounds*, arquivo `cz.wav`. Foi recortado de 2,814 a 3,264 s, convertido em mono, filtrado em alta passagem a 45 Hz, editado na cauda e codificado em ADPCM. O ZIP original contém a gravação e o [aviso de Vincent Sevedge](licenses/Gunshot-Sounds-Notice.txt), que confirma CC BY 3.0 Unported. [Fonte indicada](https://opengameart.org/content/gunshot-sounds) · [CC BY 3.0](https://creativecommons.org/licenses/by/3.0/).

A [licença MIT](LICENSE) cobre o código e a documentação próprios na medida dos direitos do titular. As amostras externas seguem os termos de seus respectivos titulares. [Manifesto por recurso](docs/evidence/asset-manifest.json).

## English

Code and parameters reconstruct geometry, materials, vehicles, characters, and some audio. The historical Living v7 and water preview builds use `game/rev11_audio.hpp`, a compact 48 kHz mono IMA ADPCM sample bank. Public builds use procedural audio and exclude the original sound bank. Reference files and model weights stay outside distribution.

Eleven events in the bank are attributed to Stable Audio 3 Small SFX. All eleven events have generation records by seed at revision `05ca3857881c94a2b84026b1111c537d78f5f9f0` with parameters recorded. The twelve bank source files, including the recording, were verified by hash. Repacking reproduced the ADPCM header byte for byte. The license for that model artifact contains terms for use of model materials, registration where applicable to commercial use, and ownership of outputs as between the parties to the extent permitted by law. The owner reported demonstration and testing use with no intent to sell. Confirmation of the applicable acceptance remains pending. [License at the model revision](https://huggingface.co/stabilityai/stable-audio-3-small-sfx/blob/05ca3857881c94a2b84026b1111c537d78f5f9f0/LICENSE.md).

The `marker` event is attributed to Vincent Sevedge (Tabasco), *Gunshot Sounds*, file `cz.wav`. It was cut from 2.814 to 3.264 seconds, converted to mono, high-passed at 45 Hz, tail-shaped, and encoded as ADPCM. The original ZIP contains the recording and [Vincent Sevedge’s notice](licenses/Gunshot-Sounds-Notice.txt), which confirms CC BY 3.0 Unported. [Recorded source](https://opengameart.org/content/gunshot-sounds) · [CC BY 3.0](https://creativecommons.org/licenses/by/3.0/).

The [MIT license](LICENSE) covers original code and documentation to the extent of the rightsholder’s rights. External samples remain subject to their respective rightsholders’ terms. [Per-asset manifest](docs/evidence/asset-manifest.json).
