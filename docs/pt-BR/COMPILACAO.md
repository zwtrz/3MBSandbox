[English](../en/BUILD.md) · [Início](../../README.md)

# Compilação e execução

O snapshot público inclui código, shaders, CMake e testes. A receita para reproduzir a versão histórica requer também o banco ADPCM `game/rev11_audio.hpp`, usado diretamente por `game/sound.cpp`. Esse cabeçalho permanece privado durante a revisão de distribuição. Os comandos abaixo descrevem a compilação verificada em cópias completas. Com apenas os arquivos públicos, o compilador falhará ao incluir o cabeçalho de áudio. A configuração verificada usa Visual Studio Build Tools 18 2026, carga **Desktop development with C++**, MSVC 14.50.35717 x64, Windows SDK 10.0.26100.0 com `fxc.exe`, CMake 4.2.3-msvc3 e Git. Python é opcional para ferramentas auxiliares e não é chamado pela suíte CTest nativa.

Com a fonte e o banco correspondente disponíveis, execute no PowerShell a partir da raiz da fonte.

```powershell
git clone https://github.com/jrouwe/JoltPhysics.git deps/JoltPhysics
git -C deps/JoltPhysics checkout --detach 9e53a3f9022842df8379c0df95ebfe501465287f
cmake -S . -B build/public -G "Visual Studio 18 2026" -A x64 "-DJOLT_SOURCE_DIR=$PWD/deps/JoltPhysics"
cmake --build build/public --config Release --parallel 6
ctest --test-dir build/public -C Release --output-on-failure -j 1
```

O clone de Jolt é o passo de rede. Aponte para um checkout limpo no mesmo commit se ele já estiver disponível. A build gera os cabeçalhos dos shaders. O jogo usa CPU Jolt e runtime MSVC estático, sem baixar som, modelos ou assets durante a compilação. Esta é uma receita de compilação funcional. Toolchains e metadados PE podem produzir hashes diferentes dos executáveis históricos.

Com um pacote autorizado, confira o SHA-256 do ZIP, extraia e abra `compressedgame.exe` em Windows x64 com suporte a Direct3D 11. Os avisos acompanham o arquivo. Executáveis sem assinatura podem gerar avisos do SmartScreen. [Checksums históricos](../releases/LIVING.md).
