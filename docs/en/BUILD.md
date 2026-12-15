[Português do Brasil](../pt-BR/COMPILACAO.md) · [Home](../../README.en.md)

# Build and run

The public checkout includes code, shaders, CMake, and tests. The public build uses procedural effects and excludes the original sounds from the historical builds. The private header `game/rev11_audio.hpp` contains recordings and generated samples. A private copy that contains the header still builds in sample-bank mode. The verified configuration uses Visual Studio Build Tools 18 2026, the **Desktop development with C++** workload, x64 MSVC 14.50.35717, Windows SDK 10.0.26100.0 with `fxc.exe`, CMake 4.2.3-msvc3, and Git. Python is optional for auxiliary tools and the native CTest suite does not invoke it.

Run the following PowerShell commands from the root of the public checkout.

```powershell
git clone https://github.com/jrouwe/JoltPhysics.git deps/JoltPhysics
git -C deps/JoltPhysics checkout --detach 9e53a3f9022842df8379c0df95ebfe501465287f
cmake -S . -B build/public -G "Visual Studio 18 2026" -A x64 "-DJOLT_SOURCE_DIR=$PWD/deps/JoltPhysics"
cmake --build build/public --config Release --parallel 6
ctest --test-dir build/public -C Release --output-on-failure -j 1
```

Cloning Jolt is the network step. Point to a clean checkout at the same commit if one is already available. The build generates shader headers. The game uses CPU Jolt and the static MSVC runtime, and the build fetches no audio, models, or assets. This recipe produces a functional build. Toolchains and PE metadata can produce hashes that differ from the historical executables.

With an approved package, check the ZIP's SHA-256, extract it, and open `compressedgame.exe` on Windows x64 with Direct3D 11 support. Notices accompany the archive. Unsigned executables may trigger a SmartScreen warning. [Historical checksums](../releases/LIVING.md).
