#!/usr/bin/env bash
set -euo pipefail

cd "${1:?Pass the path to the MokaVM checkout}"
# Install only the modules used by the compiler and the Web Image plugin.
tasks=()
for module in core interop:core extension:{apis,spi,spi-util,processor} jso:{core,apis,impl} platform \
        metaprogramming:{api,impl} classlib tools:{core,deobfuscator-wasm-gc,devserver:client,gradle,junit} \
        relocated:libs:{asm,asm-analysis,asm-tree,asm-commons,asm-util,rhino,hppc}; do
    tasks+=(":${module}:publishToMavenLocal")
done
./gradlew --no-daemon --no-configuration-cache "${tasks[@]}" -x javadoc
