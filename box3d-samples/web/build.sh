#!/usr/bin/env bash
set -euo pipefail

cd "$(dirname "$0")/../.."

if [[ ! -d vendor/box3d/data ]]; then
    echo "Missing sample assets. Run git submodule update --init vendor/box3d." >&2
    exit 1
fi

# jMonkeyEngine PR #3132 provides both the WebGL2 backend and the Web Image plugin.
revision=1854e6800a66fcd4bddbc92f44a8698a7847f30e
engine="$PWD/.gradle/web/jmonkeyengine-$revision"
if [[ ! -d "$engine" ]]; then
    mkdir -p .gradle/web
    checkout=$(mktemp -d .gradle/web/checkout.XXXXXXXX)
    trap 'rm -rf "$checkout"' EXIT
    git -C "$checkout" init -q
    git -C "$checkout" remote add origin https://github.com/jMonkeyEngine/jmonkeyengine.git
    git -C "$checkout" config remote.origin.promisor true
    git -C "$checkout" config remote.origin.partialclonefilter blob:none
    git -C "$checkout" sparse-checkout set --no-cone '/*' '!/*/' '*.gradle' 'gradle.properties' \
        '/gradle/' '/jme3-nativeimage-plugin/' '/jme3-webimage-plugin/' '/jme3-webgl2/' \
        '/jme3-core/' '/jme3-effects/' '/jme3-networking/' '/jme3-plugins/' '/jme3-plugins-json*/' \
        '/jme3-desktop/' '/jme3-terrain/' '/jme3-jogg/'
    git -C "$checkout" fetch --no-tags --depth=1 origin "$revision"
    git -C "$checkout" checkout -q --detach FETCH_HEAD
    mv "$checkout" "$engine"
fi
if [[ "$(git -C "$engine" rev-parse HEAD)" != "$revision" ]]; then
    echo "Unexpected jMonkeyEngine checkout in $engine" >&2
    exit 1
fi

./gradlew --init-script box3d-samples/web/mokavm.gradle -PwebEngine="$engine" :box3d-samples:web:site "$@"
