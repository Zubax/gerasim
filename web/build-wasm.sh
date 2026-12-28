#!/bin/sh
# Builds the simulation core for the browser. Requires Rust with the components listed in rust-toolchain.toml, which rustup
# installs on its own, and wasm-bindgen-cli of the same version as in Cargo.lock.
set -eu
cd "$(dirname "$0")/.."
# The standard library is only distributed without the support of threads, and building it is an unstable feature.
export RUSTC_BOOTSTRAP=1
cargo build --release --target wasm32-unknown-unknown -p gerasim-wasm -Zbuild-std=std,panic_abort
wasm-bindgen --target web --out-dir web/src/wasm target/wasm32-unknown-unknown/release/gerasim_wasm.wasm
if [ -x web/node_modules/.bin/wasm-opt ]; then
    # Not --all-features, because this includes encodings that the browsers do not understand yet.
    web/node_modules/.bin/wasm-opt -O3 --enable-threads --enable-simd --enable-bulk-memory --enable-reference-types \
        --enable-nontrapping-float-to-int --enable-sign-ext --enable-mutable-globals --enable-multivalue \
        web/src/wasm/gerasim_wasm_bg.wasm \
        -o web/src/wasm/gerasim_wasm_bg.wasm
fi
