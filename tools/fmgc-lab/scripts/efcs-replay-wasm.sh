#!/bin/bash
# The ELAC / SEC replay (src/elac_replay.cpp, src/sec_replay.cpp) as wasm32-wasi command modules, with the generated
# ELAC, SEC and laws (the repository's fbw_a320/src/model) compiled the way fbw.wasm compiles them
# (fbw-a32nx/src/wasm/fbw_a320/build.sh, main compile: clang -flto -O2 for wasm32 with the MSFS SDK's wasi-sysroot libc,
# libm and libc++), run with node's WASI (V8) in the dev container. A difference between the recording and the native
# replay that this reproduces comes from the maths library or the compiler front end; one that remains comes from the
# MSFS ahead-of-time compilation of fbw.wasm (finding L2). wasm keeps denormals (the sim flushes them: --ieee natively).
# Needs build/cmake/gen-stock/elac_fields.gen.h and sec_fields.gen.h (scripts/build.sh stock=...).
# Usage: scripts/efcs-replay-wasm.sh build
#        scripts/efcs-replay-wasm.sh run elac|sec <file.fdr> [replay options]
set -euo pipefail
here="$(cd "$(dirname "$0")/.." && pwd)"
repo="$(cd "$here/../.." && pwd)"
lab=tools/fmgc-lab
out=$lab/build/wasm

case "${1:-}" in
  build)
    cd "$repo"
    exec ./scripts/dev-env/run.sh bash -c "$lab/scripts/efcs-replay-wasm.sh --in-container"
    ;;
  run)
    unit=${2:?unit}
    file=$(cd "$(dirname "${3:?file}")" && pwd)/$(basename "$3")
    shift 3
    image=$(grep -m1 '^IMAGE=' "$repo/scripts/dev-env/run.sh" | cut -d'"' -f2)
    exec docker run --rm -v "$repo":/external -v "$(dirname "$file")":/corpus:ro -w /external "$image" \
      node $lab/scripts/wasi-run.mjs /external/$out/$unit-replay.wasm "$@" "/corpus/$(basename "$file")"
    ;;
  --in-container) ;;
  *)
    echo "usage: $0 build | run elac|sec <file.fdr> [replay options]" >&2
    exit 2
    ;;
esac

cd "$repo"
wasm_src=fbw-a32nx/src/wasm/fbw_a320/src
zlib=fbw-common/src/wasm/fbw_common/src/zlib
gen=$lab/build/cmake/gen-stock
[ -f "$gen/elac_fields.gen.h" ] && [ -f "$gen/sec_fields.gen.h" ] ||
  { echo "error: $gen/elac_fields.gen.h or sec_fields.gen.h missing (scripts/build.sh stock=...)" >&2; exit 2; }
rm -rf "$out/obj-efcs" && mkdir -p "$out/obj-efcs/zlib" "$out/obj-efcs/model" "$out/obj-efcs/elac" "$out/obj-efcs/sec"
sysroot="$MSFS_SDK/WASM/wasi-sysroot"
flags=(-flto -O2 -DNDEBUG -target wasm32-unknown-wasi --sysroot "$sysroot" -D_MSFS_WASM=1 -D__wasi__ -D_LARGEFILE64_SOURCE
  -D_LIBCPP_HAS_NO_THREADS -D_WINDLL -D_MBCS -mthread-model single -fno-exceptions -fms-extensions -fvisibility=hidden
  -fdata-sections -fno-stack-protector -fstack-size-section -mbulk-memory -Werror=return-type
  -Wno-unused-command-line-argument)
cxx=(-std=c++20 -DNOMINMAX -Wno-ignored-attributes -Wno-macro-redefined)

(cd "$out/obj-efcs/zlib" && clang -c "${flags[@]}" -Wno-implicit-function-declaration -Wno-deprecated-non-prototype \
  -I "$repo/$zlib" "$repo/$zlib"/{adler32,crc32,deflate,gzclose,gzlib,gzread,gzwrite,infback,inffast,inflate,inftrees,trees,zutil}.c)

# the generated models, as fbw_a320/build.sh's main compile
(cd "$out/obj-efcs/model" && clang++ -c "${flags[@]}" "${cxx[@]}" -I "$repo/$wasm_src/model" \
  "$repo/$wasm_src/model"/{ElacComputer,ElacComputer_data,SecComputer,SecComputer_data,PitchNormalLaw,PitchAlternateLaw,PitchDirectLaw,LateralNormalLaw,LateralDirectLaw,look1_binlxpw,look2_binlxpw}.cpp)

lib="$sysroot/lib/wasm32-wasi"
for unit in elac sec; do
  (cd "$out/obj-efcs/$unit" && clang++ -c "${flags[@]}" "${cxx[@]}" -Wno-deprecated-enum-float-conversion \
    -I "$repo/$wasm_src/model" -I "$repo/$wasm_src" -I "$repo/$gen" -I "$repo/$lab/src" -I "$repo/$zlib" \
    "$repo/$lab/src/${unit}_replay.cpp")
  wasm-ld -O2 --lto-O2 --strip-debug --gc-sections -z stack-size=8388608 -L "$lib" "$lib/crt1-command.o" \
    "$out"/obj-efcs/zlib/*.o "$out"/obj-efcs/model/*.o "$out/obj-efcs/$unit"/*.o -lc++ -lc++abi -lc \
    "$lib/libclang_rt.builtins-wasm32.a" -o "$out/$unit-replay.wasm"
  ls -l "$out/$unit-replay.wasm"
done
