#!/bin/bash
# ci-tools.sh NAME...: install build tools on the Intel macOS runner, each at a fixed version and sha256.
#
# Not `brew install`: Homebrew stopped making Intel bottles, so it compiles ccache's dependencies (openssl, llvm,
# rust, python) until the job times out, and the next version of any other tool here goes the same way.
# ccache is the project's own release. The others are the last Intel bottles, the files brew installed in package run
# 44428615674, put where brew puts them.
set -euo pipefail

prefix=/usr/local
[ "$(uname -sm)" = "Darwin x86_64" ] || { echo "ci-tools.sh: Intel macOS runner only" >&2; exit 1; }
work=$(mktemp -d)
trap 'rm -rf "$work"' EXIT

fetch() { # url sha256
  # The token is the anonymous one ghcr.io asks for; it is not sent to any other host.
  local auth=()
  case "$1" in https://ghcr.io/*) auth=(-H 'Authorization: Bearer QQ==') ;; esac
  curl -fsSL --retry 3 ${auth[@]+"${auth[@]}"} -o "$work/archive" "$1"
  echo "$2  $work/archive" | shasum -a 256 -c - >/dev/null
}

bottle() { # name version sha256
  local keg="$prefix/Cellar/$1/$2" file old new
  fetch "https://ghcr.io/v2/homebrew/core/$1/blobs/sha256:$3" "$3"
  mkdir -p "$prefix/Cellar" "$prefix/opt"
  tar xzf "$work/archive" -C "$prefix/Cellar"
  ln -sfn "$keg" "$prefix/opt/$1"
  for file in "$keg"/bin/*; do
    # A bottle names its libraries by placeholder; brew fills them in when it pours one.
    if [ ! -L "$file" ]; then
      for old in $(otool -L "$file" 2>/dev/null | awk '/@@HOMEBREW_/ {print $1}' || true); do
        new=${old/@@HOMEBREW_PREFIX@@/$prefix}
        new=${new/@@HOMEBREW_CELLAR@@/$prefix/Cellar}
        [ -e "$new" ] || { echo "$1: the runner has no $new" >&2; exit 1; }
        chmod u+w "$file"
        install_name_tool -change "$old" "$new" "$file"
      done
    fi
    ln -sf "$file" "$prefix/bin/"
  done
}

for tool in "$@"; do
  case "$tool" in
    ccache)
      v=4.14.4
      fetch "https://github.com/ccache/ccache/releases/download/v$v/ccache-$v-darwin.tar.gz" \
        de1429cbcd37d761c5b01153aa99f6f7df7b9a6796d0bd6661bea72782954c72
      tar xzf "$work/archive" -C "$work" --strip-components 1
      install -m 755 "$work/ccache" "$prefix/bin/ccache"
      ccache --version ;;
    dtc)
      bottle dtc 1.8.1 12e87f7f007759ce7137f039520358afeb48aae1d8f52c4a4bfe5f1acfb4f31c
      dtc --version ;;
    lzfse)
      bottle lzfse 1.0 8a0c25ee34291e5de716920b58d6b25846edbea682b3434ffecc406d667a3ce3
      echo lzfse | lzfse -encode | lzfse -decode ;;
    mtools)
      bottle mtools 4.0.49 befcc246e976f5f2669e27e33ef9a5b9a01745d5cf0dae4ed94e7f85d09c420d
      mcopy --version ;;
    nasm)
      bottle nasm 3.02 c5d1b6674c2e03de920175e8c0a9ad219ab710640a95e9f420bba6868fec3449
      nasm -v ;;
    acpica)
      bottle acpica 20260408 6b9e1d1110bfba1109e1414a60f935f367b7dcb5123c706da37bcf5a560a963f
      iasl -v ;;
    *) echo "ci-tools.sh: unknown tool $tool" >&2; exit 1 ;;
  esac | awk 'NF && n++ < 3 {print}'
done
