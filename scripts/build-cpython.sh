#!/usr/bin/env bash
# Builds the pinned CPython that cw-addins embeds into <repo>/target/cpython-<version>.
#
# The source tarball comes from python.org and is checked against its SHA-256 before use.
# The result is relocatable: libpython is found through an $ORIGIN-relative run path.
#
# Libraries for the optional modules are taken from the system. Extra install prefixes (for
# example a user-level package manager) can be listed, colon-separated, in
# CPYTHON_DEP_PREFIXES; each prefix's include/, lib/ and lib/pkgconfig are searched.
#
# The build fails when any module in REQUIRED_MODULES cannot be imported afterwards.
# Running it again with the same version and an intact result does nothing.
set -euo pipefail

VERSION=3.14.7
SHA256=3b48dac8fb59f62eaa67ac83c1eb12bda1b7a08406dd286e252c11a66be27f81
URL="https://www.python.org/ftp/python/${VERSION}/Python-${VERSION}.tar.xz"
REQUIRED_MODULES=(ssl ctypes bz2 lzma zlib sqlite3 decimal uuid readline curses dbm.gnu)

repo=$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)
prefix="$repo/target/cpython-$VERSION"
work="$repo/target/cpython-build"
stamp="$prefix/.built-$SHA256"

if [ -f "$stamp" ] && [ -x "$prefix/bin/python${VERSION%.*}" ]; then
  exit 0
fi

mkdir -p "$work"
tarball="$work/Python-$VERSION.tar.xz"
if [ ! -f "$tarball" ] || ! echo "$SHA256  $tarball" | sha256sum -c --status; then
  curl -fsSL -o "$tarball.part" "$URL"
  mv "$tarball.part" "$tarball"
fi
echo "$SHA256  $tarball" | sha256sum -c --status || {
  echo "the CPython tarball does not match its pinned SHA-256" >&2
  exit 1
}

source="$work/Python-$VERSION"
rm -rf "$source" "$prefix"
tar -xJf "$tarball" -C "$work"

cppflags=""
# make turns $$ into $; the quotes keep the recipe shell from expanding $ORIGIN.
ldflags="-Wl,-rpath,'\$\$ORIGIN/../lib'"
pkgconfig="${PKG_CONFIG_PATH:-}"
openssl=()
IFS=: read -r -a dep_prefixes <<< "${CPYTHON_DEP_PREFIXES:-}"
for dep in "${dep_prefixes[@]}"; do
  [ -n "$dep" ] || continue
  cppflags="$cppflags -I$dep/include"
  ldflags="$ldflags -L$dep/lib -Wl,-rpath,$dep/lib"
  pkgconfig="$dep/lib/pkgconfig${pkgconfig:+:$pkgconfig}"
  if [ -f "$dep/include/openssl/ssl.h" ] && [ ${#openssl[@]} -eq 0 ]; then
    openssl=(--with-openssl="$dep" --with-openssl-rpath=auto)
  fi
done

(
  cd "$source"
  CPPFLAGS="$cppflags" LDFLAGS="$ldflags" PKG_CONFIG_PATH="$pkgconfig" \
    ./configure --prefix="$prefix" --enable-shared --with-ensurepip=no \
    "${openssl[@]}" > "$work/configure.log" 2>&1
  make -j"$(nproc)" > "$work/make.log" 2>&1
  make install > "$work/install.log" 2>&1
)

python="$prefix/bin/python${VERSION%.*}"
missing=()
for module in "${REQUIRED_MODULES[@]}"; do
  "$python" -c "import $module" > /dev/null 2>&1 || missing+=("$module")
done
if [ ${#missing[@]} -gt 0 ]; then
  echo "the CPython build lacks these modules: ${missing[*]}" >&2
  echo "install their development libraries or list their prefixes in CPYTHON_DEP_PREFIXES" >&2
  exit 1
fi

touch "$stamp"
