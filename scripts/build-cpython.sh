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
REQUIRED_MODULES=(ssl ctypes bz2 lzma zlib sqlite3 decimal uuid readline curses dbm.gnu
  compression.zstd tkinter)
# Tcl/Tk for tkinter, built into the same prefix.
TCLTK_VERSION=9.0.4
TCL_SHA256=d0aed49230bc02a65c1e0229e65f34590a4b037ec40d546f32573b467f7551ea
TK_SHA256=d7a146d2917eb8b5cc95276dbf0e3d03c7464d2b19c1675357857c989301dbb4
TCLTK_URL="https://prdownloads.sourceforge.net/tcl"

repo=$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)
prefix="$repo/target/cpython-$VERSION"
work="$repo/target/cpython-build"
stamp="$prefix/.built-$SHA256-$TCL_SHA256-$TK_SHA256"

if [ -f "$stamp" ] && [ -x "$prefix/bin/python${VERSION%.*}" ]; then
  exit 0
fi

mkdir -p "$work"

# On failure, show the end of the newest build log: the build steps write only to logs.
trap 'rc=$?; if [ $rc -ne 0 ]; then log=$(ls -t "$work"/*.log 2>/dev/null | head -1); [ -n "$log" ] && { echo "--- $log" >&2; tail -40 "$log" >&2; }; fi' EXIT

# Downloads $1 to $work/$2 unless a copy with SHA-256 $3 is already there, then checks it.
fetch() {
  local url=$1 file="$work/$2" sum=$3
  if [ ! -f "$file" ] || ! echo "$sum  $file" | sha256sum -c --status; then
    curl -fsSL -o "$file.part" "$url"
    mv "$file.part" "$file"
  fi
  echo "$sum  $file" | sha256sum -c --status || {
    echo "$2 does not match its pinned SHA-256" >&2
    exit 1
  }
}

fetch "$URL" "Python-$VERSION.tar.xz" "$SHA256"
fetch "$TCLTK_URL/tcl$TCLTK_VERSION-src.tar.gz" "tcl$TCLTK_VERSION-src.tar.gz" "$TCL_SHA256"
fetch "$TCLTK_URL/tk$TCLTK_VERSION-src.tar.gz" "tk$TCLTK_VERSION-src.tar.gz" "$TK_SHA256"

source="$work/Python-$VERSION"
rm -rf "$source" "$work/tcl$TCLTK_VERSION" "$work/tk$TCLTK_VERSION" "$prefix"
tar -xJf "$work/Python-$VERSION.tar.xz" -C "$work"
tar -xzf "$work/tcl$TCLTK_VERSION-src.tar.gz" -C "$work"
tar -xzf "$work/tk$TCLTK_VERSION-src.tar.gz" -C "$work"

# make turns $$ into $; the quotes keep the recipe shell from expanding $ORIGIN. The first
# entry serves bin/ and lib/, the second the extension modules in lib/python3.x/lib-dynload.
origin_rpath="-Wl,-rpath,'\$\$ORIGIN/../lib' -Wl,-rpath,'\$\$ORIGIN/../../../lib'"

cppflags=""
ldflags="$origin_rpath"
pkgconfig="$prefix/lib/pkgconfig${PKG_CONFIG_PATH:+:$PKG_CONFIG_PATH}"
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
  cd "$work/tcl$TCLTK_VERSION/unix"
  CPPFLAGS="$cppflags" LDFLAGS="$ldflags" ./configure --prefix="$prefix" \
    > "$work/tcl-configure.log" 2>&1
  # The build runs the tclsh it has just made, whose run path points at the prefix that
  # does not exist yet: the build folder holds its library meanwhile.
  LD_LIBRARY_PATH="$PWD${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}" make -j"$(nproc)" \
    > "$work/tcl-make.log" 2>&1
  LD_LIBRARY_PATH="$PWD${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}" make install \
    > "$work/tcl-install.log" 2>&1
)
(
  cd "$work/tk$TCLTK_VERSION/unix"
  CPPFLAGS="$cppflags" LDFLAGS="$ldflags" ./configure --prefix="$prefix" --with-tcl="$prefix/lib" \
    --disable-xft > "$work/tk-configure.log" 2>&1
  LD_LIBRARY_PATH="$prefix/lib${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}" make -j"$(nproc)" \
    > "$work/tk-make.log" 2>&1
  LD_LIBRARY_PATH="$prefix/lib${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}" make install \
    > "$work/tk-install.log" 2>&1
)

(
  cd "$source"
  # The build imports each extension module from its build folder, where the $ORIGIN run
  # paths do not reach the prefix, and a system Tcl/Tk would be found instead: the prefix's
  # own lib folder is named outright as well.
  CPPFLAGS="$cppflags" LDFLAGS="$ldflags -Wl,-rpath,$prefix/lib" PKG_CONFIG_PATH="$pkgconfig" \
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
