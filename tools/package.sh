#!/usr/bin/env bash
# Builds the packages of the desktop app (`desktop/`, the UI of `app/apps/desktop` with the kernel in its process) for
# every target this machine can build, and writes them with their checksums into one directory.
#
#     tools/package.sh                                  # every target of this machine, every format of each
#     tools/package.sh --target linux-x86_64 --format deb --format appimage
#     tools/package.sh --list                           # what this machine builds, and stop
#     tools/package.sh --out /some/directory            # instead of dist/desktop/<version>
#
# A target is an operating system and a processor; it is built once (in release, by `cargo tauri build`, or by cargo
# itself if every format asked for is an archive), on a machine of its operating system, and every format of the target
# packs that one binary:
#
#     target            built on                               formats
#     linux-x86_64      Linux x86_64                           appimage deb rpm flatpak snap tar.gz
#     linux-aarch64     Linux aarch64                          appimage deb rpm flatpak snap tar.gz
#     windows-x64       Windows x64, Linux x86_64              nsis zip, and msi on Windows
#     windows-x86       Windows x64, Linux x86_64              nsis zip, and msi on Windows
#     windows-arm64     Windows x64 or ARM64, Linux x86_64     nsis zip
#     macos-x86_64      macOS                                  dmg
#     macos-aarch64     macOS                                  dmg
#     macos-universal   macOS                                  dmg
#     freebsd-x86_64    FreeBSD x86_64                         tar.gz
#
# The bundler of Tauri makes the installers (appimage, deb, rpm, msi, nsis, dmg); this script the archives (tar.gz, the
# portable zip of Windows); Flatpak and Snap repack the deb. Every Windows target gets an NSIS installer and a portable
# zip; an MSI only where WiX runs, which is Windows, and not for ARM64, for which the WiX Toolset 3 of the bundler makes
# no installer. On Linux the Windows targets are cross-compiled with cargo-xwin (clang, lld, and the C runtime and SDK
# of Microsoft, which it downloads), and NSIS is the system's `makensis`. Every file is named
# `purrametric-<version>-<target>.<extension>` (`-portable.zip`, `-setup.exe`); `SHA256SUMS.txt` lists the checksums of
# every file in the directory. Every package carries a directory `licenses` (tools/notices.py).
#
# Needs: Rust (rustup, which installs the toolchain of the repository and the targets), Node and npm (the page; `npm ci`
# runs once if `app/node_modules` is missing), for the formats of the bundler, Flatpak and Snap the Tauri CLI of the
# shell's version (`cargo install tauri-cli@2.13.1 --locked`; it does not compile on FreeBSD, whose archive does without
# it), Python 3 (the licenses, the portable zip). On Linux the libraries of the webview (`libwebkit2gtk-4.1-dev`,
# see the README), for the Windows targets `cargo-xwin` (`cargo install cargo-xwin@0.25.0 --locked`), `clang`, `lld` and
# `nsis`, for flatpak `flatpak` and `flatpak-builder` (the GNOME runtime is installed from Flathub for the user), for
# snap `snapcraft` with LXD, in which it builds (`sudo lxd init --auto`, the user in the group `lxd`). On Windows the
# build tools of Visual Studio with the compilers of every Windows target; the bundler downloads WiX and NSIS itself.
# Runs in bash 3.2 (macOS).
#
# Where systemd runs for the user, every build runs under a memory limit of its own (`BUILD_MEMORY_LIMIT`). The script
# stops at the first failure with a status other than 0.

set -euo pipefail

root=$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)
desktop=$root/desktop
app=$root/app
packaging=$desktop/packaging

# The version of the Tauri CLI the shell is built with: that of its crate `tauri` (desktop/Cargo.toml), whose major and
# minor version the CLI must share.
TAURI_CLI_VERSION=2.13.1

# The name of the program, and the reverse domain name of the app (desktop/tauri.conf.json5).
BINARY=purrametric
APP_ID=de.purrametric.Purrametric

# The memory a build may take: what every compilation of the repository is started with, or what the environment names.
# Linking the kernel and the shell as one unit takes about 6 GB on x86_64, and on aarch64 more than 8.
BUILD_MEMORY_LIMIT=${BUILD_MEMORY_LIMIT:-8G}

# The processors whose C runtime and SDK of Microsoft cargo-xwin downloads, as its names them: those of every Windows
# target (x64, x86, ARM64), so that the three share one download. Its default leaves out x86.
XWIN_ARCHITECTURES=x86,x86_64,aarch64

# Where the licenses a target's packages carry are written, one directory per target, relative to `desktop/` (as the
# bundler takes the files of a package); git ignores it.
LICENSES=gen/licenses

# Where the bundler finds the GNOME runtime of the Flatpak.
FLATHUB=https://dl.flathub.org/repo/flathub.flatpakrepo

usage() {
  echo "usage: tools/package.sh [--target <target>]... [--format <format>]... [--out <directory>] [--list]" >&2
  exit 2
}

fail() {
  echo "package: $*" >&2
  exit 1
}

say() {
  echo "package: $*"
}

# The operating system of this machine, as the targets name it.
host_os() {
  case $(uname -s) in
    Linux) echo linux ;;
    Darwin) echo macos ;;
    FreeBSD) echo freebsd ;;
    MINGW* | MSYS* | CYGWIN*) echo windows ;;
    *) fail "no desktop app for the system $(uname -s)" ;;
  esac
}

# The processor of this machine, as the targets name it. Windows reports its processor in an environment variable,
# because the shell of Git for Windows may run emulated.
host_arch() {
  local machine
  if [[ $(host_os) == windows ]]; then
    machine=${PROCESSOR_ARCHITEW6432:-${PROCESSOR_ARCHITECTURE:-}}
  else
    machine=$(uname -m)
  fi
  case $machine in
    x86_64 | amd64 | AMD64) echo x86_64 ;;
    aarch64 | arm64 | ARM64) echo aarch64 ;;
    *) fail "no desktop app for the processor $machine" ;;
  esac
}

# The targets this machine builds.
host_targets() {
  case $(host_os)-$(host_arch) in
    linux-x86_64) echo linux-x86_64 windows-x64 windows-x86 windows-arm64 ;;
    linux-aarch64) echo linux-aarch64 ;;
    windows-x86_64) echo windows-x64 windows-x86 windows-arm64 ;;
    windows-aarch64) echo windows-arm64 ;;
    macos-*) echo macos-aarch64 macos-x86_64 macos-universal ;;
    freebsd-x86_64) echo freebsd-x86_64 ;;
    *) fail "this machine ($(host_os) $(host_arch)) builds no target" ;;
  esac
}

# The Rust target of a target.
triple_of() {
  case $1 in
    linux-x86_64) echo x86_64-unknown-linux-gnu ;;
    linux-aarch64) echo aarch64-unknown-linux-gnu ;;
    windows-x64) echo x86_64-pc-windows-msvc ;;
    windows-x86) echo i686-pc-windows-msvc ;;
    windows-arm64) echo aarch64-pc-windows-msvc ;;
    macos-x86_64) echo x86_64-apple-darwin ;;
    macos-aarch64) echo aarch64-apple-darwin ;;
    macos-universal) echo universal-apple-darwin ;;
    freebsd-x86_64) echo x86_64-unknown-freebsd ;;
    *) fail "no target $1; see tools/package.sh --list" ;;
  esac
}

# The Rust targets whose standard library a target needs: the universal binary of macOS joins two.
std_targets_of() {
  case $1 in
    macos-universal) echo aarch64-apple-darwin x86_64-apple-darwin ;;
    *) triple_of "$1" ;;
  esac
}

# The formats of a target on this machine.
formats_of() {
  case $1 in
    linux-*) echo appimage deb rpm flatpak snap tar.gz ;;
    windows-arm64) echo nsis zip ;;
    windows-*) if [[ $(host_os) == windows ]]; then echo msi nsis zip; else echo nsis zip; fi ;;
    macos-*) echo dmg ;;
    freebsd-*) echo tar.gz ;;
    *) fail "no target $1" ;;
  esac
}

# The bundle of Tauri a format needs, if it needs one: its own, or the deb that Flatpak and Snap repack.
bundle_of() {
  case $1 in
    appimage | deb | rpm | msi | nsis | dmg) echo "$1" ;;
    flatpak | snap) echo deb ;;
    tar.gz | zip) ;;
    *) fail "no format $1" ;;
  esac
}

# The end of the name of a format's file, after `purrametric-<version>-<target>`.
suffix_of() {
  case $1 in
    appimage) echo .AppImage ;;
    nsis) echo -setup.exe ;;
    zip) echo -portable.zip ;;
    *) echo ".$1" ;;
  esac
}

# The extension of the file the bundler writes for a bundle, in its directory `bundle/<bundle>`.
bundle_extension() {
  case $1 in
    appimage) echo AppImage ;;
    nsis) echo exe ;;
    *) echo "$1" ;;
  esac
}

# Whether a word is one of the following words.
contains() {
  local word=$1
  shift
  local each
  for each in "$@"; do
    [[ $each == "$word" ]] && return 0
  done
  return 1
}

# Runs a command under the memory limit of builds where systemd runs for the user, else as it is.
limited() {
  if [[ $memory_limit == yes ]]; then
    systemd-run --user --scope --quiet -p MemoryMax="$BUILD_MEMORY_LIMIT" "$@"
  else
    "$@"
  fi
}

# The SHA-256 checksums of files in the format of `sha256sum`, with whichever tool the system has.
checksums() {
  if command -v sha256sum >/dev/null; then
    sha256sum "$@"
  elif command -v shasum >/dev/null; then
    shasum -a 256 "$@"
  else
    fail "neither sha256sum nor shasum"
  fi
}

# Python 3, as the system names it.
python() {
  if command -v python3 >/dev/null; then
    python3 "$@"
  elif command -v python >/dev/null; then
    command python "$@"
  else
    fail "no Python 3"
  fi
}

# The one file the bundler wrote for a bundle of the current version: `<bundle dir>/<anything with the version>.<ext>`.
bundle_file() {
  local triple=$1 bundle=$2
  local dir=$target_dir/$triple/release/bundle/$bundle
  local found=()
  local file
  for file in "$dir"/*"$version"*."$(bundle_extension "$bundle")"; do
    [[ -e $file ]] && found+=("$file")
  done
  ((${#found[@]} == 1)) || fail "expected one $bundle of version $version in $dir, found ${#found[@]}"
  echo "${found[0]}"
}

# The program of a target as the build wrote it.
program_of() {
  local triple=$1 target=$2
  case $target in
    windows-*) echo "$target_dir/$triple/release/$BINARY.exe" ;;
    *) echo "$target_dir/$triple/release/$BINARY" ;;
  esac
}

# Writes the licenses the packages of a target carry: the application's, the fonts', and the notices of the packages
# of others in its program (tools/notices.py).
write_licenses() {
  local target=$1
  local triples=() triple
  for triple in $(std_targets_of "$target"); do
    triples+=(--triple "$triple")
  done
  python "$root/tools/notices.py" --out "$desktop/$LICENSES/$target" "${triples[@]}"
}

# Puts the program of a target and its licenses into a fresh directory `<work>/<name>`.
stage_program() {
  local triple=$1 target=$2 name=$3
  local staged=$work/$name
  rm -rf "$staged"
  mkdir -p "$staged"
  cp "$(program_of "$triple" "$target")" "$staged/"
  cp -r "$desktop/$LICENSES/$target" "$staged/licenses"
  cp "$desktop/icons/128x128.png" "$staged/$BINARY.png"
}

# The archive of a target for Linux and FreeBSD: the program, its icon and the licenses, in a directory of its name.
make_tar() {
  local triple=$1 target=$2 out=$3
  local name=$BINARY-$version-$target
  stage_program "$triple" "$target" "$name"
  tar -C "$work" -czf "$out" "$name"
}

# The portable zip of a target for Windows: the program and the licenses, in a directory of its name.
make_zip() {
  local triple=$1 target=$2 out=$3
  local name=$BINARY-$version-$target
  stage_program "$triple" "$target" "$name"
  rm -f "$out"
  (cd "$work" && python -m zipfile -c "$out" "$name")
}

# The Flatpak of the deb: the GNOME runtime from Flathub, the program and its files from the deb.
make_flatpak() {
  local deb=$1 out=$2
  command -v flatpak-builder >/dev/null || fail "flatpak needs flatpak-builder"
  local dir=$work/flatpak
  rm -rf "$dir"
  mkdir -p "$dir"
  cp "$packaging/flatpak/$APP_ID.yml" "$packaging/linux/$APP_ID.metainfo.xml" "$dir/"
  cp "$deb" "$dir/$BINARY.deb"
  flatpak remote-add --user --if-not-exists flathub "$FLATHUB"
  limited flatpak-builder --user --install-deps-from=flathub --force-clean --disable-rofiles-fuse \
    --repo="$dir/repo" --state-dir="$dir/state" "$dir/build" "$dir/$APP_ID.yml"
  flatpak build-bundle --runtime-repo="$FLATHUB" "$dir/repo" "$out" "$APP_ID"
}

# The Snap of the deb: the program and its files from the deb, on the GNOME extension of Snapcraft.
make_snap() {
  local deb=$1 out=$2
  command -v snapcraft >/dev/null || fail "snap needs snapcraft"
  local dir=$work/snap
  rm -rf "$dir"
  mkdir -p "$dir/snap"
  sed "s/@VERSION@/$version/" "$packaging/snap/snapcraft.yaml" >"$dir/snap/snapcraft.yaml"
  cp "$deb" "$dir/$BINARY.deb"
  # Snapcraft writes only into the project's directory, named relative to it (the project may be mounted elsewhere).
  (cd "$dir" && limited snapcraft pack --output "$BINARY.snap")
  mv "$dir/$BINARY.snap" "$out"
}

# Ends the script unless the Tauri CLI of the shell's version is installed.
require_tauri_cli() {
  local cli
  cli=$(cd "$desktop" && cargo tauri --version 2>/dev/null) ||
    fail "no Tauri CLI; cargo install tauri-cli@$TAURI_CLI_VERSION --locked"
  [[ $cli == "tauri-cli $TAURI_CLI_VERSION" ]] ||
    fail "$cli instead of tauri-cli $TAURI_CLI_VERSION; cargo install tauri-cli@$TAURI_CLI_VERSION --locked"
}

# Builds the program of a target without the bundler, as `cargo tauri build --no-bundle` does: the page
# (`beforeBuildCommand` of the shell's configuration), then the shell with the feature that makes it carry the page
# instead of loading it from the development server. The second argument is the cargo to build with.
build_program() {
  local triple=$1 cargo=$2
  (cd "$app" && npm run build --workspace @purrametric/desktop)
  (cd "$desktop" && XWIN_ARCH=$XWIN_ARCHITECTURES limited \
    "$cargo" build --release --target "$triple" --features tauri/custom-protocol)
}

# Builds one target with the formats asked for it, into the output directory.
build_target() {
  local target=$1
  shift
  local formats=("$@")
  local triple
  triple=$(triple_of "$target")

  local bundles=() format bundle
  for format in "${formats[@]}"; do
    # shellcheck disable=SC2046 # one word per format
    contains "$format" $(formats_of "$target") || fail "$target has no format $format; it has $(formats_of "$target")"
    bundle=$(bundle_of "$format")
    if [[ -n $bundle ]] && { ((${#bundles[@]} == 0)) || ! contains "$bundle" "${bundles[@]}"; }; then
      bundles+=("$bundle")
    fi
  done

  ((${#bundles[@]} == 0)) || require_tauri_cli
  say "$target: building ($triple) for ${formats[*]}"
  # shellcheck disable=SC2046 # one word per Rust target
  rustup target add $(std_targets_of "$target") >/dev/null
  write_licenses "$target"
  # What the shell's configuration leaves to this script: the licenses of the target, and the version of the MSI, which
  # takes numbers only: those of the application's version, without a suffix such as `-alpha.1`.
  local resources="\"resources\":{\"$LICENSES/$target/\":\"licenses/\"}"
  local msi_version="\"windows\":{\"wix\":{\"version\":\"${version%%[-+]*}\"}}"
  local config="{\"bundle\":{$resources,$msi_version}}"
  # A Windows target on another system is cross-compiled: cargo-xwin runs cargo with Microsoft's C runtime and SDK.
  local runner=()
  if [[ $target == windows-* && $(host_os) != windows ]]; then
    command -v cargo-xwin >/dev/null || fail "$target needs cargo-xwin on $(host_os); cargo install cargo-xwin --locked"
    runner=(--runner cargo-xwin)
  fi
  if ((${#bundles[@]} == 0)); then
    build_program "$triple" "${runner[1]:-cargo}"
  else
    # The AppImage's tools run as AppImages themselves, which need FUSE unless they unpack themselves first.
    (cd "$desktop" &&
      XWIN_ARCH=$XWIN_ARCHITECTURES APPIMAGE_EXTRACT_AND_RUN=1 limited \
        cargo tauri build ${runner[@]+"${runner[@]}"} --target "$triple" --config "$config" \
        --bundles "$(IFS=,; echo "${bundles[*]}")")
  fi

  local out
  for format in "${formats[@]}"; do
    out=$out_dir/$BINARY-$version-$target$(suffix_of "$format")
    case $format in
      appimage | deb | rpm | msi | nsis | dmg) cp "$(bundle_file "$triple" "$format")" "$out" ;;
      tar.gz) make_tar "$triple" "$target" "$out" ;;
      zip) make_zip "$triple" "$target" "$out" ;;
      flatpak) make_flatpak "$(bundle_file "$triple" deb)" "$out" ;;
      snap) make_snap "$(bundle_file "$triple" deb)" "$out" ;;
    esac
    say "$target: $(basename "$out")"
  done
}

targets=()
formats=()
out_dir=
list=no
while (($# > 0)); do
  case $1 in
    --target)
      (($# > 1)) || usage
      targets+=("$2")
      shift 2
      ;;
    --format)
      (($# > 1)) || usage
      formats+=("$2")
      shift 2
      ;;
    --out)
      (($# > 1)) || usage
      out_dir=$2
      shift 2
      ;;
    --list)
      list=yes
      shift
      ;;
    *) usage ;;
  esac
done

# The targets of this machine; an assignment, so that a machine without targets ends the script.
hosts=$(host_targets)
if [[ $list == yes ]]; then
  for target in $hosts; do
    echo "$target: $(formats_of "$target")"
  done
  exit 0
fi
if ((${#targets[@]} == 0)); then
  read -r -a targets <<<"$hosts"
fi
for target in "${targets[@]}"; do
  triple_of "$target" >/dev/null
  # shellcheck disable=SC2086 # one word per target
  contains "$target" $hosts || fail "$target is not built on this machine; it builds $hosts"
done

command -v cargo >/dev/null || fail "no cargo; install Rust with rustup"
command -v npm >/dev/null || fail "no npm; install Node"

memory_limit=no
if command -v systemd-run >/dev/null && systemd-run --user --scope --quiet true 2>/dev/null; then
  memory_limit=yes
fi

version=$(cd "$app" && node -p "require('./apps/web/package.json').version")
target_dir=$(cd "$desktop" && cargo metadata --format-version 1 --no-deps |
  node -e "let s='';process.stdin.on('data',d=>s+=d).on('end',()=>console.log(JSON.parse(s).target_directory))")
if [[ $(host_os) == windows ]]; then
  # Cargo names the directory as Windows does; the tools of Git for Windows take it as Unix does.
  target_dir=$(cygpath -u "$target_dir")
fi
out_dir=${out_dir:-$root/dist/desktop/$version}
mkdir -p "$out_dir"
out_dir=$(cd "$out_dir" && pwd)
work=$(mktemp -d)
trap 'rm -rf "$work"' EXIT

if [[ ! -d $app/node_modules ]]; then
  say "installing the dependencies of the page (npm ci)"
  (cd "$app" && npm ci)
fi

for target in "${targets[@]}"; do
  if ((${#formats[@]} > 0)); then
    asked=()
    for format in "${formats[@]}"; do
      # shellcheck disable=SC2046 # one word per format
      if contains "$format" $(formats_of "$target"); then
        asked+=("$format")
      fi
    done
    ((${#asked[@]} > 0)) || fail "$target has none of the formats ${formats[*]}; it has $(formats_of "$target")"
  else
    read -r -a asked <<<"$(formats_of "$target")"
  fi
  build_target "$target" "${asked[@]}"
done

(cd "$out_dir" && rm -f SHA256SUMS.txt && checksums -- * >SHA256SUMS.txt.part && mv SHA256SUMS.txt.part SHA256SUMS.txt)
say "done: $out_dir"
