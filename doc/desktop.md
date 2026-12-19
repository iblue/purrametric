# The desktop app

## Goal

purrametric runs as a desktop app on Linux, Windows, macOS and FreeBSD, on the processors these systems run on, and is distributed in the package formats users of each system expect. One script builds every package the machine it runs on can build.

## Principle

**The desktop app is a third transport of the same kernel and a third environment of the same UI.** The kernel runs natively inside the app's process, on its thread pool, exactly as behind the debug server; the UI is the same React app as in the browser. Nothing above the transport and the environment knows that it runs on a desktop.

- **Kernel:** the app's process hosts sessions as the debug server does: one session per ID, the requests of one session one after the other, a stop of an exchange through its number, reproduction files of bugs in a directory. This hosting is one implementation in `pm-api` (module `host`), used by the debug server over HTTP and by the desktop app over the IPC of its webview. The UI's transport for both is one class over a channel (`SessionTransport`): HTTP or IPC.
- **Shell:** Tauri 2. It shows the UI in the system's webview (WebView2 on Windows, WKWebView on macOS, WebKitGTK on Linux and FreeBSD) and lets the page call commands in Rust. The shell is a Cargo workspace of its own (`desktop/`), apart from the kernel's, so that the kernel's build, tests and lints neither compile the shell's dependencies nor need the system libraries of the webviews.
- **Environment:** where the browser has a file input, a download and a new tab, the desktop app has the system's dialogs to open and save a file and the system's browser for a page (`desktopEnvironment` in the UI).
- **One binary per target, many packages of it:** a target is an operating system and a processor (a Rust target triple). It is built once, on a machine of its operating system; every format of the target packs that one binary. The bundler of Tauri makes the installers (MSI, NSIS, DMG, AppImage, DEB, RPM), the script the archives (portable ZIP, tar.gz), and Flatpak and Snap repack the DEB. A target is never built a second time for a format.
- **Built where it is legal and reliable:** macOS only on macOS (the license of Apple's SDK binds it to Apple hardware), MSI only on Windows (WiX), Linux and FreeBSD each on their own system (the webview's libraries are those of the system). Windows needs no Windows: Linux x86_64 cross-compiles every Windows target with cargo-xwin (clang, lld, and the C runtime and SDK of Microsoft, which it downloads under Microsoft's license) and makes the NSIS installer with the system's `makensis`. A machine builds every target whose compiler it has: Windows x64 also builds x86 and ARM64, macOS both processors and the universal binary, Linux x86_64 the three Windows targets.
- **Portable instructions:** the distributed kernel is built for the baseline of each processor, not for the processor of the building machine (`target-cpu=native` applies only to builds in `kernel/`). Results are the same on every platform anyway: the kernel's arithmetic is deterministic by construction.

## Targets and formats

| Target            | Rust target                 | Built on         | Formats                                         |
| ----------------- | --------------------------- | ---------------- | ----------------------------------------------- |
| `linux-x86_64`    | `x86_64-unknown-linux-gnu`  | Linux x86_64     | AppImage, DEB, RPM, Flatpak, Snap, tar.gz       |
| `linux-aarch64`   | `aarch64-unknown-linux-gnu` | Linux aarch64    | AppImage, DEB, RPM, Flatpak, Snap, tar.gz       |
| `windows-x64`     | `x86_64-pc-windows-msvc`    | Windows x64, Linux x86_64 | NSIS installer (`-setup.exe`), portable ZIP; MSI on Windows |
| `windows-x86`     | `i686-pc-windows-msvc`      | Windows x64, Linux x86_64 | NSIS installer, portable ZIP; MSI on Windows   |
| `windows-arm64`   | `aarch64-pc-windows-msvc`   | Windows x64, Linux x86_64 | NSIS installer, portable ZIP                   |
| `macos-x86_64`    | `x86_64-apple-darwin`       | macOS            | DMG                                             |
| `macos-aarch64`   | `aarch64-apple-darwin`      | macOS            | DMG                                             |
| `macos-universal` | `universal-apple-darwin`    | macOS            | DMG                                             |
| `freebsd-x86_64`  | `x86_64-unknown-freebsd`    | FreeBSD x86_64   | tar.gz                                          |

Every Windows target gets an NSIS installer and a portable ZIP wherever it is built; an MSI only where WiX runs (Windows), and not for ARM64, for which the WiX Toolset 3 that Tauri's bundler uses makes no installer. FreeBSD gets only the archive: Tauri's bundler has no FreeBSD format and does not compile there (the script builds archives without it), and a port of the ports tree is a matter of its own.

Every file is named `purrametric-<version>-<target>.<extension>` (`-portable.zip` for the portable ZIP, `-setup.exe` for NSIS); `SHA256SUMS.txt` lists the checksums of every file of the run.

The version is that of the application (`app/apps/web/package.json`), with its suffix before a release (`2.0.0-alpha.1`). Windows Installer takes numbers only, so inside the MSI the script leaves the suffix out (`2.0.0`); the name of the file keeps it.

## What runs where

| Concern                 | Browser                            | Desktop                                                      |
| ----------------------- | ---------------------------------- | ------------------------------------------------------------ |
| Kernel                  | WebAssembly in a web worker, one thread | native, in the app's process, on its thread pool        |
| Stop of a request       | the worker is ended, the session lost | the kernel stops at its next check, the session lives on  |
| Open a file             | file input                         | the system's open dialog                                     |
| Save a file             | download                           | the system's save dialog                                     |
| Open a page             | new tab                            | the system's browser                                         |
| Parts, fonts, settings  | the browser's storage              | the storage of the system's webview, under the app's identifier |
| Bug reproduction files  | none                               | `bugs/` in the app's data directory                          |
| Files of the earlier application | located by the earlier kernel, WebAssembly in a worker of the page | the same, in the webview: the security policy lets the page compile WebAssembly of its own files |

## Identifier

The app's identifier is `de.purrametric.Purrametric`, after the domain of its website, `purrametric.de`. It names the Tauri app, the Flatpak and the data directory; changing it would move the users' data directory.

## Licenses

Every package carries a directory `licenses`, which `tools/notices.py` writes per target before the build:

| File | Content |
| --- | --- |
| `LICENSE.txt` | the [license of the application](../LICENSE) |
| `third-party.txt` | the Rust crates and npm packages in the program, with version, license and address, every license text once, and the notices of code of others adapted in our own |
| `rust-standard-library.html` | the notices of Rust's standard library, from the toolchain that builds the app |
| `fonts/` | the licenses of the bundled fonts |

**Rule: a package is listed if it is part of the program.** That is every crate reached through normal dependencies for the target without passing a procedural macro, and every npm package the page reaches through `dependencies`. Its texts are the license files it ships, also those of the sources of others inside it. A package without one gets the standard text of its license with its authors; without a standard text the packaging fails, so that no package goes out with a gap. What a package contains without saying so is added by hand in `tools/notices/additions` (the loader of WebView2 in `webview2-com-sys`). Code of others that our own code adapts belongs to no package: each has its notice in `tools/notices/adapted` (the gradient noise of the viewer).

## Sandboxes

Flatpak and Snap run the app in a sandbox. The webview opens a file through the system's portal, which reaches every file the user chooses; the dialog to save a file is GTK's own (the default of Tauri's dialog plugin on Linux), which sees only what the sandbox grants. Both packages therefore grant the user's home directory and removable media (`--filesystem=home`, `/media`, `/run/media`; the plugs `home` and `removable-media`), and the graphics card for WebGL 2. The dialog plugin's portal backend would make these grants unnecessary, but needs a portal on every system, which minimal desktops and FreeBSD often lack.

## Open points

- **Signing:** packages are not signed. macOS builds are signed ad hoc (Gatekeeper asks the user to allow the app); Windows shows SmartScreen. Signing needs a Developer ID (Apple, with notarization) and a code-signing certificate (Windows); both are secrets of the CI, not of the repository.
- **Automatic builds:** the workflow `.github/workflows/desktop.yml` runs the script on one runner per operating system, but only for a tag or when started by hand, not for every push.
- **FreeBSD** is built in a virtual machine of the CI; its webview (WebKitGTK from the ports) is not tested.
- **Headless CLI** (scripts and export without a window) is not part of this; it is a feature of its own.
