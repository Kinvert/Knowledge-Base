# Cross Compilation

Cross compilation runs a compiler on one system to produce a program for another. A successful link proves the toolchain found enough target objects and libraries to build the executable. It does **not** prove that the destination kernel can execute it or that the destination filesystem contains its loader. The quickest way to separate those questions on Linux is to inspect the [[ELF]] file before copying more libraries.

---

## 🧭 Which machine is which?

In GNU Autoconf terminology, **build** runs the build, **host** runs the resulting package, and **target** is the machine for which a *compiler being built* will generate code. When building an ordinary application on x86-64 for ARM64, its build is x86-64 and its host is ARM64. The cross compiler calls ARM64 its **target**. These descriptions refer to different artifacts, not contradictory architectures.

`aarch64-linux-gnu` identifies an architecture and Linux GNU ABI/toolchain convention, not a board model or minimum glibc version. A bare-metal ARM microcontroller and an ARM Linux board do not share a runtime merely because both contain ARM cores.

---

## 🧪 Build on x86-64, run as AArch64

On Debian/Ubuntu the example uses `gcc-aarch64-linux-gnu`, `libc6-dev-arm64-cross`, `binutils`, and `qemu-user`. Run in an empty scratch directory. The cross-compiler driver selects the target assembler, linker, startup objects, and C library; do not pass a native x86-64 `.o` or `.so` into the link.

```sh
cat > hello.c <<'EOF'
#include <stdio.h>
int main(void) { puts("hello from the target program"); return 0; }
EOF

aarch64-linux-gnu-gcc -O2 -o hello-arm64 hello.c
readelf -hW hello-arm64 | grep Machine
readelf -lW hello-arm64 | grep 'Requesting program interpreter'
readelf -dW hello-arm64 | grep NEEDED
qemu-aarch64 -L /usr/aarch64-linux-gnu ./hello-arm64
```

Read the outputs in order:

1. **Machine:** `AArch64` means the executable contains ARM64 code. Invoking it directly on an x86-64 kernel without a foreign-binary handler normally gives `Exec format error`. A configured `binfmt_misc` handler may transparently invoke QEMU instead.
2. **Interpreter:** a normal GNU AArch64 dynamic link requests `/lib/ld-linux-aarch64.so.1` in the `PT_INTERP` segment. On a native ARM64 system, a missing interpreter can make `execve` report `ENOENT` even though `hello-arm64` exists and is executable.
3. **Needed libraries:** `libc.so.6` is resolved **by the target loader**. A missing library after loader startup produces a different diagnostic from a missing interpreter. Having a file with the right soname still does not guarantee it exports the required symbol versions.
4. **Run:** `qemu-aarch64 -L …` supplies an interpreter prefix for the target userspace. The test exercises the binary and its libraries against the host Linux kernel through QEMU user-mode translation. It does not boot an ARM kernel, simulate the board's peripherals, or measure native timing.

---

## 📦 Sysroot is a build-time decision

A sysroot is a directory tree used as a logical target root when searching for system headers and libraries. `--sysroot=DIR` changes toolchain searches; it does **not** burn the build machine's `DIR` into the runtime interpreter path. Debian cross toolchains may use multiarch/cross prefixes as well. Inspect what the actual driver uses:

```sh
aarch64-linux-gnu-gcc -dumpmachine
aarch64-linux-gnu-gcc -print-sysroot
aarch64-linux-gnu-gcc -print-file-name=crt1.o
```

- Use headers, startup files, and link libraries from a compatible target SDK. Accidentally discovering build-host libraries through `pkg-config` can yield a configure success followed by a link failure. Restrict `PKG_CONFIG_LIBDIR` to target metadata and use `PKG_CONFIG_SYSROOT_DIR` where appropriate.
- A build-time code generator is a **build-machine program**, even if the code it generates will run on the target. Build and run the generator natively; compile its output with the cross toolchain.
- In CMake, select the platform, compilers, and sysroot via a toolchain file **before the first configure**. A compile-only feature check can succeed without the target runtime; a run check needs target execution, an emulator, or a justified supplied result.

---

## 🔎 Diagnose at the boundary that failed

| Observation | Inspect first | Distinguishes |
|---|---|---|
| `file in wrong format` while linking | `readelf -hW` on the suspect object/library | Wrong build input, not missing target CPU support at runtime |
| Existing executable: `Exec format error` | ELF machine and configured binary handlers | Unsupported format/ISA versus a missing file |
| Existing executable: `No such file or directory` | Exact `PT_INTERP` path on destination | Missing loader versus missing executable |
| `error while loading shared libraries` | `DT_NEEDED`, target loader search paths, target library files | Loader started but could not resolve a dependency |
| `GLIBC_… not found` | `readelf --version-info` and destination [[GLIBC]] | Same architecture and soname, incompatible symbol versions |
| `Illegal instruction` after startup | CPU feature baseline and compiler `-march` | Correct ELF machine does not imply all emitted instructions are supported |

With [[Static Linking]], a fully static build of this example (`aarch64-linux-gnu-gcc -static -o hello-static hello.c`, with target archives installed) has no `PT_INTERP` and needs no external ELF loader. It still needs the right CPU and kernel ABI. Static linking also does not package arbitrary runtime data, configuration, or devices.

---

## 📚 References

- [GNU Autoconf: specifying target triplets](https://www.gnu.org/software/autoconf/manual/autoconf-2.72/html_node/Specifying-Target-Triplets.html) — build/host/target vocabulary.
- [GCC directory options](https://gcc.gnu.org/onlinedocs/gcc/Directory-Options.html) and [GNU readelf](https://sourceware.org/binutils/docs/binutils/readelf.html) — search paths and artifact inspection.
- [QEMU user-mode emulation](https://www.qemu.org/docs/master/user/main.html) — foreign-architecture processes, interpreter prefix, and limits.
- [CMake toolchains](https://cmake.org/cmake/help/latest/manual/cmake-toolchains.7.html) — configuring compilers and target search roots.
