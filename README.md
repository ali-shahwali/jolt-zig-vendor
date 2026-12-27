# jolt-zig-vendor

Zig bindings to [Jolt Physics](https://github.com/jrouwe/JoltPhysics) 5.6.0 through [joltc](https://github.com/amerkoleci/joltc), with prebuilt static libraries. Unlike Jolt's default build, Jolt is built cross-platform deterministic (`JPH_CROSS_PLATFORM_DETERMINISTIC`), so results match across CPUs, operating systems and compilers. The `jolt` module holds the joltc API (`JPH_*`) and extensions (`JPHX_*`).

Fetch a [release](https://github.com/ali-shahwali/jolt-zig-vendor/releases) tag:

```sh
zig fetch --save=jolt https://github.com/ali-shahwali/jolt-zig-vendor/archive/refs/tags/<tag>.tar.gz
```

```zig
const jolt = b.dependency("jolt", .{ .target = target, .optimize = optimize }).module("jolt");
```

Prebuilt: `aarch64` and `x86_64` on `macos`, `linux-gnu` and `windows-gnu`, and `wasm32-wasi`, debug and fast. Another target fails to build, `-Dsource=true` (`.source = true` from a dependency) builds from source. The libraries link Zig 0.17.1 libc++, so use the same Zig version.

## WebAssembly

The `wasm32-wasi` library has threads on, and SIMD in the fast build. It needs the C and C++ libraries of the [wasi-sdk](https://github.com/WebAssembly/wasi-sdk) 33 sysroot, from `lib/wasm32-wasip1-threads`: Zig's own have no threads on WASI.

The `jolt` module holds only the bindings. Compile your code to an object, then link it with the library in an executable that has no Zig root:

```zig
exe.root_module.addObject(object);
exe.root_module.addObjectFile(jolt_dependency.namedLazyPath("library"));
```

Start threads with `pthread_create`. In Zig 0.17.1, a `std.Thread` on WASI has 63 KiB of stack, which Jolt's jobs overrun.
