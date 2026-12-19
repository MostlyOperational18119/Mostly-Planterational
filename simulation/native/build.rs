use std::{env, fs, path::PathBuf};

fn main() {
    println!("cargo:rerun-if-env-changed=MUJOCO_DIR");
    println!("cargo:rerun-if-changed=src/physics.c");
    let root = env::var_os("MUJOCO_DIR")
        .map(PathBuf::from)
        .unwrap_or_else(|| PathBuf::from("../mujoco"))
        .canonicalize()
        .expect(
            "Install MuJoCo 4.1 in simulation/mujoco or set MUJOCO_DIR (see simulation/README.md)",
        );
    let target = env::var("CARGO_CFG_TARGET_OS").unwrap();
    let mut shim = cc::Build::new();
    shim.file("src/physics.c");
    if target == "macos" {
        println!("cargo:rustc-link-lib=framework=OpenGL");
        if root.ends_with("mujoco.framework") {
            let parent = root.parent().unwrap().display();
            shim.flag(format!("-F{parent}")).compile("physics");
            println!("cargo:rustc-link-search=framework={parent}");
            println!("cargo:rustc-link-lib=framework=mujoco");
            println!("cargo:rustc-link-arg=-Wl,-rpath,{parent}");
            return;
        }
    }

    let lib = root.join("lib");
    shim.include(root.join("include")).compile("physics");
    println!("cargo:rerun-if-changed={}", lib.display());
    println!("cargo:rustc-link-search=native={}", lib.display());
    // The standalone dylib from a macOS wheel still has a framework install
    // name. Mirror that layout inside Cargo's ignored build directory.
    if target == "macos" {
        let name = "libmujoco.4.1.0.dylib";
        if lib.join(name).exists() {
            let out = PathBuf::from(env::var_os("OUT_DIR").unwrap());
            let dir = out.join("mujoco.framework/Versions/A");
            fs::create_dir_all(&dir).unwrap();
            fs::copy(lib.join(name), dir.join(name)).unwrap();
            fs::copy(lib.join(name), out.join("libmujoco.dylib")).unwrap();
            println!("cargo:rustc-link-search=native={}", out.display());
            println!("cargo:rustc-link-arg=-Wl,-rpath,{}", out.display());
        }
    }
    if target != "windows" {
        println!("cargo:rustc-link-arg=-Wl,-rpath,{}", lib.display());
    }
    println!("cargo:rustc-link-lib=dylib=mujoco");
}
